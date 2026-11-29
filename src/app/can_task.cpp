// DroneCAN rate group (Group 2, 200 Hz + woken immediately on CAN RX or new GNSS fix, priority 7).
// Owns GnssNode, Config, and the CAN bus TX/RX pump, plus reboot / µBL firmware-update handoff.
#include "app/app.hpp"

#include <cstring>

#include "board/board.hpp"
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"
#include "mucore/mubl/mubl.hpp"

namespace globalnav::app {

namespace {

GnssNode g_node;
Config* g_config = nullptr;
mucore::hal::CanErrorTracker g_can_errors;
uint64_t g_restart_deadline_us = 0;

void on_rtcm_stream(const uint8_t* data, size_t len, uint8_t, void*)
{
    (void)shared().rtcm_bytes.write(data, len);
}

void on_config_changed(const Config& cfg, void*)
{
    (void)shared().ublox_reconfig.push(make_ublox_settings(cfg));
}

void on_can_rx_wakeup()
{
    mucore::sched::scheduler().wake(can_group);
}

void install_can_filters(mucore::hal::CanBus& can, uint8_t node_id)
{
    if (node_id >= 1U && node_id <= 127U) {
        const mucore::hal::CanFilter filters[] = {
            mucore::hal::CanFilter::dronecan_service_request(node_id, 1U),
            mucore::hal::CanFilter::dronecan_message(UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_ID, 0U),
            mucore::hal::CanFilter::dronecan_message(UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID, 0U),
        };
        (void)can.set_filters(filters, sizeof(filters) / sizeof(filters[0]));
    } else {
        const mucore::hal::CanFilter filters[] = {
            mucore::hal::CanFilter::dronecan_message(UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_ID, 0U),
            mucore::hal::CanFilter::dronecan_message(UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID, 0U),
        };
        (void)can.set_filters(filters, sizeof(filters) / sizeof(filters[0]));
    }
}

void pump_tx(mucore::hal::CanBus& can, uint64_t now_us)
{
    while (const dc_frame_t* f = g_node.peek_tx(now_us)) {
        const bool track = GnssNode::is_timesync_frame(*f);
        if (!can.transmit(f->id, f->data, f->len, track)) {
            break;
        }
        g_node.pop_tx();
    }
}

}  // namespace

void can_init(Config& cfg, const mucore::mubl::HandoffInfo& handoff, uint64_t now_us)
{
    g_config = &cfg;
    g_restart_deadline_us = 0;
    const auto& bd = board::describe();

    // Determine CAN bitrate: explicit parameter > µBL handoff > 1 Mbps default.
    uint32_t bitrate = static_cast<uint32_t>(cfg.get(ParamId::can_bitrate));
    if (bitrate == 0U) {
        bitrate = handoff.can_bitrate;
    }
    if (bitrate == 0U) {
        bitrate = 1000000U;
    }

    // Node ID comes exclusively from static configuration or µBL's dynamic allocation handoff.
    // The application never performs dynamic node ID allocation itself.
    uint8_t node_id = static_cast<uint8_t>(cfg.get(ParamId::can_node_id));
    if (node_id == 0U && handoff.valid && handoff.can_node_id > 0U && handoff.can_node_id <= 127U) {
        node_id = handoff.can_node_id;
    }

    if (bd.can != nullptr) {
        (void)bd.can->init(bitrate, false);
        install_can_filters(*bd.can, node_id);
        g_can_errors.reset(bd.can->rx_dropped());
    }

    NodeIdentity id{};
    id.name = mucore::mubl::board_name();
    id.hw_version_major = mucore::mubl::hw_version_major();
    id.hw_version_minor = mucore::mubl::hw_version_minor();
    id.sw_version_major = mucore::mubl::sw_version_major();
    id.sw_version_minor = mucore::mubl::sw_version_minor();
    id.vcs_commit = mucore::mubl::git_hash();
    id.image_crc = mucore::mubl::image_crc();
    std::memset(id.unique_id, 0, sizeof(id.unique_id));
    (void)mucore::platform::unique_id(id.unique_id, sizeof(id.unique_id));

    (void)g_node.init(cfg, bd.config_flash, id, node_id, now_us);
    g_node.set_rtcm_callback(on_rtcm_stream, nullptr);
    g_node.set_config_changed_callback(on_config_changed, nullptr);

    board::set_can_rx_wakeup(on_can_rx_wakeup);
}

void can_task()
{
    const uint64_t now = mucore::platform::time_us();
    const auto& bd = board::describe();
    if (bd.can == nullptr) return;
    auto& can = *bd.can;
    auto& sh = shared();

    // Feed hardware TX completion timestamp for GlobalTimeSync master broadcasts.
    uint64_t tx_ts = 0;
    if (can.take_tx_timestamp(tx_ts)) {
        g_node.on_timesync_tx_complete(tx_ts);
    }

    // Drain received CAN frames into sfwa/dronecan.
    mucore::hal::CanFrame frame{};
    while (can.receive(frame)) {
        g_node.receive(frame.id, frame.data, frame.len, frame.ts_us);
    }

    // Feed PPS captures to the time sync clock before publishing solutions.
    uint64_t pps_ts = 0;
    while (sh.pps_pulses.pop(pps_ts)) {
        g_node.clock().on_pps(pps_ts);
    }

    // Publish queued GNSS fixes and auxiliary DOP reports.
    drivers::GnssSolution sol{};
    while (sh.solutions.pop(sol)) {
        g_node.publish_solution(sol, now);
    }

    drivers::GnssAuxiliary aux{};
    while (sh.auxiliaries.pop(aux)) {
        g_node.publish_auxiliary(aux, now);
    }

    const bool can_err = g_can_errors.poll(can, now);
    const bool pps_ok = g_node.clock().pps_locked(now);
    sh.can_errors.store(can_err, std::memory_order_relaxed);
    sh.pps_locked.store(pps_ok, std::memory_order_relaxed);

    NodeStatusInput st{};
    st.gnss_configured = sh.gnss_configured.load(std::memory_order_relaxed);
    st.gnss_healthy = sh.gnss_healthy.load(std::memory_order_relaxed);
    st.gnss_rx_seen = sh.gnss_rx_seen.load(std::memory_order_relaxed);
    st.gnss_state = sh.gnss_state.load(std::memory_order_relaxed);
    st.pps_locked = pps_ok;
    st.rtcm_active = sh.rtcm_active.load(std::memory_order_relaxed);
    st.can_errors = can_err;
    st.prev_fault = (mucore::fault::last() != nullptr);
    st.sats_used = sh.sats_used.load(std::memory_order_relaxed);
    st.fix_status = static_cast<drivers::GnssFixStatus>(sh.fix_status.load(std::memory_order_relaxed));

    g_node.tick(st, now);
    pump_tx(can, now);

    // Handle RestartNode or BeginFirmwareUpdate once the response frame has drained from CAN TX.
    const RestartAction action = g_node.restart_action();
    if (action != RestartAction::none) {
        if (g_restart_deadline_us == 0U) {
            g_restart_deadline_us = now + 200000ULL;  // allow up to 200 ms for response TX
        }
        if ((g_node.tx_empty() && can.tx_idle()) || now >= g_restart_deadline_us) {
            if (action == RestartAction::firmware_update) {
                const auto& req = g_node.update_request();
                mucore::mubl::request_firmware_update(g_node.node_id(), can.bitrate(),
                                                      req.server_node_id, req.path);
            }
            mucore::platform::reset();
        }
    }
}

}  // namespace globalnav::app
