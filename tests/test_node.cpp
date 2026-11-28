#include <array>
#include <cmath>
#include <cstring>
#include <vector>

#include "check.hpp"
#include "core/node.hpp"

using namespace globalnav;

namespace {

class MockFlash : public hal::FlashStorage {
public:
    static constexpr size_t kPageSize = 2048;
    static constexpr size_t kPages = 2;

    MockFlash() { mem_.fill(0xFF); }
    size_t page_size() const override { return kPageSize; }
    size_t page_count() const override { return kPages; }

    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override
    {
        if (page >= kPages || offset + n > kPageSize) return false;
        std::memcpy(out, mem_.data() + page * kPageSize + offset, n);
        return true;
    }

    bool erase_page(size_t page) override
    {
        if (page >= kPages) return false;
        std::memset(mem_.data() + page * kPageSize, 0xFF, kPageSize);
        return true;
    }

    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override
    {
        if (page >= kPages || offset + n > kPageSize) return false;
        std::memcpy(mem_.data() + page * kPageSize + offset, data, n);
        return true;
    }

private:
    std::array<uint8_t, kPageSize * kPages> mem_{};
};

// Peer DroneCAN node on an in-process virtual CAN bus (acts as flight controller / allocator).
struct PeerHarness {
    alignas(8) uint8_t arena[8192]{};
    dc_node_t node{};
    dc_subscription_t subs[11]{};

    int nodestatus_count = 0;
    struct uavcan_protocol_NodeStatus last_status{};

    int fix2_count = 0;
    struct uavcan_equipment_gnss_Fix2 last_fix2{};

    int fix_legacy_count = 0;
    struct uavcan_equipment_gnss_Fix last_fix_legacy{};

    int aux_count = 0;
    struct uavcan_equipment_gnss_Auxiliary last_aux{};

    int timesync_count = 0;
    struct uavcan_protocol_GlobalTimeSync last_timesync{};

    bool got_node_info = false;
    struct uavcan_protocol_GetNodeInfoResponse node_info{};

    bool got_param_resp = false;
    struct uavcan_protocol_param_GetSetResponse param_resp{};

    bool got_opcode_resp = false;
    struct uavcan_protocol_param_ExecuteOpcodeResponse opcode_resp{};

    bool got_restart_resp = false;
    struct uavcan_protocol_RestartNodeResponse restart_resp{};

    bool got_update_resp = false;
    struct uavcan_protocol_file_BeginFirmwareUpdateResponse update_resp{};

    // Simple single-client dynamic node ID allocator state
    uint8_t alloc_uid[16]{};
    size_t alloc_uid_len = 0;
    uint8_t alloc_grant_id = 42;
    uint64_t now_us = 0;

    static void on_status(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (dc_decode_uavcan_protocol_NodeStatus(t->payload, t->length, &self->last_status, true) >= 0) {
            self->nodestatus_count++;
        }
    }

    static void on_fix2(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (dc_decode_uavcan_equipment_gnss_Fix2(t->payload, t->length, &self->last_fix2, true) >= 0) {
            self->fix2_count++;
        }
    }

    static void on_fix_legacy(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (dc_decode_uavcan_equipment_gnss_Fix(t->payload, t->length, &self->last_fix_legacy, true) >= 0) {
            self->fix_legacy_count++;
        }
    }

    static void on_aux(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (dc_decode_uavcan_equipment_gnss_Auxiliary(t->payload, t->length, &self->last_aux, true) >= 0) {
            self->aux_count++;
        }
    }

    static void on_timesync(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (dc_decode_uavcan_protocol_GlobalTimeSync(t->payload, t->length, &self->last_timesync, true) >= 0) {
            self->timesync_count++;
        }
    }

    static void on_alloc(dc_node_t* n, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        struct uavcan_protocol_dynamic_node_id_Allocation req{};
        if (dc_decode_uavcan_protocol_dynamic_node_id_Allocation(t->payload, t->length, &req, true) < 0) {
            return;
        }
        if (req.first_part_of_unique_id) {
            self->alloc_uid_len = 0;
        }
        for (size_t i = 0; i < req.unique_id.len && self->alloc_uid_len < 16; i++) {
            self->alloc_uid[self->alloc_uid_len++] = req.unique_id.data[i];
        }
        struct uavcan_protocol_dynamic_node_id_Allocation resp{};
        resp.first_part_of_unique_id = false;
        resp.unique_id.len = static_cast<uint8_t>(self->alloc_uid_len);
        std::memcpy(resp.unique_id.data, self->alloc_uid, self->alloc_uid_len);
        resp.node_id = (self->alloc_uid_len == 16) ? self->alloc_grant_id : 0;

        uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
        const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&resp, buf, true);
        if (len >= 0) {
            (void)dc_publish(n, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, 28,
                             buf, static_cast<uint16_t>(len), self->now_us);
        }
    }

    static void on_node_info_resp(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (!t->timed_out &&
            dc_decode_uavcan_protocol_GetNodeInfoResponse(t->payload, t->length, &self->node_info, true) >= 0) {
            self->got_node_info = true;
        }
    }

    static void on_param_resp(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (!t->timed_out &&
            dc_decode_uavcan_protocol_param_GetSetResponse(t->payload, t->length, &self->param_resp, true) >= 0) {
            self->got_param_resp = true;
        }
    }

    static void on_opcode_resp(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (!t->timed_out &&
            dc_decode_uavcan_protocol_param_ExecuteOpcodeResponse(t->payload, t->length, &self->opcode_resp, true) >= 0) {
            self->got_opcode_resp = true;
        }
    }

    static void on_restart_resp(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (!t->timed_out &&
            dc_decode_uavcan_protocol_RestartNodeResponse(t->payload, t->length, &self->restart_resp, true) >= 0) {
            self->got_restart_resp = true;
        }
    }

    static void on_update_resp(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        auto* self = static_cast<PeerHarness*>(u);
        if (!t->timed_out &&
            dc_decode_uavcan_protocol_file_BeginFirmwareUpdateResponse(t->payload, t->length, &self->update_resp, true) >= 0) {
            self->got_update_resp = true;
        }
    }

    bool init(uint8_t id)
    {
        const dc_subscription_t s[11] = {
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
             UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 2, on_status, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_GNSS_FIX2_ID, UAVCAN_EQUIPMENT_GNSS_FIX2_CRC_SEED,
             UAVCAN_EQUIPMENT_GNSS_FIX2_MAX_SIZE, 2, on_fix2, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_GNSS_FIX_ID, UAVCAN_EQUIPMENT_GNSS_FIX_CRC_SEED,
             UAVCAN_EQUIPMENT_GNSS_FIX_MAX_SIZE, 2, on_fix_legacy, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_GNSS_AUXILIARY_ID, UAVCAN_EQUIPMENT_GNSS_AUXILIARY_CRC_SEED,
             UAVCAN_EQUIPMENT_GNSS_AUXILIARY_MAX_SIZE, 2, on_aux, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID, UAVCAN_PROTOCOL_GLOBALTIMESYNC_CRC_SEED,
             UAVCAN_PROTOCOL_GLOBALTIMESYNC_MAX_SIZE, 2, on_timesync, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED,
             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 2, on_alloc, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID,
             UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE,
             1, nullptr, nullptr},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE,
             1, nullptr, nullptr},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE,
             1, nullptr, nullptr},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE,
             1, nullptr, nullptr},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE,
             1, nullptr, nullptr},
        };
        std::memcpy(subs, s, sizeof(subs));
        dc_node_config_t cfg{};
        cfg.node_id = id;
        cfg.interfaces = 1;
        cfg.tx_capacity = 48;
        cfg.tid_slots = 12;
        cfg.pending_requests = 6;
        cfg.subscriptions = subs;
        cfg.subscription_count = 11;
        return dc_node_init(&node, &cfg, arena, sizeof(arena)) == 0;
    }

    void exchange(GnssNode& dut, uint64_t t)
    {
        now_us = t;
        for (int round = 0; round < 4; round++) {
            while (const dc_frame_t* f = dut.peek_tx(t)) {
                dc_frame_t copy = *f;
                const bool ts = GnssNode::is_timesync_frame(copy);
                dut.pop_tx();
                if (ts) dut.on_timesync_tx_complete(t + 100ULL);
                (void)dc_rx_frame(&node, &copy, t + 100ULL);
            }
            while (const dc_frame_t* f = dc_tx_peek(&node, 0, t)) {
                dc_frame_t copy = *f;
                dc_tx_pop(&node, 0);
                dut.receive(copy.id, copy.data, copy.len, t + 100ULL);
            }
        }
        dc_node_tick(&node, t);
    }
};

void test_virtual_bus_end_to_end()
{
    MockFlash flash;
    Config cfg = Config::defaults();
    GnssNode dut;
    PeerHarness peer;
    CHECK(peer.init(100));  // peer flight controller at node ID 100

    NodeIdentity id{};
    id.name = "com.thiemar.globalnav-v1";
    id.hw_version_major = 1;
    id.hw_version_minor = 0;
    id.sw_version_major = 1;
    id.sw_version_minor = 0;
    id.vcs_commit = 0x1234ABCDU;
    id.image_crc = 0x1122334455667788ULL;
    for (uint8_t i = 0; i < 16; i++) id.unique_id[i] = static_cast<uint8_t>(0xA0U + i);

    uint64_t t = 100000ULL;
    CHECK(dut.init(cfg, &flash, id, 0 /* dynamic allocation */, 0xDEADBEEFU, t));

    std::vector<uint8_t> rtcm_rx;
    int cfg_change_count = 0;
    dut.set_rtcm_callback(
        [](const uint8_t* data, size_t len, uint8_t, void* u) {
            auto* vec = static_cast<std::vector<uint8_t>*>(u);
            vec->insert(vec->end(), data, data + len);
        },
        &rtcm_rx);
    dut.set_config_changed_callback(
        [](const Config&, void* u) { (*static_cast<int*>(u))++; }, &cfg_change_count);

    NodeStatusInput st{};
    st.gnss_configured = false;
    st.gnss_healthy = false;

    // 1. Dynamic node ID allocation over virtual bus.
    for (int i = 0; i < 400 && dut.node_id() == 0; i++) {
        t += 10000ULL;
        dut.tick(st, t);
        peer.exchange(dut, t);
    }
    CHECK(dut.node_id() == 42);

    // 2. Verify NodeStatus transitions from INITIALIZATION/WARNING to OPERATIONAL/OK.
    st.gnss_configured = true;
    st.gnss_healthy = true;
    st.pps_locked = true;
    st.sats_used = 12;
    st.fix_status = drivers::GnssFixStatus::fix_3d;
    t += 1100000ULL;
    dut.tick(st, t);
    peer.exchange(dut, t);
    CHECK(peer.nodestatus_count >= 1);
    CHECK(peer.last_status.mode == UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    CHECK(peer.last_status.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK);
    CHECK((peer.last_status.vendor_specific_status_code & 0x3FU) == 12U);
    CHECK(((peer.last_status.vendor_specific_status_code >> 6) & 0x03U) == 3U);
    CHECK((peer.last_status.vendor_specific_status_code & (1U << 8)) != 0U);
    CHECK((peer.last_status.vendor_specific_status_code & (1U << 9)) != 0U);

    // 3. GetNodeInfo service.
    CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                     UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 20, nullptr, 0, t,
                     PeerHarness::on_node_info_resp, &peer) >= 0);
    peer.exchange(dut, t);
    CHECK(peer.got_node_info);
    CHECK(peer.node_info.software_version.vcs_commit == 0x1234ABCDU);
    CHECK(peer.node_info.software_version.image_crc == 0x1122334455667788ULL);
    CHECK(peer.node_info.name.len == 24);
    CHECK(std::memcmp(peer.node_info.name.data, "com.thiemar.globalnav-v1", 24) == 0);
    CHECK(std::memcmp(peer.node_info.hardware_version.unique_id, id.unique_id, 16) == 0);

    // 4. Publish GNSS Solution (Fix2 + optional legacy Fix) and Auxiliary + GlobalTimeSync!
    dut.clock().on_pps(t - 20000ULL);
    drivers::GnssSolution sol{};
    sol.itow_ms = 556263000U;
    sol.rx_mono_us = t;
    sol.utc_us = 1795861845000000ULL;
    sol.utc_valid = true;
    sol.num_leap_seconds = 27;
    sol.lat_deg_1e8 = -3386880000LL;
    sol.lon_deg_1e8 = 15120930000LL;
    sol.height_ellipsoid_mm = 65000;
    sol.height_msl_mm = 42000;
    sol.vel_ned_m_s[0] = 10.5f;
    sol.vel_ned_m_s[1] = -2.25f;
    sol.vel_ned_m_s[2] = 0.5f;
    sol.h_acc_m = 1.5f;
    sol.v_acc_m = 2.0f;
    sol.s_acc_m_s = 0.25f;
    sol.pdop = 1.4f;
    sol.sats_used = 12;
    sol.status = drivers::GnssFixStatus::fix_3d;
    sol.mode = drivers::GnssMode::dgps;
    sol.sub_mode = drivers::GnssSubMode::dgps_sbas;
    sol.has_ecef = true;
    sol.ecef_pos_mm[0] = -4646000000LL;
    sol.ecef_pos_mm[1] =  2553000000LL;
    sol.ecef_pos_mm[2] = -3534000000LL;
    sol.ecef_vel_m_s[0] = 5.0f;
    sol.ecef_vel_m_s[1] = -2.5f;
    sol.ecef_vel_m_s[2] = 1.25f;
    sol.ecef_p_acc_m = 1.5f;
    sol.ecef_s_acc_m_s = 0.2f;

    // Enable legacy Fix temporarily to test both Fix2 and Fix.
    CHECK(cfg.set(ParamId::pub_fix_legacy, 1));
    dut.publish_solution(sol, t);
    drivers::GnssAuxiliary aux{};
    aux.gdop = 1.9f;
    aux.pdop = 1.4f;
    aux.hdop = 0.9f;
    aux.vdop = 1.1f;
    aux.tdop = 1.0f;
    aux.ndop = 0.7f;
    aux.edop = 0.6f;
    aux.sats_visible = 15;
    aux.sats_used = 12;
    dut.publish_auxiliary(aux, t);
    dut.tick(st, t);
    peer.exchange(dut, t);

    CHECK(peer.fix2_count == 1);
    CHECK(peer.last_fix2.latitude_deg_1e8 == -3386880000LL);
    CHECK(peer.last_fix2.longitude_deg_1e8 == 15120930000LL);
    CHECK(peer.last_fix2.height_ellipsoid_mm == 65000);
    CHECK(peer.last_fix2.height_msl_mm == 42000);
    CHECK(peer.last_fix2.sats_used == 12);
    CHECK(peer.last_fix2.status == UAVCAN_EQUIPMENT_GNSS_FIX2_STATUS_3D_FIX);
    CHECK(peer.last_fix2.mode == UAVCAN_EQUIPMENT_GNSS_FIX2_MODE_DGPS);
    CHECK(peer.last_fix2.sub_mode == UAVCAN_EQUIPMENT_GNSS_FIX2_SUB_MODE_DGPS_SBAS);
    CHECK(peer.last_fix2.gnss_time_standard == UAVCAN_EQUIPMENT_GNSS_FIX2_GNSS_TIME_STANDARD_UTC);
    CHECK(peer.last_fix2.gnss_timestamp.usec == 1795861845000000ULL);
    CHECK(peer.last_fix2.num_leap_seconds == 27);
    CHECK(peer.last_fix2.covariance.len == 6);
    CHECK_NEAR(peer.last_fix2.covariance.data[0], 2.25f, 0.02f);
    CHECK_NEAR(peer.last_fix2.covariance.data[2], 4.0f, 0.02f);
    CHECK(peer.last_fix2.ecef_position_velocity.len == 1);
    CHECK(peer.last_fix2.ecef_position_velocity.data[0].position_xyz_mm[0] == -4646000000LL);

    CHECK(peer.fix_legacy_count == 1);
    CHECK(peer.last_fix_legacy.sats_used == 12);

    CHECK(peer.aux_count == 1);
    CHECK(peer.last_aux.sats_visible == 15);
    CHECK(peer.last_aux.sats_used == 12);
    CHECK_NEAR(peer.last_aux.hdop, 0.9f, 0.02f);

    // GlobalTimeSync: first broadcast prev_tx == 0; second (1 s later) carries hardware TX UTC timestamp!
    CHECK(peer.timesync_count == 1);
    CHECK(peer.last_timesync.previous_transmission_timestamp_usec == 0ULL);
    t += 1050000ULL;
    dut.tick(st, t);
    peer.exchange(dut, t);
    CHECK(peer.timesync_count == 2);
    CHECK(peer.last_timesync.previous_transmission_timestamp_usec > 1795861845000000ULL);

    // 5. RTCMStream broadcast from peer -> forwarded to RTCM callback.
    {
        struct uavcan_equipment_gnss_RTCMStream rtcm{};
        rtcm.protocol_id = UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_PROTOCOL_ID_RTCM3;
        rtcm.data.len = 4;
        rtcm.data.data[0] = 0xD3;
        rtcm.data.data[1] = 0x00;
        rtcm.data.data[2] = 0x01;
        rtcm.data.data[3] = 0x55;
        uint8_t buf[UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_MAX_SIZE];
        const int32_t n = dc_encode_uavcan_equipment_gnss_RTCMStream(&rtcm, buf, true);
        CHECK(n > 0);
        CHECK(dc_publish(&peer.node, UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_ID,
                         UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_CRC_SEED, 20, buf,
                         static_cast<uint16_t>(n), t) > 0);
        peer.exchange(dut, t);
        CHECK(rtcm_rx.size() == 4 && rtcm_rx[0] == 0xD3 && rtcm_rx[3] == 0x55);
    }

    // 6. param.GetSet (set gnss_rate_hz = 10) + ExecuteOpcode SAVE + reload verify!
    {
        struct uavcan_protocol_param_GetSetRequest req{};
        req.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
        req.value.integer_value = 10;
        const char* pname = "gnss_rate_hz";
        req.name.len = static_cast<uint8_t>(std::strlen(pname));
        std::memcpy(req.name.data, pname, req.name.len);
        uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE];
        const int32_t n = dc_encode_uavcan_protocol_param_GetSetRequest(&req, buf, true);
        peer.got_param_resp = false;
        CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
                         UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED, 20, buf,
                         static_cast<uint16_t>(n), t, PeerHarness::on_param_resp, &peer) >= 0);
        peer.exchange(dut, t);
        CHECK(peer.got_param_resp);
        CHECK(peer.param_resp.value.integer_value == 10);
        CHECK(cfg.get(ParamId::gnss_rate_hz) == 10);
        CHECK(cfg_change_count == 1);

        struct uavcan_protocol_param_ExecuteOpcodeRequest op{};
        op.opcode = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE;
        uint8_t opbuf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE];
        const int32_t opn = dc_encode_uavcan_protocol_param_ExecuteOpcodeRequest(&op, opbuf, true);
        peer.got_opcode_resp = false;
        CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
                         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED, 20, opbuf,
                         static_cast<uint16_t>(opn), t, PeerHarness::on_opcode_resp, &peer) >= 0);
        peer.exchange(dut, t);
        CHECK(peer.got_opcode_resp && peer.opcode_resp.ok);

        Config reloaded{};
        CHECK(config_load(flash, reloaded));
        CHECK(reloaded.get(ParamId::gnss_rate_hz) == 10);
    }

    // 7. RestartNode: invalid magic rejected, valid magic accepted.
    {
        struct uavcan_protocol_RestartNodeRequest req{};
        req.magic_number = 0x12345678ULL;
        uint8_t buf[UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE];
        int32_t n = dc_encode_uavcan_protocol_RestartNodeRequest(&req, buf, true);
        peer.got_restart_resp = false;
        CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
                         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, 20, buf,
                         static_cast<uint16_t>(n), t, PeerHarness::on_restart_resp, &peer) >= 0);
        peer.exchange(dut, t);
        CHECK(peer.got_restart_resp && !peer.restart_resp.ok);
        CHECK(dut.restart_action() == RestartAction::none);

        req.magic_number = UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER;
        n = dc_encode_uavcan_protocol_RestartNodeRequest(&req, buf, true);
        peer.got_restart_resp = false;
        CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
                         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, 20, buf,
                         static_cast<uint16_t>(n), t, PeerHarness::on_restart_resp, &peer) >= 0);
        peer.exchange(dut, t);
        CHECK(peer.got_restart_resp && peer.restart_resp.ok);
        CHECK(dut.restart_action() == RestartAction::reboot);
    }

    // 8. BeginFirmwareUpdate: source_node_id == 0 falls back to requester (100), extracts path.
    {
        struct uavcan_protocol_file_BeginFirmwareUpdateRequest req{};
        req.source_node_id = 0;
        const char* path = "com.thiemar.globalnav-v1-1.0-1.0.deadbeef.bin";
        req.image_file_remote_path.path.len = static_cast<uint8_t>(std::strlen(path));
        std::memcpy(req.image_file_remote_path.path.data, path, req.image_file_remote_path.path.len);
        uint8_t buf[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE];
        const int32_t n = dc_encode_uavcan_protocol_file_BeginFirmwareUpdateRequest(&req, buf, true);
        peer.got_update_resp = false;
        CHECK(dc_request(&peer.node, 42, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
                         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, 20, buf,
                         static_cast<uint16_t>(n), t, PeerHarness::on_update_resp, &peer) >= 0);
        peer.exchange(dut, t);
        CHECK(peer.got_update_resp);
        CHECK(peer.update_resp.error == UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK);
        CHECK(dut.restart_action() == RestartAction::firmware_update);
        CHECK(dut.update_request().server_node_id == 100);
        CHECK(std::strcmp(dut.update_request().path, path) == 0);
    }
}

}  // namespace

TEST_MAIN({
    test_virtual_bus_end_to_end();
})
