// Portable DroneCAN GNSS node built on sfwa/dronecan (src/dronecan/dronecan.[ch]).
// Touches no hardware registers, so host tests exercise the exact same node logic over a virtual bus.
#pragma once

#include <cstddef>
#include <cstdint>

#include "core/config.hpp"
#include "core/gnss_time.hpp"
#include "dronecan.h"
#include "drivers/ublox.hpp"
#include "hal/interfaces.hpp"

namespace globalnav {

struct NodeIdentity {
    const char* name = "com.thiemar.globalnav-v1";
    uint8_t hw_version_major = 1;
    uint8_t hw_version_minor = 0;
    uint8_t sw_version_major = 1;
    uint8_t sw_version_minor = 0;
    uint32_t vcs_commit = 0;
    uint64_t image_crc = 0;
    uint8_t unique_id[16]{};
};

enum class RestartAction : uint8_t {
    none = 0,
    reboot,
    firmware_update,
};

struct FirmwareUpdateRequest {
    uint8_t server_node_id = 0;
    char path[201]{};
};

struct NodeStatusInput {
    bool gnss_configured = false;
    bool gnss_healthy = false;
    bool pps_locked = false;
    bool rtcm_active = false;
    bool can_errors = false;
    bool prev_fault = false;
    uint8_t sats_used = 0;
    drivers::GnssFixStatus fix_status = drivers::GnssFixStatus::no_fix;
};

using RtcmCallback = void (*)(const uint8_t* data, size_t len, uint8_t protocol_id, void* user);
using ConfigChangedCallback = void (*)(const Config& cfg, void* user);

class GnssNode {
public:
    static constexpr size_t tx_capacity = 48;
    static constexpr size_t arena_size = 3584;

    bool init(Config& config, hal::FlashStorage* flash, const NodeIdentity& identity,
              uint8_t initial_node_id, uint32_t random_seed, uint64_t now_us);

    void set_rtcm_callback(RtcmCallback cb, void* user)
    {
        rtcm_cb_ = cb;
        rtcm_user_ = user;
    }

    void set_config_changed_callback(ConfigChangedCallback cb, void* user)
    {
        cfg_cb_ = cb;
        cfg_user_ = user;
    }

    // Feed a received CAN frame (extended 29-bit ID, arrival monotonic timestamp).
    void receive(uint32_t can_id, const uint8_t* data, size_t len, uint64_t rx_mono_us);

    // Peek/pop queued TX frames from sfwa/dronecan's priority queue.
    const dc_frame_t* peek_tx(uint64_t now_us);
    void pop_tx();
    bool tx_empty();

    // True if the frame returned by peek_tx() is a GlobalTimeSync broadcast that should
    // record a hardware TX completion timestamp.
    static bool is_timesync_frame(const dc_frame_t& frame);

    // Notify that a tracked GlobalTimeSync frame finished transmitting on the bus.
    void on_timesync_tx_complete(uint64_t tx_mono_us);

    // Periodic tick: runs sfwa/dronecan timers, NodeStatus, dynamic node ID allocation,
    // and GlobalTimeSync master broadcasts.
    void tick(const NodeStatusInput& status, uint64_t now_us);

    // Publish GNSS updates produced by the u-blox driver.
    void publish_solution(const drivers::GnssSolution& sol, uint64_t now_us);
    void publish_auxiliary(const drivers::GnssAuxiliary& aux, uint64_t now_us);

    TimeSyncClock& clock() { return clock_; }
    const TimeSyncClock& clock() const { return clock_; }

    uint8_t node_id() const { return node_.node_id; }
    RestartAction restart_action() const { return restart_; }
    const FirmwareUpdateRequest& update_request() const { return update_req_; }
    const dc_node_stats_t& transport_stats() const { return node_.stats; }
    uint8_t health() const { return services_.info.status.health; }
    uint8_t mode() const { return services_.info.status.mode; }
    uint16_t vendor_status() const { return services_.info.status.vendor_specific_status_code; }

private:
    static uint32_t next_random_(void* user);
    static void on_rtcm_(dc_node_t* node, const dc_transfer_t* t, void* user);
    static void on_timesync_(dc_node_t* node, const dc_transfer_t* t, void* user);
    static void on_param_getset_(dc_node_t* node, const dc_transfer_t* t, void* user);
    static void on_param_opcode_(dc_node_t* node, const dc_transfer_t* t, void* user);
    static void on_restart_(dc_node_t* node, const dc_transfer_t* t, void* user);
    static void on_begin_update_(dc_node_t* node, const dc_transfer_t* t, void* user);

    void publish_fix2_(const drivers::GnssSolution& sol, uint64_t now_us);
    void publish_fix_legacy_(const drivers::GnssSolution& sol, uint64_t now_us);

    alignas(8) uint8_t arena_[arena_size]{};
    dc_node_t node_{};
    dc_services_t services_{};
    dc_subscription_t subs_[8]{};
    TimeSyncClock clock_{};

    Config* config_ = nullptr;
    hal::FlashStorage* flash_ = nullptr;
    RtcmCallback rtcm_cb_ = nullptr;
    void* rtcm_user_ = nullptr;
    ConfigChangedCallback cfg_cb_ = nullptr;
    void* cfg_user_ = nullptr;

    uint32_t rng_state_ = 0;
    uint64_t now_us_ = 0;
    uint64_t last_rx_mono_us_ = 0;
    RestartAction restart_ = RestartAction::none;
    FirmwareUpdateRequest update_req_{};
};

}  // namespace globalnav
