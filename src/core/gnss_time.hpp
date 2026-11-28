// Pure-integer GNSS/UTC epoch conversions, TIMEPULSE (1PPS) clock discipline,
// and DroneCAN uavcan.protocol.GlobalTimeSync master/slave state machine.
// Single-precision / integer only (no double-precision arithmetic).
#pragma once

#include <cstdint>

namespace globalnav {

// Convert civil UTC date/time (year >= 1970) plus signed nanosecond offset (as in UBX NAV-PVT)
// to microseconds since 1970-01-01T00:00:00Z. Returns 0 if date/time fields are out of range.
uint64_t civil_to_utc_us(uint16_t year, uint8_t month, uint8_t day,
                         uint8_t hour, uint8_t min, uint8_t sec, int32_t nano);

// Convert GPS week + iTOW (ms) + fTOW (ns) to GPS time in microseconds since 1970-01-01T00:00:00
// (following DroneCAN Fix2 convention: GPS epoch 1980-01-06 is 315964800 s after 1970-01-01).
uint64_t gps_to_gps_epoch_us(uint16_t week, uint32_t itow_ms, int32_t ftow_ns);

// Convert GPS week + iTOW (ms) + fTOW (ns) and UBX GPS-UTC leap seconds (e.g. 18 since 2017)
// to UTC microseconds since 1970-01-01T00:00:00Z.
uint64_t gps_to_utc_us(uint16_t week, uint32_t itow_ms, int32_t ftow_ns, int8_t gps_utc_leap_s);

// UBX NAV-TIMEGPS reports GPS - UTC (18 s since 2017); DroneCAN Fix2.num_leap_seconds counts
// accumulated leap seconds since 1972 (27 s since 2017, i.e., gps_utc_leap_s + 9).
inline uint8_t ubx_leap_to_dronecan(int8_t gps_utc_leap_s, bool valid)
{
    if (!valid || gps_utc_leap_s < 0) return 0;
    const int32_t total = static_cast<int32_t>(gps_utc_leap_s) + 9;
    return (total > 0 && total <= 255) ? static_cast<uint8_t>(total) : 0;
}

class TimeSyncClock {
public:
    static constexpr uint64_t master_period_us = 1000000ULL;    // 1 Hz (spec: 40..1100 ms)
    static constexpr uint64_t min_period_us    = 40000ULL;      // 40 ms
    static constexpr uint64_t max_period_us    = 1100000ULL;    // 1100 ms
    static constexpr uint64_t master_timeout_us = 2200000ULL;   // 2200 ms (spec recommended)
    static constexpr uint64_t pps_timeout_us   = 2500000ULL;    // PPS considered stale after 2.5 s

    void reset();

    // Feed a hardware TIMEPULSE (1PPS) rising-edge monotonic capture timestamp.
    void on_pps(uint64_t pps_mono_us);

    // Feed a valid GNSS UTC epoch timestamp (from NAV-PVT/TIMEGPS) paired with the
    // monotonic timestamp at which the message was received.
    void on_gnss_utc(uint64_t gnss_utc_us, uint64_t rx_mono_us);

    // Feed an incoming DroneCAN uavcan.protocol.GlobalTimeSync broadcast from another node.
    void on_timesync_rx(uint8_t source_node_id, uint8_t transfer_id,
                        uint64_t prev_tx_timestamp_us, uint64_t rx_mono_us);

    // Record the hardware TX completion timestamp of our own GlobalTimeSync broadcast.
    void on_timesync_tx_complete(uint64_t tx_mono_us);

    // Check whether it is time to transmit a GlobalTimeSync broadcast as master.
    // Returns true and writes previous_transmission_timestamp_usec when ready.
    bool poll_master_tx(uint8_t own_node_id, bool master_enabled, uint64_t now_mono_us,
                        uint64_t& out_prev_tx_ts_us);

    // Convert a local monotonic microsecond timestamp to synchronized global network time.
    // Returns 0 if no global time reference is currently synchronized.
    uint64_t monotonic_to_global(uint64_t mono_us, uint64_t now_mono_us) const;

    // Convert a local monotonic timestamp to PPS/GNSS-disciplined UTC time (0 if unavailable).
    uint64_t monotonic_to_gnss_utc(uint64_t mono_us) const;

    bool pps_locked(uint64_t now_mono_us) const;
    bool gnss_time_valid() const { return gnss_valid_; }
    bool is_synced(uint64_t now_mono_us) const;
    bool is_master(uint8_t own_node_id, bool master_enabled, uint64_t now_mono_us) const;
    uint8_t active_master_id() const { return ext_master_id_; }
    uint32_t pps_lock_count() const { return pps_lock_count_; }

private:
    // GNSS / PPS discipline state: utc_us = mono_us + gnss_offset_us_
    bool gnss_valid_ = false;
    int64_t gnss_offset_us_ = 0;
    uint64_t last_gnss_mono_us_ = 0;

    bool pps_seen_ = false;
    bool pps_locked_ = false;
    uint64_t last_pps_mono_us_ = 0;
    uint64_t prev_pps_mono_us_ = 0;
    uint32_t pps_lock_count_ = 0;

    // External GlobalTimeSync master tracking (slave state)
    uint8_t ext_master_id_ = 0;
    uint8_t ext_last_tid_ = 0;
    uint64_t ext_last_rx_mono_us_ = 0;
    bool ext_synced_ = false;
    int64_t ext_offset_us_ = 0;
    uint64_t ext_sync_mono_us_ = 0;

    // Local GlobalTimeSync master state
    bool master_tx_started_ = false;
    uint64_t master_last_sched_us_ = 0;
    bool master_have_prev_tx_ = false;
    uint64_t master_prev_tx_global_us_ = 0;
};

}  // namespace globalnav
