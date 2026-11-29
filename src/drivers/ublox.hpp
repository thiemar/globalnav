// Portable u-blox 7 (NEO-7N) UBX binary driver.
// Depends only on src/hal/interfaces.hpp (UART, optional RESET_N GPIO, optional PPS capture).
// Single-precision / integer arithmetic only.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace globalnav::drivers {

enum class GnssFixStatus : uint8_t {
    no_fix = 0,
    time_only = 1,
    fix_2d = 2,
    fix_3d = 3,
};

enum class GnssMode : uint8_t {
    single = 0,
    dgps = 1,
    rtk = 2,
    ppp = 3,
};

enum class GnssSubMode : uint8_t {
    dgps_other = 0,
    dgps_sbas = 1,
};

struct GnssSolution {
    uint32_t itow_ms = 0;
    uint64_t rx_mono_us = 0;        // monotonic timestamp when NAV-PVT arrived
    uint64_t utc_us = 0;            // UTC microseconds since 1970-01-01 (0 if unknown)
    uint64_t gps_us = 0;            // GPS microseconds since 1970-01-01 (0 if unknown)
    bool utc_valid = false;
    bool gps_time_valid = false;
    uint8_t num_leap_seconds = 0;   // DroneCAN convention (accumulated since 1972; 0 = unknown)

    int64_t lat_deg_1e8 = 0;
    int64_t lon_deg_1e8 = 0;
    int32_t height_ellipsoid_mm = 0;
    int32_t height_msl_mm = 0;
    float vel_ned_m_s[3]{};

    float h_acc_m = 0.0f;
    float v_acc_m = 0.0f;
    float s_acc_m_s = 0.0f;
    float pdop = 0.0f;

    uint8_t sats_used = 0;
    GnssFixStatus status = GnssFixStatus::no_fix;
    GnssMode mode = GnssMode::single;
    GnssSubMode sub_mode = GnssSubMode::dgps_other;

    // Optional ECEF position/velocity from UBX-NAV-SOL (same iTOW as NAV-PVT)
    bool has_ecef = false;
    int64_t ecef_pos_mm[3]{};
    float ecef_vel_m_s[3]{};
    float ecef_p_acc_m = 0.0f;
    float ecef_s_acc_m_s = 0.0f;
};

struct GnssAuxiliary {
    uint32_t itow_ms = 0;
    float gdop = 0.0f;
    float pdop = 0.0f;
    float hdop = 0.0f;
    float vdop = 0.0f;
    float tdop = 0.0f;
    float ndop = 0.0f;
    float edop = 0.0f;
    uint8_t sats_visible = 0;
    uint8_t sats_used = 0;
};

struct UbloxSettings {
    uint32_t target_baud = 0;
    uint8_t rate_hz = 0;
    uint8_t dyn_model = 0;
    uint8_t min_elev_deg = 0;
    bool sbas_enabled = false;

    static constexpr UbloxSettings defaults()
    {
        return UbloxSettings{115200U, 5U, 8U, 5U, true};
    }
};

struct UbloxStats {
    uint32_t rx_bytes = 0;
    uint32_t rx_frames = 0;
    uint32_t rx_bad_ck = 0;
    uint32_t rx_nmea = 0;
    uint32_t rx_nav_pvt = 0;
    uint32_t rx_nav_sol = 0;
    uint32_t rx_nav_dop = 0;
    uint32_t rx_nav_timegps = 0;
    uint32_t rx_nav_svinfo = 0;
    uint32_t config_retries = 0;
    uint32_t resets = 0;
    uint32_t rtcm_bytes = 0;
    uint32_t active_baud = 0;
    uint16_t hw_version_major = 0;
    char sw_version[32]{};
};

class UbloxDriver {
public:
    enum class State : uint8_t {
        reset_assert = 0,
        reset_wait,
        probe_baud,
        cfg_prt,
        cfg_rate,
        cfg_nav5,
        cfg_sbas,
        cfg_tp5,
        cfg_msg_pvt,
        cfg_msg_sol,
        cfg_msg_dop,
        cfg_msg_timegps,
        cfg_msg_svinfo,
        running,
    };

    void init(mucore::hal::UartPort* uart, mucore::hal::GpioOut* reset_n, const UbloxSettings& settings,
              uint64_t now_us);

    // Apply updated runtime settings (re-runs config steps if already running).
    void reconfigure(const UbloxSettings& settings, uint64_t now_us);

    // Drain UART bytes and advance the probe/config/watchdog state machine.
    void poll(uint64_t now_us);

    // Forward raw RTCM differential correction bytes to the NEO-7N UART.
    size_t inject_rtcm(const uint8_t* data, size_t len, uint64_t now_us);

    // Consume the latest complete navigation solution or auxiliary DOP update.
    bool take_solution(GnssSolution& out);
    bool take_auxiliary(GnssAuxiliary& out);

    State state() const { return state_; }
    bool configured() const { return state_ == State::running; }
    bool healthy(uint64_t now_us) const;
    const GnssSolution& last_solution() const { return latest_sol_; }
    const UbloxStats& stats() const { return stats_; }
    uint64_t last_rtcm_us() const { return last_rtcm_us_; }

    // Helper exposed for tests: write a framed UBX packet with Fletcher-8 checksum into out.
    static size_t encode_ubx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len,
                             uint8_t* out, size_t out_max);

private:
    static constexpr size_t max_payload_len = 128;

    enum class ParseState : uint8_t {
        sync1 = 0,
        sync2,
        cls,
        id,
        len1,
        len2,
        payload,
        ck_a,
        ck_b,
    };

    void feed_byte(uint8_t b, uint64_t now_us);
    void dispatch_frame(uint64_t now_us);
    void handle_ack(uint8_t id);
    void handle_mon_ver();
    void handle_nav_pvt(uint64_t now_us);
    void handle_nav_sol();
    void handle_nav_dop();
    void handle_nav_timegps();
    void handle_nav_svinfo();
    void flush_pending_solution();

    void send_ubx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len);
    void send_cfg_prt(uint32_t baud);
    void send_cfg_rate();
    void send_cfg_nav5();
    void send_cfg_sbas();
    void send_cfg_tp5();
    void send_cfg_msg(uint8_t msg_cls, uint8_t msg_id, uint8_t rate);
    void start_step(State next, uint64_t now_us);
    void send_current_step(uint64_t now_us);
    void start_hw_reset(uint64_t now_us);

    mucore::hal::UartPort* uart_ = nullptr;
    mucore::hal::GpioOut* reset_n_ = nullptr;
    UbloxSettings settings_{};
    UbloxStats stats_{};

    State state_ = State::reset_assert;
    uint64_t state_ts_us_ = 0;
    uint64_t last_rx_us_ = 0;
    uint64_t last_rtcm_us_ = 0;
    uint8_t probe_idx_ = 0;
    uint8_t retry_count_ = 0;
    uint8_t wait_ack_cls_ = 0;
    uint8_t wait_ack_id_ = 0;
    bool awaiting_ack_ = false;
    bool ack_received_ = false;
    bool nak_received_ = false;
    bool baud_detected_ = false;
    bool probe_repolled_ = false;

    // Minimal NMEA sentence checksum detector (used during autobaud at factory 9600 bps)
    uint8_t nmea_state_ = 0;  // 0=idle, 1=body, 2=hex1, 3=hex2
    uint8_t nmea_xor_ = 0;
    uint8_t nmea_hi_ = 0;
    uint8_t nmea_len_ = 0;

    // UBX stream parser
    ParseState pstate_ = ParseState::sync1;
    uint8_t p_cls_ = 0;
    uint8_t p_id_ = 0;
    uint16_t p_len_ = 0;
    uint16_t p_idx_ = 0;
    uint8_t p_ck_a_ = 0;
    uint8_t p_ck_b_ = 0;
    uint8_t p_rx_ck_a_ = 0;
    uint8_t p_buf_[max_payload_len]{};

    // Cached GPS time / leap second / SV count across messages
    bool have_leap_s_ = false;
    int8_t leap_s_ = 0;
    bool have_gps_week_ = false;
    uint16_t gps_week_ = 0;
    int32_t gps_ftow_ns_ = 0;
    uint8_t sats_visible_ = 0;

    // Cached ECEF solution from NAV-SOL (matched by iTOW to NAV-PVT)
    bool have_sol_ecef_ = false;
    uint32_t sol_ecef_itow_ = 0;
    int64_t sol_ecef_pos_mm_[3]{};
    float sol_ecef_vel_m_s_[3]{};
    float sol_ecef_p_acc_m_ = 0.0f;
    float sol_ecef_s_acc_m_s_ = 0.0f;

    // Pending solution buffered briefly so NAV-SOL arriving right after NAV-PVT attaches atomically
    bool pending_sol_ = false;
    GnssSolution staged_sol_{};

    // Ready-to-consume outputs
    bool solution_ready_ = false;
    GnssSolution latest_sol_{};
    bool aux_ready_ = false;
    GnssAuxiliary latest_aux_{};
};

}  // namespace globalnav::drivers
