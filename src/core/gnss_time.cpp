#include "core/gnss_time.hpp"

namespace globalnav {

namespace {

constexpr uint64_t gps_unix_epoch_offset_s = 315964800ULL;  // 1980-01-06T00:00:00Z - 1970-01-01T00:00:00Z
constexpr uint64_t seconds_per_week = 604800ULL;

// Howard Hinnant's exact civil-from-days formula: days since 1970-01-01.
int64_t days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    y -= (m <= 2) ? 1 : 0;
    const int32_t era = (y >= 0 ? y : y - 399) / 400;
    const uint32_t yoe = static_cast<uint32_t>(y - era * 400);
    const uint32_t doy = (153U * (m + (m > 2 ? static_cast<uint32_t>(-3) : 9U)) + 2U) / 5U + d - 1U;
    const uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return static_cast<int64_t>(era) * 146097LL + static_cast<int64_t>(doe) - 719468LL;
}

uint64_t abs_diff_u64(uint64_t a, uint64_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

int64_t abs_i64(int64_t v)
{
    return v < 0 ? -v : v;
}

}  // namespace

uint64_t civil_to_utc_us(uint16_t year, uint8_t month, uint8_t day,
                         uint8_t hour, uint8_t min, uint8_t sec, int32_t nano)
{
    if (year < 1970 || month < 1 || month > 12 || day < 1 || day > 31 ||
        hour > 23 || min > 59 || sec > 60) {
        return 0;
    }
    const int64_t days = days_from_civil(year, month, day);
    if (days < 0) return 0;
    const int64_t total_s = days * 86400LL +
                            static_cast<int64_t>(hour) * 3600LL +
                            static_cast<int64_t>(min) * 60LL +
                            static_cast<int64_t>(sec);
    // Round nanoseconds to nearest microsecond (nano can be negative in UBX NAV-PVT).
    const int64_t frac_us = (nano >= 0) ? ((static_cast<int64_t>(nano) + 500LL) / 1000LL)
                                        : ((static_cast<int64_t>(nano) - 500LL) / 1000LL);
    const int64_t total_us = total_s * 1000000LL + frac_us;
    return total_us > 0 ? static_cast<uint64_t>(total_us) : 0ULL;
}

uint64_t gps_to_gps_epoch_us(uint16_t week, uint32_t itow_ms, int32_t ftow_ns)
{
    if (week == 0 && itow_ms == 0) return 0;
    const int64_t base_us = static_cast<int64_t>(gps_unix_epoch_offset_s +
                                                 static_cast<uint64_t>(week) * seconds_per_week) * 1000000LL +
                            static_cast<int64_t>(itow_ms) * 1000LL;
    const int64_t frac_us = (ftow_ns >= 0) ? ((static_cast<int64_t>(ftow_ns) + 500LL) / 1000LL)
                                           : ((static_cast<int64_t>(ftow_ns) - 500LL) / 1000LL);
    const int64_t result = base_us + frac_us;
    return result > 0 ? static_cast<uint64_t>(result) : 0ULL;
}

uint64_t gps_to_utc_us(uint16_t week, uint32_t itow_ms, int32_t ftow_ns, int8_t gps_utc_leap_s)
{
    const uint64_t gps_us = gps_to_gps_epoch_us(week, itow_ms, ftow_ns);
    if (gps_us == 0) return 0;
    const int64_t utc_us = static_cast<int64_t>(gps_us) - static_cast<int64_t>(gps_utc_leap_s) * 1000000LL;
    return utc_us > 0 ? static_cast<uint64_t>(utc_us) : 0ULL;
}

void TimeSyncClock::reset()
{
    *this = TimeSyncClock{};
}

void TimeSyncClock::on_pps(uint64_t pps_mono_us)
{
    if (pps_seen_) {
        const uint64_t dt = pps_mono_us - last_pps_mono_us_;
        // Validate 1 Hz cadence within +/- 5 ms (5000 ppm guard; ASDMB MEMS osc is +/- 50 ppm).
        if (dt >= 995000ULL && dt <= 1005000ULL && gnss_valid_) {
            // Predict the UTC instant of this PPS rising edge using the current offset, then
            // snap to the nearest exact integer UTC second boundary.
            const int64_t est_utc = static_cast<int64_t>(pps_mono_us) + gnss_offset_us_;
            if (est_utc > 0) {
                const uint64_t snapped_utc = ((static_cast<uint64_t>(est_utc) + 500000ULL) / 1000000ULL) * 1000000ULL;
                const int64_t new_offset = static_cast<int64_t>(snapped_utc) - static_cast<int64_t>(pps_mono_us);
                const int64_t err = new_offset - gnss_offset_us_;
                if (!pps_locked_ || abs_i64(err) > 20000LL) {
                    gnss_offset_us_ = new_offset;
                } else {
                    // Gently track crystal drift without introducing step jitter.
                    gnss_offset_us_ += err / 2;
                }
                pps_locked_ = true;
                pps_lock_count_++;
            }
        } else if (dt > 1005000ULL) {
            pps_locked_ = false;
        }
    }
    prev_pps_mono_us_ = last_pps_mono_us_;
    last_pps_mono_us_ = pps_mono_us;
    pps_seen_ = true;
}

void TimeSyncClock::on_gnss_utc(uint64_t gnss_utc_us, uint64_t rx_mono_us)
{
    if (gnss_utc_us == 0) return;

    // Coarse offset from message arrival (account for typical ~20 ms UBX nav+UART latency
    // only when no PPS edge is available to anchor the exact second boundary).
    const int64_t coarse_offset = static_cast<int64_t>(gnss_utc_us) - static_cast<int64_t>(rx_mono_us);

    if (!gnss_valid_) {
        gnss_offset_us_ = coarse_offset;
        gnss_valid_ = true;
        last_gnss_mono_us_ = rx_mono_us;
        // If a recent PPS pulse already arrived within the last 1 s, snap immediately!
        if (pps_seen_ && rx_mono_us >= last_pps_mono_us_ && (rx_mono_us - last_pps_mono_us_) < 950000ULL) {
            const uint64_t pps_utc_sec = (gnss_utc_us / 1000000ULL) * 1000000ULL;
            if (abs_diff_u64(gnss_utc_us, pps_utc_sec) < 950000ULL) {
                gnss_offset_us_ = static_cast<int64_t>(pps_utc_sec) - static_cast<int64_t>(last_pps_mono_us_);
                pps_locked_ = true;
                pps_lock_count_++;
            }
        }
        return;
    }

    last_gnss_mono_us_ = rx_mono_us;
    const int64_t err = coarse_offset - gnss_offset_us_;
    if (!pps_locked(rx_mono_us)) {
        // Without active PPS, track GNSS message timestamps with a slow filter (step on large jump).
        if (abs_i64(err) > 250000LL) {
            gnss_offset_us_ = coarse_offset;
        } else {
            gnss_offset_us_ += err / 8;
        }
    } else if (abs_i64(err) > 400000LL) {
        // Integer-second ambiguity correction (e.g. leap second or receiver time jump).
        const int64_t sec_jump = ((err >= 0) ? (err + 500000LL) : (err - 500000LL)) / 1000000LL;
        gnss_offset_us_ += sec_jump * 1000000LL;
    }
}

void TimeSyncClock::on_timesync_rx(uint8_t source_node_id, uint8_t transfer_id,
                                   uint64_t prev_tx_timestamp_us, uint64_t rx_mono_us)
{
    if (source_node_id == 0) return;

    const bool master_expired = (ext_master_id_ == 0) ||
                                (rx_mono_us >= ext_last_rx_mono_us_ &&
                                 (rx_mono_us - ext_last_rx_mono_us_) > master_timeout_us);

    // DroneCAN GlobalTimeSync arbitration: lower node ID wins mastership.
    if (master_expired || source_node_id < ext_master_id_) {
        ext_master_id_ = source_node_id;
        ext_last_tid_ = transfer_id;
        ext_last_rx_mono_us_ = rx_mono_us;
        return;
    }

    if (source_node_id != ext_master_id_) {
        return;
    }

    // Same master: verify consecutive transfer ID and valid inter-message period.
    const uint8_t expected_tid = static_cast<uint8_t>((ext_last_tid_ + 1U) & 0x1FU);
    const uint64_t dt = (rx_mono_us >= ext_last_rx_mono_us_) ? (rx_mono_us - ext_last_rx_mono_us_) : 0;

    if (transfer_id == expected_tid && prev_tx_timestamp_us != 0 &&
        dt >= min_period_us && dt <= max_period_us) {
        // prev_tx_timestamp_us is the global timestamp of the PREVIOUS message we received at ext_last_rx_mono_us_.
        const int64_t sample_offset = static_cast<int64_t>(prev_tx_timestamp_us) -
                                      static_cast<int64_t>(ext_last_rx_mono_us_);
        if (!ext_synced_ || abs_i64(sample_offset - ext_offset_us_) > 50000LL) {
            ext_offset_us_ = sample_offset;
        } else {
            ext_offset_us_ += (sample_offset - ext_offset_us_) / 4;
        }
        ext_synced_ = true;
        ext_sync_mono_us_ = rx_mono_us;
    }

    ext_last_tid_ = transfer_id;
    ext_last_rx_mono_us_ = rx_mono_us;
}

void TimeSyncClock::on_timesync_tx_complete(uint64_t tx_mono_us)
{
    const uint64_t g = monotonic_to_gnss_utc(tx_mono_us);
    if (g != 0) {
        master_prev_tx_global_us_ = g;
        master_have_prev_tx_ = true;
    }
}

bool TimeSyncClock::is_master(uint8_t own_node_id, bool master_enabled, uint64_t now_mono_us) const
{
    if (!master_enabled || own_node_id == 0 || !gnss_valid_) return false;
    const bool ext_active = (ext_master_id_ != 0) &&
                            (now_mono_us >= ext_last_rx_mono_us_) &&
                            ((now_mono_us - ext_last_rx_mono_us_) <= master_timeout_us);
    if (ext_active && ext_master_id_ < own_node_id) {
        return false;
    }
    return true;
}

bool TimeSyncClock::poll_master_tx(uint8_t own_node_id, bool master_enabled, uint64_t now_mono_us,
                                   uint64_t& out_prev_tx_ts_us)
{
    if (!is_master(own_node_id, master_enabled, now_mono_us)) {
        master_tx_started_ = false;
        master_have_prev_tx_ = false;
        return false;
    }

    if (master_tx_started_ && (now_mono_us - master_last_sched_us_) < master_period_us) {
        return false;
    }

    out_prev_tx_ts_us = master_have_prev_tx_ ? master_prev_tx_global_us_ : 0ULL;
    // Clear so we never send a stale previous timestamp if a frame fails to complete.
    master_have_prev_tx_ = false;
    master_tx_started_ = true;
    master_last_sched_us_ = now_mono_us;
    return true;
}

bool TimeSyncClock::pps_locked(uint64_t now_mono_us) const
{
    return pps_locked_ && (now_mono_us >= last_pps_mono_us_) &&
           ((now_mono_us - last_pps_mono_us_) <= pps_timeout_us);
}

uint64_t TimeSyncClock::monotonic_to_gnss_utc(uint64_t mono_us) const
{
    if (!gnss_valid_) return 0;
    const int64_t t = static_cast<int64_t>(mono_us) + gnss_offset_us_;
    return t > 0 ? static_cast<uint64_t>(t) : 0ULL;
}

uint64_t TimeSyncClock::monotonic_to_global(uint64_t mono_us, uint64_t now_mono_us) const
{
    // If an external GlobalTimeSync master is active and synchronized, use its timescale
    // so every node on the bus shares one network clock.
    const bool ext_fresh = ext_synced_ && (now_mono_us >= ext_sync_mono_us_) &&
                           ((now_mono_us - ext_sync_mono_us_) <= master_timeout_us);
    if (ext_fresh) {
        const int64_t t = static_cast<int64_t>(mono_us) + ext_offset_us_;
        return t > 0 ? static_cast<uint64_t>(t) : 0ULL;
    }
    return monotonic_to_gnss_utc(mono_us);
}

bool TimeSyncClock::is_synced(uint64_t now_mono_us) const
{
    const bool ext_fresh = ext_synced_ && (now_mono_us >= ext_sync_mono_us_) &&
                           ((now_mono_us - ext_sync_mono_us_) <= master_timeout_us);
    return ext_fresh || gnss_valid_;
}

}  // namespace globalnav
