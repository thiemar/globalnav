#include "check.hpp"
#include "core/gnss_time.hpp"

using namespace globalnav;

namespace {

void test_epoch_conversions()
{
    // 1970-01-01T00:00:01Z == 1,000,000 us
    CHECK(civil_to_utc_us(1970, 1, 1, 0, 0, 1, 0) == 1000000ULL);
    // 1980-01-06T00:00:00Z (GPS epoch) == 315,964,800 s
    CHECK(civil_to_utc_us(1980, 1, 6, 0, 0, 0, 0) == 315964800000000ULL);
    // 2000-02-29T12:00:00Z (divisible-by-400 leap day) == 951825600 s
    CHECK(civil_to_utc_us(2000, 2, 29, 12, 0, 0, 0) == 951825600000000ULL);
    // 2024-02-29T00:00:00Z == 1709164800 s
    CHECK(civil_to_utc_us(2024, 2, 29, 0, 0, 0, 0) == 1709164800000000ULL);
    // 2026-11-28T10:30:45.123456Z
    const uint64_t expected_2026 = 1795861845123456ULL;
    CHECK(civil_to_utc_us(2026, 11, 28, 10, 30, 45, 123456000) == expected_2026);
    // Negative UBX NAV-PVT nano offset (-500,000 ns = -500 us)
    CHECK(civil_to_utc_us(2026, 11, 28, 10, 30, 45, -500000) == 1795861844999500ULL);
    // Post-2038 check (2040-01-01T00:00:00Z == 2208988800 s)
    CHECK(civil_to_utc_us(2040, 1, 1, 0, 0, 0, 0) == 2208988800000000ULL);
    // Invalid date rejected
    CHECK(civil_to_utc_us(1969, 12, 31, 23, 59, 59, 0) == 0ULL);
    CHECK(civil_to_utc_us(2026, 13, 1, 0, 0, 0, 0) == 0ULL);

    // GPS week + iTOW + leap seconds (18 s since 2017):
    // 2026-11-28T10:30:45Z -> GPS time is +18 s = 1795861863 s.
    // Seconds since GPS epoch (315964800): 1,479,897,063 s = week 2446, tow 556,263 s.
    const uint64_t gps_us = gps_to_gps_epoch_us(2446, 556263000U, 0);
    CHECK(gps_us == 1795861863000000ULL);
    const uint64_t utc_from_gps = gps_to_utc_us(2446, 556263000U, 0, 18);
    CHECK(utc_from_gps == 1795861845000000ULL);
    CHECK(ubx_leap_to_dronecan(18, true) == 27);
    CHECK(ubx_leap_to_dronecan(18, false) == 0);
}

void test_pps_discipline()
{
    TimeSyncClock clk;
    const uint64_t utc_sec0 = 1795861845000000ULL;

    // Simulate a monotonic clock starting at 10,000,000 us with +20 us/s drift.
    // PPS rising edge at exact integer UTC seconds; NAV-PVT arrives 22 ms later.
    uint64_t mono_pps0 = 10000000ULL;
    clk.on_pps(mono_pps0);
    clk.on_gnss_utc(utc_sec0, mono_pps0 + 22000ULL);
    CHECK(clk.gnss_time_valid());
    CHECK(clk.pps_locked(mono_pps0 + 50000ULL));

    // At mono_pps0, PPS-disciplined UTC must match exact utc_sec0 (within 1 us, not 22 ms!).
    CHECK(clk.monotonic_to_gnss_utc(mono_pps0) == utc_sec0);

    // Next PPS 1,000,020 us later (20 ppm clock fast) -> should track drift cleanly.
    const uint64_t mono_pps1 = mono_pps0 + 1000020ULL;
    clk.on_pps(mono_pps1);
    const uint64_t est1 = clk.monotonic_to_gnss_utc(mono_pps1);
    const int64_t err1 = static_cast<int64_t>(est1) - static_cast<int64_t>(utc_sec0 + 1000000ULL);
    CHECK(err1 >= -15 && err1 <= 15);

    // Stale PPS after 3 seconds without a pulse.
    CHECK(!clk.pps_locked(mono_pps1 + 3000000ULL));
}

void test_timesync_master_and_arbitration()
{
    TimeSyncClock clk;
    const uint64_t utc_base = 1795861845000000ULL;
    clk.on_pps(1000000ULL);
    clk.on_gnss_utc(utc_base, 1020000ULL);

    // Our node ID is 42, master enabled -> should broadcast first frame with prev_tx = 0.
    uint64_t prev_ts = 999;
    CHECK(clk.poll_master_tx(42, true, 1050000ULL, prev_ts));
    CHECK(prev_ts == 0ULL);

    // Hardware TX completes at monotonic 1,050,500 us -> UTC = utc_base + 50,500 us.
    clk.on_timesync_tx_complete(1050500ULL);

    // Too soon (500 ms later) -> must not transmit yet.
    CHECK(!clk.poll_master_tx(42, true, 1550000ULL, prev_ts));

    // At 1 s later -> transmits previous exact hardware UTC timestamp!
    CHECK(clk.poll_master_tx(42, true, 2050000ULL, prev_ts));
    CHECK(prev_ts == utc_base + 50500ULL);

    // Higher-ID node (node 80) broadcasts GlobalTimeSync -> we MUST remain master (42 < 80).
    clk.on_timesync_rx(80, 1, 0, 2100000ULL);
    CHECK(clk.is_master(42, true, 2100000ULL));

    // Lower-ID node (node 10) broadcasts GlobalTimeSync -> we MUST yield mastership!
    const uint64_t ext_base = 2000000000000000ULL;
    clk.on_timesync_rx(10, 5, 0, 2200000ULL);
    CHECK(!clk.is_master(42, true, 2200000ULL));
    CHECK(!clk.poll_master_tx(42, true, 3100000ULL, prev_ts));

    // Second consecutive frame from master node 10 (TID 6, 500 ms later) with prev_tx = ext_base.
    clk.on_timesync_rx(10, 6, ext_base, 2700000ULL);
    // Global time now tracks external master node 10: at mono 2,700,000 -> ext_base + 500,000 us.
    CHECK(clk.monotonic_to_global(2700000ULL, 2700000ULL) == ext_base + 500000ULL);

    // After 2200 ms master timeout (at 5,000,000 us), node 42 resumes mastership!
    CHECK(clk.is_master(42, true, 5000000ULL));
    CHECK(clk.poll_master_tx(42, true, 5000000ULL, prev_ts));
    CHECK(prev_ts == 0ULL);
}

}  // namespace

TEST_MAIN({
    test_epoch_conversions();
    test_pps_discipline();
    test_timesync_master_and_arbitration();
})
