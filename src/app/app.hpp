// Application rate-group tasks and lock-free inter-group queues.
#pragma once

#include <atomic>
#include <cstdint>

#include "core/config.hpp"
#include "core/node.hpp"
#include "core/spsc_ring.hpp"
#include "drivers/ublox.hpp"
#include "mubl/mubl.hpp"

namespace globalnav::app {

inline constexpr unsigned gnss_group   = 1;
inline constexpr unsigned can_group    = 2;
inline constexpr unsigned status_group = 3;

struct SharedState {
    // gnss_task (prio 5) -> can_task (prio 7)
    SpscRing<drivers::GnssSolution, 4> solutions;
    SpscRing<drivers::GnssAuxiliary, 4> auxiliaries;
    SpscRing<uint64_t, 4> pps_pulses;

    // can_task (prio 7) -> gnss_task (prio 5)
    ByteRing<256> rtcm_bytes;
    SpscRing<drivers::UbloxSettings, 2> ublox_reconfig;

    // Atomic telemetry snapshots for NodeStatus and status_task
    std::atomic<bool> gnss_configured{false};
    std::atomic<bool> gnss_healthy{false};
    std::atomic<bool> gnss_rx_seen{false};
    std::atomic<uint8_t> gnss_state{0};
    std::atomic<uint8_t> sats_used{0};
    std::atomic<uint8_t> fix_status{0};
    std::atomic<bool> rtcm_active{false};
    std::atomic<bool> can_errors{false};
    std::atomic<bool> pps_locked{false};
};

SharedState& shared();
drivers::UbloxSettings make_ublox_settings(const Config& cfg);

void gnss_init(const Config& cfg, uint64_t now_us);
void gnss_task();

void can_init(Config& cfg, const mubl::HandoffInfo& handoff, uint64_t now_us);
void can_task();

void status_init(uint64_t now_us);
void status_task();

}  // namespace globalnav::app
