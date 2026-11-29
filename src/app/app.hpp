// Application rate-group tasks and lock-free inter-group queues.
#pragma once

#include <atomic>
#include <cstdint>

#include "core/config.hpp"
#include "core/node.hpp"
#include "drivers/ublox.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/mubl/mubl.hpp"

namespace globalnav::app {

// NVIC priorities (4 priority bits on STM32F302: 0 highest .. 15 lowest).
inline constexpr uint8_t prio_pps    = 1;   // TIM2 64-bit timebase + PA5 TIM2_CH1 1PPS capture
inline constexpr uint8_t prio_tick   = 2;   // TIM6 1 kHz scheduler tick + group 0
inline constexpr uint8_t prio_device = 3;   // USART2 RX/TX, bxCAN RX0/RX1/TX ISRs
inline constexpr uint8_t prio_gnss   = 5;   // group 1: UBX parser, config, PPS correlation
inline constexpr uint8_t prio_can    = 7;   // group 2: DroneCAN node RX/TX, TimeSync, params
inline constexpr uint8_t prio_status = 10;  // group 3: 2 Hz watchdog, mubl confirm, status

inline constexpr unsigned gnss_group   = 1;
inline constexpr unsigned can_group    = 2;
inline constexpr unsigned status_group = 3;

struct SharedState {
    // gnss_task (prio 5) -> can_task (prio 7)
    mucore::SpscRing<drivers::GnssSolution, 4> solutions;
    mucore::SpscRing<drivers::GnssAuxiliary, 4> auxiliaries;
    mucore::SpscRing<uint64_t, 4> pps_pulses;

    // can_task (prio 7) -> gnss_task (prio 5)
    mucore::ByteRing<256> rtcm_bytes;
    mucore::SpscRing<drivers::UbloxSettings, 2> ublox_reconfig;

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

void can_init(Config& cfg, const mucore::mubl::HandoffInfo& handoff, uint64_t now_us);
void can_task();

void status_init(uint64_t now_us);
void status_task();

}  // namespace globalnav::app
