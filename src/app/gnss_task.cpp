// GNSS rate group (Group 1, 200 Hz, priority 5): owns UbloxDriver, drains
// USART2 RX and TIM2_CH1 PPS captures, injects RTCM bytes, and posts
// solutions/aux/PPS to can_task.
#include "app/app.hpp"
#include "board/board.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"

namespace globalnav::app {

namespace {

SharedState g_shared;
drivers::UbloxDriver g_ublox;

}  // namespace

SharedState& shared() { return g_shared; }

drivers::UbloxSettings make_ublox_settings(const Config& cfg) {
  drivers::UbloxSettings s{};
  s.target_baud = static_cast<uint32_t>(cfg.get(ParamId::gnss_baud));
  s.rate_hz = static_cast<uint8_t>(cfg.get(ParamId::gnss_rate_hz));
  s.dyn_model = static_cast<uint8_t>(cfg.get(ParamId::gnss_dyn_model));
  s.min_elev_deg = static_cast<uint8_t>(cfg.get(ParamId::gnss_min_elev));
  s.sbas_enabled = cfg.get(ParamId::gnss_sbas) != 0;
  return s;
}

void gnss_init(const Config& cfg, uint64_t now_us) {
  const auto& bd = board::describe();
  g_ublox.init(bd.gnss_uart, bd.gnss_reset_n, make_ublox_settings(cfg), now_us);
}

void gnss_task() {
  const uint64_t now = mucore::platform::time_us();
  const auto& bd = board::describe();
  bool wake_can = false;

  // Apply any runtime parameter update posted by can_task.
  drivers::UbloxSettings new_settings{};
  while (g_shared.ublox_reconfig.pop(new_settings)) {
    g_ublox.reconfigure(new_settings, now);
  }

  // Drain any hardware TIMEPULSE (1PPS) captures first so TimeSync sees them
  // before NAV-PVT.
  if (bd.gnss_pps != nullptr) {
    uint64_t pps_ts = 0;
    if (bd.gnss_pps->take_pulse(pps_ts)) {
      (void)g_shared.pps_pulses.push(pps_ts);
      wake_can = true;
    }
  }

  // Forward any queued RTCM differential corrections to the NEO-7N UART.
  uint8_t rtcm_buf[64];
  size_t rtcm_n = g_shared.rtcm_bytes.read(rtcm_buf, sizeof(rtcm_buf));
  if (rtcm_n > 0) {
    (void)g_ublox.inject_rtcm(rtcm_buf, rtcm_n, now);
  }

  // Poll UART bytes and advance the u-blox probe/config/parser state machine.
  g_ublox.poll(now);

  drivers::GnssSolution sol{};
  if (g_ublox.take_solution(sol)) {
    (void)g_shared.solutions.push(sol);
    g_shared.sats_used.store(sol.sats_used, std::memory_order_relaxed);
    g_shared.fix_status.store(static_cast<uint8_t>(sol.status),
                              std::memory_order_relaxed);
    wake_can = true;
  }

  drivers::GnssAuxiliary aux{};
  if (g_ublox.take_auxiliary(aux)) {
    (void)g_shared.auxiliaries.push(aux);
    wake_can = true;
  }

  g_shared.gnss_configured.store(g_ublox.configured(),
                                 std::memory_order_relaxed);
  g_shared.gnss_healthy.store(g_ublox.healthy(now), std::memory_order_relaxed);
  g_shared.gnss_rx_seen.store(g_ublox.stats().rx_bytes > 0U,
                              std::memory_order_relaxed);
  g_shared.gnss_state.store(static_cast<uint8_t>(g_ublox.state()),
                            std::memory_order_relaxed);
  const uint64_t last_rtcm = g_ublox.last_rtcm_us();
  const bool rtcm_ok = (last_rtcm != 0U) && (now >= last_rtcm) &&
                       ((now - last_rtcm) < 10000000ULL);
  g_shared.rtcm_active.store(rtcm_ok, std::memory_order_relaxed);

  if (wake_can) {
    mucore::sched::scheduler().wake(can_group);
  }
}

}  // namespace globalnav::app
