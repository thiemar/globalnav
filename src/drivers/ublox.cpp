#include "drivers/ublox.hpp"

#include <cmath>
#include <cstring>

#include "core/gnss_time.hpp"
#include "mcu_geo.h"

namespace globalnav::drivers {

namespace {

constexpr uint8_t ubx_sync1 = 0xB5;
constexpr uint8_t ubx_sync2 = 0x62;

// UBX message classes
constexpr uint8_t cls_nav = 0x01;
constexpr uint8_t cls_ack = 0x05;
constexpr uint8_t cls_cfg = 0x06;
constexpr uint8_t cls_mon = 0x0A;

// UBX message IDs
constexpr uint8_t id_nav_dop = 0x04;
constexpr uint8_t id_nav_sol = 0x06;
constexpr uint8_t id_nav_pvt = 0x07;
constexpr uint8_t id_nav_timegps = 0x20;
constexpr uint8_t id_nav_svinfo = 0x30;

constexpr uint8_t id_ack_nak = 0x00;
constexpr uint8_t id_ack_ack = 0x01;

constexpr uint8_t id_cfg_prt = 0x00;
constexpr uint8_t id_cfg_msg = 0x01;
constexpr uint8_t id_cfg_rate = 0x08;
constexpr uint8_t id_cfg_sbas = 0x16;
constexpr uint8_t id_cfg_nav5 = 0x24;
constexpr uint8_t id_cfg_tp5 = 0x31;

constexpr uint8_t id_mon_ver = 0x04;

// Timings
constexpr uint64_t reset_assert_us =
    20000ULL;  // 20 ms RESET_N low pulse (NEO-7 min 1 ms)
constexpr uint64_t reset_boot_us =
    600000ULL;  // 600 ms NEO-7 boot settling time
constexpr uint64_t probe_dwell_hi_us =
    400000ULL;  // 400 ms dwell at >= 38400 bps
constexpr uint64_t probe_dwell_lo_us =
    1100000ULL;  // 1.1 s dwell at <= 19200 bps (covers 1 Hz NMEA burst +
                 // MON-VER)
constexpr uint64_t cfg_prt_switch_us =
    80000ULL;  // 80 ms settle for 28 B CFG-PRT at 9600 bps + baud switch
constexpr uint64_t cfg_timeout_us =
    500000ULL;  // 500 ms ACK wait per CFG command
constexpr uint64_t rx_watchdog_us =
    3000000ULL;  // 3.0 s silence triggers recovery
constexpr uint64_t coalesce_us =
    25000ULL;  // 25 ms window for NAV-SOL after NAV-PVT
constexpr uint8_t max_cfg_retries = 4;

constexpr uint32_t probe_bauds[] = {9600, 115200, 38400, 57600, 19200, 230400};
constexpr size_t probe_baud_count =
    sizeof(probe_bauds) / sizeof(probe_bauds[0]);

int hex_val(uint8_t c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

uint16_t get_u16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) |
         static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

int16_t get_i16(const uint8_t* p) { return static_cast<int16_t>(get_u16(p)); }

uint32_t get_u32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

int32_t get_i32(const uint8_t* p) { return static_cast<int32_t>(get_u32(p)); }

void put_u16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

void put_u32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

// Convert signed ECEF coordinate in centimetres (UBX-NAV-SOL native) to
// 2^-10 m Q10 ticks (< 0.5 mm rounding error, 32-bit division only, zero
// double).
int64_t ecef_cm_to_q10(int32_t cm) {
  const int32_t m = cm / 100;
  const int32_t rem_cm = cm - m * 100;
  const int32_t rem_q10 = (rem_cm * 1024 + (rem_cm >= 0 ? 50 : -50)) / 100;
  return static_cast<int64_t>(m) * 1024LL + static_cast<int64_t>(rem_q10);
}

int32_t round_m_to_mm(float m) {
  const float mm = m * 1000.0f;
  return static_cast<int32_t>(mm + (mm >= 0.0f ? 0.5f : -0.5f));
}

}  // namespace

size_t UbloxDriver::encode_ubx(uint8_t cls, uint8_t id, const uint8_t* payload,
                               uint16_t len, uint8_t* out, size_t out_max) {
  const size_t total = static_cast<size_t>(len) + 8U;
  if (out == nullptr || out_max < total) return 0;

  out[0] = ubx_sync1;
  out[1] = ubx_sync2;
  out[2] = cls;
  out[3] = id;
  out[4] = static_cast<uint8_t>(len & 0xFFU);
  out[5] = static_cast<uint8_t>((len >> 8) & 0xFFU);
  if (len > 0 && payload != nullptr) {
    std::memcpy(out + 6, payload, len);
  }

  uint8_t ck_a = 0;
  uint8_t ck_b = 0;
  for (size_t i = 2; i < static_cast<size_t>(len) + 6U; i++) {
    ck_a = static_cast<uint8_t>(ck_a + out[i]);
    ck_b = static_cast<uint8_t>(ck_b + ck_a);
  }
  out[6U + len] = ck_a;
  out[7U + len] = ck_b;
  return total;
}

void UbloxDriver::init(mucore::hal::UartPort* uart,
                       mucore::hal::GpioOut* reset_n,
                       const UbloxSettings& settings, uint64_t now_us) {
  uart_ = uart;
  reset_n_ = reset_n;
  settings_ =
      (settings.target_baud != 0U) ? settings : UbloxSettings::defaults();
  stats_ = UbloxStats{};
  pstate_ = ParseState::sync1;
  have_leap_s_ = false;
  have_gps_week_ = false;
  have_sol_ecef_ = false;
  pending_sol_ = false;
  solution_ready_ = false;
  aux_ready_ = false;
  last_rx_us_ = 0;
  last_rtcm_us_ = 0;

  // Release RESET_N initially (keep warm start if already running!) and probe
  // baud directly.
  if (reset_n_ != nullptr) {
    reset_n_->write(true);
  }
  probe_idx_ = 0;
  retry_count_ = 0;
  start_step(State::probe_baud, now_us);
}

void UbloxDriver::reconfigure(const UbloxSettings& settings, uint64_t now_us) {
  const bool baud_changed = (settings.target_baud != settings_.target_baud);
  settings_ = settings;
  if (state_ == State::running) {
    retry_count_ = 0;
    start_step(baud_changed ? State::cfg_prt : State::cfg_rate, now_us);
  }
}

void UbloxDriver::start_hw_reset(uint64_t now_us) {
  stats_.resets++;
  pstate_ = ParseState::sync1;
  pending_sol_ = false;
  if (reset_n_ != nullptr) {
    reset_n_->write(false);
    state_ = State::reset_assert;
    state_ts_us_ = now_us;
  } else {
    probe_idx_ = 0;
    start_step(State::probe_baud, now_us);
  }
}

void UbloxDriver::send_ubx(uint8_t cls, uint8_t id, const uint8_t* payload,
                           uint16_t len) {
  if (uart_ == nullptr) return;
  uint8_t frame[64];
  const size_t n = encode_ubx(cls, id, payload, len, frame, sizeof(frame));
  if (n > 0) {
    (void)uart_->write(frame, n);
  }
}

void UbloxDriver::send_cfg_prt(uint32_t baud) {
  // UBX-CFG-PRT (0x06 0x00), 20 bytes: UART1, 8N1, inProto=UBX+NMEA+RTCM,
  // outProto=UBX.
  uint8_t p[20]{};
  p[0] = 1;                     // portID = 1 (UART1)
  put_u32(p + 4, 0x000008D0U);  // mode: 8-bit, no parity, 1 stop bit
  put_u32(p + 8, baud);         // baudRate
  put_u16(p + 12, 0x0007U);     // inProtoMask: UBX (1) | NMEA (2) | RTCM2 (4)
  put_u16(p + 14, 0x0001U);     // outProtoMask: UBX only (disable NMEA chatter)
  send_ubx(cls_cfg, id_cfg_prt, p, sizeof(p));
}

void UbloxDriver::send_cfg_rate() {
  // UBX-CFG-RATE (0x06 0x08), 6 bytes.
  const uint8_t rate = (settings_.rate_hz < 1)
                           ? 1
                           : (settings_.rate_hz > 10 ? 10 : settings_.rate_hz);
  const uint16_t meas_ms = static_cast<uint16_t>(1000U / rate);
  uint8_t p[6]{};
  put_u16(p + 0, meas_ms);  // measRate (ms)
  put_u16(p + 2, 1);        // navRate = 1 cycle
  put_u16(p + 4, 0);        // timeRef = 0 (UTC)
  send_ubx(cls_cfg, id_cfg_rate, p, sizeof(p));
}

void UbloxDriver::send_cfg_nav5() {
  // UBX-CFG-NAV5 (0x06 0x24), 36 bytes.
  uint8_t p[36]{};
  put_u16(p + 0,
          0x0007U);  // mask: dyn (bit0) | minEl (bit1) | posFixMode (bit2)
  p[2] = settings_.dyn_model;      // dynModel (default 8 = airborne <4g)
  p[3] = 3;                        // fixMode = 3 (auto 2D/3D)
  p[12] = settings_.min_elev_deg;  // minElev (degrees, signed int8)
  send_ubx(cls_cfg, id_cfg_nav5, p, sizeof(p));
}

void UbloxDriver::send_cfg_sbas() {
  // UBX-CFG-SBAS (0x06 0x16), 8 bytes.
  uint8_t p[8]{};
  p[0] = settings_.sbas_enabled ? 0x01U : 0x00U;  // mode: bit0 enabled
  p[1] = 0x07U;  // usage: range | diffCorr | integrity
  p[2] = 3;      // maxSBAS
  // scanmode1/2 = 0 -> auto-scan all SBAS PRNs
  send_ubx(cls_cfg, id_cfg_sbas, p, sizeof(p));
}

void UbloxDriver::send_cfg_tp5() {
  // UBX-CFG-TP5 (0x06 0x31), 32 bytes: 1 Hz TIMEPULSE on PA5 (TIM2_CH1).
  // Output suppressed when unlocked (pulseLenRatio = 0); 100 ms rising-edge
  // pulse when locked, aligned to top of UTC second.
  uint8_t p[32]{};
  p[0] = 0;                   // tpIdx = 0 (TIMEPULSE)
  p[1] = 0;                   // version = 0 (u-blox 7)
  put_u16(p + 4, 50);         // antCableDelay = 50 ns
  put_u16(p + 6, 0);          // rfGroupDelay = 0 ns
  put_u32(p + 8, 1000000U);   // freqPeriod = 1,000,000 us (1 Hz)
  put_u32(p + 12, 1000000U);  // freqPeriodLock = 1,000,000 us (1 Hz)
  put_u32(p + 16, 0U);        // pulseLenRatio = 0 us (silent when unlocked)
  put_u32(p + 20,
          100000U);     // pulseLenRatioLock = 100,000 us (100 ms when locked)
  put_u32(p + 24, 0U);  // userConfigDelay = 0 ns
  // flags: active(0) | lockGpsFreq(1) | lockedOtherSet(2) | isFreq=0(3) |
  //        isLength=1(4) | alignToTow=1(5) | polarity=1 rising(6) |
  //        gridUtcGps=0 UTC(7)
  put_u32(p + 28, 0x00000077U);
  send_ubx(cls_cfg, id_cfg_tp5, p, sizeof(p));
}

void UbloxDriver::send_cfg_msg(uint8_t msg_cls, uint8_t msg_id, uint8_t rate) {
  // UBX-CFG-MSG (0x06 0x01), 3 bytes: sets rate for current port (UART1).
  const uint8_t p[3] = {msg_cls, msg_id, rate};
  send_ubx(cls_cfg, id_cfg_msg, p, sizeof(p));
}

void UbloxDriver::start_step(State next, uint64_t now_us) {
  state_ = next;
  state_ts_us_ = now_us;
  awaiting_ack_ = false;
  ack_received_ = false;
  nak_received_ = false;
  baud_detected_ = false;
  probe_repolled_ = false;
  send_current_step(now_us);
}

void UbloxDriver::send_current_step(uint64_t now_us) {
  state_ts_us_ = now_us;
  ack_received_ = false;
  nak_received_ = false;
  baud_detected_ = false;
  probe_repolled_ = false;
  awaiting_ack_ = false;

  if (uart_ == nullptr) return;

  switch (state_) {
    case State::probe_baud: {
      // First probe target_baud, then walk probe_bauds[] (starting with factory
      // 9600 bps).
      const uint32_t baud =
          (probe_idx_ == 0) ? settings_.target_baud
                            : probe_bauds[(probe_idx_ - 1U) % probe_baud_count];
      (void)uart_->set_baud(baud);
      stats_.active_baud = baud;
      pstate_ = ParseState::sync1;
      nmea_state_ = 0;
      // Poll MON-VER at the candidate baud; any valid UBX frame or NMEA
      // sentence locks the baud.
      send_ubx(cls_mon, id_mon_ver, nullptr, 0);
      break;
    }
    case State::cfg_prt:
      // Send CFG-PRT at current baud; if baud differs, poll() switches the host
      // UART after cfg_prt_switch_us and confirms CFG-PRT at target_baud.
      send_cfg_prt(settings_.target_baud);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_prt;
      awaiting_ack_ = true;
      break;
    case State::cfg_rate:
      send_cfg_rate();
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_rate;
      awaiting_ack_ = true;
      break;
    case State::cfg_nav5:
      send_cfg_nav5();
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_nav5;
      awaiting_ack_ = true;
      break;
    case State::cfg_sbas:
      send_cfg_sbas();
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_sbas;
      awaiting_ack_ = true;
      break;
    case State::cfg_tp5:
      send_cfg_tp5();
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_tp5;
      awaiting_ack_ = true;
      break;
    case State::cfg_msg_pvt:
      send_cfg_msg(cls_nav, id_nav_pvt, 1);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_msg;
      awaiting_ack_ = true;
      break;
    case State::cfg_msg_sol:
      send_cfg_msg(cls_nav, id_nav_sol, 1);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_msg;
      awaiting_ack_ = true;
      break;
    case State::cfg_msg_dop:
      send_cfg_msg(cls_nav, id_nav_dop, 1);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_msg;
      awaiting_ack_ = true;
      break;
    case State::cfg_msg_timegps:
      // ~1 Hz at 5 Hz nav rate, or every epoch at 1 Hz
      send_cfg_msg(cls_nav, id_nav_timegps, settings_.rate_hz >= 5 ? 5 : 1);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_msg;
      awaiting_ack_ = true;
      break;
    case State::cfg_msg_svinfo:
      send_cfg_msg(cls_nav, id_nav_svinfo, settings_.rate_hz >= 5 ? 5 : 1);
      wait_ack_cls_ = cls_cfg;
      wait_ack_id_ = id_cfg_msg;
      awaiting_ack_ = true;
      break;
    case State::reset_assert:
    case State::reset_wait:
    case State::running:
      break;
  }
}

void UbloxDriver::poll(uint64_t now_us) {
  if (uart_ != nullptr) {
    uint8_t buf[64];
    for (int iter = 0; iter < 8; iter++) {
      const size_t n = uart_->read(buf, sizeof(buf));
      if (n == 0) break;
      for (size_t i = 0; i < n; i++) {
        feed_byte(buf[i], now_us);
      }
    }
  }

  // Flush staged NAV-PVT if its NAV-SOL companion didn't arrive within the
  // coalescing window.
  if (pending_sol_ && (now_us - staged_sol_.rx_mono_us) >= coalesce_us) {
    flush_pending_solution();
  }

  switch (state_) {
    case State::reset_assert:
      if ((now_us - state_ts_us_) >= reset_assert_us) {
        if (reset_n_ != nullptr) reset_n_->write(true);
        state_ = State::reset_wait;
        state_ts_us_ = now_us;
      }
      break;

    case State::reset_wait:
      if ((now_us - state_ts_us_) >= reset_boot_us) {
        probe_idx_ = 0;
        retry_count_ = 0;
        start_step(State::probe_baud, now_us);
      }
      break;

    case State::probe_baud: {
      const uint64_t dwell = (stats_.active_baud <= 19200U) ? probe_dwell_lo_us
                                                            : probe_dwell_hi_us;
      if (baud_detected_) {
        retry_count_ = 0;
        start_step(State::cfg_prt, now_us);
      } else {
        // Re-poll MON-VER once mid-dwell in case the first poll collided with
        // UART settle or NMEA.
        if (!probe_repolled_ && (now_us - state_ts_us_) >= (dwell / 2U)) {
          probe_repolled_ = true;
          send_ubx(cls_mon, id_mon_ver, nullptr, 0);
        }
        if ((now_us - state_ts_us_) >= dwell) {
          probe_idx_++;
          if (probe_idx_ > probe_baud_count) {
            // Exhausted all baud rates: pulse RESET_N and retry from scratch.
            start_hw_reset(now_us);
          } else {
            send_current_step(now_us);
          }
        }
      }
      break;
    }

    case State::cfg_prt:
      // When changing baud rate, wait for CFG-PRT to finish transmitting at old
      // baud and for NEO-7N to switch UART1, then switch MCU UART and confirm
      // with CFG-PRT at target baud.
      if (stats_.active_baud != settings_.target_baud &&
          (now_us - state_ts_us_) >= cfg_prt_switch_us) {
        if (uart_ != nullptr) {
          (void)uart_->set_baud(settings_.target_baud);
        }
        stats_.active_baud = settings_.target_baud;
        pstate_ = ParseState::sync1;
        nmea_state_ = 0;
        send_cfg_prt(settings_.target_baud);
        state_ts_us_ = now_us;
        break;
      }
      if (ack_received_) {
        retry_count_ = 0;
        start_step(State::cfg_rate, now_us);
      } else if (nak_received_ || (now_us - state_ts_us_) >= cfg_timeout_us) {
        if (++retry_count_ <= max_cfg_retries) {
          stats_.config_retries++;
          send_current_step(now_us);
        } else {
          probe_idx_ = 0;
          start_step(State::probe_baud, now_us);
        }
      }
      break;

    case State::cfg_rate:
    case State::cfg_nav5:
    case State::cfg_sbas:
    case State::cfg_tp5:
    case State::cfg_msg_pvt:
    case State::cfg_msg_sol:
    case State::cfg_msg_dop:
    case State::cfg_msg_timegps:
    case State::cfg_msg_svinfo: {
      // Advance on ACK (or NAK for optional settings like SBAS/TP5 on limited
      // variants).
      const bool optional_step =
          (state_ == State::cfg_sbas || state_ == State::cfg_tp5 ||
           state_ == State::cfg_msg_svinfo);
      if (ack_received_ || (nak_received_ && optional_step)) {
        retry_count_ = 0;
        const auto next = static_cast<State>(static_cast<uint8_t>(state_) + 1U);
        if (next == State::running) {
          state_ = State::running;
          state_ts_us_ = now_us;
          last_rx_us_ = now_us;
        } else {
          start_step(next, now_us);
        }
      } else if (nak_received_ || (now_us - state_ts_us_) >= cfg_timeout_us) {
        if (++retry_count_ <= max_cfg_retries) {
          stats_.config_retries++;
          send_current_step(now_us);
        } else {
          start_hw_reset(now_us);
        }
      }
      break;
    }

    case State::running:
      if (last_rx_us_ != 0 && (now_us - last_rx_us_) >= rx_watchdog_us) {
        // Receiver stopped talking (e.g., reset via USB or brownout): re-probe
        // & reconfigure.
        probe_idx_ = 0;
        retry_count_ = 0;
        start_step(State::probe_baud, now_us);
      }
      break;
  }
}

size_t UbloxDriver::inject_rtcm(const uint8_t* data, size_t len,
                                uint64_t now_us) {
  if (uart_ == nullptr || data == nullptr || len == 0 ||
      state_ != State::running)
    return 0;
  const size_t n = uart_->write(data, len);
  if (n > 0) {
    stats_.rtcm_bytes += static_cast<uint32_t>(n);
    last_rtcm_us_ = now_us;
  }
  return n;
}

bool UbloxDriver::take_solution(GnssSolution& out) {
  if (!solution_ready_) return false;
  out = latest_sol_;
  solution_ready_ = false;
  return true;
}

bool UbloxDriver::take_auxiliary(GnssAuxiliary& out) {
  if (!aux_ready_) return false;
  out = latest_aux_;
  aux_ready_ = false;
  return true;
}

bool UbloxDriver::healthy(uint64_t now_us) const {
  return state_ == State::running && last_rx_us_ != 0 &&
         (now_us >= last_rx_us_) && ((now_us - last_rx_us_) < rx_watchdog_us);
}

void UbloxDriver::feed_byte(uint8_t b, uint64_t now_us) {
  stats_.rx_bytes++;

  // Lightweight NMEA checksum check during autobaud: locks immediately onto
  // factory 9600 bps.
  if (state_ == State::probe_baud) {
    if (b == '$') {
      nmea_state_ = 1;
      nmea_xor_ = 0;
      nmea_len_ = 0;
    } else if (nmea_state_ == 1) {
      if (b == '*') {
        nmea_state_ = (nmea_len_ >= 5U) ? 2 : 0;
      } else if (b < 0x20U || b > 0x7EU || nmea_len_ >= 96U) {
        nmea_state_ = 0;
      } else {
        nmea_xor_ ^= b;
        nmea_len_++;
      }
    } else if (nmea_state_ == 2) {
      const int hi = hex_val(b);
      if (hi >= 0) {
        nmea_hi_ = static_cast<uint8_t>(hi);
        nmea_state_ = 3;
      } else {
        nmea_state_ = 0;
      }
    } else if (nmea_state_ == 3) {
      const int lo = hex_val(b);
      nmea_state_ = 0;
      if (lo >= 0 && static_cast<uint8_t>((nmea_hi_ << 4) | lo) == nmea_xor_) {
        stats_.rx_nmea++;
        baud_detected_ = true;
      }
    }
  }

  switch (pstate_) {
    case ParseState::sync1:
      if (b == ubx_sync1) pstate_ = ParseState::sync2;
      break;
    case ParseState::sync2:
      if (b == ubx_sync2) {
        pstate_ = ParseState::cls;
        p_ck_a_ = 0;
        p_ck_b_ = 0;
      } else if (b != ubx_sync1) {
        pstate_ = ParseState::sync1;
      }
      break;
    case ParseState::cls:
      p_cls_ = b;
      p_ck_a_ = static_cast<uint8_t>(p_ck_a_ + b);
      p_ck_b_ = static_cast<uint8_t>(p_ck_b_ + p_ck_a_);
      pstate_ = ParseState::id;
      break;
    case ParseState::id:
      p_id_ = b;
      p_ck_a_ = static_cast<uint8_t>(p_ck_a_ + b);
      p_ck_b_ = static_cast<uint8_t>(p_ck_b_ + p_ck_a_);
      pstate_ = ParseState::len1;
      break;
    case ParseState::len1:
      p_len_ = b;
      p_ck_a_ = static_cast<uint8_t>(p_ck_a_ + b);
      p_ck_b_ = static_cast<uint8_t>(p_ck_b_ + p_ck_a_);
      pstate_ = ParseState::len2;
      break;
    case ParseState::len2:
      p_len_ = static_cast<uint16_t>(p_len_ | (static_cast<uint16_t>(b) << 8));
      p_ck_a_ = static_cast<uint8_t>(p_ck_a_ + b);
      p_ck_b_ = static_cast<uint8_t>(p_ck_b_ + p_ck_a_);
      p_idx_ = 0;
      // Reject absurdly large frames (> 2048 B) immediately.
      if (p_len_ > 2048U) {
        stats_.rx_bad_ck++;
        pstate_ = ParseState::sync1;
      } else if (p_len_ == 0) {
        pstate_ = ParseState::ck_a;
      } else {
        pstate_ = ParseState::payload;
      }
      break;
    case ParseState::payload:
      if (p_idx_ < max_payload_len) {
        p_buf_[p_idx_] = b;
      }
      p_idx_++;
      p_ck_a_ = static_cast<uint8_t>(p_ck_a_ + b);
      p_ck_b_ = static_cast<uint8_t>(p_ck_b_ + p_ck_a_);
      if (p_idx_ >= p_len_) {
        pstate_ = ParseState::ck_a;
      }
      break;
    case ParseState::ck_a:
      p_rx_ck_a_ = b;
      pstate_ = ParseState::ck_b;
      break;
    case ParseState::ck_b:
      pstate_ = ParseState::sync1;
      if (p_rx_ck_a_ == p_ck_a_ && b == p_ck_b_) {
        stats_.rx_frames++;
        last_rx_us_ = now_us;
        baud_detected_ = true;
        dispatch_frame(now_us);
      } else {
        stats_.rx_bad_ck++;
      }
      break;
  }
}

void UbloxDriver::dispatch_frame(uint64_t now_us) {
  if (p_cls_ == cls_ack && (p_id_ == id_ack_ack || p_id_ == id_ack_nak)) {
    handle_ack(p_id_);
  } else if (p_cls_ == cls_mon && p_id_ == id_mon_ver) {
    handle_mon_ver();
  } else if (p_cls_ == cls_nav) {
    switch (p_id_) {
      case id_nav_pvt:
        handle_nav_pvt(now_us);
        break;
      case id_nav_sol:
        handle_nav_sol();
        break;
      case id_nav_dop:
        handle_nav_dop();
        break;
      case id_nav_timegps:
        handle_nav_timegps();
        break;
      case id_nav_svinfo:
        handle_nav_svinfo();
        break;
      default:
        break;
    }
  }
}

void UbloxDriver::handle_ack(uint8_t id) {
  if (p_len_ < 2 || !awaiting_ack_) return;
  if (p_buf_[0] == wait_ack_cls_ && p_buf_[1] == wait_ack_id_) {
    if (id == id_ack_ack)
      ack_received_ = true;
    else
      nak_received_ = true;
  }
}

void UbloxDriver::handle_mon_ver() {
  if (p_len_ < 40) return;
  baud_detected_ = true;
  std::memset(stats_.sw_version, 0, sizeof(stats_.sw_version));
  std::memcpy(stats_.sw_version, p_buf_, 30);
  // hwVersion at bytes 30..39 is ASCII e.g. "00070000" for u-blox 7
  uint16_t hw = 0;
  for (int i = 0; i < 4; i++) {
    const uint8_t c = p_buf_[30 + i];
    if (c >= '0' && c <= '9') hw = static_cast<uint16_t>(hw * 10U + (c - '0'));
  }
  stats_.hw_version_major = hw;
}

void UbloxDriver::flush_pending_solution() {
  if (!pending_sol_) return;
  bool ecef_lla_ok = false;
  if (have_sol_ecef_ && sol_ecef_itow_ == staged_sol_.itow_ms) {
    staged_sol_.has_ecef = true;
    for (int i = 0; i < 3; i++) {
      staged_sol_.ecef_pos_mm[i] = sol_ecef_pos_mm_[i];
      staged_sol_.ecef_vel_m_s[i] = sol_ecef_vel_m_s_[i];
    }
    staged_sol_.ecef_p_acc_m = sol_ecef_p_acc_m_;
    staged_sol_.ecef_s_acc_m_s = sol_ecef_s_acc_m_s_;

    // Derive WGS84 geodetic lat/lon/HAE and EGM2008 MSL directly from ECEF
    // using sfwa/mcu-geo rather than u-blox's internal EGM96/LLH conversion.
    const mcu_geo_ecef_q10_t ecef_q10{
        ecef_cm_to_q10(sol_ecef_pos_cm_[0]),
        ecef_cm_to_q10(sol_ecef_pos_cm_[1]),
        ecef_cm_to_q10(sol_ecef_pos_cm_[2]),
    };
    mcu_geo_lla_e8_t lla{};
    if (mcu_geo_wgs84_ecef_q10_to_lla_e8(&ecef_q10, &lla)) {
      staged_sol_.lat_deg_1e8 = lla.lat_e8;
      staged_sol_.lon_deg_1e8 = lla.lon_e8;
      staged_sol_.height_ellipsoid_mm = lla.hae_mm;
      const float lat_deg = mcu_geo_e8_to_deg(lla.lat_e8);
      const float lon_deg = mcu_geo_e8_to_deg(lla.lon_e8);
      const float geoid_n_m = mcu_geo_egm2008_dct15(lat_deg, lon_deg);
      const int32_t geoid_n_mm =
          std::isfinite(geoid_n_m) ? round_m_to_mm(geoid_n_m) : 0;
      staged_sol_.height_msl_mm = lla.hae_mm - geoid_n_mm;
      ecef_lla_ok = true;
    }
  }
  if (!ecef_lla_ok && staged_sol_.status >= GnssFixStatus::fix_2d) {
    // Do not publish a 2D/3D fix without valid ECEF-derived geodetic coords.
    staged_sol_.status = GnssFixStatus::no_fix;
    staged_sol_.mode = GnssMode::single;
    staged_sol_.sub_mode = GnssSubMode::dgps_other;
  }
  latest_sol_ = staged_sol_;
  solution_ready_ = true;
  pending_sol_ = false;
}

void UbloxDriver::handle_nav_pvt(uint64_t now_us) {
  // u-blox 7 NAV-PVT payload is 84 bytes (u-blox 8+ extended it to 92 bytes).
  if (p_len_ < 84) return;
  stats_.rx_nav_pvt++;

  // If a previous epoch was still staged waiting for NAV-SOL, publish it first.
  if (pending_sol_) {
    flush_pending_solution();
  }

  GnssSolution sol{};
  sol.itow_ms = get_u32(p_buf_ + 0);
  sol.rx_mono_us = now_us;

  const uint16_t year = get_u16(p_buf_ + 4);
  const uint8_t month = p_buf_[6];
  const uint8_t day = p_buf_[7];
  const uint8_t hour = p_buf_[8];
  const uint8_t min = p_buf_[9];
  const uint8_t sec = p_buf_[10];
  const uint8_t valid = p_buf_[11];
  const int32_t nano = get_i32(p_buf_ + 16);

  const bool date_ok = (valid & 0x01U) != 0;
  const bool time_ok = (valid & 0x02U) != 0;
  if (date_ok && time_ok) {
    sol.utc_us = civil_to_utc_us(year, month, day, hour, min, sec, nano);
    sol.utc_valid = (sol.utc_us != 0);
  }

  if (have_gps_week_) {
    sol.gps_us = gps_to_gps_epoch_us(gps_week_, sol.itow_ms, gps_ftow_ns_);
    sol.gps_time_valid = (sol.gps_us != 0);
    if (!sol.utc_valid && have_leap_s_) {
      sol.utc_us = gps_to_utc_us(gps_week_, sol.itow_ms, gps_ftow_ns_, leap_s_);
      sol.utc_valid = (sol.utc_us != 0);
    }
  }
  sol.num_leap_seconds = ubx_leap_to_dronecan(leap_s_, have_leap_s_);

  const uint8_t fix_type = p_buf_[20];
  const uint8_t flags = p_buf_[21];
  const bool gnss_fix_ok = (flags & 0x01U) != 0;
  const bool diff_soln = (flags & 0x02U) != 0;

  sol.status = GnssFixStatus::no_fix;
  if (gnss_fix_ok) {
    if (fix_type == 5) {
      sol.status = GnssFixStatus::time_only;
    } else if (fix_type == 2) {
      sol.status = GnssFixStatus::fix_2d;
    } else if (fix_type == 3 || fix_type == 4) {
      sol.status = GnssFixStatus::fix_3d;
    }
  }

  if (diff_soln && sol.status >= GnssFixStatus::fix_2d) {
    sol.mode = GnssMode::dgps;
    sol.sub_mode = settings_.sbas_enabled ? GnssSubMode::dgps_sbas
                                          : GnssSubMode::dgps_other;
  } else {
    sol.mode = GnssMode::single;
    sol.sub_mode = GnssSubMode::dgps_other;
  }

  sol.sats_used = p_buf_[23];
  // Geodetic lat/lon/HAE/MSL are computed from NAV-SOL ECEF via sfwa/mcu-geo
  // in flush_pending_solution(), rather than using u-blox NAV-PVT outputs.

  sol.h_acc_m = static_cast<float>(get_u32(p_buf_ + 40)) * 1e-3f;
  sol.v_acc_m = static_cast<float>(get_u32(p_buf_ + 44)) * 1e-3f;

  sol.vel_ned_m_s[0] = static_cast<float>(get_i32(p_buf_ + 48)) * 1e-3f;
  sol.vel_ned_m_s[1] = static_cast<float>(get_i32(p_buf_ + 52)) * 1e-3f;
  sol.vel_ned_m_s[2] = static_cast<float>(get_i32(p_buf_ + 56)) * 1e-3f;

  sol.s_acc_m_s = static_cast<float>(get_u32(p_buf_ + 68)) * 1e-3f;
  sol.pdop = static_cast<float>(get_u16(p_buf_ + 76)) * 0.01f;

  staged_sol_ = sol;
  pending_sol_ = true;

  // If matching NAV-SOL already arrived earlier in this epoch, flush
  // immediately!
  if (have_sol_ecef_ && sol_ecef_itow_ == staged_sol_.itow_ms) {
    flush_pending_solution();
  }
}

void UbloxDriver::handle_nav_sol() {
  if (p_len_ < 52) return;
  stats_.rx_nav_sol++;

  const uint32_t itow = get_u32(p_buf_ + 0);
  const int32_t ftow = get_i32(p_buf_ + 4);
  const int16_t week = get_i16(p_buf_ + 8);
  const uint8_t flags = p_buf_[11];

  if ((flags & 0x08U) != 0 && week > 0) {  // WKNSET
    gps_week_ = static_cast<uint16_t>(week);
    gps_ftow_ns_ = ftow;
    have_gps_week_ = true;
  }

  // ECEF coordinates are cm -> mm (* 10); velocities are cm/s -> m/s (* 0.01f).
  sol_ecef_itow_ = itow;
  sol_ecef_pos_cm_[0] = get_i32(p_buf_ + 12);
  sol_ecef_pos_cm_[1] = get_i32(p_buf_ + 16);
  sol_ecef_pos_cm_[2] = get_i32(p_buf_ + 20);
  sol_ecef_pos_mm_[0] = static_cast<int64_t>(sol_ecef_pos_cm_[0]) * 10LL;
  sol_ecef_pos_mm_[1] = static_cast<int64_t>(sol_ecef_pos_cm_[1]) * 10LL;
  sol_ecef_pos_mm_[2] = static_cast<int64_t>(sol_ecef_pos_cm_[2]) * 10LL;
  sol_ecef_p_acc_m_ = static_cast<float>(get_u32(p_buf_ + 24)) * 1e-2f;
  sol_ecef_vel_m_s_[0] = static_cast<float>(get_i32(p_buf_ + 28)) * 1e-2f;
  sol_ecef_vel_m_s_[1] = static_cast<float>(get_i32(p_buf_ + 32)) * 1e-2f;
  sol_ecef_vel_m_s_[2] = static_cast<float>(get_i32(p_buf_ + 36)) * 1e-2f;
  sol_ecef_s_acc_m_s_ = static_cast<float>(get_u32(p_buf_ + 40)) * 1e-2f;
  have_sol_ecef_ = true;

  if (pending_sol_ && staged_sol_.itow_ms == itow) {
    flush_pending_solution();
  }
}

void UbloxDriver::handle_nav_dop() {
  if (p_len_ < 18) return;
  stats_.rx_nav_dop++;

  GnssAuxiliary aux{};
  aux.itow_ms = get_u32(p_buf_ + 0);
  aux.gdop = static_cast<float>(get_u16(p_buf_ + 4)) * 0.01f;
  aux.pdop = static_cast<float>(get_u16(p_buf_ + 6)) * 0.01f;
  aux.tdop = static_cast<float>(get_u16(p_buf_ + 8)) * 0.01f;
  aux.vdop = static_cast<float>(get_u16(p_buf_ + 10)) * 0.01f;
  aux.hdop = static_cast<float>(get_u16(p_buf_ + 12)) * 0.01f;
  aux.ndop = static_cast<float>(get_u16(p_buf_ + 14)) * 0.01f;
  aux.edop = static_cast<float>(get_u16(p_buf_ + 16)) * 0.01f;
  aux.sats_used = latest_sol_.sats_used;
  aux.sats_visible =
      sats_visible_ >= aux.sats_used ? sats_visible_ : aux.sats_used;
  latest_aux_ = aux;
  aux_ready_ = true;
}

void UbloxDriver::handle_nav_timegps() {
  if (p_len_ < 16) return;
  stats_.rx_nav_timegps++;

  const int32_t ftow = get_i32(p_buf_ + 4);
  const int16_t week = get_i16(p_buf_ + 8);
  const int8_t leap_s = static_cast<int8_t>(p_buf_[10]);
  const uint8_t valid = p_buf_[11];

  if ((valid & 0x02U) != 0 && week > 0) {  // weekValid
    gps_week_ = static_cast<uint16_t>(week);
    gps_ftow_ns_ = ftow;
    have_gps_week_ = true;
  }
  if ((valid & 0x04U) != 0) {  // leapSValid
    leap_s_ = leap_s;
    have_leap_s_ = true;
  }
}

void UbloxDriver::handle_nav_svinfo() {
  if (p_len_ < 8) return;
  stats_.rx_nav_svinfo++;
  // numCh (byte 4) is the number of tracked/visible satellite channels.
  // Even if payload exceeded max_payload_len (128), header bytes 0..7 were
  // captured.
  const uint8_t n = p_buf_[4];
  sats_visible_ = n > 127U ? 127U : n;
}

}  // namespace globalnav::drivers
