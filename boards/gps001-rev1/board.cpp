// Thiemar GPS001 rev 1 board support (STM32F302K8U6 + u-blox NEO-7N +
// TJA1051TK/3).
//
// Schematic pin map (UAV Schematics/gps/MCU.SchDoc & Sensor.SchDoc):
//   Clock:   PF0/OSC_IN <- Y1 ASDMB-8.000MHZ-LC-T (8 MHz active MEMS
//   oscillator, HSE bypass) USART2:  PA2 TX (AF7) -> U4-21 NEO-7N RXD
//            PA3 RX (AF7) <- U4-20 NEO-7N TXD
//   GNSS:    PA4 GPIO OD  -> U4-8  NEO-7N RESET_N (active-low open-drain)
//            PA5 TIM2_CH1 (AF1) <- U4-3 NEO-7N TIMEPULSE (1PPS)
//   bxCAN:   PA11 CAN_RX (AF9) <- U2-4 TJA1051TK/3 RXD
//            PA12 CAN_TX (AF9) -> U2-1 TJA1051TK/3 TXD (U2-8 S tied to GND,
//            always active)
//   SWD:     PA13 SWDIO, PA14 SWCLK (P1 10-pin Cortex debug header)
//   USB:     P2 Micro-AB wired directly to NEO-7N USB_DM/USB_DP (not connected
//   to STM32)
#include "board/board.hpp"

#include "app/app.hpp"
#include "mucore/chip/stm32f3/peripherals.hpp"

namespace globalnav::board {

namespace {

using namespace mucore::stm32f3;

// 8 MHz active MEMS oscillator (HSE bypass) / 1 * 9 = 72 MHz SYSCLK, 36 MHz
// APB1, 72 MHz APB2.
constexpr ClockConfig clock_cfg = {
    8000000U,  // hse_hz
    true,      // hse_bypass (ASDMB-8.000MHZ-LC-T drives PF0/OSC_IN; PF1
               // unconnected)
    1,         // prediv
    9,         // pll_mul
};

constexpr Pin pin_gnss_tx = {GPIOA, 2, 7};      // USART2_TX -> NEO-7N RXD
constexpr Pin pin_gnss_rx = {GPIOA, 3, 7};      // USART2_RX <- NEO-7N TXD
constexpr Pin pin_gnss_resetn = {GPIOA, 4, 0};  // Open-drain -> NEO-7N RESET_N
constexpr Pin pin_gnss_pps = {GPIOA, 5, 1};     // TIM2_CH1 <- NEO-7N TIMEPULSE
constexpr Pin pin_can_rx = {GPIOA, 11, 9};      // CAN_RX <- TJA1051TK/3 RXD
constexpr Pin pin_can_tx = {GPIOA, 12, 9};      // CAN_TX -> TJA1051TK/3 TXD

Uart gnss_uart(USART2, pin_gnss_tx, pin_gnss_rx, 9600U, app::prio_device);
// Open-drain high = Hi-Z (NEO-7N has internal pull-up on RESET_N); drive low to
// assert reset.
GpioOutput gnss_reset_n(pin_gnss_resetn, true, true, gpio::Pull::none,
                        gpio::Speed::low);
PpsTimerCapture gnss_pps;
BxCan can_bus(pin_can_rx, pin_can_tx, Pin{}, true, app::prio_device);
// Top 2 x 2 KiB flash pages (pages 30 & 31 of 64 KiB STM32F302K8,
// 0x0800F000..0x0800FFFF).
InternalFlash config_flash(0x0800F000U, 2);

const Description board_desc = {
    "gps001-rev1", &gnss_uart, &gnss_reset_n,
    &gnss_pps,     &can_bus,   &config_flash,
};

}  // namespace

void init() {
  clock::init(clock_cfg);
  timebase::init(pin_gnss_pps, app::prio_pps);

  gnss_reset_n.init();
  gnss_uart.init();
}

void start_tick() { timebase::start_tick(app::prio_tick); }

const Description& describe() { return board_desc; }

void set_status_led(bool, bool) {
  // GPS001 rev 1 has no status LED on the schematic/BOM.
}

void set_can_rx_wakeup(void (*fn)()) { can_bus.set_rx_wakeup(fn); }

}  // namespace globalnav::board
