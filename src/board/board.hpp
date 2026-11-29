// Board support interface implemented by each boards/<board>/board.cpp.
#pragma once

#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace globalnav::board {

struct Description {
    const char* name = "";
    mucore::hal::UartPort* gnss_uart = nullptr;
    mucore::hal::GpioOut* gnss_reset_n = nullptr;
    mucore::hal::PpsCapture* gnss_pps = nullptr;
    mucore::hal::CanBus* can = nullptr;
    mucore::hal::FlashStorage* config_flash = nullptr;
};

void init();
void start_tick();
const Description& describe();

// Optional status hook (no-op on boards without status LEDs such as gps001-rev1).
void set_status_led(bool fix_ok, bool error);

// Register callback invoked from CAN RX ISR to wake the CAN rate group immediately.
void set_can_rx_wakeup(void (*fn)());

}  // namespace globalnav::board
