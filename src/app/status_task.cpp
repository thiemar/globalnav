// Status rate group (Group 3, 2 Hz, priority 10): kicks the independent watchdog,
// confirms healthy boot to µBL after 2 s, and updates optional status LEDs.
#include "app/app.hpp"

#include "board/board.hpp"
#include "mucore/hal/platform.hpp"
#include "mucore/mubl/mubl.hpp"

namespace globalnav::app {

namespace {

uint64_t g_boot_us = 0;
bool g_boot_confirmed = false;

}  // namespace

void status_init(uint64_t now_us)
{
    g_boot_us = now_us;
    g_boot_confirmed = false;
}

void status_task()
{
    mucore::platform::watchdog_kick();

    const uint64_t now = mucore::platform::time_us();
    if (!g_boot_confirmed && (now - g_boot_us) >= 2000000ULL) {
        mucore::mubl::confirm();
        g_boot_confirmed = true;
    }

    const auto& sh = shared();
    const auto fix = static_cast<drivers::GnssFixStatus>(sh.fix_status.load(std::memory_order_relaxed));
    const bool fix_ok = fix >= drivers::GnssFixStatus::fix_2d;
    const bool err = !sh.gnss_healthy.load(std::memory_order_relaxed) ||
                     sh.can_errors.load(std::memory_order_relaxed);
    board::set_status_led(fix_ok, err);
}

}  // namespace globalnav::app
