// Entry point (mirrors sfwa/airlink & sfwa/airside):
// read µBL handoff, bring up clocks/peripherals, load persistent config, start NVIC rate groups,
// enable independent watchdog, and sleep in WFI.
#include "app/app.hpp"
#include "arch/cortex_m/irq.hpp"
#include "board/board.hpp"
#include "core/config.hpp"
#include "core/scheduler.hpp"
#include "hal/platform.hpp"
#include "mubl/mubl.hpp"

namespace {

globalnav::Config g_config;

void tick_task() {}

}  // namespace

int main()
{
    using namespace globalnav;

    // Read µBL handoff block before anything else touches retained RAM.
    const mubl::HandoffInfo handoff = mubl::read_handoff();

    board::init();
    const auto& bd = board::describe();
    if (bd.config_flash != nullptr) {
        (void)config_load(*bd.config_flash, g_config);
    } else {
        g_config = Config::defaults();
    }

    const uint64_t now = platform::time_us();
    app::gnss_init(g_config, now);
    app::can_init(g_config, handoff, now);
    app::status_init(now);

    auto& s = sched::scheduler();
    s.reset();
    s.add({"tick",   1,   irq::prio_tick,   sched::Deadline::hard, tick_task});
    s.add({"gnss",   5,   irq::prio_gnss,   sched::Deadline::hard, app::gnss_task});
    s.add({"can",    5,   irq::prio_can,    sched::Deadline::soft, app::can_task});
    s.add({"status", 500, irq::prio_status, sched::Deadline::soft, app::status_task});
    s.start();

    // Start the 1 kHz scheduler tick before arming the 2 s independent watchdog (kicked at 2 Hz
    // by status_task, priority 10).
    board::start_tick();
    platform::watchdog_start(2000U);

    for (;;) {
        __asm volatile("wfi");
    }
}
