// Host simulation stand-in for platform primitives and scheduler backend.
#include "core/scheduler.hpp"
#include "hal/platform.hpp"

#include <cstdlib>
#include <cstring>

namespace globalnav::platform {

namespace {
uint64_t sim_time_us = 0;
}

void set_sim_time_us(uint64_t t) { sim_time_us = t; }
void advance_sim_time_us(uint64_t dt) { sim_time_us += dt; }

uint64_t time_us() { return sim_time_us; }
void delay_us(uint32_t us) { sim_time_us += us; }

size_t unique_id(uint8_t* out, size_t max)
{
    static constexpr uint8_t host_uid[12] = {
        0x47, 0x4E, 0x41, 0x56, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
    const size_t n = max < sizeof(host_uid) ? max : sizeof(host_uid);
    std::memcpy(out, host_uid, n);
    return n;
}

void watchdog_start(uint32_t) {}
void watchdog_kick() {}
[[noreturn]] void reset() { std::abort(); }
const char* reset_cause() { return "host"; }

}  // namespace globalnav::platform

namespace globalnav::sched::backend {

namespace {
bool attached[max_groups]{};
bool pending[max_groups]{};
bool active[max_groups]{};
uint32_t sim_cycles = 0;
}  // namespace

void attach(unsigned g, uint8_t)
{
    if (g < max_groups) attached[g] = true;
}

void pend(unsigned g)
{
    if (g >= max_groups || !attached[g]) return;
    pending[g] = true;
    // Execute synchronously on host when pended, mirroring immediate NVIC dispatch.
    if (!active[g]) {
        active[g] = true;
        pending[g] = false;
        scheduler().run_group(g);
        active[g] = false;
    }
}

bool busy(unsigned g)
{
    return g < max_groups && (pending[g] || active[g]);
}

uint32_t cycles()
{
    sim_cycles += 72U;
    return sim_cycles;
}

uint32_t cycles_per_us() { return 72U; }

}  // namespace globalnav::sched::backend
