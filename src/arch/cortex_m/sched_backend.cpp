// NVIC backend for the portable rate-group scheduler (mirrors sfwa/airlink & sfwa/airside).
#include "arch/cortex_m/irq.hpp"
#include "chip.hpp"
#include "cmsis_device.h"
#include "core/scheduler.hpp"

extern uint32_t SystemCoreClock;

namespace globalnav::sched::backend {

namespace {

void group1_isr() { scheduler().run_group(1); }
void group2_isr() { scheduler().run_group(2); }
void group3_isr() { scheduler().run_group(3); }
void group4_isr() { scheduler().run_group(4); }

constexpr irq::Handler isrs[max_groups - 1] = {group1_isr, group2_isr, group3_isr, group4_isr};

IRQn_Type line(unsigned g) { return static_cast<IRQn_Type>(chip::sched_irqs[g - 1]); }

}  // namespace

void attach(unsigned g, uint8_t priority)
{
    if (g == 0 || g >= max_groups) return;
    irq::attach(static_cast<int>(line(g)), isrs[g - 1], priority);
}

void pend(unsigned g)
{
    if (g == 0 || g >= max_groups) return;
    NVIC_SetPendingIRQ(line(g));
}

bool busy(unsigned g)
{
    if (g == 0 || g >= max_groups) return false;
    const auto irqn = line(g);
    return NVIC_GetPendingIRQ(irqn) != 0 || NVIC_GetActive(irqn) != 0;
}

uint32_t cycles() { return DWT->CYCCNT; }

uint32_t cycles_per_us() { return SystemCoreClock / 1000000U; }

}  // namespace globalnav::sched::backend
