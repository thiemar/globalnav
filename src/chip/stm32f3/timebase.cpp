// STM32F302 timebase, PPS hardware input capture, 1 kHz scheduler tick, IWDG, and platform hooks.
// - TIM2 (32-bit, 1 MHz): monotonic 64-bit microsecond clock + TIM2_CH1 (PA5 AF1) 1PPS rising-edge capture.
// - TIM16 (16-bit, 1 kHz): scheduler tick driving rate groups 0..3.
#include "arch/cortex_m/irq.hpp"
#include "chip/stm32f3/peripherals.hpp"
#include "core/scheduler.hpp"
#include "hal/platform.hpp"

#include <atomic>

uint32_t SystemCoreClock = 8000000U;

namespace globalnav::stm32f3::timebase {

namespace {

std::atomic<uint32_t> tim2_hi{0};
std::atomic<bool> pps_ready{false};
std::atomic<uint32_t> pps_count{0};
uint64_t pps_ts_us = 0;

void tim2_isr()
{
    const uint32_t sr = TIM2->SR;
    if (sr & TIM_SR_UIF) {
        TIM2->SR = ~TIM_SR_UIF;
        tim2_hi.fetch_add(1, std::memory_order_release);
    }
    if (sr & TIM_SR_CC1IF) {
        const uint32_t ccr = TIM2->CCR1;  // reading CCR1 clears CC1IF
        uint32_t hi = tim2_hi.load(std::memory_order_acquire);
        // If an overflow occurred right before we captured a high CCR value near 0xFFFFFFFF,
        // the capture belonged to the previous wrap period.
        if ((sr & TIM_SR_UIF) != 0U && ccr >= 0x80000000U) {
            hi -= 1U;
        }
        pps_ts_us = (static_cast<uint64_t>(hi) << 32) | ccr;
        pps_count.fetch_add(1, std::memory_order_relaxed);
        pps_ready.store(true, std::memory_order_release);
    }
}

void tim16_isr()
{
    if (TIM16->SR & TIM_SR_UIF) {
        TIM16->SR = ~TIM_SR_UIF;
        sched::scheduler().on_tick();
    }
}

}  // namespace

void init(Pin pps_pin)
{
    // Configure PA5 (TIM2_CH1, AF1) for rising-edge TIMEPULSE capture.
    gpio::alternate(pps_pin, gpio::Pull::down, gpio::Speed::high);

    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM2RST;

    TIM2->PSC = static_cast<uint16_t>(clock::tim_apb1_hz() / 1000000U - 1U);
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;

    // CH1 = input capture mapped to TI1 with 8-sample digital glitch filter (~111 ns @ 72 MHz).
    TIM2->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (3U << TIM_CCMR1_IC1F_Pos);
    TIM2->CCER = TIM_CCER_CC1E;  // rising edge (CC1P=0, CC1NP=0)
    TIM2->DIER = TIM_DIER_UIE | TIM_DIER_CC1IE;

    irq::attach(TIM2_IRQn, tim2_isr, irq::prio_pps);
    TIM2->CR1 = TIM_CR1_CEN;
}

void start_tick()
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM16EN;
    (void)RCC->APB2ENR;
    RCC->APB2RSTR |= RCC_APB2RSTR_TIM16RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_TIM16RST;

    TIM16->PSC = static_cast<uint16_t>(clock::tim_apb2_hz() / 1000000U - 1U);
    TIM16->ARR = 999U;  // 1000 us = 1 kHz
    TIM16->EGR = TIM_EGR_UG;
    TIM16->SR = 0U;
    TIM16->DIER = TIM_DIER_UIE;

    irq::attach(TIM1_UP_TIM16_IRQn, tim16_isr, irq::prio_tick);
    TIM16->CR1 = TIM_CR1_CEN;
}

}  // namespace globalnav::stm32f3::timebase

namespace globalnav::stm32f3 {

bool PpsTimerCapture::take_pulse(uint64_t& ts_us)
{
    if (!timebase::pps_ready.load(std::memory_order_acquire)) return false;
    ts_us = timebase::pps_ts_us;
    timebase::pps_ready.store(false, std::memory_order_release);
    return true;
}

uint32_t PpsTimerCapture::pulse_count() const
{
    return timebase::pps_count.load(std::memory_order_relaxed);
}

}  // namespace globalnav::stm32f3

namespace globalnav::platform {

uint64_t time_us()
{
    using namespace globalnav::stm32f3::timebase;
    for (;;) {
        const uint32_t hi1 = tim2_hi.load(std::memory_order_acquire);
        const uint32_t cnt = TIM2->CNT;
        const bool wrapped = (TIM2->SR & TIM_SR_UIF) != 0U;
        const uint32_t hi2 = tim2_hi.load(std::memory_order_acquire);
        if (hi1 != hi2) continue;
        uint32_t hi = hi1;
        if (wrapped && cnt < 0x80000000U) hi += 1U;
        return (static_cast<uint64_t>(hi) << 32) | cnt;
    }
}

void delay_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while (DWT->CYCCNT - start < cycles) {
    }
}

size_t unique_id(uint8_t* out, size_t max)
{
    const auto* uid = reinterpret_cast<const volatile uint8_t*>(UID_BASE);
    size_t n = 0;
    for (; n < 12U && n < max; n++) out[n] = uid[n];
    return n;
}

void watchdog_start(uint32_t timeout_ms)
{
    // Freeze IWDG when a debugger halts the core.
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;

    // LSI is nominally 40 kHz; prescaler /64 gives 625 Hz (1.6 ms/tick).
    uint32_t rlr = (timeout_ms * 40U) / 64U;
    if (rlr < 1U) rlr = 1U;
    if (rlr > 4095U) rlr = 4095U;

    // RM0365 §24.3.2: start IWDG first (0xCCCC) so hardware enables LSI before syncing PR/RLR.
    IWDG->KR = 0xCCCCU;  // start (also enables LSI)
    IWDG->KR = 0x5555U;  // enable register write access
    IWDG->PR = 4U;       // /64
    IWDG->RLR = rlr;
    const uint64_t deadline = time_us() + 20000ULL;
    while (IWDG->SR != 0U && time_us() < deadline) {
    }
    IWDG->KR = 0xAAAAU;  // reload with new PR/RLR
}

void watchdog_kick()
{
    IWDG->KR = 0xAAAAU;
}

[[noreturn]] void reset()
{
    __DSB();
    NVIC_SystemReset();
}

const char* reset_cause()
{
    static uint32_t csr = 0;
    static bool read = false;
    if (!read) {
        csr = RCC->CSR;
        RCC->CSR |= RCC_CSR_RMVF;
        read = true;
    }
    if (csr & RCC_CSR_PORRSTF) return "power-on";
    if (csr & RCC_CSR_IWDGRSTF) return "independent watchdog";
    if (csr & RCC_CSR_WWDGRSTF) return "window watchdog";
    if (csr & RCC_CSR_LPWRRSTF) return "low-power";
    if (csr & RCC_CSR_SFTRSTF) return "software";
    if (csr & RCC_CSR_PINRSTF) return "reset pin";
    if (csr & RCC_CSR_OBLRSTF) return "option-byte";
    return "none";
}

}  // namespace globalnav::platform
