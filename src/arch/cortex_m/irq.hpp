// RAM vector table and NVIC priority allocation (mirrors sfwa/airlink & sfwa/airside).
#pragma once

#include <cstdint>

namespace globalnav::irq {

using Handler = void (*)();

// NVIC priorities (4 priority bits on STM32F302: 0 highest .. 15 lowest).
inline constexpr uint8_t prio_pps    = 1;   // TIM2 64-bit timebase + PA5 TIM2_CH1 1PPS capture
inline constexpr uint8_t prio_tick   = 2;   // TIM16 1 kHz scheduler tick + group 0
inline constexpr uint8_t prio_device = 3;   // USART2 RX/TX, bxCAN RX0/RX1/TX ISRs
inline constexpr uint8_t prio_gnss   = 5;   // group 1: UBX parser, config, PPS correlation
inline constexpr uint8_t prio_can    = 7;   // group 2: DroneCAN node RX/TX, TimeSync, params
inline constexpr uint8_t prio_status = 10;  // group 3: 1 Hz watchdog, mubl confirm, status

void init();
void set_handler(int irqn, Handler handler);
void enable(int irqn, uint8_t priority);
void attach(int irqn, Handler handler, uint8_t priority);
void disable(int irqn);
uint32_t unexpected_count();

}  // namespace globalnav::irq
