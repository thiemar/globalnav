// Concrete STM32F302 peripheral implementations behind src/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "chip/stm32f3/chip.hpp"
#include "core/spsc_ring.hpp"
#include "hal/interfaces.hpp"

namespace globalnav::stm32f3 {

class GpioOutput : public hal::GpioOut {
public:
    GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
               gpio::Pull pull = gpio::Pull::none, gpio::Speed speed = gpio::Speed::low);
    void init();
    void write(bool high) override;

private:
    Pin pin_;
    bool initial_;
    bool open_drain_;
    gpio::Pull pull_;
    gpio::Speed speed_;
};

class PpsTimerCapture : public hal::PpsCapture {
public:
    bool take_pulse(uint64_t& ts_us) override;
    uint32_t pulse_count() const override;
};

class Uart : public hal::UartPort {
public:
    Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud);
    void init();
    size_t write(const uint8_t* data, size_t n) override;
    size_t read(uint8_t* data, size_t max) override;
    size_t available() const override { return rx_.size(); }
    size_t write_space() const override { return tx_.free(); }
    bool set_baud(uint32_t baud) override;
    uint32_t rx_overruns() const override { return overruns_.load(std::memory_order_relaxed); }

    void on_irq();

private:
    void apply_baud(uint32_t baud);

    USART_TypeDef* reg_;
    Pin tx_pin_;
    Pin rx_pin_;
    uint32_t baud_;
    ByteRing<512> rx_;
    ByteRing<128> tx_;
    std::atomic<uint32_t> overruns_{0};
};

class BxCan : public hal::CanBus {
public:
    BxCan(Pin rx, Pin tx);

    bool init(uint32_t bitrate) override;
    bool receive(hal::CanFrame& out) override;
    bool transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts = false) override;
    bool tx_idle() const override;
    bool take_tx_timestamp(uint64_t& ts_us) override;
    uint32_t rx_dropped() const override { return rx_dropped_.load(std::memory_order_relaxed); }
    bool error_warning() const override;
    uint32_t bitrate() const override { return bitrate_; }

    void set_rx_wakeup(void (*fn)()) { rx_wakeup_ = fn; }

    void on_rx_irq(uint8_t fifo);
    void on_tx_irq();

private:
    Pin rx_pin_;
    Pin tx_pin_;
    uint32_t bitrate_ = 1000000U;
    SpscRing<hal::CanFrame, 16> rx_ring_;
    std::atomic<uint32_t> rx_dropped_{0};
    std::atomic<uint8_t> track_ts_mask_{0};
    std::atomic<bool> tx_ts_ready_{false};
    uint64_t last_tx_ts_us_ = 0;
    void (*rx_wakeup_)() = nullptr;
};

class InternalFlash : public hal::FlashStorage {
public:
    InternalFlash(uint32_t base_addr, size_t page_count);
    size_t page_size() const override { return 2048U; }
    size_t page_count() const override { return pages_; }
    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
    bool erase_page(size_t page) override;
    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override;

private:
    uint32_t base_addr_;
    size_t pages_;
};

}  // namespace globalnav::stm32f3
