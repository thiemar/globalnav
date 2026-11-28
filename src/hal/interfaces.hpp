// Hardware abstraction interfaces. Everything in src/core/ and src/drivers/ depends only on
// these types, never on a specific MCU or board layout.
#pragma once

#include <cstddef>
#include <cstdint>

namespace globalnav::hal {

class UartPort {
public:
    virtual ~UartPort() = default;
    virtual size_t write(const uint8_t* data, size_t n) = 0;
    virtual size_t read(uint8_t* data, size_t max) = 0;
    virtual size_t available() const = 0;
    virtual size_t write_space() const = 0;
    virtual bool set_baud(uint32_t baud) { (void)baud; return true; }
    virtual uint32_t rx_overruns() const { return 0; }
};

struct CanFrame {
    uint32_t id = 0;       // 29-bit extended CAN ID
    uint8_t data[8]{};
    uint8_t len = 0;
    uint64_t ts_us = 0;    // hardware arrival timestamp (monotonic us)
};

class CanBus {
public:
    virtual ~CanBus() = default;
    virtual bool init(uint32_t bitrate) = 0;
    virtual bool receive(CanFrame& out) = 0;
    // Queue a 29-bit extended frame for transmission. When track_ts is true, the bus
    // records the hardware TX completion timestamp retrievable via take_tx_timestamp().
    virtual bool transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts = false) = 0;
    virtual bool tx_idle() const = 0;
    virtual bool take_tx_timestamp(uint64_t& ts_us) = 0;
    virtual uint32_t rx_dropped() const = 0;
    virtual bool error_warning() const = 0;
    virtual uint32_t bitrate() const = 0;
};

class GpioOut {
public:
    virtual ~GpioOut() = default;
    virtual void write(bool high) = 0;
};

// Hardware rising-edge capture for the GNSS TIMEPULSE (1PPS) signal.
class PpsCapture {
public:
    virtual ~PpsCapture() = default;
    // Returns true and writes the monotonic microsecond timestamp if a new pulse was captured.
    virtual bool take_pulse(uint64_t& ts_us) = 0;
    virtual uint32_t pulse_count() const = 0;
};

// Page-oriented non-volatile storage for persistent runtime configuration.
class FlashStorage {
public:
    virtual ~FlashStorage() = default;
    virtual size_t page_size() const = 0;
    virtual size_t page_count() const = 0;
    virtual bool read(size_t page, size_t offset, uint8_t* out, size_t n) const = 0;
    virtual bool erase_page(size_t page) = 0;
    virtual bool program(size_t page, size_t offset, const uint8_t* data, size_t n) = 0;
};

}  // namespace globalnav::hal
