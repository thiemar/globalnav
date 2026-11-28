// STM32F302 bxCAN interrupt-driven driver (DroneCAN 29-bit extended frames).
// - FIFO 0 + FIFO 1 RX ISRs stamp exact monotonic arrival time into an SPSC ring and wake the CAN task.
// - 3 TX mailboxes in request-FIFO order (TXFP) preserve multi-frame transfer order.
// - Optional hardware TX completion timestamp capture (via TMEIE) for GlobalTimeSync.
#include "arch/cortex_m/irq.hpp"
#include "chip/stm32f3/peripherals.hpp"
#include "hal/platform.hpp"

#include <cstring>

namespace globalnav::stm32f3 {

namespace {

BxCan* g_can = nullptr;

void can_rx0_isr() { if (g_can) g_can->on_rx_irq(0); }
void can_rx1_isr() { if (g_can) g_can->on_rx_irq(1); }
void can_tx_isr()  { if (g_can) g_can->on_tx_irq(); }

struct BitTiming {
    uint16_t brp;
    uint8_t ts1;
    uint8_t ts2;
};

// Largest time quanta per bit in [8..20] dividing pclk exactly, sample point closest to 87.5%.
bool compute_timing(uint32_t pclk, uint32_t bitrate, BitTiming& out)
{
    if (bitrate == 0U) return false;
    for (uint32_t tq = 20U; tq >= 8U; tq--) {
        const uint32_t per = bitrate * tq;
        if (pclk % per != 0U) continue;
        const uint32_t brp = pclk / per;
        if (brp == 0U || brp > 1024U) continue;
        uint32_t ts1 = (tq * 7U + 4U) / 8U - 1U;
        if (ts1 > 16U) ts1 = 16U;
        const uint32_t ts2 = tq - 1U - ts1;
        if (ts2 < 1U || ts2 > 8U) continue;
        out.brp = static_cast<uint16_t>(brp);
        out.ts1 = static_cast<uint8_t>(ts1);
        out.ts2 = static_cast<uint8_t>(ts2);
        return true;
    }
    return false;
}

bool wait_flag(volatile uint32_t& reg, uint32_t mask, uint32_t expect)
{
    uint32_t limit = 500000U;
    while ((reg & mask) != expect) {
        if (limit-- == 0U) return false;
    }
    return true;
}

}  // namespace

BxCan::BxCan(Pin rx, Pin tx) : rx_pin_(rx), tx_pin_(tx) {}

bool BxCan::init(uint32_t bitrate)
{
    g_can = this;
    rx_ring_.clear();
    track_ts_mask_.store(0, std::memory_order_relaxed);
    tx_ts_ready_.store(false, std::memory_order_relaxed);

    gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);
    gpio::alternate(tx_pin_, gpio::Pull::none, gpio::Speed::high);

    RCC->APB1ENR |= RCC_APB1ENR_CANEN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_CANRST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CANRST;

    BitTiming t{};
    if (!compute_timing(clock::pclk1_hz(), bitrate, t)) {
        return false;
    }
    bitrate_ = bitrate;

    // Exit sleep and enter initialization mode.
    CAN->MCR = CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;

    // TXFP: transmit mailboxes in chronological request order (required for DroneCAN multi-frame).
    // ABOM: automatic bus-off recovery.
    CAN->MCR = CAN_MCR_INRQ | CAN_MCR_TXFP | CAN_MCR_ABOM;
    CAN->BTR = ((static_cast<uint32_t>(t.ts2 - 1U)) << CAN_BTR_TS2_Pos) |
               ((static_cast<uint32_t>(t.ts1 - 1U)) << CAN_BTR_TS1_Pos) |
               (static_cast<uint32_t>(t.brp - 1U));

    // Filter bank 0: accept all 29-bit extended data frames (IDE=1, RTR=0) into FIFO 0.
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R = 0U;
    CAN->FS1R = 1U;                     // 32-bit scale for bank 0
    CAN->FM1R = 0U;                     // mask mode
    CAN->FFA1R = 0U;                    // route to FIFO 0
    CAN->sFilterRegister[0].FR1 = CAN_RI0R_IDE;
    CAN->sFilterRegister[0].FR2 = CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN->FA1R = 1U;
    CAN->FMR &= ~CAN_FMR_FINIT;

    // Leave initialization mode (waits for 11 recessive bits on the bus).
    CAN->MCR &= ~CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, 0U)) return false;

    // Enable RX FIFO 0/1 message pending and TX mailbox empty interrupts.
    CAN->IER = CAN_IER_FMPIE0 | CAN_IER_FMPIE1 | CAN_IER_TMEIE;
    irq::attach(USB_LP_CAN_RX0_IRQn, can_rx0_isr, irq::prio_device);
    irq::attach(CAN_RX1_IRQn, can_rx1_isr, irq::prio_device);
    irq::attach(USB_HP_CAN_TX_IRQn, can_tx_isr, irq::prio_device);
    return true;
}

bool BxCan::receive(hal::CanFrame& out)
{
    return rx_ring_.pop(out);
}

bool BxCan::transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts)
{
    const uint32_t tsr = CAN->TSR;
    if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) {
        return false;
    }
    const uint32_t mb = (tsr & CAN_TSR_CODE_Msk) >> CAN_TSR_CODE_Pos;
    if (mb > 2U) return false;

    uint32_t lo = 0;
    uint32_t hi = 0;
    const uint8_t n = len > 8U ? 8U : len;
    if (n > 0U && data != nullptr) {
        uint8_t buf[8]{};
        std::memcpy(buf, data, n);
        std::memcpy(&lo, buf, 4);
        std::memcpy(&hi, buf + 4, 4);
    }

    if (track_ts) {
        track_ts_mask_.fetch_or(static_cast<uint8_t>(1U << mb), std::memory_order_relaxed);
    } else {
        track_ts_mask_.fetch_and(static_cast<uint8_t>(~(1U << mb)), std::memory_order_relaxed);
    }

    CAN->sTxMailBox[mb].TDTR = n;
    CAN->sTxMailBox[mb].TDLR = lo;
    CAN->sTxMailBox[mb].TDHR = hi;
    CAN->sTxMailBox[mb].TIR = ((id & 0x1FFFFFFFU) << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE | CAN_TI0R_TXRQ;
    return true;
}

bool BxCan::tx_idle() const
{
    constexpr uint32_t all_empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (CAN->TSR & all_empty) == all_empty;
}

bool BxCan::take_tx_timestamp(uint64_t& ts_us)
{
    if (!tx_ts_ready_.load(std::memory_order_acquire)) return false;
    ts_us = last_tx_ts_us_;
    tx_ts_ready_.store(false, std::memory_order_release);
    return true;
}

bool BxCan::error_warning() const
{
    return (CAN->ESR & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0U;
}

void BxCan::on_rx_irq(uint8_t fifo)
{
    volatile uint32_t& rfr = (fifo == 0) ? CAN->RF0R : CAN->RF1R;
    const uint32_t fmp_mask = (fifo == 0) ? CAN_RF0R_FMP0 : CAN_RF1R_FMP1;
    const uint32_t rfom_bit = (fifo == 0) ? CAN_RF0R_RFOM0 : CAN_RF1R_RFOM1;
    const uint32_t fovr_bit = (fifo == 0) ? CAN_RF0R_FOVR0 : CAN_RF1R_FOVR1;

    bool got_frame = false;
    while ((rfr & fmp_mask) != 0U) {
        const uint64_t now = platform::time_us();
        const uint32_t rir = CAN->sFIFOMailBox[fifo].RIR;
        const uint32_t rdtr = CAN->sFIFOMailBox[fifo].RDTR;
        const uint32_t lo = CAN->sFIFOMailBox[fifo].RDLR;
        const uint32_t hi = CAN->sFIFOMailBox[fifo].RDHR;
        rfr = rfom_bit;
        while ((rfr & rfom_bit) != 0U) {
            // Wait for hardware to release the FIFO output mailbox before re-checking FMP.
        }

        if ((rir & CAN_RI0R_IDE) != 0U && (rir & CAN_RI0R_RTR) == 0U) {
            hal::CanFrame f{};
            // Extended 29-bit ID spans STID[31:21] | EXID[20:3] in RIR (RM0365 §32.9.4).
            f.id = rir >> CAN_RI0R_EXID_Pos;
            const uint8_t dlc = static_cast<uint8_t>(rdtr & CAN_RDT0R_DLC_Msk);
            f.len = dlc > 8U ? 8U : dlc;
            f.ts_us = now;
            std::memcpy(f.data, &lo, 4);
            std::memcpy(f.data + 4, &hi, 4);
            if (!rx_ring_.push(f)) {
                rx_dropped_.fetch_add(1, std::memory_order_relaxed);
            } else {
                got_frame = true;
            }
        }
    }

    if (rfr & fovr_bit) {
        rfr = fovr_bit;
        rx_dropped_.fetch_add(1, std::memory_order_relaxed);
    }

    if (got_frame && rx_wakeup_ != nullptr) {
        rx_wakeup_();
    }
}

void BxCan::on_tx_irq()
{
    const uint64_t now = platform::time_us();
    const uint32_t tsr = CAN->TSR;
    uint32_t clear_bits = 0;

    static constexpr uint32_t rqcp_bits[3] = {CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2};
    static constexpr uint32_t txok_bits[3] = {CAN_TSR_TXOK0, CAN_TSR_TXOK1, CAN_TSR_TXOK2};

    for (uint8_t mb = 0; mb < 3U; mb++) {
        if (tsr & rqcp_bits[mb]) {
            clear_bits |= rqcp_bits[mb];
            const uint8_t mask = static_cast<uint8_t>(1U << mb);
            if ((track_ts_mask_.fetch_and(static_cast<uint8_t>(~mask), std::memory_order_relaxed) & mask) != 0U &&
                (tsr & txok_bits[mb]) != 0U) {
                last_tx_ts_us_ = now;
                tx_ts_ready_.store(true, std::memory_order_release);
            }
        }
    }
    if (clear_bits != 0U) {
        CAN->TSR = clear_bits;
    }
}

}  // namespace globalnav::stm32f3
