#include <cstring>
#include <vector>

#include "check.hpp"
#include "drivers/ublox.hpp"

using namespace globalnav;
using namespace globalnav::drivers;

namespace {

void put_u16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

void put_i16(uint8_t* p, int16_t v) { put_u16(p, static_cast<uint16_t>(v)); }

void put_u32(uint8_t* p, uint32_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

void put_i32(uint8_t* p, int32_t v) { put_u32(p, static_cast<uint32_t>(v)); }

uint32_t get_u32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

class MockResetPin : public mucore::hal::GpioOut {
public:
    void write(bool high) override
    {
        if (high_ && !high) low_edges++;
        high_ = high;
    }
    bool high_ = true;
    int low_edges = 0;
};

// Behavioral simulator of a u-blox NEO-7N receiver connected over UART.
class MockNeo7Uart : public mucore::hal::UartPort {
public:
    uint32_t host_baud = 9600;
    uint32_t neo_baud = 9600;
    bool nak_sbas = false;
    bool drop_acks = false;
    bool drop_mon_ver = false;
    int cfg_msgs_acked = 0;
    uint16_t meas_rate_ms = 1000;
    uint8_t dyn_model = 0;
    bool tp5_configured = false;
    std::vector<uint8_t> rtcm_seen;

    bool set_baud(uint32_t baud) override
    {
        host_baud = baud;
        return true;
    }

    size_t write(const uint8_t* data, size_t n) override
    {
        if (host_baud != neo_baud) {
            // Mismatched baud: NEO-7N sees framing garbage and ignores it.
            return n;
        }
        for (size_t i = 0; i < n; i++) {
            parse_host_byte(data[i]);
        }
        return n;
    }

    size_t read(uint8_t* data, size_t max) override
    {
        const size_t n = (rx_buf_.size() < max) ? rx_buf_.size() : max;
        if (n > 0) {
            std::memcpy(data, rx_buf_.data(), n);
            rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + static_cast<std::ptrdiff_t>(n));
        }
        return n;
    }

    size_t available() const override { return rx_buf_.size(); }
    size_t write_space() const override { return 1024; }

    void push_rx(const uint8_t* data, size_t n)
    {
        rx_buf_.insert(rx_buf_.end(), data, data + n);
    }

    void push_ubx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len)
    {
        uint8_t frame[256];
        const size_t n = UbloxDriver::encode_ubx(cls, id, payload, len, frame, sizeof(frame));
        push_rx(frame, n);
    }

private:
    void parse_host_byte(uint8_t b)
    {
        // Track RTCM3 preamble 0xD3 or raw bytes when not in UBX frame
        if (pstate_ == 0 && b != 0xB5) {
            rtcm_seen.push_back(b);
            return;
        }
        switch (pstate_) {
        case 0: if (b == 0xB5) pstate_ = 1; break;
        case 1: pstate_ = (b == 0x62) ? 2 : 0; ck_a_ = ck_b_ = 0; break;
        case 2: cls_ = b; upd(b); pstate_ = 3; break;
        case 3: id_ = b; upd(b); pstate_ = 4; break;
        case 4: len_ = b; upd(b); pstate_ = 5; break;
        case 5:
            len_ = static_cast<uint16_t>(len_ | (static_cast<uint16_t>(b) << 8));
            upd(b);
            idx_ = 0;
            pstate_ = (len_ == 0) ? 7 : 6;
            break;
        case 6:
            if (idx_ < sizeof(pay_)) pay_[idx_] = b;
            idx_++;
            upd(b);
            if (idx_ >= len_) pstate_ = 7;
            break;
        case 7: rx_ck_a_ = b; pstate_ = 8; break;
        case 8:
            pstate_ = 0;
            if (rx_ck_a_ == ck_a_ && b == ck_b_) handle_cmd();
            break;
        }
    }

    void upd(uint8_t b)
    {
        ck_a_ = static_cast<uint8_t>(ck_a_ + b);
        ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
    }

    void send_ack(uint8_t cls, uint8_t id, bool ack)
    {
        if (drop_acks) return;
        const uint8_t p[2] = {cls, id};
        push_ubx(0x05, ack ? 0x01 : 0x00, p, 2);
    }

    void handle_cmd()
    {
        if (cls_ == 0x0A && id_ == 0x04 && len_ == 0) {
            if (drop_mon_ver) return;
            // MON-VER response for NEO-7N
            uint8_t p[40]{};
            std::memcpy(p, "1.00 (59842)", 12);
            std::memcpy(p + 30, "00070000", 8);
            push_ubx(0x0A, 0x04, p, sizeof(p));
            return;
        }
        if (cls_ == 0x06) {
            if (id_ == 0x00 && len_ >= 20) {
                const uint32_t new_baud = get_u32(pay_ + 8);
                neo_baud = new_baud;
                if (host_baud == neo_baud) send_ack(cls_, id_, true);
                return;
            }
            if (id_ == 0x08 && len_ >= 6) {
                meas_rate_ms = static_cast<uint16_t>(pay_[0] | (pay_[1] << 8));
                send_ack(cls_, id_, true);
                return;
            }
            if (id_ == 0x24 && len_ >= 36) {
                dyn_model = pay_[2];
                send_ack(cls_, id_, true);
                return;
            }
            if (id_ == 0x16) {
                send_ack(cls_, id_, !nak_sbas);
                return;
            }
            if (id_ == 0x31 && len_ >= 32) {
                tp5_configured = true;
                send_ack(cls_, id_, true);
                return;
            }
            if (id_ == 0x01 && len_ >= 3) {
                cfg_msgs_acked++;
                send_ack(cls_, id_, true);
                return;
            }
        }
    }

    std::vector<uint8_t> rx_buf_;
    int pstate_ = 0;
    uint8_t cls_ = 0, id_ = 0, ck_a_ = 0, ck_b_ = 0, rx_ck_a_ = 0;
    uint16_t len_ = 0, idx_ = 0;
    uint8_t pay_[64]{};
};

void push_nav_timegps(MockNeo7Uart& uart, uint32_t itow, int32_t ftow, int16_t week, int8_t leap_s)
{
    uint8_t p[16]{};
    put_u32(p + 0, itow);
    put_i32(p + 4, ftow);
    put_i16(p + 8, week);
    p[10] = static_cast<uint8_t>(leap_s);
    p[11] = 0x07;  // towValid | weekValid | leapSValid
    uart.push_ubx(0x01, 0x20, p, sizeof(p));
}

void push_nav_pvt(MockNeo7Uart& uart, uint32_t itow)
{
    // u-blox 7 NAV-PVT is 84 bytes.
    uint8_t p[84]{};
    put_u32(p + 0, itow);
    put_u16(p + 4, 2026);
    p[6] = 11;
    p[7] = 28;
    p[8] = 10;
    p[9] = 30;
    p[10] = 45;
    p[11] = 0x03;  // validDate | validTime
    put_i32(p + 16, 0);
    p[20] = 3;     // 3D fix
    p[21] = 0x03;  // gnssFixOK | diffSoln (SBAS)
    p[23] = 11;    // numSV
    put_i32(p + 24, 1512093000);   // 151.2093 deg E (Sydney)
    put_i32(p + 28, -338688000);   // -33.8688 deg S
    put_i32(p + 32, 65000);        // 65.0 m ellipsoid
    put_i32(p + 36, 42000);        // 42.0 m MSL
    put_u32(p + 40, 1200);         // hAcc = 1.2 m
    put_u32(p + 44, 1800);         // vAcc = 1.8 m
    put_i32(p + 48, 12500);        // velN = 12.5 m/s
    put_i32(p + 52, -3200);        // velE = -3.2 m/s
    put_i32(p + 56, 400);          // velD = 0.4 m/s
    put_u32(p + 68, 250);          // sAcc = 0.25 m/s
    put_u16(p + 76, 135);          // pDOP = 1.35
    uart.push_ubx(0x01, 0x07, p, sizeof(p));
}

void push_nav_sol(MockNeo7Uart& uart, uint32_t itow, int16_t week)
{
    uint8_t p[52]{};
    put_u32(p + 0, itow);
    put_i32(p + 4, 0);
    put_i16(p + 8, week);
    p[10] = 3;     // 3D fix
    p[11] = 0x0F;  // GPSfixOK | DiffSoln | WKNSET | TOWSET
    put_i32(p + 12, -464600000);   // ecefX cm -> -4,646,000,000 mm
    put_i32(p + 16,  255300000);   // ecefY cm
    put_i32(p + 20, -353400000);   // ecefZ cm
    put_u32(p + 24, 150);          // pAcc = 1.50 m
    put_i32(p + 28, 500);          // ecefVX = 5.00 m/s
    put_i32(p + 32, -250);         // ecefVY = -2.50 m/s
    put_i32(p + 36, 125);          // ecefVZ = 1.25 m/s
    put_u32(p + 40, 20);           // sAcc = 0.20 m/s
    uart.push_ubx(0x01, 0x06, p, sizeof(p));
}

void push_nav_dop(MockNeo7Uart& uart, uint32_t itow)
{
    uint8_t p[18]{};
    put_u32(p + 0, itow);
    put_u16(p + 4, 180);   // gDOP
    put_u16(p + 6, 135);   // pDOP
    put_u16(p + 8, 95);    // tDOP
    put_u16(p + 10, 110);  // vDOP
    put_u16(p + 12, 85);   // hDOP
    put_u16(p + 14, 62);   // nDOP
    put_u16(p + 16, 58);   // eDOP
    uart.push_ubx(0x01, 0x04, p, sizeof(p));
}

void push_nav_svinfo(MockNeo7Uart& uart, uint32_t itow, uint8_t num_ch)
{
    uint8_t p[8]{};
    put_u32(p + 0, itow);
    p[4] = num_ch;
    uart.push_ubx(0x01, 0x30, p, sizeof(p));
}

void test_autobaud_config_and_navigation()
{
    MockNeo7Uart uart;
    MockResetPin reset_n;
    UbloxDriver drv;

    // NEO-7N starts at factory 9600 bps with NMEA chatter; target is 115200 bps, 10 Hz.
    uart.neo_baud = 9600;
    uart.nak_sbas = true;  // verify optional NAK does not stall configuration

    UbloxSettings s = UbloxSettings::defaults();
    s.target_baud = 115200;
    s.rate_hz = 10;
    s.dyn_model = 8;
    s.sbas_enabled = true;

    uint64_t t = 0;
    drv.init(&uart, &reset_n, s, t);

    // Step in 10 ms increments until configured.
    for (int i = 0; i < 400 && !drv.configured(); i++) {
        t += 10000ULL;
        drv.poll(t);
    }

    CHECK(drv.configured());
    CHECK(uart.host_baud == 115200);
    CHECK(uart.neo_baud == 115200);
    CHECK(uart.meas_rate_ms == 100);
    CHECK(uart.dyn_model == 8);
    CHECK(uart.tp5_configured);
    CHECK(uart.cfg_msgs_acked == 5);
    CHECK(drv.stats().hw_version_major == 7);

    // Inject corrupt frame -> bad checksum counted, parser recovers cleanly.
    uint8_t bad[10] = {0xB5, 0x62, 0x01, 0x07, 0x02, 0x00, 0xAA, 0xBB, 0x00, 0x00};
    uart.push_rx(bad, sizeof(bad));
    t += 10000ULL;
    drv.poll(t);
    CHECK(drv.stats().rx_bad_ck == 1);

    // Feed TIMEGPS + SVINFO + PVT + SOL + DOP for one epoch.
    const uint32_t itow = 556263000U;
    push_nav_timegps(uart, itow, 0, 2446, 18);
    push_nav_svinfo(uart, itow, 16);
    push_nav_pvt(uart, itow);
    push_nav_sol(uart, itow, 2446);
    push_nav_dop(uart, itow);

    t += 10000ULL;
    drv.poll(t);

    GnssSolution sol{};
    CHECK(drv.take_solution(sol));
    CHECK(sol.status == GnssFixStatus::fix_3d);
    CHECK(sol.mode == GnssMode::dgps);
    CHECK(sol.sub_mode == GnssSubMode::dgps_sbas);
    CHECK(sol.sats_used == 11);
    CHECK(sol.lat_deg_1e8 == -3386880000LL);
    CHECK(sol.lon_deg_1e8 == 15120930000LL);
    CHECK(sol.height_ellipsoid_mm == 65000);
    CHECK(sol.height_msl_mm == 42000);
    CHECK_NEAR(sol.vel_ned_m_s[0], 12.5f, 1e-3f);
    CHECK_NEAR(sol.vel_ned_m_s[1], -3.2f, 1e-3f);
    CHECK_NEAR(sol.vel_ned_m_s[2], 0.4f, 1e-3f);
    CHECK_NEAR(sol.h_acc_m, 1.2f, 1e-3f);
    CHECK_NEAR(sol.v_acc_m, 1.8f, 1e-3f);
    CHECK_NEAR(sol.s_acc_m_s, 0.25f, 1e-3f);
    CHECK_NEAR(sol.pdop, 1.35f, 1e-3f);
    CHECK(sol.utc_valid && sol.utc_us == 1795861845000000ULL);
    CHECK(sol.num_leap_seconds == 27);
    CHECK(sol.has_ecef);
    CHECK(sol.ecef_pos_mm[0] == -4646000000LL);
    CHECK_NEAR(sol.ecef_vel_m_s[0], 5.0f, 1e-3f);

    GnssAuxiliary aux{};
    CHECK(drv.take_auxiliary(aux));
    CHECK_NEAR(aux.gdop, 1.80f, 1e-3f);
    CHECK_NEAR(aux.hdop, 0.85f, 1e-3f);
    CHECK_NEAR(aux.vdop, 1.10f, 1e-3f);
    CHECK(aux.sats_visible == 16);
    CHECK(aux.sats_used == 11);

    // RTCM injection forwards raw bytes to UART TX.
    const uint8_t rtcm[6] = {0xD3, 0x00, 0x02, 0x3E, 0xD7, 0x99};
    CHECK(drv.inject_rtcm(rtcm, sizeof(rtcm), t) == sizeof(rtcm));
    CHECK(uart.rtcm_seen.size() == sizeof(rtcm));
    CHECK(std::memcmp(uart.rtcm_seen.data(), rtcm, sizeof(rtcm)) == 0);

    // Verify NAV-PVT without NAV-SOL still flushes after coalescing timeout.
    push_nav_pvt(uart, itow + 100);
    t += 5000ULL;
    drv.poll(t);
    CHECK(!drv.take_solution(sol));
    t += 30000ULL;
    drv.poll(t);
    CHECK(drv.take_solution(sol));
    CHECK(!sol.has_ecef);

    // Live reconfigure updates rate and dynamic model.
    s.rate_hz = 5;
    s.dyn_model = 6;
    drv.reconfigure(s, t);
    for (int i = 0; i < 100 && !drv.configured(); i++) {
        t += 10000ULL;
        drv.poll(t);
    }
    CHECK(drv.configured());
    CHECK(uart.meas_rate_ms == 200);
    CHECK(uart.dyn_model == 6);
}

void test_nmea_baud_lock()
{
    MockNeo7Uart uart;
    MockResetPin reset_n;
    UbloxDriver drv;

    uart.neo_baud = 9600;
    uart.drop_mon_ver = true;  // prove NMEA checksum alone locks the baud rate
    UbloxSettings s = UbloxSettings::defaults();
    uint64_t t = 0;
    drv.init(&uart, &reset_n, s, t);

    // Build a valid checksummed NMEA sentence.
    const char* body = "GPRMC,103045.00,A,3352.128,S,15112.558,E,0.0,,281126,,,A";
    uint8_t xr = 0;
    for (const char* p = body; *p; p++) xr ^= static_cast<uint8_t>(*p);
    char nmea[96];
    const int nlen = std::snprintf(nmea, sizeof(nmea), "$%s*%02X\r\n", body, xr);
    bool sent = false;
    for (int i = 0; i < 400 && !drv.configured(); i++) {
        t += 10000ULL;
        if (!sent && uart.host_baud == 9600) {
            uart.push_rx(reinterpret_cast<const uint8_t*>(nmea), static_cast<size_t>(nlen));
            sent = true;
        }
        drv.poll(t);
    }
    CHECK(drv.configured());
    CHECK(drv.stats().rx_nmea >= 1);
    CHECK(uart.host_baud == 115200);
}

void test_reset_recovery_on_unresponsive_receiver()
{
    MockNeo7Uart uart;
    MockResetPin reset_n;
    UbloxDriver drv;

    uart.drop_acks = true;
    uart.neo_baud = 4800;  // not in probe list -> forces full sweep + hardware RESET_N!

    UbloxSettings s = UbloxSettings::defaults();
    uint64_t t = 0;
    drv.init(&uart, &reset_n, s, t);

    for (int i = 0; i < 600; i++) {
        t += 10000ULL;
        drv.poll(t);
    }
    CHECK(reset_n.low_edges >= 1);
    CHECK(drv.stats().resets >= 1);
}

}  // namespace

TEST_MAIN({
    test_autobaud_config_and_navigation();
    test_nmea_baud_lock();
    test_reset_recovery_on_unresponsive_receiver();
})
