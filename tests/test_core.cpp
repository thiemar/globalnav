#include <array>
#include <cstring>

#include "check.hpp"
#include "core/config.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/core/spsc_ring.hpp"

using namespace globalnav;

namespace {

class MemoryFlash : public mucore::hal::FlashStorage {
public:
    static constexpr size_t kPageSize = 2048;
    static constexpr size_t kPages = 2;

    MemoryFlash() { erase_all(); }

    void erase_all() { mem_.fill(0xFF); }

    size_t page_size() const override { return kPageSize; }
    size_t page_count() const override { return kPages; }

    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override
    {
        if (page >= kPages || offset + n > kPageSize) return false;
        std::memcpy(out, mem_.data() + page * kPageSize + offset, n);
        return true;
    }

    bool erase_page(size_t page) override
    {
        if (page >= kPages) return false;
        std::memset(mem_.data() + page * kPageSize, 0xFF, kPageSize);
        return true;
    }

    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override
    {
        if (page >= kPages || (offset & 1U) != 0 || offset + n > kPageSize) return false;
        uint8_t* dst = mem_.data() + page * kPageSize + offset;
        // Real NOR flash can only clear 1-bits to 0-bits.
        for (size_t i = 0; i < n; i++) {
            dst[i] &= data[i];
        }
        return true;
    }

    void corrupt_byte(size_t page, size_t offset)
    {
        mem_[page * kPageSize + offset] ^= 0x55U;
    }

private:
    std::array<uint8_t, kPageSize * kPages> mem_{};
};

void test_crc32()
{
    const auto* msg = reinterpret_cast<const uint8_t*>("123456789");
    CHECK(mucore::crc32(msg, 9) == 0xCBF43926U);
    CHECK(mucore::crc32(nullptr, 0) == 0x00000000U);
}

void test_rings()
{
    mucore::SpscRing<uint32_t, 4> ring;
    CHECK(ring.empty());
    CHECK(ring.capacity() == 3);
    CHECK(ring.push(10));
    CHECK(ring.push(20));
    CHECK(ring.push(30));
    CHECK(!ring.push(40));
    CHECK(ring.size() == 3);

    uint32_t v = 0;
    CHECK(ring.pop(v) && v == 10);
    CHECK(ring.push(40));
    CHECK(ring.pop(v) && v == 20);
    CHECK(ring.pop(v) && v == 30);
    CHECK(ring.pop(v) && v == 40);
    CHECK(ring.empty());

    mucore::ByteRing<8> bytes;
    const uint8_t in[5] = {1, 2, 3, 4, 5};
    CHECK(bytes.write(in, 5) == 5);
    CHECK(bytes.size() == 5);
    uint8_t out[8]{};
    CHECK(bytes.read(out, 3) == 3);
    CHECK(out[0] == 1 && out[1] == 2 && out[2] == 3);
    CHECK(bytes.write(in, 5) == 5);  // capacity 7, 2 currently used -> 5 fit
    CHECK(bytes.size() == 7);
    bytes.clear();
    CHECK(bytes.empty());
}

void test_config_and_flash()
{
    MemoryFlash flash;
    Config cfg{};

    // Blank flash -> returns false and populates defaults.
    CHECK(!config_load(flash, cfg));
    CHECK(cfg.valid());
    CHECK(cfg.get(ParamId::can_node_id) == 0);
    CHECK(cfg.get(ParamId::gnss_rate_hz) == 5);
    CHECK(cfg.get(ParamId::gnss_dyn_model) == 8);
    CHECK(cfg.get(ParamId::gnss_baud) == 115200);

    // Parameter validation.
    CHECK(cfg.set(ParamId::gnss_rate_hz, 10));
    CHECK(!cfg.set(ParamId::gnss_rate_hz, 11));
    CHECK(!cfg.set(ParamId::gnss_dyn_model, 1));   // reserved in u-blox 7
    CHECK(cfg.set(ParamId::gnss_dyn_model, 6));
    CHECK(!cfg.set(ParamId::can_bitrate, 333333));
    CHECK(cfg.set(ParamId::can_bitrate, 500000));
    CHECK(!cfg.set(ParamId::gnss_baud, 12345));
    CHECK(cfg.set(ParamId::gnss_baud, 38400));

    // Name lookup.
    const ParamDesc* d = Config::find_by_name("gnss_rate_hz", 12);
    CHECK(d != nullptr && d->id == ParamId::gnss_rate_hz);
    CHECK(Config::find_by_name("nonexistent", 11) == nullptr);

    // Ping-pong save: save 1 -> page 0 (seq 1), save 2 -> page 1 (seq 2).
    CHECK(config_save(flash, cfg));
    CHECK(cfg.seq == 1);

    CHECK(cfg.set(ParamId::can_node_id, 42));
    CHECK(config_save(flash, cfg));
    CHECK(cfg.seq == 2);

    Config loaded{};
    CHECK(config_load(flash, loaded));
    CHECK(loaded.seq == 2);
    CHECK(loaded.get(ParamId::can_node_id) == 42);
    CHECK(loaded.get(ParamId::can_bitrate) == 500000);
    CHECK(loaded.get(ParamId::gnss_rate_hz) == 10);

    // Corrupt newest page (page 1) -> gracefully recovers previous valid page (page 0, seq 1)!
    flash.corrupt_byte(1, 16);
    CHECK(config_load(flash, loaded));
    CHECK(loaded.seq == 1);
    CHECK(loaded.get(ParamId::can_node_id) == 0);
    CHECK(loaded.get(ParamId::can_bitrate) == 500000);

    // Erase resets defaults and wipes both pages.
    CHECK(config_erase(flash, loaded));
    CHECK(loaded.get(ParamId::gnss_rate_hz) == 5);
    CHECK(!config_load(flash, loaded));
}

int g_tick_runs = 0;
int g_fast_runs = 0;
int g_slow_runs = 0;

void test_scheduler()
{
    g_tick_runs = g_fast_runs = g_slow_runs = 0;
    auto& s = mucore::sched::scheduler();
    s.reset();
    CHECK(s.add({"tick", 1, 2, mucore::sched::Deadline::hard, []() { g_tick_runs++; }}));
    CHECK(s.add({"fast", 5, 5, mucore::sched::Deadline::hard, []() { g_fast_runs++; }}));
    CHECK(s.add({"slow", 10, 7, mucore::sched::Deadline::soft, []() { g_slow_runs++; }}));
    s.start();

    for (int i = 0; i < 20; i++) {
        s.on_tick();
    }
    CHECK(g_tick_runs == 20);
    CHECK(g_fast_runs == 4);
    CHECK(g_slow_runs == 2);
    CHECK(s.stats(1).runs == 4);
    CHECK(!s.hard_overrun());

    s.wake(2);
    CHECK(g_slow_runs == 3);
}

}  // namespace

TEST_MAIN({
    test_crc32();
    test_rings();
    test_config_and_flash();
    test_scheduler();
})
