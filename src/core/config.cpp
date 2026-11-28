#include "core/config.hpp"

#include <cstddef>
#include <cstring>

#include "core/crc.hpp"

namespace globalnav {

namespace {

constexpr uint32_t config_magic = 0x474E4156U;  // "GNAV"
constexpr uint16_t config_version = 1;

constexpr ParamDesc param_table[param_count] = {
    {ParamId::can_node_id,     "can_node_id",     0,      0,    127},
    {ParamId::can_bitrate,     "can_bitrate",     0,      0, 1000000},
    {ParamId::gnss_rate_hz,    "gnss_rate_hz",    5,      1,     10},
    {ParamId::gnss_dyn_model,  "gnss_dyn_model",  8,      0,      8},
    {ParamId::gnss_sbas,       "gnss_sbas",       1,      0,      1},
    {ParamId::gnss_baud,       "gnss_baud",       115200, 9600, 230400},
    {ParamId::gnss_min_elev,   "gnss_min_elev",   5,      0,     45},
    {ParamId::pub_fix2,        "pub_fix2",        1,      0,      1},
    {ParamId::pub_fix_legacy,  "pub_fix_legacy",  0,      0,      1},
    {ParamId::pub_aux,         "pub_aux",         1,      0,      1},
    {ParamId::pub_ecef,        "pub_ecef",        1,      0,      1},
    {ParamId::timesync_master, "timesync_master", 1,      0,      1},
};

bool valid_dyn_model(int64_t m)
{
    // u-blox 7 dynamic models: 0 portable, 2 stationary, 3 pedestrian, 4 automotive,
    // 5 sea, 6 airborne <1g, 7 airborne <2g, 8 airborne <4g (1 is reserved).
    return m == 0 || (m >= 2 && m <= 8);
}

}  // namespace

const ParamDesc* Config::describe(size_t index)
{
    if (index >= param_count) return nullptr;
    return &param_table[index];
}

const ParamDesc* Config::find_by_name(const char* name, size_t len)
{
    if (name == nullptr || len == 0) return nullptr;
    for (const auto& d : param_table) {
        const size_t n = std::strlen(d.name);
        if (n == len && std::memcmp(d.name, name, len) == 0) {
            return &d;
        }
    }
    return nullptr;
}

bool Config::valid_can_bitrate(int64_t bitrate)
{
    return bitrate == 0 || bitrate == 125000 || bitrate == 250000 ||
           bitrate == 500000 || bitrate == 1000000;
}

bool Config::valid_gnss_baud(int64_t baud)
{
    return baud == 9600 || baud == 19200 || baud == 38400 ||
           baud == 57600 || baud == 115200 || baud == 230400;
}

Config Config::defaults()
{
    Config c{};
    c.magic = config_magic;
    c.version = config_version;
    c.reserved = 0;
    c.seq = 0;
    for (size_t i = 0; i < param_count; i++) {
        c.values[i] = static_cast<int32_t>(param_table[i].def_val);
    }
    c.update_crc();
    return c;
}

void Config::clamp()
{
    for (size_t i = 0; i < param_count; i++) {
        const auto& d = param_table[i];
        int64_t v = values[i];
        if (v < d.min_val) v = d.min_val;
        if (v > d.max_val) v = d.max_val;
        if (d.id == ParamId::can_bitrate && !valid_can_bitrate(v)) v = d.def_val;
        if (d.id == ParamId::gnss_baud && !valid_gnss_baud(v)) v = d.def_val;
        if (d.id == ParamId::gnss_dyn_model && !valid_dyn_model(v)) v = d.def_val;
        values[i] = static_cast<int32_t>(v);
    }
}

bool Config::set(ParamId id, int64_t value)
{
    const auto idx = static_cast<size_t>(id);
    if (idx >= param_count) return false;
    const auto& d = param_table[idx];
    if (value < d.min_val || value > d.max_val) return false;
    if (id == ParamId::can_bitrate && !valid_can_bitrate(value)) return false;
    if (id == ParamId::gnss_baud && !valid_gnss_baud(value)) return false;
    if (id == ParamId::gnss_dyn_model && !valid_dyn_model(value)) return false;
    values[idx] = static_cast<int32_t>(value);
    update_crc();
    return true;
}

void Config::update_crc()
{
    magic = config_magic;
    version = config_version;
    reserved = 0;
    crc32_val = crc32(reinterpret_cast<const uint8_t*>(this), offsetof(Config, crc32_val));
}

bool Config::valid() const
{
    if (magic != config_magic || version != config_version) return false;
    const uint32_t expected = crc32(reinterpret_cast<const uint8_t*>(this), offsetof(Config, crc32_val));
    return crc32_val == expected;
}

bool config_load(const hal::FlashStorage& flash, Config& out)
{
    Config best{};
    bool found = false;
    const size_t pages = flash.page_count();
    for (size_t p = 0; p < pages; p++) {
        Config candidate{};
        if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate))) continue;
        if (!candidate.valid()) continue;
        if (!found || static_cast<int32_t>(candidate.seq - best.seq) > 0) {
            best = candidate;
            found = true;
        }
    }
    if (!found) {
        out = Config::defaults();
        return false;
    }
    best.clamp();
    best.update_crc();
    out = best;
    return true;
}

bool config_save(hal::FlashStorage& flash, Config& cfg)
{
    const size_t pages = flash.page_count();
    if (pages == 0 || flash.page_size() < sizeof(Config)) return false;

    size_t target_page = 0;
    uint32_t best_seq = 0;
    bool found = false;
    for (size_t p = 0; p < pages; p++) {
        Config candidate{};
        if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate))) continue;
        if (!candidate.valid()) continue;
        if (!found || static_cast<int32_t>(candidate.seq - best_seq) > 0) {
            best_seq = candidate.seq;
            target_page = (p + 1) % pages;
            found = true;
        }
    }

    cfg.clamp();
    cfg.seq = found ? (best_seq + 1U) : 1U;
    cfg.update_crc();

    if (!flash.erase_page(target_page)) return false;
    if (!flash.program(target_page, 0, reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg))) {
        return false;
    }

    Config verify{};
    if (!flash.read(target_page, 0, reinterpret_cast<uint8_t*>(&verify), sizeof(verify))) return false;
    return std::memcmp(&verify, &cfg, sizeof(cfg)) == 0;
}

bool config_erase(hal::FlashStorage& flash, Config& cfg)
{
    const size_t pages = flash.page_count();
    bool ok = true;
    for (size_t p = 0; p < pages; p++) {
        if (!flash.erase_page(p)) ok = false;
    }
    cfg = Config::defaults();
    return ok;
}

}  // namespace globalnav
