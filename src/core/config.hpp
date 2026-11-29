// Persistent DroneCAN runtime configuration with CRC-32 ping-pong flash storage.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace globalnav {

enum class ParamId : uint8_t {
    can_node_id = 0,     // 0 = use µBL bootloader allocation handoff, 1..127 = static node ID
    can_bitrate,         // 0 = mubl handoff or 1 Mbps default; else 125000, 250000, 500000, 1000000
    gnss_rate_hz,        // 1..10 Hz navigation rate (default 5 Hz; 10 Hz supported in GPS+SBAS)
    gnss_dyn_model,      // u-blox dynamic platform model (0..8, default 8 = airborne <4g)
    gnss_sbas,           // 0 = disabled, 1 = enabled (default 1)
    gnss_baud,           // target NEO-7N UART baud rate (9600..230400, default 115200)
    gnss_min_elev,       // minimum satellite elevation mask in degrees (0..45, default 5)
    pub_fix2,            // publish uavcan.equipment.gnss.Fix2 (default 1)
    pub_fix_legacy,      // publish legacy uavcan.equipment.gnss.Fix (default 0)
    pub_aux,             // publish uavcan.equipment.gnss.Auxiliary (default 1)
    pub_ecef,            // include ECEFPositionVelocity in Fix2 (default 1)
    timesync_master,     // publish GlobalTimeSync when GNSS time locked (default 1)
    count
};

inline constexpr size_t param_count = static_cast<size_t>(ParamId::count);

struct ParamDesc {
    ParamId id;
    const char* name;
    int64_t def_val;
    int64_t min_val;
    int64_t max_val;
};

struct Config {
    uint32_t magic = 0;             // "GNAV" (0x474E4156) once initialized
    uint16_t version = 0;
    uint16_t reserved = 0;
    uint32_t seq = 0;               // monotonically incremented on each flash save
    int32_t values[param_count]{};
    uint32_t crc32_val = 0;

    static Config defaults();
    void clamp();
    bool valid() const;
    void update_crc();

    int32_t get(ParamId id) const { return values[static_cast<size_t>(id)]; }
    bool set(ParamId id, int64_t value);

    static const ParamDesc* describe(size_t index);
    static const ParamDesc* find_by_name(const char* name, size_t len);
    static bool valid_can_bitrate(int64_t bitrate);
    static bool valid_gnss_baud(int64_t baud);
};

// Load newest valid config from ping-pong flash pages; returns false and leaves out=defaults if blank.
bool config_load(const mucore::hal::FlashStorage& flash, Config& out);
// Atomically save config to the alternate flash page with incremented sequence number.
bool config_save(mucore::hal::FlashStorage& flash, Config& cfg);
// Erase all config flash pages and reset cfg to factory defaults.
bool config_erase(mucore::hal::FlashStorage& flash, Config& cfg);

}  // namespace globalnav
