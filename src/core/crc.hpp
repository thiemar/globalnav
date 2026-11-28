#pragma once

#include <cstddef>
#include <cstdint>

namespace globalnav {

// Standard IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320).
uint32_t crc32(const uint8_t* data, size_t len, uint32_t init = 0xFFFFFFFFU);

}  // namespace globalnav
