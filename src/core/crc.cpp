#include "core/crc.hpp"

namespace globalnav {

uint32_t crc32(const uint8_t* data, size_t len, uint32_t init)
{
    uint32_t c = init;
    for (size_t i = 0; i < len; i++) {
        c ^= data[i];
        for (int b = 0; b < 8; b++) {
            c = (c >> 1) ^ (0xEDB88320U & (0U - (c & 1U)));
        }
    }
    return ~c;
}

}  // namespace globalnav
