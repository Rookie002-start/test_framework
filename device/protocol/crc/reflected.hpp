#pragma once

#include "device/protocol/frame.hpp"

namespace robot::device::protocol {

template<typename UInt>
constexpr UInt crc_reflected(Bytes bytes, UInt polynomial, UInt initial)
{
    UInt crc = initial;
    for (size_t i = 0; i < bytes.size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? polynomial : 0);
        }
    }
    return crc;
}

} // namespace robot::device::protocol
