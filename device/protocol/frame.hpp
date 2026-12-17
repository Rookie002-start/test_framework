#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robot::device::protocol {

template<typename Byte>
struct ByteView {
    Byte *data;
    size_t size;

    Byte &operator[](size_t index) const { return data[index]; }
};

using Bytes = ByteView<const uint8_t>;
using WritableBytes = ByteView<uint8_t>;

template<typename ProtocolTag>
struct FrameView {
    uint16_t command;
    uint8_t sequence;
    Bytes payload;
};

enum class Status { ok, identifier, length, value, capacity };

} // namespace robot::device::protocol
