#pragma once

#include <stdint.h>

namespace robot {

struct CanFrame {
    uint32_t id;
    uint64_t received_at_us;
    uint8_t size;
    bool extended;
    uint8_t data[8];
    uint32_t session;
    uint32_t sequence;
};

enum class CanState { unavailable, active, warning, passive, bus_off, stopped };

constexpr uint32_t can_id_limit(bool extended)
{
    return extended ? 0x1fffffffU : 0x7ffU;
}

constexpr bool valid_can_frame(const CanFrame &frame)
{
    return frame.size <= sizeof(frame.data) && frame.id <= can_id_limit(frame.extended);
}

} // namespace robot
