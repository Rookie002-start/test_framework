#pragma once

#include "device/protocol/packet_traits.hpp"

namespace robot::device::motor::dji {

struct C620 {};

constexpr bool valid_motor_id(unsigned id) { return id >= 1 && id <= 8; }
constexpr uint32_t feedback_id(unsigned id) { return 0x200 + id; }
constexpr bool valid_current_units(int value) { return value >= -16384 && value <= 16384; }

struct Feedback {
    uint16_t rotor_angle;
    int16_t rotor_rpm;
    int16_t torque_current_raw;
    uint8_t temperature_c;
};

struct GroupCurrent {
    int16_t slots[4];
};

} // namespace robot::device::motor::dji

namespace robot::device::protocol {

template<>
struct ProtocolTraits<motor::dji::C620> {
    static constexpr auto format = WireFormat::can;
    static constexpr bool extended = false;
    static constexpr size_t max_payload = 8;
};

template<>
struct PacketTraits<motor::dji::Feedback> {
    using Protocol = motor::dji::C620;
    static constexpr size_t payload_size = 8;

    static bool matches(uint32_t id) { return id >= 0x201 && id <= 0x208; }
    static Status read(Bytes bytes, motor::dji::Feedback &packet);
};

template<>
struct PacketTraits<motor::dji::GroupCurrent> {
    using Protocol = motor::dji::C620;
    static constexpr size_t payload_size = 8;

    static bool matches(uint32_t id) { return id == 0x200 || id == 0x1ff; }
    static Status write(const motor::dji::GroupCurrent &packet, WritableBytes bytes);
};

} // namespace robot::device::protocol
