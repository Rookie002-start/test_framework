#pragma once

#include "device/motor/dji/protocol/c620.hpp"

namespace robot::device::motor::dji {

struct C610 {};
constexpr bool valid_c610_current_units(int value) { return value >= -10000 && value <= 10000; }

// C610 reserves bytes 6 and 7; it does not report temperature.
struct C610Feedback {
    uint16_t rotor_angle;
    int16_t rotor_rpm;
    int16_t torque_current_raw;
};

struct C610GroupCurrent { int16_t slots[4]; };

} // namespace robot::device::motor::dji

namespace robot::device::protocol {

template<>
struct ProtocolTraits<motor::dji::C610> : ProtocolTraits<motor::dji::C620> {};

template<>
struct PacketTraits<motor::dji::C610Feedback> {
    using Protocol = motor::dji::C610;
    static constexpr size_t payload_size = 8;
    static bool matches(uint32_t id) { return PacketTraits<motor::dji::Feedback>::matches(id); }
    static Status read(Bytes bytes, motor::dji::C610Feedback &packet);
};

template<>
struct PacketTraits<motor::dji::C610GroupCurrent> {
    using Protocol = motor::dji::C610;
    static constexpr size_t payload_size = 8;
    static bool matches(uint32_t id) { return PacketTraits<motor::dji::GroupCurrent>::matches(id); }
    static Status write(const motor::dji::C610GroupCurrent &packet, WritableBytes bytes);
};

} // namespace robot::device::protocol
