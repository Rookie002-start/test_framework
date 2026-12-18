#include "device/motor/dji/protocol/c620.hpp"
#include "device/motor/dji/protocol/c610.hpp"

namespace robot::device::protocol {
namespace {

uint16_t read_be16(Bytes bytes, size_t offset)
{
    return (uint16_t(bytes[offset]) << 8) | bytes[offset + 1];
}

} // namespace

Status PacketTraits<motor::dji::Feedback>::read(Bytes bytes, motor::dji::Feedback &packet)
{
    motor::dji::C610Feedback common{};
    const auto status = PacketTraits<motor::dji::C610Feedback>::read(bytes, common);
    if (status == Status::ok) {
        packet = {common.rotor_angle, common.rotor_rpm, common.torque_current_raw, bytes[6]};
    }
    return status;
}

Status PacketTraits<motor::dji::C610Feedback>::read(Bytes bytes, motor::dji::C610Feedback &packet)
{
    const auto angle = read_be16(bytes, 0);
    if (angle >= 8192) {
        return Status::value;
    }
    packet = {angle, static_cast<int16_t>(read_be16(bytes, 2)),
              static_cast<int16_t>(read_be16(bytes, 4))};
    return Status::ok;
}

Status PacketTraits<motor::dji::C610GroupCurrent>::write(const motor::dji::C610GroupCurrent &packet,
                                                        WritableBytes bytes)
{
    motor::dji::GroupCurrent common{};
    for (size_t slot = 0; slot < 4; ++slot) {
        if (!motor::dji::valid_c610_current_units(packet.slots[slot])) {
            return Status::value;
        }
        common.slots[slot] = packet.slots[slot];
    }
    return PacketTraits<motor::dji::GroupCurrent>::write(common, bytes);
}

Status PacketTraits<motor::dji::GroupCurrent>::write(const motor::dji::GroupCurrent &packet,
                                                    WritableBytes bytes)
{
    for (const auto value : packet.slots) {
        if (!motor::dji::valid_current_units(value)) {
            return Status::value;
        }
    }
    for (size_t slot = 0; slot < 4; ++slot) {
        const auto value = static_cast<uint16_t>(packet.slots[slot]);
        bytes[2 * slot] = value >> 8;
        bytes[2 * slot + 1] = value & 0xff;
    }
    return Status::ok;
}

} // namespace robot::device::protocol
