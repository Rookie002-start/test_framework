#include "device/motor/dji/protocol/c620.hpp"

namespace robot::device::protocol {
namespace {

uint16_t read_be16(Bytes bytes, size_t offset)
{
    return (uint16_t(bytes[offset]) << 8) | bytes[offset + 1];
}

} // namespace

Status PacketTraits<motor::dji::Feedback>::read(Bytes bytes, motor::dji::Feedback &packet)
{
    const auto angle = read_be16(bytes, 0);
    if (angle >= 8192) {
        return Status::value;
    }
    packet = {angle, static_cast<int16_t>(read_be16(bytes, 2)),
              static_cast<int16_t>(read_be16(bytes, 4)), bytes[6]};
    return Status::ok;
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
