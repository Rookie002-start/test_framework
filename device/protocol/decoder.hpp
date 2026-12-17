#pragma once

#include "common/can_frame.hpp"
#include "device/protocol/packet_traits.hpp"

namespace robot::device::protocol {

template<ReadablePayload Packet>
Status decode_payload(Bytes bytes, Packet &output)
{
    if (bytes.size != PacketTraits<Packet>::payload_size) {
        return Status::length;
    }
    Packet packet{};
    const auto status = PacketTraits<Packet>::read(bytes, packet);
    if (status == Status::ok) {
        output = packet;
    }
    return status;
}

template<typename Packet>
    requires WirePacket<Packet, WireFormat::can> && ReadablePayload<Packet>
Status decode(const CanFrame &frame, uint32_t expected_id, Packet &output)
{
    using Format = ProtocolTraits<typename PacketTraits<Packet>::Protocol>;
    static_assert(PacketTraits<Packet>::payload_size <= sizeof(CanFrame::data));
    if (frame.extended != Format::extended || frame.id != expected_id ||
        !PacketTraits<Packet>::matches(frame.id)) {
        return Status::identifier;
    }
    return decode_payload(Bytes{frame.data, frame.size}, output);
}

template<typename Packet>
    requires WirePacket<Packet, WireFormat::uart> && ReadablePayload<Packet>
Status decode(FrameView<typename PacketTraits<Packet>::Protocol> frame, Packet &output)
{
    if (frame.command != PacketTraits<Packet>::command) {
        return Status::identifier;
    }
    return decode_payload(frame.payload, output);
}

} // namespace robot::device::protocol
