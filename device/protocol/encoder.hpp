#pragma once

#include "common/can_frame.hpp"
#include "device/protocol/packet_traits.hpp"

namespace robot::device::protocol {

template<typename Packet>
    requires WirePacket<Packet, WireFormat::can> && WritablePayload<Packet>
Status encode(const Packet &packet, uint32_t id, CanFrame &output)
{
    using Traits = PacketTraits<Packet>;
    using Format = ProtocolTraits<typename Traits::Protocol>;
    static_assert(Traits::payload_size <= sizeof(CanFrame::data));
    if (id > can_id_limit(Format::extended) || !Traits::matches(id)) {
        return Status::identifier;
    }
    CanFrame frame{};
    frame.id = id;
    frame.extended = Format::extended;
    frame.size = Traits::payload_size;
    const auto status = Traits::write(packet, {frame.data, frame.size});
    if (status == Status::ok) {
        output = frame;
    }
    return status;
}

template<typename Packet>
    requires WirePacket<Packet, WireFormat::uart> && WritablePayload<Packet>
Status encode(const Packet &packet, uint8_t sequence, WritableBytes output, size_t &written)
{
    using Traits = PacketTraits<Packet>;
    using Format = ProtocolTraits<typename Traits::Protocol>;
    constexpr size_t size = Format::prefix_size + Traits::payload_size + Format::tail_size;
    written = 0;
    if (output.size < size) {
        return Status::capacity;
    }
    const auto status = Traits::write(packet, {output.data + Format::prefix_size,
                                                Traits::payload_size});
    if (status == Status::ok) {
        Format::write_framing({output.data, size}, Traits::command, sequence);
        written = size;
    }
    return status;
}

} // namespace robot::device::protocol
