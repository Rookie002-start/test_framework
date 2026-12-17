#pragma once

#include "device/protocol/frame.hpp"
#include "device/protocol/protocol_traits.hpp"

namespace robot::device::protocol {

template<typename Packet>
struct PacketTraits;

template<typename Packet, WireFormat Format>
concept WirePacket = requires {
    typename PacketTraits<Packet>::Protocol;
    requires ProtocolTraits<typename PacketTraits<Packet>::Protocol>::format == Format;
    requires PacketTraits<Packet>::payload_size <=
             ProtocolTraits<typename PacketTraits<Packet>::Protocol>::max_payload;
};

template<typename Packet>
concept ReadablePayload = requires(Bytes bytes, Packet &packet) {
    PacketTraits<Packet>::read(bytes, packet);
};

template<typename Packet>
concept WritablePayload = requires(WritableBytes bytes, const Packet &packet) {
    PacketTraits<Packet>::write(packet, bytes);
};

} // namespace robot::device::protocol
