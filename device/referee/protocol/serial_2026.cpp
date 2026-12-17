#include "device/referee/protocol/serial_2026.hpp"

#include "device/protocol/crc/reflected.hpp"

namespace robot::device::protocol {
namespace {

using Format = ProtocolTraits<referee::Serial2026V130>;

uint16_t read_le16(Bytes bytes, size_t offset)
{
    return bytes[offset] | (uint16_t(bytes[offset + 1]) << 8);
}

void write_le16(WritableBytes bytes, size_t offset, uint16_t value)
{
    bytes[offset] = value & 0xff;
    bytes[offset + 1] = value >> 8;
}

uint8_t header_crc(Bytes bytes) { return crc_reflected<uint8_t>(bytes, 0x8c, 0xff); }
uint16_t frame_crc(Bytes bytes) { return crc_reflected<uint16_t>(bytes, 0x8408, 0xffff); }

} // namespace

size_t Format::payload_length(Bytes header) { return read_le16(header, 1); }
uint16_t Format::command(Bytes frame) { return read_le16(frame, header_size); }

bool Format::valid_header(Bytes header)
{
    return header[4] == header_crc({header.data, 4});
}

bool Format::valid_frame(Bytes frame)
{
    const size_t end = frame.size - tail_size;
    return read_le16(frame, end) == frame_crc({frame.data, end});
}

void Format::write_framing(WritableBytes frame, uint16_t command, uint8_t sequence)
{
    const size_t end = frame.size - tail_size;
    frame[0] = sync;
    write_le16(frame, 1, end - prefix_size);
    frame[3] = sequence;
    frame[4] = header_crc({frame.data, 4});
    write_le16(frame, header_size, command);
    write_le16(frame, end, frame_crc({frame.data, end}));
}

Status PacketTraits<referee::GameStatus>::read(Bytes bytes, referee::GameStatus &packet)
{
    packet.game_type = bytes[0] & 0x0f;
    packet.stage = bytes[0] >> 4;
    packet.seconds_remaining = read_le16(bytes, 1);
    for (unsigned i = 0; i < 8; ++i) {
        packet.unix_time |= uint64_t(bytes[3 + i]) << (8 * i);
    }
    return Status::ok;
}

Status PacketTraits<referee::GameStatus>::write(const referee::GameStatus &packet,
                                               WritableBytes bytes)
{
    if (packet.game_type > 15 || packet.stage > 15) {
        return Status::value;
    }
    bytes[0] = (packet.stage << 4) | packet.game_type;
    write_le16(bytes, 1, packet.seconds_remaining);
    for (unsigned i = 0; i < 8; ++i) {
        bytes[3 + i] = (packet.unix_time >> (8 * i)) & 0xff;
    }
    return Status::ok;
}

Status PacketTraits<referee::GameResult>::read(Bytes bytes, referee::GameResult &packet)
{
    if (bytes[0] > 2) {
        return Status::value;
    }
    packet.winner = bytes[0];
    return Status::ok;
}

Status PacketTraits<referee::GameResult>::write(const referee::GameResult &packet,
                                               WritableBytes bytes)
{
    if (packet.winner > 2) {
        return Status::value;
    }
    bytes[0] = packet.winner;
    return Status::ok;
}

} // namespace robot::device::protocol
