#pragma once

#include "device/protocol/packet_traits.hpp"

namespace robot::device::referee {

struct Serial2026V130 {};

struct GameStatus {
    uint8_t game_type;
    uint8_t stage;
    uint16_t seconds_remaining;
    uint64_t unix_time;
};

struct GameResult {
    uint8_t winner;
};

} // namespace robot::device::referee

namespace robot::device::protocol {

template<>
struct ProtocolTraits<referee::Serial2026V130> {
    static constexpr auto format = WireFormat::uart;
    static constexpr uint8_t sync = 0xa5;
    static constexpr size_t header_size = 5;
    static constexpr size_t prefix_size = header_size + 2;
    static constexpr size_t tail_size = 2;
    // Largest payload listed for the regular link in V1.3.0.
    static constexpr size_t max_payload = 118;

    static size_t payload_length(Bytes header);
    static uint8_t sequence(Bytes header) { return header[3]; }
    static uint16_t command(Bytes frame);
    static bool valid_header(Bytes header);
    static bool valid_frame(Bytes frame);
    static void write_framing(WritableBytes frame, uint16_t command, uint8_t sequence);
};

template<>
struct PacketTraits<referee::GameStatus> {
    using Protocol = referee::Serial2026V130;
    static constexpr uint16_t command = 0x0001;
    static constexpr size_t payload_size = 11;
    static Status read(Bytes bytes, referee::GameStatus &packet);
    static Status write(const referee::GameStatus &packet, WritableBytes bytes);
};

template<>
struct PacketTraits<referee::GameResult> {
    using Protocol = referee::Serial2026V130;
    static constexpr uint16_t command = 0x0002;
    static constexpr size_t payload_size = 1;
    static Status read(Bytes bytes, referee::GameResult &packet);
    static Status write(const referee::GameResult &packet, WritableBytes bytes);
};

} // namespace robot::device::protocol
