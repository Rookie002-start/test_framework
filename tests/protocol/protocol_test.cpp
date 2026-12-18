#include "device/motor/dji/m3508/m3508.hpp"
#include "device/motor/dji/m2006/m2006.hpp"
#include "device/motor/dji/protocol/c610.hpp"
#include "device/motor/dji/protocol/c620.hpp"
#include "device/motor/dm/dm.hpp"
#include "device/protocol/crc/reflected.hpp"
#include "device/protocol/decoder.hpp"
#include "device/protocol/encoder.hpp"
#include "device/referee/referee.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <thread>

#define CHECK(condition)                                                              \
    do {                                                                              \
        if (!(condition)) {                                                           \
            std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition);        \
            std::abort();                                                             \
        }                                                                             \
    } while (false)

struct OversizedPacket {};

template<>
struct robot::device::protocol::PacketTraits<OversizedPacket> {
    using Protocol = robot::device::motor::dji::C620;
    static constexpr size_t payload_size = 9;
};

namespace {

using namespace robot;
using namespace robot::device;
using namespace robot::device::protocol;
using namespace robot::device::motor::dji;
using namespace robot::device::referee;

static_assert(WirePacket<Feedback, WireFormat::can>);
static_assert(ReadablePayload<Feedback> && !WritablePayload<Feedback>);
static_assert(WritablePayload<GroupCurrent> && !ReadablePayload<GroupCurrent>);
static_assert(!WirePacket<int, WireFormat::can>);
static_assert(!WirePacket<OversizedPacket, WireFormat::can>);

// Calculated independently of the implementation from protocol fields and reference CRC rules.
constexpr uint8_t game[]{0xa5, 0x0b, 0, 0xfe, 0x69, 1, 0, 0x41, 0x34, 0x12,
                         0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0xfe, 0x0d};
constexpr uint8_t blue[]{0xa5, 1, 0, 0xff, 0x5d, 2, 0, 2, 0x43, 0x34};
constexpr uint8_t red[]{0xa5, 1, 0, 0, 0x68, 2, 0, 1, 0x27, 0xd1};
constexpr uint8_t unknown[]{0xa5, 1, 0, 1, 0x36, 0, 0x55, 3, 0xd2, 0x9a};
constexpr uint8_t wrong_length[]{0xa5, 2, 0, 0x2a, 0xd1, 2, 0, 1, 2, 0x20, 0x5f};
constexpr uint8_t oversized[]{0xa5, 119, 0, 0, 0x56};
constexpr CanFrame feedback{.id = 0x201, .received_at_us = 1000, .size = 8, .extended = false,
                            .data = {0x10, 0, 0xff, 0x88, 0x80, 0, 45, 0},
                            .session = 1, .sequence = 1};

void can_test()
{
    Feedback output{};
    CHECK(decode(feedback, 0x201, output) == Status::ok);
    CHECK(output.rotor_angle == 4096 && output.rotor_rpm == -120);
    CHECK(output.torque_current_raw == -32768 && output.temperature_c == 45);
    CHECK(decode(feedback, 0x202, output) == Status::identifier);
    auto invalid = feedback;
    invalid.extended = true;
    CHECK(decode(invalid, 0x201, output) == Status::identifier);
    invalid = feedback;
    invalid.size = 7;
    CHECK(decode(invalid, 0x201, output) == Status::length);
    invalid = feedback;
    invalid.data[0] = 0x20;
    CHECK(decode(invalid, 0x201, output) == Status::value);
    CHECK(output.rotor_angle == 4096);

    CanFrame frame{};
    constexpr uint8_t wire[]{0xc0, 0, 0xff, 0xff, 0, 1, 0x40, 0};
    for (const uint32_t id : {0x200, 0x1ff}) {
        CHECK(encode(GroupCurrent{{-16384, -1, 1, 16384}}, id, frame) == Status::ok);
        CHECK(frame.id == id && !frame.extended && frame.size == 8);
        CHECK(std::memcmp(frame.data, wire, sizeof(wire)) == 0);
    }
    CHECK(encode(GroupCurrent{{}}, 0x201, frame) == Status::identifier);
    CHECK(encode(GroupCurrent{{0, 0, 0, 16385}}, 0x200, frame) == Status::value);
    CHECK(frame.id == 0x1ff && std::memcmp(frame.data, wire, sizeof(wire)) == 0);
}

void uart_test()
{
    constexpr uint8_t digits[]{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc_reflected<uint8_t>({digits, sizeof(digits)}, 0x8c, 0xff) == 0x0b);
    CHECK(crc_reflected<uint16_t>({digits, sizeof(digits)}, 0x8408, 0xffff) == 0x6f91);
    uint8_t encoded[sizeof(game)]{};
    size_t written = 0;
    CHECK(encode(GameStatus{1, 4, 0x1234, 0x1122334455667788}, 0xfe,
                 {encoded, sizeof(encoded)}, written) == Status::ok);
    CHECK(written == sizeof(game) && std::memcmp(encoded, game, written) == 0);
    CHECK(encode(GameResult{2}, 0xff, {encoded, sizeof(encoded)}, written) == Status::ok);
    CHECK(written == sizeof(blue) && std::memcmp(encoded, blue, written) == 0);
    CHECK(encode(GameResult{1}, 0, {encoded, sizeof(red) - 1}, written) == Status::capacity);
    CHECK(written == 0);

    for (size_t split = 0; split <= sizeof(game); ++split) {
        StreamFramer<Serial2026V130> framer;
        unsigned frames = 0;
        const auto on_frame = [&](auto frame, uint64_t time) {
            GameStatus output{};
            CHECK(frame.sequence == 0xfe);
            CHECK(time == (split == sizeof(game) ? 1u : 2u));
            CHECK(decode(frame, output) == Status::ok);
            CHECK(output.game_type == 1 && output.stage == 4 && output.seconds_remaining == 0x1234);
            CHECK(output.unix_time == 0x1122334455667788);
            ++frames;
        };
        const auto on_error = [](auto) { CHECK(false); };
        framer.consume({game, split}, 1, on_frame, on_error);
        framer.consume({game + split, sizeof(game) - split}, 2, on_frame, on_error);
        CHECK(frames == 1);
    }

    StreamFramer<Serial2026V130> framer;
    unsigned received = 0;
    unsigned errors = 0;
    const auto got_result = [&](auto frame, uint64_t) {
        GameResult result{};
        CHECK(decode(frame, result) == Status::ok);
        ++received;
    };
    const auto malformed = [&](auto) { ++errors; };
    for (const auto &byte : blue) {
        framer.consume({&byte, 1}, 1, got_result, malformed);
    }
    uint8_t stream[1 + 4 * sizeof(red)]{};
    std::memcpy(stream + 1, blue, sizeof(blue));
    stream[5] ^= 1; // Header CRC.
    std::memcpy(stream + 1 + sizeof(red), blue, sizeof(blue));
    stream[2 * sizeof(red)] ^= 1; // Final CRC byte.
    std::memcpy(stream + 1 + 2 * sizeof(red), red, sizeof(red));
    std::memcpy(stream + 1 + 3 * sizeof(red), blue, sizeof(blue));
    framer.consume({stream, sizeof(stream)}, 2, got_result, malformed);
    framer.consume({oversized, sizeof(oversized)}, 3, got_result, malformed);
    CHECK(received == 3 && errors == 3);

    // A rejected outer candidate contains a valid frame completed in an earlier chunk.
    uint8_t outer[20]{};
    std::memcpy(outer, game, 5);
    std::memcpy(outer + 5, red, sizeof(red));
    framer.consume({outer, 15}, 4, got_result, malformed);
    CHECK(received == 3);
    framer.consume({outer + 15, 5}, 5, [&](auto frame, uint64_t time) {
        CHECK(time == 4);
        got_result(frame, time);
    }, malformed);
    CHECK(received == 4 && errors == 4);
}

void feed(Referee &referee, const uint8_t *bytes, size_t size, uint64_t time,
          uint32_t session = 1, uint32_t generation = 1)
{
    communication::UartChunk chunk{};
    CHECK(size <= sizeof(chunk.data));
    chunk.received_at_us = time;
    chunk.session = session;
    chunk.generation = generation;
    chunk.size = size;
    std::memcpy(chunk.data, bytes, size);
    referee.receive(chunk);
}

void state_test()
{
    M3508 motor{{1, 100, false, 20.0f, 0.001f, 45}};
    M3508 other_motor{{1}};
    motor.set_link(true);
    other_motor.set_link(true);
    CHECK(motor.latest(0).state == Availability::waiting_feedback);
    motor.receive(feedback);
    const auto sample = motor.latest(1000);
    CHECK(sample.state == Availability::online && sample.current_a_valid && sample.over_temperature);
    CHECK(std::abs(sample.rotor_angle_rad - 3.14159265f) < 0.0001f);
    CHECK(std::abs(sample.shaft_velocity_rad_s - (-0.6283185f)) < 0.0001f);
    CHECK(other_motor.latest(1000).state == Availability::waiting_feedback);
    auto next = feedback;
    next.received_at_us = 1050;
    motor.receive(next); // Re-reading Latest must not refresh the sample.
    next.sequence = 2;
    next.size = 1;
    motor.receive(next);
    motor.receive(next);
    CHECK(motor.latest(1100).state == Availability::timed_out);
    CHECK(motor.latest(1100).invalid_frames == 1);
    motor.set_link(false);
    CHECK(motor.latest(1100).state == Availability::link_down);
    motor.set_link(true);
    CHECK(motor.latest(1100).state == Availability::waiting_feedback);
    next = feedback;
    next.session = 2;
    next.received_at_us = 1101;
    motor.receive(next);
    CHECK(motor.latest(1101).state == Availability::online);

    Referee a{100}, b{100};
    a.set_link(true);
    b.set_link(true);
    feed(a, game, 10, 1);
    feed(b, red, sizeof(red), 2);
    feed(a, game + 10, sizeof(game) - 10, 3, 1, 2);
    CHECK(a.latest(3).state == Availability::waiting_feedback);
    CHECK(b.latest(3).state == Availability::online && !b.latest(3).game_valid);
    CHECK(a.stats().discontinuities == 1);
    feed(a, game, sizeof(game), 4, 1, 2);
    feed(a, unknown, sizeof(unknown), 90, 1, 2);
    feed(a, wrong_length, sizeof(wrong_length), 91, 1, 2);
    CHECK(a.latest(104).state == Availability::timed_out);
    CHECK(a.stats().unknown_commands == 1 && a.stats().invalid_payloads == 1);
    feed(a, game, sizeof(game), 110, 2, 1);
    CHECK(a.latest(110).game_valid);
    feed(a, blue, sizeof(blue), 111, 2, 1);
    feed(a, red, sizeof(red), 112, 2, 1);
    feed(a, blue, sizeof(blue), 113, 2, 1);
    feed(a, red, sizeof(red), 114, 2, 1);
    feed(a, blue, sizeof(blue), 115, 2, 1);
    CHECK(a.stats().dropped_events == 1);
    ResultEvent event{};
    for (const unsigned winner : {2, 1, 2, 1}) {
        CHECK(a.try_take_event(event) && event.result.winner == winner && event.session == 2);
    }
    CHECK(!a.try_take_event(event));
    CHECK(b.try_take_event(event) && event.result.winner == 1);
}

void motors_test()
{
    namespace dm = robot::device::motor::dm;
    M2006 m2006{{2, 100, true, 36.0f, 0.001f}};
    auto frame = feedback;
    frame.id = 0x202;
    frame.data[6] = 255; // Reserved in C610.
    frame.data[4] = 0x03;
    frame.data[5] = 0xe8;
    CHECK(!m2006.is_online(1000));
    m2006.receive(frame);
    auto sample = m2006.latest(1000);
    CHECK(m2006.is_online(1000) && sample.current_a_valid);
    CHECK(std::abs(sample.rotor_angle_rad + 3.14159265f) < 1e-4f);
    CHECK(std::abs(sample.shaft_velocity_rad_s - 0.34906585f) < 1e-4f);
    CHECK(sample.current_raw == 1000 && std::abs(sample.current_a + 1.0f) < 1e-4f);
    frame.sequence++;
    frame.extended = true;
    m2006.receive(frame);
    CHECK(m2006.latest(1100).state == Availability::timed_out);
    CHECK(m2006.latest(1100).invalid_frames == 1);
    CHECK(m2006.latest(1100).current_raw == 1000);
    frame.session++;
    frame.sequence = 1;
    frame.size = 7;
    m2006.receive(frame);
    CHECK(m2006.latest(1100).state == Availability::waiting_feedback);

    M2006 standalone{{2}};
    frame = feedback;
    frame.id = 0x202;
    frame.session = frame.sequence = 0;
    standalone.receive(frame);
    frame.received_at_us++;
    frame.data[4] = 0;
    frame.data[5] = 3;
    standalone.receive(frame);
    CHECK(standalone.latest(frame.received_at_us).received_at_us == frame.received_at_us);
    CHECK(standalone.latest(frame.received_at_us).current_raw == 3);

    CanFrame command{};
    CHECK(encode(C610GroupCurrent{{10000, -10000, 0, 1}}, 0x200, command) == Status::ok);
    constexpr uint8_t c610_wire[]{0x27, 0x10, 0xd8, 0xf0, 0, 0, 0, 1};
    CHECK(std::memcmp(command.data, c610_wire, sizeof(c610_wire)) == 0);
    CHECK(encode(C610GroupCurrent{{10001, 0, 0, 0}}, 0x200, command) == Status::value);

    dm::DM motor{{1, 0x11, dm::dm4310_limits, 100, true}};
    const CanFrame dm_feedback{.id = 0x11, .received_at_us = 1000, .size = 8,
        .data = {0x11, 0xff, 0xff, 0, 0x0f, 0xff, 42, 53}, .session = 1, .sequence = 1};
    CHECK(!motor.is_online(1000));
    motor.receive(dm_feedback);
    auto dm_sample = motor.latest(1000);
    CHECK(motor.is_online(1000) && dm_sample.enabled && !dm_sample.fault);
    CHECK(dm_sample.position_rad == -12.5f && dm_sample.velocity_rad_s == 30.0f &&
          dm_sample.torque_nm == -10.0f);
    CHECK(dm_sample.mos_temperature_c == 42 && dm_sample.rotor_temperature_c == 53);
    auto bad = dm_feedback;
    bad.sequence++;
    bad.data[0] = 0x12;
    motor.receive(bad);
    bad.sequence++;
    bad.size = 7;
    motor.receive(bad);
    bad.sequence++;
    bad.size = 8;
    bad.extended = true;
    motor.receive(bad);
    CHECK(motor.latest(1100).invalid_frames == 3 && !motor.is_online(1100));
    bad.sequence++;
    bad.extended = false;
    bad.received_at_us = 1101;
    bad.data[0] = 0xb1;
    motor.receive(bad);
    CHECK(motor.is_online(1101) && motor.latest(1101).fault && !motor.latest(1101).enabled);
    dm::DM other{{1, 0x11, dm::dm4340_limits}};
    other.receive(dm_feedback);
    CHECK(other.latest(1000).velocity_rad_s == -10.0f && other.latest(1000).torque_nm == 28.0f);

    CHECK(motor.encode(dm::MitCommand{12.5f, 30, 0, 0, -10}, command) == Status::ok);
    constexpr uint8_t mit_wire[]{0, 0, 0, 0, 0, 0, 0x0f, 0xff};
    CHECK(command.id == 1 && command.size == 8 && !command.extended);
    CHECK(std::memcmp(command.data, mit_wire, sizeof(mit_wire)) == 0);
    CHECK(other.encode(dm::MitCommand{0, 11, 0, 0, 0}, command) == Status::value);
    CHECK(other.encode(dm::MitCommand{0, 0, 501, 0, 0}, command) == Status::value);
    CHECK(other.encode(dm::MitCommand{NAN, 0, 0, 0, 0}, command) == Status::value);
    CHECK(motor.encode(dm::MitSpecialCommand::enable, command) == Status::ok);
    CHECK(command.data[0] == 0xff && command.data[7] == 0xfc);

    dm::DM high_id{{0x31, 0x11, dm::dm4310_limits}};
    high_id.receive(dm_feedback); // Feedback carries the low nibble of the motor ID.
    CHECK(high_id.is_online(1000));
    CHECK(high_id.encode(dm::MitCommand{}, command) == Status::ok && command.id == 0x31);

    // One feedback producer and a concurrent consumer must never observe a
    // snapshot with fields from different received frames.
    M3508 concurrent{{1}};
    std::thread writer([&] {
        CanFrame sample_frame = feedback;
        for (uint32_t i = 1; i <= 10000; ++i) {
            sample_frame.received_at_us = i;
            sample_frame.sequence = i;
            sample_frame.data[4] = 0;
            sample_frame.data[5] = sample_frame.data[6] = static_cast<uint8_t>(i);
            concurrent.receive(sample_frame);
        }
    });
    for (unsigned i = 0; i < 10000; ++i) {
        const auto snapshot = concurrent.latest(10000);
        CHECK(snapshot.current_raw == snapshot.temperature_c);
        CHECK(snapshot.temperature_c == static_cast<uint8_t>(snapshot.received_at_us));
    }
    writer.join();
    CHECK(concurrent.latest(10000).received_at_us == 10000);
}

} // namespace

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (std::strcmp(argv[1], "can") == 0) {
        can_test();
    } else if (std::strcmp(argv[1], "uart") == 0) {
        uart_test();
    } else if (std::strcmp(argv[1], "motors") == 0) {
        motors_test();
    } else {
        CHECK(std::strcmp(argv[1], "state") == 0);
        state_test();
    }
}
