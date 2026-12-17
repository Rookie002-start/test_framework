#pragma once

#include "communication/uart/endpoint.hpp"
#include "device/protocol/stream_framer.hpp"
#include "device/referee/protocol/serial_2026.hpp"
#include "device/state_lock.hpp"

namespace robot::device::referee {

struct RefereeSnapshot {
    GameStatus game;
    uint64_t game_received_at_us;
    uint64_t last_feedback_at_us;
    Availability state;
    bool game_valid;
};

struct ResultEvent {
    GameResult result;
    uint64_t received_at_us;
    uint32_t session;
    uint8_t wire_sequence;
};

struct RefereeStats {
    uint32_t invalid_frames;
    uint32_t invalid_payloads;
    uint32_t unknown_commands;
    uint32_t discontinuities;
    uint32_t wire_sequence_gaps;
    uint32_t dropped_events;
};

class Referee {
public:
    explicit Referee(uint64_t timeout_us = 3000000) : timeout_us_(timeout_us) {}

    // Call on one endpoint-consumer thread. Snapshot and event readers can run concurrently.
    void set_link(bool up);
    void receive(const communication::UartChunk &chunk);
    RefereeSnapshot latest(uint64_t now_us) const;
    RefereeStats stats() const;
    bool try_take_event(ResultEvent &event);

private:
    void on_frame(protocol::FrameView<Serial2026V130> frame, uint64_t received_at_us);
    void reset_stream();

    const uint64_t timeout_us_;
    protocol::StreamFramer<Serial2026V130> framer_;
    uint32_t session_{};
    uint32_t generation_{};
    uint8_t wire_sequence_{};
    bool stream_seen_{};
    bool wire_seen_{};
    bool link_up_{};
    mutable StateLock lock_;
    RefereeSnapshot sample_{};
    RefereeStats stats_{};
    bool seen_{};
    static constexpr unsigned event_capacity = 4;
    ResultEvent events_[event_capacity]{};
    unsigned event_read_{};
    unsigned event_count_{};
};

#ifdef CONFIG_ROBOT_REFEREE
Referee &registered_referee();
// Poll from the same thread that controls the registered device lifecycle.
void poll_referee();
#endif

} // namespace robot::device::referee
