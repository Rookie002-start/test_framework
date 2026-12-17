#include "device/referee/referee.hpp"

#include "device/protocol/decoder.hpp"

namespace robot::device::referee {

void Referee::reset_stream()
{
    framer_.reset();
    wire_seen_ = false;
}

void Referee::set_link(bool up)
{
    if (!up && link_up_) {
        reset_stream();
        stream_seen_ = false;
    }
    StateLock::Guard guard(lock_);
    if (!up) {
        seen_ = false;
        sample_.game_valid = false;
    }
    link_up_ = up;
}

void Referee::reset()
{
    set_link(false);
    StateLock::Guard guard(lock_);
    event_read_ = 0;
    event_count_ = 0;
}

void Referee::receive(const communication::UartChunk &chunk)
{
    if (!link_up_ || chunk.size > sizeof(chunk.data)) {
        return;
    }
    if (!stream_seen_ || session_ != chunk.session || generation_ != chunk.generation) {
        reset_stream();
        {
            StateLock::Guard guard(lock_);
            if (stream_seen_) {
                ++stats_.discontinuities;
            }
            if (session_ != chunk.session) {
                seen_ = false;
                sample_.game_valid = false;
            }
        }
        stream_seen_ = true;
        session_ = chunk.session;
        generation_ = chunk.generation;
    }
    framer_.consume({chunk.data, chunk.size}, chunk.received_at_us, [this](auto frame, auto time) {
        on_frame(frame, time);
    }, [this](auto) {
        StateLock::Guard guard(lock_);
        ++stats_.invalid_frames;
    });
}

void Referee::on_frame(protocol::FrameView<Serial2026V130> frame, uint64_t received_at_us)
{
    const bool gap = wire_seen_ && frame.sequence != static_cast<uint8_t>(wire_sequence_ + 1);
    wire_seen_ = true;
    wire_sequence_ = frame.sequence;

    constexpr auto game_status = protocol::PacketTraits<GameStatus>::command;
    constexpr auto game_result = protocol::PacketTraits<GameResult>::command;
    GameStatus game{};
    GameResult result{};
    auto status = protocol::Status::ok;
    switch (frame.command) {
    case game_status: status = protocol::decode(frame, game); break;
    case game_result: status = protocol::decode(frame, result); break;
    default: break;
    }

    StateLock::Guard guard(lock_);
    stats_.wire_sequence_gaps += gap;
    if (frame.command != game_status && frame.command != game_result) {
        ++stats_.unknown_commands;
        return;
    }
    if (status != protocol::Status::ok) {
        ++stats_.invalid_payloads;
        return;
    }
    sample_.last_feedback_at_us = received_at_us;
    seen_ = true;
    if (frame.command == game_status) {
        sample_.game = game;
        sample_.game_received_at_us = received_at_us;
        sample_.game_valid = true;
    } else if (event_count_ < event_capacity) {
        events_[(event_read_ + event_count_) % event_capacity] =
            {result, received_at_us, session_, frame.sequence};
        ++event_count_;
    } else {
        ++stats_.dropped_events;
    }
}

RefereeSnapshot Referee::latest(uint64_t now_us) const
{
    StateLock::Guard guard(lock_);
    auto sample = sample_;
    sample.state = availability(link_up_, seen_, sample.last_feedback_at_us, now_us, timeout_us_);
    sample.game_valid = sample.game_valid &&
                        availability(link_up_, true, sample.game_received_at_us, now_us, timeout_us_) ==
                            Availability::online;
    return sample;
}

RefereeStats Referee::stats() const
{
    StateLock::Guard guard(lock_);
    return stats_;
}

bool Referee::try_take_event(ResultEvent &event)
{
    StateLock::Guard guard(lock_);
    if (event_count_ == 0) {
        return false;
    }
    event = events_[event_read_];
    event_read_ = (event_read_ + 1) % event_capacity;
    --event_count_;
    return true;
}

} // namespace robot::device::referee
