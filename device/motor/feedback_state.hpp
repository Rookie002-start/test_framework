#pragma once

#include "common/can_frame.hpp"
#include "device/state_lock.hpp"

namespace robot::device::motor {

// Keep protocol decoding outside the critical section. Publication, sequence
// checking and snapshot copying share one short ISR-safe critical section.
template<typename Snapshot>
class FeedbackState {
public:
    void set_link(bool up)
    {
        StateLock::Guard guard(lock_);
        if (!up) {
            seen_ = false;
            received_ = false;
        }
        link_up_ = up;
    }

    void update(const CanFrame &frame, bool valid, Snapshot sample)
    {
        StateLock::Guard guard(lock_);
        // Frames supplied by a standalone motor user may lack endpoint
        // sequencing (both fields zero). Each such receive is a new sample.
        const bool sequenced = frame.session != 0 || frame.sequence != 0;
        if (!link_up_ || (sequenced && received_ && frame.session == session_ &&
                          static_cast<int32_t>(frame.sequence - sequence_) <= 0)) {
            return;
        }
        if (received_ && frame.session != session_) {
            seen_ = false;
        }
        session_ = frame.session;
        sequence_ = frame.sequence;
        received_ = true;
        if (!valid) {
            ++sample_.invalid_frames;
            return;
        }
        sample.received_at_us = frame.received_at_us;
        sample.invalid_frames = sample_.invalid_frames;
        sample_ = sample;
        seen_ = true;
    }

    Snapshot latest(uint64_t now_us, uint64_t timeout_us) const
    {
        StateLock::Guard guard(lock_);
        auto sample = sample_;
        sample.state = availability(link_up_, seen_, sample.received_at_us, now_us, timeout_us);
        return sample;
    }

private:
    mutable StateLock lock_;
    Snapshot sample_{};
    uint32_t session_{};
    uint32_t sequence_{};
    bool link_up_{true};
    bool seen_{};
    bool received_{};
};

} // namespace robot::device::motor
