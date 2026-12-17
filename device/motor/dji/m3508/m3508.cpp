#include "device/motor/dji/m3508/m3508.hpp"

#include "device/motor/dji/protocol/c620.hpp"
#include "device/protocol/decoder.hpp"

namespace robot::device::motor::dji {

void M3508::set_link(bool up)
{
    StateLock::Guard guard(lock_);
    if (!up) {
        seen_ = false;
        received_ = false;
    }
    link_up_ = up;
}

void M3508::receive(const CanFrame &frame)
{
    {
        StateLock::Guard guard(lock_);
        if (!link_up_ || (received_ && frame.session == session_ &&
                          static_cast<int32_t>(frame.sequence - sequence_) <= 0)) {
            return;
        }
    }
    Feedback feedback{};
    const auto status = protocol::decode(frame, feedback_id(config_.id), feedback);
    constexpr float turn_rad = 6.283185307179586f;
    const float direction = config_.reverse ? -1.0f : 1.0f;
    const float rotor_angle = direction * feedback.rotor_angle * (turn_rad / 8192.0f);
    const float ratio = config_.rotor_turns_per_shaft_turn;
    const float shaft_speed = ratio > 0
                                  ? direction * feedback.rotor_rpm * (turn_rad / 60.0f) / ratio
                                  : 0.0f;
    const float scale = config_.feedback_amperes_per_unit;
    const bool over_temperature = config_.temperature_fault_threshold_c != 0 &&
                                  feedback.temperature_c >= config_.temperature_fault_threshold_c;

    StateLock::Guard guard(lock_);
    session_ = frame.session;
    sequence_ = frame.sequence;
    received_ = true;
    if (status != protocol::Status::ok) {
        if (seen_ && frame.session != sample_session_) {
            seen_ = false;
        }
        ++sample_.invalid_frames;
        return;
    }
    sample_ = {rotor_angle, shaft_speed, direction * feedback.torque_current_raw * scale,
               feedback.torque_current_raw, feedback.temperature_c, scale > 0, over_temperature,
               frame.received_at_us, Availability::online, sample_.invalid_frames};
    sample_session_ = frame.session;
    seen_ = true;
}

MotorSnapshot M3508::latest(uint64_t now_us) const
{
    StateLock::Guard guard(lock_);
    auto sample = sample_;
    sample.state = availability(link_up_, seen_, sample.received_at_us, now_us, config_.timeout_us);
    return sample;
}

bool M3508::supports_current_command() const
{
    return valid_motor_id(config_.id);
}

} // namespace robot::device::motor::dji
