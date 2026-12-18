#include "device/motor/dji/m3508/m3508.hpp"

#include "device/motor/dji/protocol/c620.hpp"
#include "device/protocol/decoder.hpp"

namespace robot::device::motor::dji {

void M3508::receive(const CanFrame &frame)
{
    Feedback feedback{};
    const auto status = protocol::decode(frame, feedback_id(config_.id), feedback);
    if (status != protocol::Status::ok) {
        feedback_.update(frame, false, {});
        return;
    }
    const bool over_temperature = config_.temperature_fault_threshold_c != 0 &&
                                  feedback.temperature_c >= config_.temperature_fault_threshold_c;

    feedback_.update(frame, true, {
        .rotor_angle_rad = feedback.rotor_angle * conversion_.angle_scale,
        .shaft_velocity_rad_s = feedback.rotor_rpm * conversion_.speed_scale,
        .current_a = feedback.torque_current_raw * conversion_.current_scale,
        .current_raw = feedback.torque_current_raw,
        .temperature_c = feedback.temperature_c,
        .current_a_valid = conversion_.current_valid,
        .over_temperature = over_temperature,
    });
}

MotorSnapshot M3508::latest(uint64_t now_us) const
{
    return feedback_.latest(now_us, config_.timeout_us);
}

bool M3508::supports_current_command() const
{
    return valid_motor_id(config_.id);
}

} // namespace robot::device::motor::dji
