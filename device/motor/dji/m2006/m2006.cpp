#include "device/motor/dji/m2006/m2006.hpp"

#include "device/motor/dji/protocol/c610.hpp"
#include "device/protocol/decoder.hpp"

namespace robot::device::motor::dji {

void M2006::receive(const CanFrame &frame)
{
    C610Feedback feedback{};
    if (protocol::decode(frame, feedback_id(config_.id), feedback) != protocol::Status::ok) {
        feedback_.update(frame, false, {});
        return;
    }
    feedback_.update(frame, true, {
        .rotor_angle_rad = feedback.rotor_angle * conversion_.angle_scale,
        .shaft_velocity_rad_s = feedback.rotor_rpm * conversion_.speed_scale,
        .current_a = feedback.torque_current_raw * conversion_.current_scale,
        .current_raw = feedback.torque_current_raw,
        .current_a_valid = conversion_.current_valid,
    });
}

bool M2006::supports_current_command() const { return valid_motor_id(config_.id); }

} // namespace robot::device::motor::dji
