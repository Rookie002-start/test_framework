#include "device/motor/dm/dm.hpp"

namespace robot::device::motor::dm {

void DM::receive(const CanFrame &frame)
{
    MitFeedback feedback{};
    if (decode_feedback(frame, config_.master_id, config_.motor_id, config_.limits, feedback) !=
        protocol::Status::ok) {
        feedback_.update(frame, false, {});
        return;
    }
    const float direction = config_.reverse ? -1.0f : 1.0f;
    feedback_.update(frame, true, {
        .position_rad = direction * feedback.position_rad,
        .velocity_rad_s = direction * feedback.velocity_rad_s,
        .torque_nm = direction * feedback.torque_nm,
        .mos_temperature_c = feedback.mos_temperature_c,
        .rotor_temperature_c = feedback.rotor_temperature_c,
        .drive_status = feedback.status,
        .enabled = feedback.status == 1,
        .fault = feedback.status > 1,
    });
}

protocol::Status DM::encode(MitCommand command, CanFrame &output) const
{
    if (config_.reverse) {
        command.position_rad = -command.position_rad;
        command.velocity_rad_s = -command.velocity_rad_s;
        command.torque_nm = -command.torque_nm;
    }
    return encode_command(command, config_.motor_id, config_.limits, output);
}

protocol::Status DM::encode(MitSpecialCommand command, CanFrame &output) const
{
    return encode_special(command, config_.motor_id, output);
}

} // namespace robot::device::motor::dm
