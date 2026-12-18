#include "device/motor/dm/protocol/mit.hpp"

#include <float.h>

namespace robot::device::motor::dm {
namespace {

using protocol::Status;

bool in_range(float value, float min, float max) { return value >= min && value <= max; }

float unpack(uint16_t raw, float max, float scale)
{
    return (float(raw) * scale - 1.0f) * max;
}

uint16_t pack(float value, float min, float max, unsigned mask)
{
    return static_cast<uint16_t>((value - min) / (max - min) * float(mask));
}

bool valid_motor_id(unsigned id) { return id <= 0x7fe; } // 0x7ff is reserved for drive parameters.

} // namespace

bool valid_limits(MitLimits limits)
{
    return limits.position_rad > 0 && limits.position_rad <= FLT_MAX / 2 &&
           limits.velocity_rad_s > 0 && limits.velocity_rad_s <= FLT_MAX / 2 &&
           limits.torque_nm > 0 && limits.torque_nm <= FLT_MAX / 2;
}

Status decode_feedback(const CanFrame &frame, uint32_t master_id, uint16_t motor_id,
                       MitLimits limits, MitFeedback &output)
{
    if (frame.extended || frame.id != master_id || master_id > 0x7ff || !valid_motor_id(motor_id)) {
        return Status::identifier;
    }
    if (frame.size != 8) {
        return Status::length;
    }
    const auto *data = frame.data;
    if ((data[0] & 0xf) != (motor_id & 0xf)) {
        return Status::identifier;
    }
    if (!valid_limits(limits)) {
        return Status::value;
    }
    const uint16_t position = uint16_t(data[1]) << 8 | data[2];
    const uint16_t velocity = uint16_t(data[3]) << 4 | (data[4] >> 4);
    const uint16_t torque = uint16_t(data[4] & 0xf) << 8 | data[5];
    output = {static_cast<uint8_t>(data[0] & 0xf), static_cast<uint8_t>(data[0] >> 4),
              unpack(position, limits.position_rad, 2.0f / 65535.0f),
              unpack(velocity, limits.velocity_rad_s, 2.0f / 4095.0f),
              unpack(torque, limits.torque_nm, 2.0f / 4095.0f), data[6], data[7]};
    return Status::ok;
}

Status encode_command(MitCommand command, uint16_t motor_id, MitLimits limits, CanFrame &output)
{
    if (!valid_motor_id(motor_id)) {
        return Status::identifier;
    }
    if (!valid_limits(limits) ||
        !in_range(command.position_rad, -limits.position_rad, limits.position_rad) ||
        !in_range(command.velocity_rad_s, -limits.velocity_rad_s, limits.velocity_rad_s) ||
        !in_range(command.torque_nm, -limits.torque_nm, limits.torque_nm) ||
        !in_range(command.kp, 0, 500) || !in_range(command.kd, 0, 5)) {
        return Status::value;
    }
    const auto p = pack(command.position_rad, -limits.position_rad, limits.position_rad, 65535);
    const auto v = pack(command.velocity_rad_s, -limits.velocity_rad_s, limits.velocity_rad_s, 4095);
    const auto kp = pack(command.kp, 0, 500, 4095);
    const auto kd = pack(command.kd, 0, 5, 4095);
    const auto t = pack(command.torque_nm, -limits.torque_nm, limits.torque_nm, 4095);
    CanFrame frame{};
    frame.id = motor_id;
    frame.size = 8;
    frame.data[0] = p >> 8;
    frame.data[1] = p & 0xff;
    frame.data[2] = v >> 4;
    frame.data[3] = ((v & 0xf) << 4) | (kp >> 8);
    frame.data[4] = kp & 0xff;
    frame.data[5] = kd >> 4;
    frame.data[6] = ((kd & 0xf) << 4) | (t >> 8);
    frame.data[7] = t & 0xff;
    // The all-ones prefix is reserved for special drive commands.
    if (p == 65535 && v == 4095 && kp == 4095 && kd == 4095 && t >= 0xffb && t <= 0xffe) {
        return Status::value;
    }
    output = frame;
    return Status::ok;
}

Status encode_special(MitSpecialCommand command, uint16_t motor_id, CanFrame &output)
{
    if (!valid_motor_id(motor_id)) {
        return Status::identifier;
    }
    if (command != MitSpecialCommand::enable && command != MitSpecialCommand::disable) {
        return Status::value;
    }
    output = {};
    output.id = motor_id;
    output.size = 8;
    for (unsigned i = 0; i < 7; ++i) {
        output.data[i] = 0xff;
    }
    output.data[7] = static_cast<uint8_t>(command);
    return Status::ok;
}

} // namespace robot::device::motor::dm
