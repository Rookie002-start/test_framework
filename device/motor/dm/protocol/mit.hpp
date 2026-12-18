#pragma once

#include "common/can_frame.hpp"
#include "device/protocol/packet_traits.hpp"

namespace robot::device::motor::dm {

struct MitLimits {
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
};

// Mapping ranges from the manufacturer's SDK; match these to the drive's
// configured PMAX, VMAX and TMAX before using them.
inline constexpr MitLimits dm4310_limits{12.5f, 30.0f, 10.0f};
inline constexpr MitLimits dm4340_limits{12.5f, 10.0f, 28.0f};
inline constexpr MitLimits dm4310_48v_limits{12.5f, 50.0f, 10.0f};

struct MitCommand {
    float position_rad;
    float velocity_rad_s;
    float kp;
    float kd;
    float torque_nm;
};

struct MitFeedback {
    uint8_t motor_id;
    uint8_t status;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t mos_temperature_c;
    uint8_t rotor_temperature_c;
};

enum class MitSpecialCommand : uint8_t { enable = 0xfc, disable = 0xfd };

bool valid_limits(MitLimits limits);
protocol::Status decode_feedback(const CanFrame &frame, uint32_t master_id, uint16_t motor_id,
                                 MitLimits limits, MitFeedback &output);
protocol::Status encode_command(MitCommand command, uint16_t motor_id, MitLimits limits,
                                CanFrame &output);
protocol::Status encode_special(MitSpecialCommand command, uint16_t motor_id, CanFrame &output);

} // namespace robot::device::motor::dm
