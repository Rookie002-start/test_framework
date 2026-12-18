#pragma once

#include "device/motor/dm/protocol/mit.hpp"
#include "device/motor/feedback_state.hpp"

namespace robot::device::motor::dm {

struct DMConfig {
    uint16_t motor_id;
    uint32_t master_id;
    MitLimits limits;
    uint64_t timeout_us = 50000;
    bool reverse = false;
};

struct DMSnapshot {
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t mos_temperature_c;
    uint8_t rotor_temperature_c;
    uint8_t drive_status;
    bool enabled;
    bool fault;
    uint64_t received_at_us;
    Availability state;
    uint32_t invalid_frames;
};

class DM {
public:
    explicit DM(DMConfig config) : config_(config) {}
    void set_link(bool up) { feedback_.set_link(up); }
    void receive(const CanFrame &frame);
    DMSnapshot latest(uint64_t now_us) const { return feedback_.latest(now_us, config_.timeout_us); }
    bool is_online(uint64_t now_us) const { return latest(now_us).state == Availability::online; }
    protocol::Status encode(MitCommand command, CanFrame &output) const;
    protocol::Status encode(MitSpecialCommand command, CanFrame &output) const;

private:
    const DMConfig config_;
    FeedbackState<DMSnapshot> feedback_;
};

#ifdef CONFIG_ROBOT_DM
DM &registered_dm();
#endif

} // namespace robot::device::motor::dm
