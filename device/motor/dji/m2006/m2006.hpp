#pragma once

#include "device/motor/feedback_state.hpp"
#include "device/motor/dji/feedback_conversion.hpp"

namespace robot::device::motor::dji {

struct M2006Config {
    uint8_t id;
    uint64_t timeout_us = 50000;
    bool reverse = false;
    float rotor_turns_per_shaft_turn = 36.0f;
    float feedback_amperes_per_unit = 0.0f; // Set with a known feedback calibration.
};

struct M2006Snapshot {
    float rotor_angle_rad;
    float shaft_velocity_rad_s;
    float current_a;
    int16_t current_raw;
    bool current_a_valid;
    uint64_t received_at_us;
    Availability state;
    uint32_t invalid_frames;
};

class M2006 {
public:
    explicit M2006(M2006Config config)
        : config_(config), conversion_(config.reverse, config.rotor_turns_per_shaft_turn,
                                      config.feedback_amperes_per_unit) {}
    void set_link(bool up) { feedback_.set_link(up); }
    void receive(const CanFrame &frame);
    M2006Snapshot latest(uint64_t now_us) const { return feedback_.latest(now_us, config_.timeout_us); }
    bool is_online(uint64_t now_us) const { return latest(now_us).state == Availability::online; }
    bool supports_current_command() const;

private:
    const M2006Config config_;
    const FeedbackConversion conversion_;
    FeedbackState<M2006Snapshot> feedback_;
};

#ifdef CONFIG_ROBOT_M2006
M2006 &registered_m2006();
#endif

} // namespace robot::device::motor::dji
