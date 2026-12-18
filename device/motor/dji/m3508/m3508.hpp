#pragma once

#include "device/motor/feedback_state.hpp"
#include "device/motor/dji/feedback_conversion.hpp"

namespace robot::device::motor::dji {

struct M3508Config {
    uint8_t id;
    uint64_t timeout_us = 50000;
    bool reverse = false;
    float rotor_turns_per_shaft_turn = 3591.0f / 187.0f;
    // Zero leaves the uncalibrated current count available without reporting amperes.
    float feedback_amperes_per_unit = 0.0f;
    uint8_t temperature_fault_threshold_c = 0; // Zero disables the configured threshold.
};

struct MotorSnapshot {
    float rotor_angle_rad;
    float shaft_velocity_rad_s;
    float current_a;
    int16_t current_raw;
    uint8_t temperature_c;
    bool current_a_valid;
    bool over_temperature;
    uint64_t received_at_us;
    Availability state;
    uint32_t invalid_frames;
};

class M3508 {
public:
    explicit M3508(M3508Config config)
        : config_(config), conversion_(config.reverse, config.rotor_turns_per_shaft_turn,
                                      config.feedback_amperes_per_unit) {}

    // The endpoint owner serializes updates. Readers can run concurrently.
    void set_link(bool up) { feedback_.set_link(up); }
    void receive(const CanFrame &frame);
    MotorSnapshot latest(uint64_t now_us) const;
    bool is_online(uint64_t now_us) const { return latest(now_us).state == Availability::online; }
    bool supports_current_command() const;

private:
    const M3508Config config_;
    const FeedbackConversion conversion_;
    FeedbackState<MotorSnapshot> feedback_;
};

#ifdef CONFIG_ROBOT_M3508
M3508 &registered_m3508();
#endif

} // namespace robot::device::motor::dji
