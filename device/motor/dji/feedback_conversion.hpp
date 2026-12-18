#pragma once

namespace robot::device::motor::dji {

// Both ESCs report rotor angle counts and rotor RPM. Precompute the conversion
// factors from each motor's own configuration before entering the RX path.
struct FeedbackConversion {
    constexpr FeedbackConversion(bool reverse, float ratio, float amperes_per_unit)
        : angle_scale((reverse ? -1.0f : 1.0f) * (turn_rad / 8192.0f)),
          speed_scale(ratio > 0 ? (reverse ? -1.0f : 1.0f) * (turn_rad / 60.0f) / ratio : 0.0f),
          current_scale((reverse ? -1.0f : 1.0f) * amperes_per_unit),
          current_valid(amperes_per_unit > 0) {}

    static constexpr float turn_rad = 6.283185307179586f;
    float angle_scale;
    float speed_scale;
    float current_scale;
    bool current_valid;
};

} // namespace robot::device::motor::dji
