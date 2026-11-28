#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace selfwar::core {

struct WheelCalibration {
    float neutral_us = 1500.0f;
    float min_us = 500.0f;
    float max_us = 2500.0f;
    float deadband_fwd_us = 35.0f;
    float deadband_rev_us = 35.0f;
    float gain_fwd = 1.0f;
    float gain_rev = 1.0f;
    float gamma = 1.0f;
    bool inverted = false;
};

struct MotionConfig {
    uint32_t schema_version = 3;
    WheelCalibration left{};
    WheelCalibration right{
        .neutral_us = 1500.0f,
        .min_us = 500.0f,
        .max_us = 2500.0f,
        .deadband_fwd_us = 35.0f,
        .deadband_rev_us = 35.0f,
        .gain_fwd = 1.0f,
        .gain_rev = 1.0f,
        .gamma = 1.0f,
        .inverted = true,
    };

    float key_linear_speed = 1.0f;
    float key_turn_speed = 0.85f;

    float max_accel_v = 40.0f;
    float max_decel_v = 50.0f;
    float max_jerk_v = 500.0f;

    float max_accel_w = 40.0f;
    float max_decel_w = 50.0f;
    float max_jerk_w = 500.0f;

    float estop_decel = 50.0f;
    uint32_t command_timeout_ms = 80;
    uint32_t control_rate_hz = 200;
    uint32_t idle_cutoff_ms = 150;  // 0 = hold neutral; >0 = cut PWM after idle
    uint8_t turn_mode = 1;          // 0 = spin in place; 1 = smart arc blend
};

inline float finite_or(float val, float fallback) {
    return std::isfinite(val) ? val : fallback;
}

inline void sanitize_wheel(WheelCalibration& w, bool default_inverted) {
    w.neutral_us = std::clamp(finite_or(w.neutral_us, 1500.0f), 1400.0f, 1600.0f);
    w.min_us = std::clamp(finite_or(w.min_us, 500.0f), 400.0f, 1200.0f);
    w.max_us = std::clamp(finite_or(w.max_us, 2500.0f), 1800.0f, 2600.0f);
    if (w.min_us >= w.neutral_us - 50.0f) {
        w.min_us = 500.0f;
    }
    if (w.max_us <= w.neutral_us + 50.0f) {
        w.max_us = 2500.0f;
    }
    w.deadband_fwd_us = std::clamp(finite_or(w.deadband_fwd_us, 35.0f), 0.0f, 200.0f);
    w.deadband_rev_us = std::clamp(finite_or(w.deadband_rev_us, 35.0f), 0.0f, 200.0f);
    w.gain_fwd = std::clamp(finite_or(w.gain_fwd, 1.0f), 0.1f, 1.5f);
    w.gain_rev = std::clamp(finite_or(w.gain_rev, 1.0f), 0.1f, 1.5f);
    w.gamma = std::clamp(finite_or(w.gamma, 1.35f), 0.5f, 3.0f);
    (void)default_inverted;
}

inline void sanitize(MotionConfig& cfg) {
    cfg.schema_version = 3;
    sanitize_wheel(cfg.left, false);
    sanitize_wheel(cfg.right, true);

    cfg.key_linear_speed = std::clamp(finite_or(cfg.key_linear_speed, 1.0f), 0.05f, 1.0f);
    cfg.key_turn_speed = std::clamp(finite_or(cfg.key_turn_speed, 0.85f), 0.05f, 1.0f);

    cfg.max_accel_v = std::clamp(finite_or(cfg.max_accel_v, 6.0f), 0.2f, 20.0f);
    cfg.max_decel_v = std::clamp(finite_or(cfg.max_decel_v, 8.0f), 0.2f, 30.0f);
    cfg.max_jerk_v = std::clamp(finite_or(cfg.max_jerk_v, 50.0f), 1.0f, 200.0f);

    cfg.max_accel_w = std::clamp(finite_or(cfg.max_accel_w, 7.0f), 0.2f, 30.0f);
    cfg.max_decel_w = std::clamp(finite_or(cfg.max_decel_w, 10.0f), 0.2f, 40.0f);
    cfg.max_jerk_w = std::clamp(finite_or(cfg.max_jerk_w, 60.0f), 1.0f, 250.0f);

    cfg.estop_decel = std::clamp(finite_or(cfg.estop_decel, 10.0f), 1.0f, 50.0f);
    if (cfg.command_timeout_ms > 10000) {
        cfg.command_timeout_ms = 10000;
    }
    cfg.control_rate_hz = std::clamp<uint32_t>(cfg.control_rate_hz, 50, 500);
    if (cfg.idle_cutoff_ms > 5000) {
        cfg.idle_cutoff_ms = 5000;
    }
    cfg.turn_mode = (cfg.turn_mode == 0) ? 0 : 1;
}

}  // namespace selfwar::core
