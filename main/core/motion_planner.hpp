#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "core/config.hpp"
#include "core/protocol.hpp"

namespace selfwar::core {

struct ServoOutput {
    float left_us = 1500.0f;
    float right_us = 1500.0f;
    bool active = true;
};

struct WheelPair {
    float left = 0.0f;
    float right = 0.0f;
};

class SCurveAxis {
public:
    float step(float target, float max_accel, float max_decel, float max_jerk, float dt) {
        if (dt <= 0.0f) {
            return v_;
        }
        float err = target - v_;
        if (std::fabs(err) < 1e-4f && std::fabs(a_) < 1e-3f) {
            v_ = target;
            a_ = 0.0f;
            return v_;
        }

        float dir = (err >= 0.0f) ? 1.0f : -1.0f;
        bool braking = (v_ * dir < 0.0f) || (std::fabs(target) < std::fabs(v_) && v_ * target >= 0.0f);
        float a_lim = braking ? max_decel : max_accel;

        // Braking-distance lookahead so we smoothly flare acceleration to 0 at target
        float desired_a = dir * a_lim;
        float stop_dist = (a_ * a_) / (2.0f * std::max(max_jerk, 1e-3f));
        if (std::fabs(err) <= stop_dist + std::fabs(v_ - target) * 0.0f && (a_ * dir > 0.0f)) {
            desired_a = 0.0f;
        } else {
            float max_v_step = std::sqrt(2.0f * max_jerk * std::fabs(err));
            float a_flare = std::clamp(max_v_step, 0.0f, a_lim) * dir;
            if (std::fabs(a_flare) < std::fabs(desired_a)) {
                desired_a = a_flare;
            }
        }

        float da = std::clamp(desired_a - a_, -max_jerk * dt, max_jerk * dt);
        a_ += da;
        v_ += a_ * dt;

        // Prevent overshoot past target
        if ((err > 0.0f && v_ > target) || (err < 0.0f && v_ < target)) {
            v_ = target;
            a_ = 0.0f;
        }
        return v_;
    }

    float ramp_stop(float decel, float dt) {
        if (dt <= 0.0f) {
            return v_;
        }
        a_ = 0.0f;
        if (std::fabs(v_) <= decel * dt) {
            v_ = 0.0f;
            return 0.0f;
        }
        v_ += (v_ > 0.0f ? -decel : decel) * dt;
        return v_;
    }

    void force_zero() {
        v_ = 0.0f;
        a_ = 0.0f;
    }

    float value() const { return v_; }
    float accel() const { return a_; }

private:
    float v_ = 0.0f;
    float a_ = 0.0f;
};

inline WheelPair mix_differential(float v, float w) {
    float left = v + w;
    float right = v - w;
    float mag = std::max(std::fabs(left), std::fabs(right));
    if (mag > 1.0f) {
        left /= mag;
        right /= mag;
    }
    return {.left = left, .right = right};
}

inline float wheel_to_pulse_us(float norm_speed, const WheelCalibration& cal) {
    if (!std::isfinite(norm_speed) || std::fabs(norm_speed) < 1e-4f) {
        return cal.neutral_us;
    }
    float u = std::clamp(norm_speed, -1.0f, 1.0f);
    if (cal.inverted) {
        u = -u;
    }

    bool fwd = (u > 0.0f);
    float mag = std::fabs(u);
    float shaped = std::pow(mag, cal.gamma);
    float gain = fwd ? cal.gain_fwd : cal.gain_rev;
    float eff = std::clamp(shaped * gain, 0.0f, 1.0f);

    if (fwd) {
        float span = std::max(0.0f, cal.max_us - (cal.neutral_us + cal.deadband_fwd_us));
        return std::clamp(cal.neutral_us + cal.deadband_fwd_us + eff * span, cal.min_us, cal.max_us);
    }
    float span = std::max(0.0f, (cal.neutral_us - cal.deadband_rev_us) - cal.min_us);
    return std::clamp(cal.neutral_us - cal.deadband_rev_us - eff * span, cal.min_us, cal.max_us);
}

enum class DriveMode : uint8_t {
    Idle,
    Differential,
    DirectWheel,
    DirectPulse,
    EmergencyRamp,
};

struct CommandResult {
    bool request_nvs_save = false;
    bool request_nvs_reset = false;
    bool send_reply = false;
    char reply[96]{};
};

class DriveController {
public:
    explicit DriveController(const MotionConfig& cfg = MotionConfig{}) : cfg_(cfg) {
        sanitize(cfg_);
    }

    void set_config(const MotionConfig& cfg) {
        cfg_ = cfg;
        sanitize(cfg_);
    }

    const MotionConfig& config() const { return cfg_; }
    DriveMode mode() const { return mode_; }
    float current_v() const { return axis_v_.value(); }
    float current_w() const { return axis_w_.value(); }
    uint32_t rx_count() const { return rx_count_; }

    CommandResult apply_command(const ParsedCommand& cmd, uint32_t now_ms) {
        CommandResult res{};
        if (cmd.kind == CommandKind::Ignore) {
            return res;
        }

        ++rx_count_;
        switch (cmd.kind) {
            case CommandKind::Forward:
                apply_linear_key(1.0f, now_ms);
                break;
            case CommandKind::Backward:
                apply_linear_key(-1.0f, now_ms);
                break;
            case CommandKind::Left:
                apply_angular_key(-1.0f, now_ms);
                break;
            case CommandKind::Right:
                apply_angular_key(1.0f, now_ms);
                break;
            case CommandKind::Velocity:
                set_diff_target(std::clamp(cmd.arg0, -1.0f, 1.0f),
                                std::clamp(cmd.arg1, -1.0f, 1.0f), now_ms);
                break;
            case CommandKind::Wheel:
                mode_ = DriveMode::DirectWheel;
                target_wl_ = std::clamp(cmd.arg0, -1.0f, 1.0f);
                target_wr_ = std::clamp(cmd.arg1, -1.0f, 1.0f);
                last_cmd_ms_ = now_ms;
                has_active_cmd_ = true;
                break;
            case CommandKind::Pulse:
                mode_ = DriveMode::DirectPulse;
                raw_pl_ = std::clamp(cmd.arg0, cfg_.left.min_us, cfg_.left.max_us);
                raw_pr_ = std::clamp(cmd.arg1, cfg_.right.min_us, cfg_.right.max_us);
                last_cmd_ms_ = now_ms;
                has_active_cmd_ = true;
                break;
            case CommandKind::SoftStop:
                enter_soft_stop();
                break;
            case CommandKind::HardStop:
                force_stop();
                break;
            case CommandKind::QueryStatus:
                res.send_reply = true;
                std::snprintf(res.reply, sizeof(res.reply),
                              "OK v=%.2f w=%.2f l=%.0f r=%.0f to=%lu rx=%lu\n",
                              static_cast<double>(axis_v_.value()),
                              static_cast<double>(axis_w_.value()),
                              static_cast<double>(last_out_.left_us),
                              static_cast<double>(last_out_.right_us),
                              static_cast<unsigned long>(cfg_.command_timeout_ms),
                              static_cast<unsigned long>(rx_count_));
                break;
            case CommandKind::Config:
                apply_config_param(cmd, res);
                break;
            case CommandKind::Ignore:
                break;
        }
        return res;
    }

    void on_disconnect() {
        has_active_cmd_ = false;
        has_v_ = false;
        has_w_ = false;
        target_v_ = 0.0f;
        target_w_ = 0.0f;
        target_wl_ = 0.0f;
        target_wr_ = 0.0f;
        if (mode_ == DriveMode::DirectPulse || mode_ == DriveMode::DirectWheel) {
            axis_v_.force_zero();
            axis_w_.force_zero();
            mode_ = DriveMode::Idle;
        } else {
            mode_ = DriveMode::EmergencyRamp;
        }
    }

    ServoOutput step(uint32_t now_ms, float dt_s) {
        if (has_active_cmd_ && cfg_.command_timeout_ms > 0) {
            uint32_t elapsed = now_ms - last_cmd_ms_;
            if (elapsed >= cfg_.command_timeout_ms) {
                on_disconnect();
            }
        }

        ServoOutput out{cfg_.left.neutral_us, cfg_.right.neutral_us, true};
        switch (mode_) {
            case DriveMode::Idle:
                if (!in_idle_) {
                    in_idle_ = true;
                    idle_entered_ms_ = now_ms;
                }
                if (cfg_.idle_cutoff_ms > 0 && (now_ms - idle_entered_ms_) >= cfg_.idle_cutoff_ms) {
                    out.active = false;
                }
                break;
            case DriveMode::Differential: {
                in_idle_ = false;
                float v = axis_v_.step(target_v_, cfg_.max_accel_v, cfg_.max_decel_v, cfg_.max_jerk_v, dt_s);
                float w = axis_w_.step(target_w_, cfg_.max_accel_w, cfg_.max_decel_w, cfg_.max_jerk_w, dt_s);
                WheelPair pair = mix_differential(v, w);
                out.left_us = wheel_to_pulse_us(pair.left, cfg_.left);
                out.right_us = wheel_to_pulse_us(pair.right, cfg_.right);
                if (std::fabs(target_v_) < 1e-4f && std::fabs(target_w_) < 1e-4f &&
                    std::fabs(v) < 1e-4f && std::fabs(w) < 1e-4f) {
                    mode_ = DriveMode::Idle;
                }
                break;
            }
            case DriveMode::EmergencyRamp: {
                float v = axis_v_.ramp_stop(cfg_.estop_decel, dt_s);
                float w = axis_w_.ramp_stop(cfg_.estop_decel, dt_s);
                WheelPair pair = mix_differential(v, w);
                out.left_us = wheel_to_pulse_us(pair.left, cfg_.left);
                out.right_us = wheel_to_pulse_us(pair.right, cfg_.right);
                if (std::fabs(v) < 1e-4f && std::fabs(w) < 1e-4f) {
                    mode_ = DriveMode::Idle;
                }
                break;
            }
            case DriveMode::DirectWheel:
                out.left_us = wheel_to_pulse_us(target_wl_, cfg_.left);
                out.right_us = wheel_to_pulse_us(target_wr_, cfg_.right);
                break;
            case DriveMode::DirectPulse:
                out.left_us = raw_pl_;
                out.right_us = raw_pr_;
                break;
        }
        last_out_ = out;
        return out;
    }

private:
    static constexpr uint32_t kVectorBlendWindowMs = 350;

    void apply_linear_key(float dir_v, uint32_t now_ms) {
        last_v_dir_ = dir_v;
        last_v_ms_ = now_ms;
        has_v_ = true;
        float w = 0.0f;
        if (cfg_.turn_mode == 1 && has_w_ && (now_ms - last_w_ms_) <= kVectorBlendWindowMs) {
            w = last_w_dir_ * cfg_.key_turn_speed;
        } else {
            has_w_ = false;
        }
        set_diff_target(dir_v * cfg_.key_linear_speed, w, now_ms);
    }

    void apply_angular_key(float dir_w, uint32_t now_ms) {
        last_w_dir_ = dir_w;
        last_w_ms_ = now_ms;
        has_w_ = true;
        float v = 0.0f;
        if (cfg_.turn_mode == 1 &&
            ((has_v_ && (now_ms - last_v_ms_) <= kVectorBlendWindowMs) || std::fabs(axis_v_.value()) > 0.12f)) {
            float v_dir = has_v_ ? last_v_dir_ : (axis_v_.value() >= 0.0f ? 1.0f : -1.0f);
            last_v_dir_ = v_dir;
            last_v_ms_ = now_ms;
            has_v_ = true;
            v = v_dir * cfg_.key_linear_speed;
        } else {
            has_v_ = false;
        }
        set_diff_target(v, dir_w * cfg_.key_turn_speed, now_ms);
    }

    void set_diff_target(float v, float w, uint32_t now_ms) {
        in_idle_ = false;
        mode_ = DriveMode::Differential;
        target_v_ = v;
        target_w_ = w;
        last_cmd_ms_ = now_ms;
        has_active_cmd_ = true;
    }

    void enter_soft_stop() {
        has_active_cmd_ = false;
        has_v_ = false;
        has_w_ = false;
        target_v_ = 0.0f;
        target_w_ = 0.0f;
        if (mode_ == DriveMode::DirectPulse || mode_ == DriveMode::DirectWheel) {
            axis_v_.force_zero();
            axis_w_.force_zero();
            mode_ = DriveMode::Idle;
        } else if (mode_ != DriveMode::Idle) {
            mode_ = DriveMode::Differential;
        }
    }

    void force_stop() {
        has_active_cmd_ = false;
        has_v_ = false;
        has_w_ = false;
        target_v_ = 0.0f;
        target_w_ = 0.0f;
        target_wl_ = 0.0f;
        target_wr_ = 0.0f;
        axis_v_.force_zero();
        axis_w_.force_zero();
        mode_ = DriveMode::Idle;
    }

    void apply_config_param(const ParsedCommand& cmd, CommandResult& res) {
        switch (cmd.param) {
            case ConfigParam::TrimL: cfg_.left.neutral_us = cmd.arg0; break;
            case ConfigParam::TrimR: cfg_.right.neutral_us = cmd.arg0; break;
            case ConfigParam::InvL:  cfg_.left.inverted = (cmd.arg0 >= 0.5f); break;
            case ConfigParam::InvR:  cfg_.right.inverted = (cmd.arg0 >= 0.5f); break;
            case ConfigParam::DbL:
                cfg_.left.deadband_fwd_us = cmd.arg0;
                cfg_.left.deadband_rev_us = cmd.arg0;
                break;
            case ConfigParam::DbR:
                cfg_.right.deadband_fwd_us = cmd.arg0;
                cfg_.right.deadband_rev_us = cmd.arg0;
                break;
            case ConfigParam::GainL:
                cfg_.left.gain_fwd = cmd.arg0;
                cfg_.left.gain_rev = cmd.arg0;
                break;
            case ConfigParam::GainR:
                cfg_.right.gain_fwd = cmd.arg0;
                cfg_.right.gain_rev = cmd.arg0;
                break;
            case ConfigParam::Gamma:
                cfg_.left.gamma = cmd.arg0;
                cfg_.right.gamma = cmd.arg0;
                break;
            case ConfigParam::VMax: cfg_.key_linear_speed = cmd.arg0; break;
            case ConfigParam::WMax: cfg_.key_turn_speed = cmd.arg0; break;
            case ConfigParam::Accel:
                cfg_.max_accel_v = cmd.arg0;
                cfg_.max_accel_w = cmd.arg0 * 1.4f;
                break;
            case ConfigParam::Decel:
                cfg_.max_decel_v = cmd.arg0;
                cfg_.max_decel_w = cmd.arg0 * 1.4f;
                break;
            case ConfigParam::Jerk:
                cfg_.max_jerk_v = cmd.arg0;
                cfg_.max_jerk_w = cmd.arg0 * 1.4f;
                break;
            case ConfigParam::Timeout:
                cfg_.command_timeout_ms = (cmd.arg0 < 0.0f) ? 0U : static_cast<uint32_t>(cmd.arg0);
                break;
            case ConfigParam::TurnMode:
                cfg_.turn_mode = (cmd.arg0 >= 0.5f) ? 1 : 0;
                break;
            case ConfigParam::IdleCut:
                cfg_.idle_cutoff_ms = (cmd.arg0 < 0.0f) ? 0U : static_cast<uint32_t>(cmd.arg0);
                break;
            case ConfigParam::Save:
                res.request_nvs_save = true;
                break;
            case ConfigParam::Reset:
                cfg_ = MotionConfig{};
                res.request_nvs_reset = true;
                break;
            case ConfigParam::None:
                return;
        }
        sanitize(cfg_);
        res.send_reply = true;
        std::snprintf(res.reply, sizeof(res.reply), "OK\n");
    }

    MotionConfig cfg_{};
    DriveMode mode_ = DriveMode::Idle;
    SCurveAxis axis_v_{};
    SCurveAxis axis_w_{};
    float target_v_ = 0.0f;
    float target_w_ = 0.0f;
    float target_wl_ = 0.0f;
    float target_wr_ = 0.0f;
    float raw_pl_ = 1500.0f;
    float raw_pr_ = 1500.0f;
    uint32_t last_cmd_ms_ = 0;
    uint32_t idle_entered_ms_ = 0;
    uint32_t last_v_ms_ = 0;
    uint32_t last_w_ms_ = 0;
    uint32_t rx_count_ = 0;
    float last_v_dir_ = 0.0f;
    float last_w_dir_ = 0.0f;
    bool has_active_cmd_ = false;
    bool has_v_ = false;
    bool has_w_ = false;
    bool in_idle_ = true;
    ServoOutput last_out_{};
};

}  // namespace selfwar::core
