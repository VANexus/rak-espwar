#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

#include "core/config.hpp"
#include "core/motion_planner.hpp"
#include "core/protocol.hpp"

using namespace selfwar::core;

namespace {

ParsedCommand parse_str(std::string_view s) {
    return parse_command(reinterpret_cast<const uint8_t*>(s.data()), s.size());
}

void test_protocol_single_bytes() {
    assert(parse_str("F").kind == CommandKind::Forward);
    assert(parse_str(" f \r\n").kind == CommandKind::Forward);
    assert(parse_str("B").kind == CommandKind::Backward);
    assert(parse_str("L").kind == CommandKind::Left);
    assert(parse_str("R").kind == CommandKind::Right);
    assert(parse_str("S").kind == CommandKind::SoftStop);
    assert(parse_str("E").kind == CommandKind::HardStop);
    assert(parse_str("?").kind == CommandKind::QueryStatus);
    assert(parse_str("   \t\n").kind == CommandKind::Ignore);
    assert(parse_str("").kind == CommandKind::Ignore);

    // Exhaustive 256-byte check
    for (int b = 0; b < 256; ++b) {
        uint8_t c = static_cast<uint8_t>(b);
        auto res = parse_command(&c, 1);
        char ch = static_cast<char>(c);
        if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
            assert(res.kind == CommandKind::Ignore);
        } else if (ch == 'F' || ch == 'f') {
            assert(res.kind == CommandKind::Forward);
        } else if (ch == 'B' || ch == 'b') {
            assert(res.kind == CommandKind::Backward);
        } else if (ch == 'L' || ch == 'l') {
            assert(res.kind == CommandKind::Left);
        } else if (ch == 'R' || ch == 'r') {
            assert(res.kind == CommandKind::Right);
        } else if (ch == 'S' || ch == 's') {
            assert(res.kind == CommandKind::SoftStop);
        } else if (ch == 'E' || ch == 'e') {
            assert(res.kind == CommandKind::HardStop);
        } else if (ch == '?') {
            assert(res.kind == CommandKind::QueryStatus);
        } else {
            assert(res.kind == CommandKind::SoftStop);
        }
    }
}

void test_protocol_extended() {
    auto v = parse_str("V 0.65 -0.25");
    assert(v.kind == CommandKind::Velocity);
    assert(std::fabs(v.arg0 - 0.65f) < 1e-5f);
    assert(std::fabs(v.arg1 + 0.25f) < 1e-5f);

    auto w = parse_str("W -0.5 0.8");
    assert(w.kind == CommandKind::Wheel);
    assert(std::fabs(w.arg0 + 0.5f) < 1e-5f);
    assert(std::fabs(w.arg1 - 0.8f) < 1e-5f);

    auto p = parse_str("P 1200 1800");
    assert(p.kind == CommandKind::Pulse);
    assert(std::fabs(p.arg0 - 1200.0f) < 1e-5f);
    assert(std::fabs(p.arg1 - 1800.0f) < 1e-5f);

    auto c = parse_str("C trim_l 1492");
    assert(c.kind == CommandKind::Config);
    assert(c.param == ConfigParam::TrimL);
    assert(std::fabs(c.arg0 - 1492.0f) < 1e-5f);

    auto save = parse_str("C save");
    assert(save.kind == CommandKind::Config && save.param == ConfigParam::Save);

    // Malformed, NaN, oversized -> SoftStop
    assert(parse_str("V nan 0.1").kind == CommandKind::SoftStop);
    assert(parse_str("V 0.1").kind == CommandKind::SoftStop);
    assert(parse_str("V 0.1 0.2 0.3").kind == CommandKind::SoftStop);
    assert(parse_str("C unknown 1").kind == CommandKind::SoftStop);
    std::string oversized(70, 'F');
    assert(parse_str(oversized).kind == CommandKind::SoftStop);
}

void test_differential_and_pulse_mapping() {
    auto pair = mix_differential(0.8f, 0.6f);
    assert(std::fabs(pair.left - 1.0f) < 1e-5f);
    assert(std::fabs(pair.right - (0.2f / 1.4f)) < 1e-5f);

    WheelCalibration cal{};
    cal.neutral_us = 1500.0f;
    cal.deadband_fwd_us = 40.0f;
    cal.deadband_rev_us = 40.0f;
    cal.inverted = false;

    assert(std::fabs(wheel_to_pulse_us(0.0f, cal) - 1500.0f) < 1e-4f);
    assert(wheel_to_pulse_us(0.01f, cal) >= 1540.0f);
    assert(wheel_to_pulse_us(-0.01f, cal) <= 1460.0f);
    assert(std::fabs(wheel_to_pulse_us(1.0f, cal) - 2500.0f) < 1e-4f);
    assert(std::fabs(wheel_to_pulse_us(-1.0f, cal) - 500.0f) < 1e-4f);

    cal.inverted = true;
    assert(std::fabs(wheel_to_pulse_us(1.0f, cal) - 500.0f) < 1e-4f);
}

void test_scurve_and_watchdog() {
    DriveController ctrl{};
    ctrl.apply_command(parse_str("F"), 100);

    float prev_v = 0.0f;
    for (int i = 1; i <= 50; ++i) {
        uint32_t t = 100 + static_cast<uint32_t>(i * 5);
        if (i % 10 == 0) {
            ctrl.apply_command(parse_str("F"), t);
        }
        auto out = ctrl.step(t, 0.005f);
        assert(out.left_us >= 1500.0f);
        assert(out.right_us <= 1500.0f);  // right inverted by default
        assert(ctrl.current_v() >= prev_v - 1e-5f);
        prev_v = ctrl.current_v();
    }
    assert(ctrl.current_v() > 0.5f);

    // Watchdog timeout at 250 ms after last command (t=350 -> timeout at 600)
    for (uint32_t t = 355; t <= 800; t += 5) {
        ctrl.step(t, 0.005f);
    }
    assert(ctrl.mode() == DriveMode::Idle);
    assert(std::fabs(ctrl.current_v()) < 1e-4f);
}

void test_wraparound_and_estop() {
    DriveController ctrl{};
    uint32_t t0 = 0xFFFFFFF0u;
    ctrl.apply_command(parse_str("V 0.8 0.0"), t0);
    ctrl.step(t0 + 10u, 0.005f);
    assert(ctrl.mode() == DriveMode::Differential);

    // 250ms later across uint32_t wraparound
    auto out = ctrl.step(t0 + 260u, 0.005f);
    (void)out;
    assert(ctrl.mode() == DriveMode::EmergencyRamp || ctrl.mode() == DriveMode::Idle);

    // Hard E-stop
    ctrl.apply_command(parse_str("F"), 1000);
    ctrl.step(1005, 0.005f);
    ctrl.apply_command(parse_str("E"), 1010);
    auto estop_out = ctrl.step(1015, 0.005f);
    assert(ctrl.mode() == DriveMode::Idle);
    assert(std::fabs(estop_out.left_us - 1500.0f) < 1e-4f);
    assert(std::fabs(estop_out.right_us - 1500.0f) < 1e-4f);
    assert(estop_out.active == true);

    // Idle cutoff after 150 ms
    auto cut_out = ctrl.step(1200, 0.005f);
    assert(cut_out.active == false);
}

void test_vector_blending() {
    DriveController ctrl{};
    // 1. Alternating F, L, F, L while both keys held -> maintains both v > 0 and w < 0
    uint32_t t = 100;
    for (int i = 0; i < 6; ++i) {
        ctrl.apply_command(parse_str(i % 2 == 0 ? "F" : "L"), t);
        for (int s = 0; s < 6; ++s) {
            t += 5;
            ctrl.step(t, 0.005f);
        }
    }
    assert(ctrl.current_v() > 0.3f);
    assert(ctrl.current_w() < -0.3f);

    // 2. From rest, L spins in place (v == 0, w < 0)
    ctrl.apply_command(parse_str("E"), t + 5);
    ctrl.step(t + 10, 0.005f);
    t += 20;
    ctrl.apply_command(parse_str("L"), t);
    for (int s = 0; s < 20; ++s) {
        t += 5;
        ctrl.step(t, 0.005f);
    }
    assert(std::fabs(ctrl.current_v()) < 1e-4f);
    assert(ctrl.current_w() < -0.3f);
}

}  // namespace

int main() {
    test_protocol_single_bytes();
    test_protocol_extended();
    test_differential_and_pulse_mapping();
    test_scurve_and_watchdog();
    test_wraparound_and_estop();
    test_vector_blending();
    std::printf("All selfwar host tests passed!\n");
    return 0;
}
