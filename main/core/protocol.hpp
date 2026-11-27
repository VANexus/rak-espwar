#pragma once

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace selfwar::core {

constexpr size_t kMaxCommandBytes = 64;

enum class CommandKind : uint8_t {
    Ignore,
    SoftStop,
    HardStop,
    Forward,
    Backward,
    Left,
    Right,
    Velocity,
    Wheel,
    Pulse,
    Config,
    QueryStatus,
};

enum class ConfigParam : uint8_t {
    None,
    TrimL,
    TrimR,
    InvL,
    InvR,
    DbL,
    DbR,
    GainL,
    GainR,
    Gamma,
    VMax,
    WMax,
    Accel,
    Decel,
    Jerk,
    Timeout,
    TurnMode,
    IdleCut,
    Save,
    Reset,
};

struct ParsedCommand {
    CommandKind kind = CommandKind::SoftStop;
    float arg0 = 0.0f;
    float arg1 = 0.0f;
    ConfigParam param = ConfigParam::None;
};

namespace detail {

constexpr bool is_ws(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

constexpr char to_upper(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

inline std::string_view trim(std::string_view s) {
    while (!s.empty() && is_ws(s.front())) {
        s.remove_prefix(1);
    }
    while (!s.empty() && is_ws(s.back())) {
        s.remove_suffix(1);
    }
    return s;
}

inline std::string_view next_token(std::string_view& s) {
    while (!s.empty() && is_ws(s.front())) {
        s.remove_prefix(1);
    }
    size_t len = 0;
    while (len < s.size() && !is_ws(s[len])) {
        ++len;
    }
    std::string_view tok = s.substr(0, len);
    s.remove_prefix(len);
    return tok;
}

inline bool parse_float(std::string_view tok, float& out) {
    if (tok.empty()) {
        return false;
    }
    float val = 0.0f;
    auto [ptr, ec] = std::from_chars(tok.data(), tok.data() + tok.size(), val);
    if (ec != std::errc{} || ptr != tok.data() + tok.size() || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

inline bool eq_icase(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (to_upper(a[i]) != to_upper(b[i])) {
            return false;
        }
    }
    return true;
}

inline ConfigParam parse_config_param(std::string_view key) {
    if (eq_icase(key, "TRIM_L")) return ConfigParam::TrimL;
    if (eq_icase(key, "TRIM_R")) return ConfigParam::TrimR;
    if (eq_icase(key, "INV_L")) return ConfigParam::InvL;
    if (eq_icase(key, "INV_R")) return ConfigParam::InvR;
    if (eq_icase(key, "DB_L")) return ConfigParam::DbL;
    if (eq_icase(key, "DB_R")) return ConfigParam::DbR;
    if (eq_icase(key, "GAIN_L")) return ConfigParam::GainL;
    if (eq_icase(key, "GAIN_R")) return ConfigParam::GainR;
    if (eq_icase(key, "GAMMA")) return ConfigParam::Gamma;
    if (eq_icase(key, "VMAX")) return ConfigParam::VMax;
    if (eq_icase(key, "WMAX")) return ConfigParam::WMax;
    if (eq_icase(key, "ACCEL")) return ConfigParam::Accel;
    if (eq_icase(key, "DECEL")) return ConfigParam::Decel;
    if (eq_icase(key, "JERK")) return ConfigParam::Jerk;
    if (eq_icase(key, "TIMEOUT")) return ConfigParam::Timeout;
    if (eq_icase(key, "TURN_MODE")) return ConfigParam::TurnMode;
    if (eq_icase(key, "IDLE_CUT")) return ConfigParam::IdleCut;
    if (eq_icase(key, "SAVE")) return ConfigParam::Save;
    if (eq_icase(key, "RESET")) return ConfigParam::Reset;
    return ConfigParam::None;
}

}  // namespace detail

inline ParsedCommand parse_command(const uint8_t* data, size_t length, size_t limit = kMaxCommandBytes) {
    if (length > limit || (length != 0 && data == nullptr)) {
        return {.kind = CommandKind::SoftStop};
    }
    std::string_view sv(reinterpret_cast<const char*>(data), length);
    sv = detail::trim(sv);
    if (sv.empty()) {
        return {.kind = CommandKind::Ignore};
    }

    if (sv.size() == 1) {
        switch (detail::to_upper(sv[0])) {
            case 'F': return {.kind = CommandKind::Forward};
            case 'B': return {.kind = CommandKind::Backward};
            case 'L': return {.kind = CommandKind::Left};
            case 'R': return {.kind = CommandKind::Right};
            case 'S': return {.kind = CommandKind::SoftStop};
            case 'E': return {.kind = CommandKind::HardStop};
            case '?': return {.kind = CommandKind::QueryStatus};
            default:  return {.kind = CommandKind::SoftStop};
        }
    }

    std::string_view op = detail::next_token(sv);
    if (op.size() != 1) {
        return {.kind = CommandKind::SoftStop};
    }

    char code = detail::to_upper(op[0]);
    if (code == 'V' || code == 'W' || code == 'P') {
        std::string_view t0 = detail::next_token(sv);
        std::string_view t1 = detail::next_token(sv);
        std::string_view extra = detail::next_token(sv);
        float a0 = 0.0f;
        float a1 = 0.0f;
        if (!extra.empty() || !detail::parse_float(t0, a0) || !detail::parse_float(t1, a1)) {
            return {.kind = CommandKind::SoftStop};
        }
        if (code == 'V') return {.kind = CommandKind::Velocity, .arg0 = a0, .arg1 = a1};
        if (code == 'W') return {.kind = CommandKind::Wheel, .arg0 = a0, .arg1 = a1};
        return {.kind = CommandKind::Pulse, .arg0 = a0, .arg1 = a1};
    }

    if (code == 'C') {
        std::string_view key = detail::next_token(sv);
        ConfigParam p = detail::parse_config_param(key);
        if (p == ConfigParam::None) {
            return {.kind = CommandKind::SoftStop};
        }
        if (p == ConfigParam::Save || p == ConfigParam::Reset) {
            if (!detail::next_token(sv).empty()) {
                return {.kind = CommandKind::SoftStop};
            }
            return {.kind = CommandKind::Config, .param = p};
        }
        std::string_view val_tok = detail::next_token(sv);
        std::string_view extra = detail::next_token(sv);
        float val = 0.0f;
        if (!extra.empty() || !detail::parse_float(val_tok, val)) {
            return {.kind = CommandKind::SoftStop};
        }
        return {.kind = CommandKind::Config, .arg0 = val, .param = p};
    }

    return {.kind = CommandKind::SoftStop};
}

}  // namespace selfwar::core
