#include "gokay/pilot_override.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {
namespace {

float clamp1(float v) noexcept {
    return std::max(-1.0f, std::min(1.0f, v));
}

}  // namespace

PilotOverrideController::PilotOverrideController(PilotOverrideConfig cfg) noexcept
    : cfg_(cfg) {}

float PilotOverrideController::apply_deadzone(float v) const noexcept {
    const float c = clamp1(v);
    if (std::abs(c) <= cfg_.deadzone) {
        return 0.0f;
    }
    const float denom = std::max(0.01f, 1.0f - cfg_.deadzone);
    const float sign = (c >= 0.0f) ? 1.0f : -1.0f;
    return sign * ((std::abs(c) - cfg_.deadzone) / denom);
}

float PilotOverrideController::pwm_to_norm(uint16_t pwm_us) noexcept {
    const float clamped = static_cast<float>(std::max<uint16_t>(1000U, std::min<uint16_t>(2000U, pwm_us)));
    return (clamped - 1500.0f) / 500.0f;
}

void PilotOverrideController::set_stick_normalized(float pitch_norm,
                                                   float roll_norm,
                                                   float throttle_norm,
                                                   float yaw_norm,
                                                   bool override_switch,
                                                   uint64_t now_ns) noexcept {
    pitch_norm_ = apply_deadzone(pitch_norm);
    roll_norm_ = apply_deadzone(roll_norm);
    throttle_norm_ = apply_deadzone(throttle_norm);
    yaw_norm_ = apply_deadzone(yaw_norm);
    const bool sticks_moved =
        (std::abs(pitch_norm_) > 0.0f) ||
        (std::abs(roll_norm_) > 0.0f) ||
        (std::abs(throttle_norm_) > 0.0f) ||
        (std::abs(yaw_norm_) > 0.0f);
    switch_held_ = override_switch;
    if (override_switch || sticks_moved) {
        active_ = true;
        last_input_ns_ = now_ns;
    } else if (active_ &&
               (last_input_ns_ == 0ULL || now_ns < last_input_ns_ ||
                (now_ns - last_input_ns_) < cfg_.input_timeout_ns)) {
        // External GCS is sending neutral-stick keepalives within the 2000ms window:
        // hold hover cleanly without extending last_input_ns_ so NAV auto-resumes on time.
        active_ = true;
    } else {
        active_ = false;
    }
}

void PilotOverrideController::set_rc_pwm(uint16_t roll_us,
                                         uint16_t pitch_us,
                                         uint16_t throttle_us,
                                         uint16_t yaw_us,
                                         uint16_t mode_switch_us,
                                         uint64_t now_ns) noexcept {
    set_stick_normalized(
        pwm_to_norm(pitch_us),
        pwm_to_norm(roll_us),
        pwm_to_norm(throttle_us),
        pwm_to_norm(yaw_us),
        mode_switch_us >= 1700U,
        now_ns);
}

void PilotOverrideController::clear() noexcept {
    active_ = false;
    switch_held_ = false;
    pitch_norm_ = 0.0f;
    roll_norm_ = 0.0f;
    throttle_norm_ = 0.0f;
    yaw_norm_ = 0.0f;
    last_input_ns_ = 0ULL;
}

bool PilotOverrideController::is_override_active(uint64_t now_ns) const noexcept {
    if (!active_) {
        return false;
    }
    if (last_input_ns_ == 0ULL || now_ns < last_input_ns_) {
        return true;
    }
    return (now_ns - last_input_ns_) < cfg_.input_timeout_ns;
}

uint64_t PilotOverrideController::remaining_timeout_ms(uint64_t now_ns) const noexcept {
    if (!is_override_active(now_ns)) {
        return 0ULL;
    }
    if (last_input_ns_ == 0ULL || now_ns < last_input_ns_) {
        return (cfg_.input_timeout_ns + 999'999ULL) / 1'000'000ULL;
    }
    const uint64_t elapsed = now_ns - last_input_ns_;
    if (elapsed >= cfg_.input_timeout_ns) {
        return 0ULL;
    }
    const uint64_t rem_ns = cfg_.input_timeout_ns - elapsed;
    return (rem_ns + 999'999ULL) / 1'000'000ULL;
}

AlgorithmCommand PilotOverrideController::evaluate(uint64_t now_ns) const noexcept {
    AlgorithmCommand cmd{};
    cmd.timestamp_ns = now_ns;
    cmd.source_capture_ns = last_input_ns_;
    cmd.source = AlgorithmSourceId::PilotOverride;
    cmd.dynamic_multiplier = 1.0f;
    cmd.braking_damping_factor = 1.0f;

    if (!is_override_active(now_ns)) {
        cmd.base_score = 0.0f;
        return cmd;
    }

    cmd.base_score = cfg_.base_score;
    cmd.vx_mps = pitch_norm_ * cfg_.max_xy_mps;
    cmd.vy_mps = roll_norm_ * cfg_.max_xy_mps;
    // Positive stick throttle up maps to negative NED vz (climb)
    cmd.vz_mps = -throttle_norm_ * cfg_.max_z_mps;
    cmd.yaw_rate_dps = yaw_norm_ * cfg_.max_yaw_rate_dps;
    return cmd;
}

}  // namespace gokay
