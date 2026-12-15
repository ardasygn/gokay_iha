#pragma once

#include "gokay/density_filter.hpp"

#include <cstdint>

namespace gokay {

struct PilotOverrideConfig {
    float deadzone{0.05f};
    float max_xy_mps{6.0f};
    float max_z_mps{2.5f};
    float max_yaw_rate_dps{60.0f};
    uint64_t input_timeout_ns{2'000'000'000ULL};
    float base_score{100.0f};
};

/**
 * Core 3 C++20 Pilot Override Controller (Issue #10).
 * Normalizes RC PWM or GCS manual stick commands with symmetric deadzone,
 * timeout safety expiry, and top priority base_score = 100.0.
 */
class PilotOverrideController {
public:
    explicit PilotOverrideController(PilotOverrideConfig cfg = {}) noexcept;

    void set_stick_normalized(float pitch_norm,
                              float roll_norm,
                              float throttle_norm,
                              float yaw_norm,
                              bool override_switch,
                              uint64_t now_ns) noexcept;

    void set_rc_pwm(uint16_t roll_us,
                    uint16_t pitch_us,
                    uint16_t throttle_us,
                    uint16_t yaw_us,
                    uint16_t mode_switch_us,
                    uint64_t now_ns) noexcept;

    void clear() noexcept;

    [[nodiscard]] AlgorithmCommand evaluate(uint64_t now_ns) const noexcept;
    [[nodiscard]] bool is_override_active(uint64_t now_ns) const noexcept;
    [[nodiscard]] uint64_t remaining_timeout_ms(uint64_t now_ns) const noexcept;
    [[nodiscard]] bool is_switch_held() const noexcept { return switch_held_; }

private:
    float apply_deadzone(float v) const noexcept;
    static float pwm_to_norm(uint16_t pwm_us) noexcept;

    PilotOverrideConfig cfg_{};
    bool active_{false};
    bool switch_held_{false};
    float pitch_norm_{0.0f};
    float roll_norm_{0.0f};
    float throttle_norm_{0.0f};
    float yaw_norm_{0.0f};
    uint64_t last_input_ns_{0ULL};
};

}  // namespace gokay
