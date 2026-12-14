#pragma once

#include "gokay/density_filter.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/types.hpp"

#include <cstdint>

namespace gokay {

struct PrecisionLandingConfig {
    float fx_px{600.0f};
    float fy_px{600.0f};
    float default_cx_px{320.0f};
    float default_cy_px{240.0f};
    float kp_xy{0.90f};
    float kd_xy{0.35f};
    float ki_wind{0.35f};
    float deriv_lpf_alpha{0.35f};
    float wind_integral_limit_mps{2.0f};
    float max_horiz_speed_mps{2.0f};
    float descent_rate_mps{0.45f};
    float slow_descent_rate_mps{0.20f};
    float align_radius_m{0.25f};
    float hold_descent_radius_m{0.75f};
    uint32_t required_confirm_frames{5U};
    uint32_t target_lost_timeout_frames{10U};
    float payload_actuate_alt_m{0.50f};
    float min_confidence{0.45f};
    float base_score{90.0f};
};

/**
 * Core 3 C++20 Precision Landing Controller (Issue #10).
 * Implements PD alignment with low-pass filtered derivative damping,
 * integral wind disturbance compensation with anti-windup & clamping,
 * multi-frame verification, and modular payload actuation requests.
 */
class PrecisionLandingController {
public:
    explicit PrecisionLandingController(PrecisionLandingConfig cfg = {}) noexcept;

    void reset() noexcept;

    [[nodiscard]] AlgorithmCommand evaluate(const VisionTarget& target,
                                            float altitude_agl_m,
                                            float dt_sec,
                                            ModuleMode active_mode,
                                            const ModuleProfileManager* profile_mgr,
                                            uint64_t now_ns) noexcept;

    [[nodiscard]] AlgorithmCommand evaluate_metric_offset(
        float err_fwd_m,
        float err_right_m,
        bool target_detected,
        float confidence,
        float altitude_agl_m,
        float dt_sec,
        ModuleMode active_mode,
        const ModuleProfileManager* profile_mgr,
        uint64_t capture_ts_ns,
        uint64_t now_ns) noexcept;

    [[nodiscard]] float wind_estimate_x() const noexcept { return wind_int_x_; }
    [[nodiscard]] float wind_estimate_y() const noexcept { return wind_int_y_; }
    [[nodiscard]] uint32_t confirmed_frames() const noexcept { return confirmed_frames_; }
    [[nodiscard]] bool is_aligned() const noexcept { return aligned_; }

private:
    static PayloadActuatorMask default_mask_for_mode(ModuleMode mode) noexcept;

    PrecisionLandingConfig cfg_{};
    uint32_t confirmed_frames_{0U};
    uint32_t missed_frames_{0U};
    bool has_prev_error_{false};
    float prev_err_x_m_{0.0f};
    float prev_err_y_m_{0.0f};
    float filt_deriv_x_{0.0f};
    float filt_deriv_y_{0.0f};
    float wind_int_x_{0.0f};
    float wind_int_y_{0.0f};
    bool aligned_{false};
};

}  // namespace gokay
