#include "gokay/precision_landing.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {
namespace {

float clamp_sym(float v, float limit) noexcept {
    return std::max(-limit, std::min(limit, v));
}

}  // namespace

PrecisionLandingController::PrecisionLandingController(PrecisionLandingConfig cfg) noexcept
    : cfg_(cfg) {}

void PrecisionLandingController::reset() noexcept {
    confirmed_frames_ = 0U;
    missed_frames_ = 0U;
    has_prev_error_ = false;
    prev_err_x_m_ = 0.0f;
    prev_err_y_m_ = 0.0f;
    filt_deriv_x_ = 0.0f;
    filt_deriv_y_ = 0.0f;
    wind_int_x_ = 0.0f;
    wind_int_y_ = 0.0f;
    aligned_ = false;
}

PayloadActuatorMask PrecisionLandingController::default_mask_for_mode(ModuleMode mode) noexcept {
    switch (mode) {
        case ModuleMode::Mode1: return kGasPump;
        case ModuleMode::Mode2: return kSprayPumpMosfet;
        case ModuleMode::Mode3: return kSeederRelease;
        case ModuleMode::None: break;
    }
    return kActuatorNone;
}

AlgorithmCommand PrecisionLandingController::evaluate(const VisionTarget& target,
                                                      float altitude_agl_m,
                                                      float dt_sec,
                                                      ModuleMode active_mode,
                                                      const ModuleProfileManager* profile_mgr,
                                                      uint64_t now_ns) noexcept {
    const bool detected = (target.valid != 0U && target.target_detected != 0U);
    const float conf = static_cast<float>(target.conf_q16) / 65536.0f;

    const float u_px = static_cast<float>(target.u_px_q16) / 65536.0f;
    const float v_px = static_cast<float>(target.v_px_q16) / 65536.0f;
    const float cx = (target.width_px > 0U) ? 0.5f * static_cast<float>(target.width_px)
                                            : cfg_.default_cx_px;
    const float cy = (target.height_px > 0U) ? 0.5f * static_cast<float>(target.height_px)
                                             : cfg_.default_cy_px;

    const float eff_alt = std::max(0.20f, altitude_agl_m);
    const float fx = std::max(1.0f, cfg_.fx_px);
    const float fy = std::max(1.0f, cfg_.fy_px);

    // Downward camera projection: image +X -> FRD right (+vy), image -Y -> FRD fwd (+vx)
    const float err_right_m = ((u_px - cx) / fx) * eff_alt;
    const float err_fwd_m = ((cy - v_px) / fy) * eff_alt;

    return evaluate_metric_offset(
        err_fwd_m,
        err_right_m,
        detected,
        conf,
        altitude_agl_m,
        dt_sec,
        active_mode,
        profile_mgr,
        target.capture_ts_ns,
        now_ns);
}

AlgorithmCommand PrecisionLandingController::evaluate_metric_offset(
    float err_fwd_m,
    float err_right_m,
    bool target_detected,
    float confidence,
    float altitude_agl_m,
    float dt_sec,
    ModuleMode active_mode,
    const ModuleProfileManager* profile_mgr,
    uint64_t capture_ts_ns,
    uint64_t now_ns) noexcept {
    AlgorithmCommand cmd{};
    cmd.timestamp_ns = now_ns;
    cmd.source_capture_ns = capture_ts_ns;
    cmd.source = AlgorithmSourceId::PrecisionLanding;
    cmd.dynamic_multiplier = 1.0f;
    cmd.braking_damping_factor = 1.0f;

    if (!target_detected || confidence < cfg_.min_confidence) {
        aligned_ = false;
        ++missed_frames_;
        if (missed_frames_ >= cfg_.target_lost_timeout_frames) {
            confirmed_frames_ = 0U;
            has_prev_error_ = false;
            filt_deriv_x_ = 0.0f;
            filt_deriv_y_ = 0.0f;
        }
        if (confirmed_frames_ >= cfg_.required_confirm_frames &&
            missed_frames_ < cfg_.target_lost_timeout_frames) {
            // Brief target occlusion coasting: hold position with wind compensation
            cmd.base_score = cfg_.base_score;
            cmd.vx_mps = clamp_sym(wind_int_x_, cfg_.max_horiz_speed_mps);
            cmd.vy_mps = clamp_sym(wind_int_y_, cfg_.max_horiz_speed_mps);
            cmd.vz_mps = 0.0f;
        } else {
            cmd.base_score = 0.0f;
        }
        return cmd;
    }

    missed_frames_ = 0U;
    if (confirmed_frames_ < cfg_.required_confirm_frames) {
        ++confirmed_frames_;
    }

    const float dt = std::max(0.005f, std::min(0.25f, dt_sec));

    // Low-pass filtered derivative for velocity damping
    if (has_prev_error_) {
        const float raw_dx = (err_fwd_m - prev_err_x_m_) / dt;
        const float raw_dy = (err_right_m - prev_err_y_m_) / dt;
        const float alpha = std::max(0.05f, std::min(1.0f, cfg_.deriv_lpf_alpha));
        filt_deriv_x_ = alpha * raw_dx + (1.0f - alpha) * filt_deriv_x_;
        filt_deriv_y_ = alpha * raw_dy + (1.0f - alpha) * filt_deriv_y_;
    } else {
        has_prev_error_ = true;
        filt_deriv_x_ = 0.0f;
        filt_deriv_y_ = 0.0f;
    }
    prev_err_x_m_ = err_fwd_m;
    prev_err_y_m_ = err_right_m;

    // Require consecutive confirmed detections before descending or actuating
    if (confirmed_frames_ < cfg_.required_confirm_frames) {
        cmd.base_score = 0.0f;
        return cmd;
    }

    const float pd_x = cfg_.kp_xy * err_fwd_m + cfg_.kd_xy * filt_deriv_x_;
    const float pd_y = cfg_.kp_xy * err_right_m + cfg_.kd_xy * filt_deriv_y_;

    // Conditional anti-windup wind disturbance integral estimation
    const float unsat_x = pd_x + wind_int_x_;
    const float unsat_y = pd_y + wind_int_y_;
    if (!(std::abs(unsat_x) > cfg_.max_horiz_speed_mps && (unsat_x * err_fwd_m > 0.0f))) {
        wind_int_x_ = clamp_sym(
            wind_int_x_ + cfg_.ki_wind * err_fwd_m * dt, cfg_.wind_integral_limit_mps);
    }
    if (!(std::abs(unsat_y) > cfg_.max_horiz_speed_mps && (unsat_y * err_right_m > 0.0f))) {
        wind_int_y_ = clamp_sym(
            wind_int_y_ + cfg_.ki_wind * err_right_m * dt, cfg_.wind_integral_limit_mps);
    }

    cmd.base_score = cfg_.base_score;
    cmd.vx_mps = clamp_sym(pd_x + wind_int_x_, cfg_.max_horiz_speed_mps);
    cmd.vy_mps = clamp_sym(pd_y + wind_int_y_, cfg_.max_horiz_speed_mps);

    const float horiz_err_m = std::hypot(err_fwd_m, err_right_m);
    aligned_ = (horiz_err_m <= cfg_.align_radius_m);

    if (horiz_err_m > cfg_.hold_descent_radius_m) {
        cmd.vz_mps = 0.0f;
    } else if (altitude_agl_m <= 1.2f) {
        cmd.vz_mps = cfg_.slow_descent_rate_mps;
    } else {
        cmd.vz_mps = cfg_.descent_rate_mps;
    }

    if (aligned_ && altitude_agl_m <= cfg_.payload_actuate_alt_m &&
        active_mode != ModuleMode::None) {
        PayloadActuatorMask mask = default_mask_for_mode(active_mode);
        if (profile_mgr != nullptr && profile_mgr->active_mode() == active_mode) {
            mask = profile_mgr->active_profile().allowed_actuator_mask();
        }
        if (mask != kActuatorNone) {
            cmd.request_payload_actuate = true;
            cmd.requested_actuator_mask = mask;
            cmd.vz_mps = 0.0f;
        }
    }

    return cmd;
}

}  // namespace gokay
