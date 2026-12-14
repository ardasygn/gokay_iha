#include "gokay/collision_avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {
namespace {

float clamp01(float v) noexcept {
    return std::max(0.0f, std::min(1.0f, v));
}

}  // namespace

CollisionAvoidanceController::CollisionAvoidanceController(CollisionAvoidanceConfig cfg) noexcept
    : cfg_(cfg) {}

void CollisionAvoidanceController::reset() noexcept {
    engaged_ = false;
    latched_escape_sign_ = 0.0f;
}

AlgorithmCommand CollisionAvoidanceController::evaluate(const LidarScan& scan,
                                                        float altitude_agl_m,
                                                        float throttle_pct,
                                                        float current_vx_mps,
                                                        float current_vy_mps,
                                                        uint64_t now_ns) noexcept {
    AlgorithmCommand cmd{};
    cmd.timestamp_ns = now_ns;
    cmd.source_capture_ns = scan.timestamp_ns;
    cmd.source = AlgorithmSourceId::CollisionAvoidance;
    cmd.dynamic_multiplier = 1.0f;
    cmd.braking_damping_factor = 1.0f;

    // Ground inhibit: never lock takeoff while on ground or below min throttle
    if (altitude_agl_m < cfg_.ground_inhibit_alt_m || throttle_pct < cfg_.min_throttle_pct) {
        reset();
        cmd.base_score = 0.0f;
        return cmd;
    }

    if (scan.valid == 0U || scan.min_dist_mm <= 0) {
        reset();
        cmd.base_score = 0.0f;
        return cmd;
    }

    const float ox_m = static_cast<float>(scan.obs_x_mm) * 0.001f;
    const float oy_m = static_cast<float>(scan.obs_y_mm) * 0.001f;
    const float min_dist_m = static_cast<float>(scan.min_dist_mm) * 0.001f;
    const float vec_norm_m = std::hypot(ox_m, oy_m);

    float ux = 1.0f;
    float uy = 0.0f;
    float dist_m = min_dist_m;
    if (vec_norm_m > 1e-4f) {
        ux = ox_m / vec_norm_m;
        uy = oy_m / vec_norm_m;
        dist_m = std::min(min_dist_m, vec_norm_m);
    }

    const float release_dist = cfg_.caution_distance_m + cfg_.clear_hysteresis_m;
    if (engaged_) {
        if (dist_m > release_dist) {
            reset();
            cmd.base_score = 0.0f;
            return cmd;
        }
    } else {
        if (dist_m > cfg_.caution_distance_m) {
            cmd.base_score = 0.0f;
            return cmd;
        }
        engaged_ = true;
        // Latch escape side away from obstacle lateral offset (left if obs is at >= 0 right)
        latched_escape_sign_ = (uy >= 0.0f) ? -1.0f : 1.0f;
    }

    const float span = std::max(0.01f, cfg_.caution_distance_m - cfg_.stop_distance_m);
    const float urgency = (dist_m <= cfg_.stop_distance_m)
                              ? 1.0f
                              : clamp01((cfg_.caution_distance_m - dist_m) / span);
    const float braking = (dist_m <= cfg_.stop_distance_m)
                              ? 0.0f
                              : clamp01((dist_m - cfg_.stop_distance_m) / span);

    // Dynamic priority ramps smoothly from base_score_min (80) to base_score_max (100)
    const float target_score =
        cfg_.base_score_min + (cfg_.base_score_max - cfg_.base_score_min) * urgency;
    cmd.base_score = cfg_.base_score_min;
    cmd.dynamic_multiplier = (cfg_.base_score_min > 0.0f)
                                 ? (target_score / cfg_.base_score_min)
                                 : 1.0f;
    cmd.braking_damping_factor = braking;

    // Radial repulsion away from obstacle + latched perpendicular bypass vector
    const float rad_vx = -ux;
    const float rad_vy = -uy;
    const float tang_vx = -uy * latched_escape_sign_;
    const float tang_vy = ux * latched_escape_sign_;

    const float closing_speed = current_vx_mps * ux + current_vy_mps * uy;
    float vx_out = 0.0f;
    float vy_out = 0.0f;

    if (dist_m <= cfg_.stop_distance_m) {
        // Hard stop/retreat boundary: braking_damping_factor == 0.0 cancels competing
        // forward sources in CommandArbiter while CA emits a bounded safe retreat vector
        // away from the obstacle (preserved by CommandArbiter and clamped below).
        const float retreat_gain =
            cfg_.max_escape_speed_mps * (0.75f + 0.25f * urgency);
        vx_out = rad_vx * retreat_gain + tang_vx * 0.35f * cfg_.max_escape_speed_mps;
        vy_out = rad_vy * retreat_gain + tang_vy * 0.35f * cfg_.max_escape_speed_mps;
    } else {
        // Blend radial braking and lateral bypass depending on proximity and closing rate
        const float radial_w =
            0.35f + 0.65f * urgency + (closing_speed > 0.2f ? 0.25f * urgency : 0.0f);
        const float tang_w = (std::abs(uy) > 0.001f || ox_m > -0.2f) ? (0.65f + 0.35f * urgency) : 0.0f;
        const float speed = cfg_.max_escape_speed_mps * (0.45f + 0.55f * urgency);
        vx_out = (rad_vx * radial_w + tang_vx * tang_w) * speed;
        vy_out = (rad_vy * radial_w + tang_vy * tang_w) * speed;
    }

    const float out_mag = std::hypot(vx_out, vy_out);
    if (out_mag > cfg_.max_escape_speed_mps && out_mag > 1e-6f) {
        const float scale = cfg_.max_escape_speed_mps / out_mag;
        vx_out *= scale;
        vy_out *= scale;
    }

    cmd.vx_mps = vx_out;
    cmd.vy_mps = vy_out;
    cmd.vz_mps = 0.0f;
    cmd.yaw_rate_dps = 0.0f;
    return cmd;
}

}  // namespace gokay
