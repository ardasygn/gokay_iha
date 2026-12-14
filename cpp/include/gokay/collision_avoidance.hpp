#pragma once

#include "gokay/density_filter.hpp"
#include "gokay/types.hpp"

#include <cstdint>

namespace gokay {

struct CollisionAvoidanceConfig {
    float stop_distance_m{1.0f};
    float caution_distance_m{4.0f};
    float clear_hysteresis_m{0.35f};
    float ground_inhibit_alt_m{0.50f};
    float min_throttle_pct{10.0f};
    float max_escape_speed_mps{3.0f};
    float base_score_min{80.0f};
    float base_score_max{100.0f};
};

/**
 * Core 3 C++20 Dynamic-Priority Collision Avoidance Controller (Issue #10).
 * Uses OBSTACLE_DISTANCE / LidarScan obstacle vector (obs_x_mm, obs_y_mm, min_dist_mm)
 * with latched lateral escape direction, 1.0 m hard stop/retreat boundary, ground inhibit,
 * dynamic priority ramp 80 -> 100, and braking_damping_factor 1.0 -> 0.0.
 *
 * Braking vs retreat contract (coordinated with CommandArbiter):
 * - braking_damping_factor damps competing forward-motion sources (Nav/Pilot/Landing).
 * - Inside stop_distance_m, braking_damping_factor = 0.0 fully cancels competing forward
 *   commands while CommandArbiter preserves CA's own bounded retreat vector (clamped to
 *   max_escape_speed_mps) so the vehicle actively retreats instead of freezing at 0 m/s.
 */
class CollisionAvoidanceController {
public:
    explicit CollisionAvoidanceController(CollisionAvoidanceConfig cfg = {}) noexcept;

    void reset() noexcept;

    [[nodiscard]] AlgorithmCommand evaluate(const LidarScan& scan,
                                            float altitude_agl_m,
                                            float throttle_pct,
                                            float current_vx_mps,
                                            float current_vy_mps,
                                            uint64_t now_ns) noexcept;

    [[nodiscard]] bool is_engaged() const noexcept { return engaged_; }
    [[nodiscard]] float latched_escape_sign() const noexcept { return latched_escape_sign_; }

private:
    CollisionAvoidanceConfig cfg_{};
    bool engaged_{false};
    float latched_escape_sign_{0.0f};
};

}  // namespace gokay
