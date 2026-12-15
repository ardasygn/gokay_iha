#include "gokay/collision_avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {
namespace {

constexpr float kPi = 3.14159265358979323846f;

float clamp01(float v) noexcept {
    return std::max(0.0f, std::min(1.0f, v));
}

float wrap_angle_pi(float a) noexcept {
    while (a > kPi) {
        a -= 2.0f * kPi;
    }
    while (a < -kPi) {
        a += 2.0f * kPi;
    }
    return a;
}

float obstacle_weight(float d_m, float stop_m, float caution_m) noexcept {
    if (d_m <= 0.0f || d_m >= caution_m) {
        return 0.0f;
    }
    const float span = std::max(0.05f, caution_m - stop_m);
    if (d_m <= stop_m) {
        const float inner = clamp01((stop_m - d_m) / std::max(0.10f, stop_m));
        return 1.0f + inner;
    }
    return clamp01((caution_m - d_m) / span);
}

void project_velocity_out_of_cone(float& vx, float& vy, float ux, float uy, float vmax) noexcept {
    const float closing = vx * ux + vy * uy;
    if (closing > vmax) {
        const float excess = closing - std::max(0.0f, vmax);
        vx -= excess * ux;
        vy -= excess * uy;
    }
}

void compute_widest_free_gap(const ObstacleSectorArray& sectors,
                             float caution_m,
                             float required_width_m,
                             float ref_dist_m,
                             bool& out_valid,
                             float& out_vx,
                             float& out_vy) noexcept {
    out_valid = false;
    out_vx = 0.0f;
    out_vy = 0.0f;

    const std::size_t n = std::min(sectors.count, ObstacleSectorArray::kMaxSectors);
    if (n < 3U) {
        return;
    }

    std::array<bool, ObstacleSectorArray::kMaxSectors> is_free{};
    std::size_t free_count = 0U;
    for (std::size_t i = 0U; i < n; ++i) {
        const float d = sectors.distances_m[i];
        const bool free = (d <= 0.0f) || (d >= sectors.max_range_m) || (d >= caution_m);
        is_free[i] = free;
        if (free) {
            ++free_count;
        }
    }

    if (free_count == 0U || free_count == n) {
        return;
    }

    const float sector_arc = (2.0f * kPi) / static_cast<float>(n);
    std::size_t best_len = 0U;
    std::size_t best_start = 0U;
    float best_score = -1.0f;

    // Circular scan across 2*n so wrap-around gaps are measured intact.
    std::size_t run_start = 0U;
    std::size_t run_len = 0U;
    bool prev_free = false;
    for (std::size_t k = 0U; k < 2U * n; ++k) {
        const std::size_t idx = k % n;
        if (is_free[idx]) {
            if (!prev_free) {
                run_start = idx;
                run_len = 1U;
            } else {
                ++run_len;
            }
            if (run_len > n) {
                run_len = n;
            }
            prev_free = true;
            const float arc_rad = std::min(kPi, static_cast<float>(run_len) * sector_arc);
            const float chord_m = 2.0f * std::max(1.0f, ref_dist_m) * std::sin(0.5f * arc_rad);
            const float passable_bonus = (chord_m >= required_width_m) ? 100.0f : 0.0f;
            const float score = passable_bonus + chord_m + 0.01f * static_cast<float>(run_len);
            if (score > best_score && run_len > best_len) {
                best_score = score;
                best_len = run_len;
                best_start = run_start;
            }
        } else {
            prev_free = false;
            run_len = 0U;
        }
    }

    if (best_len == 0U) {
        return;
    }

    // Average unit vectors inside the widest free gap so wrapped angles average cleanly.
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    for (std::size_t step = 0U; step < best_len; ++step) {
        const std::size_t idx = (best_start + step) % n;
        sum_x += std::cos(sectors.azimuth_rad[idx]);
        sum_y += std::sin(sectors.azimuth_rad[idx]);
    }
    const float norm = std::hypot(sum_x, sum_y);
    if (norm > 1e-4f) {
        out_vx = sum_x / norm;
        out_vy = sum_y / norm;
        out_valid = true;
    }
}

}  // namespace

ObstacleSectorArray obstacle_sectors_from_mavlink(const gokay_mav_obstacle_distance_t& msg,
                                                  uint64_t now_ns) noexcept {
    ObstacleSectorArray out{};
    out.timestamp_ns = now_ns;
    out.count = ObstacleSectorArray::kMaxSectors;
    out.max_range_m =
        (msg.max_distance_cm > 0U && msg.max_distance_cm < 65535U)
            ? static_cast<float>(msg.max_distance_cm) * 0.01f
            : 40.0f;

    const float inc_deg = (msg.increment_f > 0.1f)
                              ? msg.increment_f
                              : ((msg.increment > 0U) ? static_cast<float>(msg.increment) : 5.0f);
    const float min_cm_f = static_cast<float>(msg.min_distance_cm);
    bool any_valid = false;

    for (std::size_t i = 0U; i < ObstacleSectorArray::kMaxSectors; ++i) {
        const float az_deg = msg.angle_offset + static_cast<float>(i) * inc_deg;
        out.azimuth_rad[i] = wrap_angle_pi(az_deg * (kPi / 180.0f));
        out.obstacle_ids[i] = -1;

        const uint16_t raw = msg.distances[i];
        if (raw < 65535U && raw > 0U &&
            static_cast<float>(raw) >= min_cm_f &&
            (msg.max_distance_cm == 0U || raw <= msg.max_distance_cm)) {
            out.distances_m[i] = static_cast<float>(raw) * 0.01f;
            any_valid = true;
        } else {
            out.distances_m[i] = out.max_range_m + 1.0f;
        }
    }
    out.valid = any_valid;
    return out;
}

CollisionAvoidanceController::CollisionAvoidanceController(CollisionAvoidanceConfig cfg) noexcept
    : cfg_(cfg),
      last_effective_stop_m_(cfg.stop_distance_m),
      last_effective_caution_m_(cfg.caution_distance_m) {}

void CollisionAvoidanceController::clear_engagement_latch() noexcept {
    engaged_ = false;
    latched_escape_sign_ = 0.0f;
    latched_obs_id_ = -1;
    latched_obs_az_rad_ = 0.0f;
    latch_ts_ns_ = 0ULL;
}

void CollisionAvoidanceController::reset() noexcept {
    clear_engagement_latch();
    last_net_rep_x_ = 0.0f;
    last_net_rep_y_ = 0.0f;
    last_gap_valid_ = false;
    last_gap_vx_ = 0.0f;
    last_gap_vy_ = 0.0f;
    active_speed_tier_ = ThreatSpeedTier::Low;
    tracked_approach_speed_mps_ = 0.0f;
    last_eval_ts_ns_ = 0ULL;
    last_effective_stop_m_ = cfg_.stop_distance_m;
    last_effective_caution_m_ = cfg_.caution_distance_m;
}

float CollisionAvoidanceController::max_closing_speed_mps(float dist_m, float stop_dist_m) const noexcept {
    const float margin = dist_m - stop_dist_m;
    if (margin <= 0.0f) {
        return 0.0f;
    }
    const float a_fren = std::max(0.25f, cfg_.a_fren_mps2);
    return std::sqrt(2.0f * a_fren * margin);
}

float CollisionAvoidanceController::max_closing_speed_mps(float dist_m) const noexcept {
    return max_closing_speed_mps(dist_m, cfg_.stop_distance_m);
}

void CollisionAvoidanceController::limit_velocity_toward_obstacles(
    float& vx_mps,
    float& vy_mps,
    const LidarScan& scan,
    const ObstacleSectorArray* sectors) const noexcept {
    if (!cfg_.enable_speed_limiter) {
        return;
    }
    const float max_scale = std::max({1.0f,
                                      cfg_.low_speed_dist_scale,
                                      cfg_.medium_speed_dist_scale,
                                      cfg_.high_speed_dist_scale});
    const float horizon = std::max(cfg_.caution_distance_m * max_scale, cfg_.speed_limit_horizon_m);
    const float eff_stop = cfg_.enable_speed_scaled_envelope
                               ? std::max(cfg_.stop_distance_m, last_effective_stop_m_)
                               : cfg_.stop_distance_m;

    if (sectors != nullptr && sectors->valid && sectors->count > 0U) {
        const std::size_t n = std::min(sectors->count, ObstacleSectorArray::kMaxSectors);
        // Two passes ensure simultaneous constraints across multiple nearby obstacles converge cleanly.
        for (int pass = 0; pass < 2; ++pass) {
            for (std::size_t i = 0U; i < n; ++i) {
                const float d = sectors->distances_m[i];
                if (d <= 0.0f || d >= sectors->max_range_m || d > horizon) {
                    continue;
                }
                const float ux = std::cos(sectors->azimuth_rad[i]);
                const float uy = std::sin(sectors->azimuth_rad[i]);
                project_velocity_out_of_cone(vx_mps, vy_mps, ux, uy, max_closing_speed_mps(d, eff_stop));
            }
        }
        return;
    }

    if (scan.valid != 0U && scan.min_dist_mm > 0) {
        const float ox_m = static_cast<float>(scan.obs_x_mm) / 1000.0f;
        const float oy_m = static_cast<float>(scan.obs_y_mm) / 1000.0f;
        const float min_d = static_cast<float>(scan.min_dist_mm) / 1000.0f;
        const float norm_m = std::hypot(ox_m, oy_m);
        if (norm_m > 1e-4f) {
            const float d = std::min(min_d, norm_m);
            if (d <= horizon) {
                project_velocity_out_of_cone(
                    vx_mps, vy_mps, ox_m / norm_m, oy_m / norm_m, max_closing_speed_mps(d, eff_stop));
            }
        }
    }
}

AlgorithmCommand CollisionAvoidanceController::evaluate(const LidarScan& scan,
                                                        float altitude_agl_m,
                                                        float throttle_pct,
                                                        float current_vx_mps,
                                                        float current_vy_mps,
                                                        uint64_t now_ns) noexcept {
    return evaluate(scan, nullptr, altitude_agl_m, throttle_pct, current_vx_mps, current_vy_mps, now_ns);
}

AlgorithmCommand CollisionAvoidanceController::evaluate(const LidarScan& scan,
                                                        const ObstacleSectorArray* sectors,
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
    last_net_rep_x_ = 0.0f;
    last_net_rep_y_ = 0.0f;
    last_gap_valid_ = false;
    last_gap_vx_ = 0.0f;
    last_gap_vy_ = 0.0f;

    // Ground inhibit: never lock takeoff while on ground or below min throttle
    if (altitude_agl_m < cfg_.ground_inhibit_alt_m || throttle_pct < cfg_.min_throttle_pct) {
        reset();
        cmd.base_score = 0.0f;
        return cmd;
    }

    const bool use_sectors = (sectors != nullptr && sectors->valid && sectors->count > 0U);
    if (!use_sectors && (scan.valid == 0U || scan.min_dist_mm <= 0)) {
        reset();
        cmd.base_score = 0.0f;
        return cmd;
    }

    float ux = 1.0f;
    float uy = 0.0f;
    float dist_m = 999.0f;
    float nearest_az = 0.0f;
    int32_t nearest_id = -1;
    float rep_x = 0.0f;
    float rep_y = 0.0f;
    bool has_rep_sum = false;
    float raw_approach_speed = 0.0f;

    const float max_scale = std::max({1.0f,
                                      cfg_.low_speed_dist_scale,
                                      cfg_.medium_speed_dist_scale,
                                      cfg_.high_speed_dist_scale});
    const float max_detect_m = cfg_.caution_distance_m * max_scale + cfg_.clear_hysteresis_m;

    // Pass 1: find nearest obstacle geometry and worst-case positive closing speed toward any threat within horizon.
    if (use_sectors) {
        const std::size_t n = std::min(sectors->count, ObstacleSectorArray::kMaxSectors);
        for (std::size_t i = 0U; i < n; ++i) {
            const float d = sectors->distances_m[i];
            if (d <= 0.0f || d >= sectors->max_range_m) {
                continue;
            }
            const float az = sectors->azimuth_rad[i];
            const float c_az = std::cos(az);
            const float s_az = std::sin(az);
            if (d < dist_m) {
                dist_m = d;
                ux = c_az;
                uy = s_az;
                nearest_az = az;
                nearest_id = sectors->obstacle_ids[i];
            }
            if (d <= max_detect_m) {
                const float closing_i = current_vx_mps * c_az + current_vy_mps * s_az;
                if (closing_i > raw_approach_speed) {
                    raw_approach_speed = closing_i;
                }
            }
        }
    } else {
        const float ox_m = static_cast<float>(scan.obs_x_mm) / 1000.0f;
        const float oy_m = static_cast<float>(scan.obs_y_mm) / 1000.0f;
        const float min_dist_m = static_cast<float>(scan.min_dist_mm) / 1000.0f;
        const float vec_norm_m = std::hypot(ox_m, oy_m);

        dist_m = min_dist_m;
        if (vec_norm_m > 1e-4f) {
            ux = ox_m / vec_norm_m;
            uy = oy_m / vec_norm_m;
            dist_m = std::min(min_dist_m, vec_norm_m);
            nearest_az = std::atan2(uy, ux);
        }
        raw_approach_speed = std::max(0.0f, current_vx_mps * ux + current_vy_mps * uy);
    }

    // Speed-tier classification with asymmetric peak-hold decay & hysteresis so braking does not chatter.
    if (!cfg_.enable_speed_scaled_envelope) {
        tracked_approach_speed_mps_ = raw_approach_speed;
        active_speed_tier_ = ThreatSpeedTier::Low;
    } else {
        if (last_eval_ts_ns_ == 0ULL || now_ns <= last_eval_ts_ns_ ||
            (now_ns - last_eval_ts_ns_) > 1'000'000'000ULL) {
            tracked_approach_speed_mps_ = raw_approach_speed;
        } else if (raw_approach_speed >= tracked_approach_speed_mps_) {
            tracked_approach_speed_mps_ = raw_approach_speed;
        } else {
            const float dt_s = static_cast<float>(now_ns - last_eval_ts_ns_) * 1e-9f;
            const float decay = std::max(0.1f, cfg_.speed_tier_decay_mps2) * dt_s;
            tracked_approach_speed_mps_ = std::max(raw_approach_speed, tracked_approach_speed_mps_ - decay);
        }
        last_eval_ts_ns_ = now_ns;

        const float med_up = cfg_.medium_speed_threshold_mps;
        const float high_up = std::max(med_up + 0.1f, cfg_.high_speed_threshold_mps);
        const float hyst = std::max(0.0f, cfg_.speed_tier_hysteresis_mps);
        const float med_dn = std::max(0.0f, med_up - hyst);
        const float high_dn = std::max(med_up, high_up - hyst);

        if (active_speed_tier_ == ThreatSpeedTier::High) {
            if (tracked_approach_speed_mps_ < med_dn) {
                active_speed_tier_ = ThreatSpeedTier::Low;
            } else if (tracked_approach_speed_mps_ < high_dn) {
                active_speed_tier_ = ThreatSpeedTier::Medium;
            }
        } else if (active_speed_tier_ == ThreatSpeedTier::Medium) {
            if (tracked_approach_speed_mps_ >= high_up) {
                active_speed_tier_ = ThreatSpeedTier::High;
            } else if (tracked_approach_speed_mps_ < med_dn) {
                active_speed_tier_ = ThreatSpeedTier::Low;
            }
        } else {
            if (tracked_approach_speed_mps_ >= high_up) {
                active_speed_tier_ = ThreatSpeedTier::High;
            } else if (tracked_approach_speed_mps_ >= med_up) {
                active_speed_tier_ = ThreatSpeedTier::Medium;
            }
        }
    }

    float dist_scale = cfg_.low_speed_dist_scale;
    if (!cfg_.enable_speed_scaled_envelope) {
        dist_scale = 1.0f;
    } else if (active_speed_tier_ == ThreatSpeedTier::High) {
        dist_scale = cfg_.high_speed_dist_scale;
    } else if (active_speed_tier_ == ThreatSpeedTier::Medium) {
        dist_scale = cfg_.medium_speed_dist_scale;
    }
    dist_scale = std::max(0.5f, dist_scale);

    const float eff_stop_m = cfg_.stop_distance_m * dist_scale;
    const float eff_caution_m = std::max(eff_stop_m + 0.25f, cfg_.caution_distance_m * dist_scale);
    last_effective_stop_m_ = eff_stop_m;
    last_effective_caution_m_ = eff_caution_m;

    // Pass 2: multi-obstacle weighted repulsion & widest passable corridor gap under active envelope.
    if (use_sectors) {
        const std::size_t n = std::min(sectors->count, ObstacleSectorArray::kMaxSectors);
        std::size_t active_sectors = 0U;
        for (std::size_t i = 0U; i < n; ++i) {
            const float d = sectors->distances_m[i];
            if (d <= 0.0f || d >= sectors->max_range_m) {
                continue;
            }
            const float w = obstacle_weight(d, eff_stop_m, eff_caution_m);
            if (w > 0.0f) {
                const float az = sectors->azimuth_rad[i];
                rep_x += -std::cos(az) * w;
                rep_y += -std::sin(az) * w;
                ++active_sectors;
            }
        }

        if (active_sectors == 0U && dist_m > eff_caution_m + cfg_.clear_hysteresis_m) {
            clear_engagement_latch();
            cmd.base_score = 0.0f;
            return cmd;
        }
        has_rep_sum = (active_sectors > 0U);
        last_net_rep_x_ = rep_x;
        last_net_rep_y_ = rep_y;

        // Keep physical passability requirement based on airframe geometry, not scaled stop distance.
        const float req_gap_m = cfg_.vehicle_width_m + 2.0f * cfg_.stop_distance_m;
        const float ref_d = std::max(eff_caution_m, dist_m + 1.0f);
        compute_widest_free_gap(
            *sectors, eff_caution_m, req_gap_m, ref_d, last_gap_valid_, last_gap_vx_, last_gap_vy_);
    } else {
        const float w = obstacle_weight(dist_m, eff_stop_m, eff_caution_m);
        rep_x = -ux * w;
        rep_y = -uy * w;
        last_net_rep_x_ = rep_x;
        last_net_rep_y_ = rep_y;
    }

    const float release_dist = eff_caution_m + cfg_.clear_hysteresis_m;
    const float angle_thresh_rad = cfg_.escape_angle_change_deg * (kPi / 180.0f);
    const uint64_t refresh_period_ns =
        static_cast<uint64_t>(std::max(1.0f, cfg_.escape_latch_refresh_ms) * 1'000'000.0f);

    if (engaged_) {
        if (dist_m > release_dist) {
            clear_engagement_latch();
            cmd.base_score = 0.0f;
            return cmd;
        }
    } else {
        if (dist_m > eff_caution_m) {
            cmd.base_score = 0.0f;
            return cmd;
        }
        engaged_ = true;
    }

    const bool id_changed = (nearest_id >= 0 && latched_obs_id_ >= 0 && nearest_id != latched_obs_id_);
    const bool angle_changed =
        (std::abs(wrap_angle_pi(nearest_az - latched_obs_az_rad_)) >= angle_thresh_rad);
    const bool timer_expired =
        (latch_ts_ns_ == 0ULL) || (now_ns >= latch_ts_ns_ && (now_ns - latch_ts_ns_) >= refresh_period_ns);

    if (latched_escape_sign_ == 0.0f || id_changed || angle_changed || timer_expired) {
        const float rep_norm = std::hypot(rep_x, rep_y);
        const float gap_dot_obs = last_gap_valid_ ? (last_gap_vx_ * ux + last_gap_vy_ * uy) : -1.0f;
        if (last_gap_valid_ && gap_dot_obs > -0.35f) {
            // Forward/lateral corridor gap: align bypass tangent with passable free corridor.
            const float dot_pos_tang = (-uy * last_gap_vx_) + (ux * last_gap_vy_);
            if (std::abs(dot_pos_tang) > 1e-2f) {
                latched_escape_sign_ = (dot_pos_tang >= 0.0f) ? 1.0f : -1.0f;
            } else {
                latched_escape_sign_ = (uy >= 0.0f) ? -1.0f : 1.0f;
            }
        } else if (has_rep_sum && rep_norm > 1e-4f && std::abs(rep_y) > 0.02f) {
            // Multi-obstacle net lateral push points away from dominant obstruction.
            latched_escape_sign_ = (rep_y >= 0.0f) ? 1.0f : -1.0f;
        } else {
            latched_escape_sign_ = (uy >= 0.0f) ? -1.0f : 1.0f;
        }
        latched_obs_id_ = nearest_id;
        latched_obs_az_rad_ = nearest_az;
        latch_ts_ns_ = now_ns;
    } else if (nearest_id >= 0 && latched_obs_id_ < 0) {
        latched_obs_id_ = nearest_id;
    }

    const float span = std::max(0.01f, eff_caution_m - eff_stop_m);
    const float urgency = (dist_m <= eff_stop_m)
                              ? 1.0f
                              : clamp01((eff_caution_m - dist_m) / span);
    const float braking = (dist_m <= eff_stop_m)
                              ? 0.0f
                              : clamp01((dist_m - eff_stop_m) / span);

    // Dynamic priority ramps smoothly from base_score_min (80) to base_score_max (100)
    const float target_score =
        cfg_.base_score_min + (cfg_.base_score_max - cfg_.base_score_min) * urgency;
    cmd.base_score = cfg_.base_score_min;
    cmd.dynamic_multiplier = (cfg_.base_score_min > 0.0f)
                                 ? (target_score / cfg_.base_score_min)
                                 : 1.0f;
    cmd.braking_damping_factor = braking;

    float rad_vx = -ux;
    float rad_vy = -uy;
    const float tang_vx = -uy * latched_escape_sign_;
    const float tang_vy = ux * latched_escape_sign_;

    float bypass_vx = tang_vx;
    float bypass_vy = tang_vy;
    const float rep_norm = std::hypot(rep_x, rep_y);
    if (use_sectors && has_rep_sum && rep_norm > 1e-4f) {
        const float rep_ux = rep_x / rep_norm;
        const float rep_uy = rep_y / rep_norm;
        // Blend direct multi-obstacle repulsion with nearest-obstacle radial vector
        rad_vx = 0.70f * rep_ux + 0.30f * (-ux);
        rad_vy = 0.70f * rep_uy + 0.30f * (-uy);
        const float rn = std::hypot(rad_vx, rad_vy);
        if (rn > 1e-4f) {
            rad_vx /= rn;
            rad_vy /= rn;
        }
        if (last_gap_valid_) {
            bypass_vx = 0.65f * last_gap_vx_ + 0.35f * tang_vx;
            bypass_vy = 0.65f * last_gap_vy_ + 0.35f * tang_vy;
            const float bn = std::hypot(bypass_vx, bypass_vy);
            if (bn > 1e-4f) {
                bypass_vx /= bn;
                bypass_vy /= bn;
            }
        }
    }

    const float closing_speed = current_vx_mps * ux + current_vy_mps * uy;
    const bool low_speed_gentle =
        cfg_.enable_speed_scaled_envelope && (active_speed_tier_ == ThreatSpeedTier::Low);
    const float low_caution_cap =
        std::min(cfg_.max_escape_speed_mps, std::max(0.20f, cfg_.low_speed_caution_escape_max_mps));
    const float low_stop_cap =
        std::min(cfg_.max_escape_speed_mps, std::max(0.20f, cfg_.low_speed_stop_escape_max_mps));
    float vx_out = 0.0f;
    float vy_out = 0.0f;

    if (dist_m <= eff_stop_m) {
        if (low_speed_gentle) {
            const float penetration = clamp01((eff_stop_m - dist_m) / std::max(0.10f, eff_stop_m));
            const float gentle_spd = low_stop_cap * (0.60f + 0.40f * penetration);
            const float dir_x = rad_vx + 0.35f * bypass_vx;
            const float dir_y = rad_vy + 0.35f * bypass_vy;
            const float dir_norm = std::hypot(dir_x, dir_y);
            if (dir_norm > 1e-4f) {
                vx_out = (dir_x / dir_norm) * gentle_spd;
                vy_out = (dir_y / dir_norm) * gentle_spd;
            }
        } else {
            const float retreat_gain =
                cfg_.max_escape_speed_mps * (0.75f + 0.25f * urgency);
            vx_out = rad_vx * retreat_gain + bypass_vx * 0.35f * cfg_.max_escape_speed_mps;
            vy_out = rad_vy * retreat_gain + bypass_vy * 0.35f * cfg_.max_escape_speed_mps;
        }
    } else {
        const float radial_w =
            0.35f + 0.65f * urgency + (closing_speed > 0.2f ? 0.25f * urgency : 0.0f);
        const float tang_w =
            (use_sectors || std::abs(uy) > 0.001f || ux > -0.2f)
                ? (0.65f + 0.35f * urgency)
                : 0.0f;
        if (low_speed_gentle) {
            const float gentle_spd = low_caution_cap * (0.40f + 0.60f * urgency);
            const float dir_x = rad_vx * radial_w + bypass_vx * tang_w;
            const float dir_y = rad_vy * radial_w + bypass_vy * tang_w;
            const float dir_norm = std::hypot(dir_x, dir_y);
            if (dir_norm > 1e-4f) {
                vx_out = (dir_x / dir_norm) * gentle_spd;
                vy_out = (dir_y / dir_norm) * gentle_spd;
            }
        } else {
            const float speed = cfg_.max_escape_speed_mps * (0.45f + 0.55f * urgency);
            vx_out = (rad_vx * radial_w + bypass_vx * tang_w) * speed;
            vy_out = (rad_vy * radial_w + bypass_vy * tang_w) * speed;
        }
    }

    const float mag_cap = low_speed_gentle
                              ? ((dist_m <= eff_stop_m) ? low_stop_cap : low_caution_cap)
                              : cfg_.max_escape_speed_mps;
    const float out_mag = std::hypot(vx_out, vy_out);
    if (out_mag > mag_cap && out_mag > 1e-6f) {
        const float scale = mag_cap / out_mag;
        vx_out *= scale;
        vy_out *= scale;
    }

    // Ensure CA's own escape vector never drives into another nearby tree sector.
    if (use_sectors && cfg_.enable_speed_limiter) {
        limit_velocity_toward_obstacles(vx_out, vy_out, scan, sectors);
    }

    cmd.vx_mps = vx_out;
    cmd.vy_mps = vy_out;
    cmd.vz_mps = 0.0f;  // Vertical escape disabled by default without upward sensor
    cmd.yaw_rate_dps = 0.0f;
    return cmd;
}

}  // namespace gokay
