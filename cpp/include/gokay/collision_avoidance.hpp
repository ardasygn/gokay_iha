#pragma once

#include "gokay/density_filter.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gokay {

enum class ThreatSpeedTier : uint8_t {
    Low = 0,
    Medium = 1,
    High = 2
};

struct CollisionAvoidanceConfig {
    float stop_distance_m{1.0f};
    float caution_distance_m{4.0f};
    float clear_hysteresis_m{0.35f};
    float ground_inhibit_alt_m{0.50f};
    float min_throttle_pct{10.0f};
    float max_escape_speed_mps{3.0f};
    float base_score_min{80.0f};
    float base_score_max{100.0f};

    // Multi-obstacle, corridor-gap & kinematic braking parameters
    // NOTE: NOT measured in sim or field; calibrate on real hardware bench/flight tests.
    float vehicle_width_m{1.20f};
    float a_fren_mps2{3.0f};
    float speed_limit_horizon_m{12.0f};
    float escape_latch_refresh_ms{400.0f};
    float escape_angle_change_deg{35.0f};
    bool enable_speed_limiter{true};
    bool enable_vertical_escape{false};  // Default OFF: no upward clearance sensor

    // Speed-adaptive threat envelope (1x Low / 2x Medium / 3x High) & low-speed gentle repulsion.
    // NOTE: Initial defaults, NOT measured or calibrated in Gazebo SITL or real field flight.
    bool enable_speed_scaled_envelope{true};
    float medium_speed_threshold_mps{2.0f};
    float high_speed_threshold_mps{4.5f};
    float speed_tier_hysteresis_mps{0.35f};
    float speed_tier_decay_mps2{2.0f};
    float low_speed_dist_scale{1.0f};
    float medium_speed_dist_scale{2.0f};
    float high_speed_dist_scale{3.0f};
    float low_speed_caution_escape_max_mps{0.85f};
    float low_speed_stop_escape_max_mps{1.15f};
};

/**
 * Fixed-size, zero-heap multi-sector obstacle scan (body FRD frame: 0 rad = +X fwd, +pi/2 = +Y right).
 * Sectors with distance_m <= 0 or distance_m >= max_range_m are treated as clear.
 */
struct ObstacleSectorArray {
    static constexpr std::size_t kMaxSectors = 72U;

    std::array<float, kMaxSectors> distances_m{};
    std::array<float, kMaxSectors> azimuth_rad{};
    std::array<int32_t, kMaxSectors> obstacle_ids{};
    float max_range_m{40.0f};
    std::size_t count{0U};
    uint64_t timestamp_ns{0ULL};
    bool valid{false};
};

[[nodiscard]] ObstacleSectorArray obstacle_sectors_from_mavlink(
    const gokay_mav_obstacle_distance_t& msg,
    uint64_t now_ns) noexcept;

/**
 * Core 3 C++20 Dynamic-Priority Collision Avoidance Controller (Issue #10 + Multi-Obstacle Fix).
 * - Uses multi-obstacle weighted repulsion sum across ObstacleSectorArray when available,
 *   preserving backward compatibility with single-vector LidarScan when sectors == nullptr.
 * - Dynamically refreshes escape latch on nearest obstacle ID change, angle shift, or period,
 *   selecting the widest passable corridor gap (>= vehicle_width_m + 2 * stop_distance_m).
 * - Enforces physical closing-speed envelope v_max = sqrt(2 * a_fren * max(0, d - d_stop)).
 * - Zero heap allocations, noexcept.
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

    [[nodiscard]] AlgorithmCommand evaluate(const LidarScan& scan,
                                            const ObstacleSectorArray* sectors,
                                            float altitude_agl_m,
                                            float throttle_pct,
                                            float current_vx_mps,
                                            float current_vy_mps,
                                            uint64_t now_ns) noexcept;

    [[nodiscard]] float max_closing_speed_mps(float dist_m) const noexcept;
    [[nodiscard]] float max_closing_speed_mps(float dist_m, float stop_dist_m) const noexcept;

    void limit_velocity_toward_obstacles(float& vx_mps,
                                         float& vy_mps,
                                         const LidarScan& scan,
                                         const ObstacleSectorArray* sectors = nullptr) const noexcept;

    [[nodiscard]] bool is_engaged() const noexcept { return engaged_; }
    [[nodiscard]] float latched_escape_sign() const noexcept { return latched_escape_sign_; }
    [[nodiscard]] float last_net_repulsion_x() const noexcept { return last_net_rep_x_; }
    [[nodiscard]] float last_net_repulsion_y() const noexcept { return last_net_rep_y_; }
    [[nodiscard]] bool last_gap_valid() const noexcept { return last_gap_valid_; }
    [[nodiscard]] float last_gap_dir_x() const noexcept { return last_gap_vx_; }
    [[nodiscard]] float last_gap_dir_y() const noexcept { return last_gap_vy_; }
    [[nodiscard]] int32_t last_nearest_obstacle_id() const noexcept { return latched_obs_id_; }
    [[nodiscard]] ThreatSpeedTier active_speed_tier() const noexcept { return active_speed_tier_; }
    [[nodiscard]] float last_effective_stop_m() const noexcept { return last_effective_stop_m_; }
    [[nodiscard]] float last_effective_caution_m() const noexcept { return last_effective_caution_m_; }
    [[nodiscard]] float last_approach_speed_mps() const noexcept { return tracked_approach_speed_mps_; }
    [[nodiscard]] const CollisionAvoidanceConfig& config() const noexcept { return cfg_; }

private:
    void clear_engagement_latch() noexcept;

    CollisionAvoidanceConfig cfg_{};
    bool engaged_{false};
    float latched_escape_sign_{0.0f};
    int32_t latched_obs_id_{-1};
    float latched_obs_az_rad_{0.0f};
    uint64_t latch_ts_ns_{0ULL};
    float last_net_rep_x_{0.0f};
    float last_net_rep_y_{0.0f};
    bool last_gap_valid_{false};
    float last_gap_vx_{0.0f};
    float last_gap_vy_{0.0f};
    ThreatSpeedTier active_speed_tier_{ThreatSpeedTier::Low};
    float tracked_approach_speed_mps_{0.0f};
    uint64_t last_eval_ts_ns_{0ULL};
    float last_effective_stop_m_{1.0f};
    float last_effective_caution_m_{4.0f};
};

}  // namespace gokay
