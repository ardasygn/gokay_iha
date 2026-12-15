#pragma once

#include "gokay/density_filter.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <vector>

namespace gokay {

struct Waypoint2D {
    float north_m{0.0f};
    float east_m{0.0f};
    float alt_m{15.0f};
};

enum class CoveragePattern : uint8_t {
    Lawnmower = 0,
    Spiral = 1,
};

struct AutonomousNavConfig {
    float cruise_speed_mps{3.0f};
    float cruise_alt_m{15.0f};
    float swath_spacing_m{6.0f};
    float acceptance_radius_m{1.0f};
    float kp_pos{0.80f};
    float kp_alt{0.60f};
    float max_vz_mps{1.5f};
    float base_score{50.0f};
};

/**
 * Core 3 C++20 Systematic Area Coverage & Waypoint Navigator (Issue #10).
 * Supports Lawnmower and inward Spiral coverage path generation over arbitrary
 * non-self-intersecting 2D polygons, HOME coordinate latching, RTL leg, and replanning.
 */
class AutonomousNavigator {
public:
    explicit AutonomousNavigator(AutonomousNavConfig cfg = {}) noexcept;

    [[nodiscard]] static bool point_in_polygon(float north_m,
                                               float east_m,
                                               const std::vector<Waypoint2D>& polygon) noexcept;

    [[nodiscard]] static std::vector<Waypoint2D> generate_lawnmower_route(
        const std::vector<Waypoint2D>& polygon,
        float swath_spacing_m,
        float cruise_alt_m);

    [[nodiscard]] static std::vector<Waypoint2D> generate_spiral_route(
        const std::vector<Waypoint2D>& polygon,
        float swath_spacing_m,
        float cruise_alt_m);

    [[nodiscard]] static double compute_polygon_coverage_ratio(
        const std::vector<Waypoint2D>& polygon,
        const std::vector<Waypoint2D>& route,
        float sensor_radius_m,
        float grid_step_m = 0.5f);

    void set_home(float north_m, float east_m) noexcept;
    void set_route(std::vector<Waypoint2D> route);
    bool generate_coverage_mission(const std::vector<Waypoint2D>& polygon,
                                   CoveragePattern pattern,
                                   bool append_rtl = true);

    void replan_from_position(float north_m, float east_m) noexcept;
    void trigger_rtl() noexcept;
    void reset() noexcept;

    [[nodiscard]] AlgorithmCommand evaluate(float north_m,
                                            float east_m,
                                            float alt_m,
                                            float yaw_rad,
                                            uint64_t now_ns) noexcept;

    [[nodiscard]] bool is_route_complete() const noexcept { return route_complete_; }
    [[nodiscard]] bool has_current_waypoint() const noexcept { return !route_complete_ && wp_idx_ < route_.size(); }
    [[nodiscard]] Waypoint2D current_waypoint() const noexcept {
        return has_current_waypoint() ? route_[wp_idx_] : Waypoint2D{};
    }
    [[nodiscard]] bool home_latched() const noexcept { return home_latched_; }
    [[nodiscard]] Waypoint2D home_position() const noexcept { return home_; }
    [[nodiscard]] std::size_t waypoint_count() const noexcept { return route_.size(); }
    [[nodiscard]] std::size_t current_index() const noexcept { return wp_idx_; }
    [[nodiscard]] const std::vector<Waypoint2D>& route() const noexcept { return route_; }

private:
    AutonomousNavConfig cfg_{};
    std::vector<Waypoint2D> route_{};
    std::size_t wp_idx_{0U};
    Waypoint2D home_{};
    bool home_latched_{false};
    bool route_complete_{true};
    bool rtl_active_{false};
};

}  // namespace gokay
