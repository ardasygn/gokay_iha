#include "gokay/autonomous_nav.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace gokay {
namespace {

float clamp_val(float v, float lo, float hi) noexcept {
    return std::max(lo, std::min(hi, v));
}

float point_to_segment_dist(float pn,
                            float pe,
                            const Waypoint2D& a,
                            const Waypoint2D& b) noexcept {
    const float dn = b.north_m - a.north_m;
    const float de = b.east_m - a.east_m;
    const float len_sq = dn * dn + de * de;
    if (len_sq <= 1e-8f) {
        return std::hypot(pn - a.north_m, pe - a.east_m);
    }
    const float t = clamp_val(((pn - a.north_m) * dn + (pe - a.east_m) * de) / len_sq, 0.0f, 1.0f);
    const float proj_n = a.north_m + t * dn;
    const float proj_e = a.east_m + t * de;
    return std::hypot(pn - proj_n, pe - proj_e);
}

std::vector<std::pair<float, float>> scanline_spans_east(const std::vector<Waypoint2D>& polygon,
                                                         float north_line) {
    std::vector<float> intersections;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0U; i < n; ++i) {
        const Waypoint2D& a = polygon[i];
        const Waypoint2D& b = polygon[(i + 1U) % n];
        if ((a.north_m <= north_line && b.north_m > north_line) ||
            (b.north_m <= north_line && a.north_m > north_line)) {
            const float t = (north_line - a.north_m) / (b.north_m - a.north_m);
            intersections.push_back(a.east_m + t * (b.east_m - a.east_m));
        }
    }
    std::sort(intersections.begin(), intersections.end());
    std::vector<std::pair<float, float>> spans;
    for (std::size_t i = 0U; i + 1U < intersections.size(); i += 2U) {
        spans.emplace_back(intersections[i], intersections[i + 1U]);
    }
    return spans;
}

std::vector<std::pair<float, float>> scanline_spans_north(const std::vector<Waypoint2D>& polygon,
                                                          float east_line) {
    std::vector<float> intersections;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0U; i < n; ++i) {
        const Waypoint2D& a = polygon[i];
        const Waypoint2D& b = polygon[(i + 1U) % n];
        if ((a.east_m <= east_line && b.east_m > east_line) ||
            (b.east_m <= east_line && a.east_m > east_line)) {
            const float t = (east_line - a.east_m) / (b.east_m - a.east_m);
            intersections.push_back(a.north_m + t * (b.north_m - a.north_m));
        }
    }
    std::sort(intersections.begin(), intersections.end());
    std::vector<std::pair<float, float>> spans;
    for (std::size_t i = 0U; i + 1U < intersections.size(); i += 2U) {
        spans.emplace_back(intersections[i], intersections[i + 1U]);
    }
    return spans;
}

}  // namespace

AutonomousNavigator::AutonomousNavigator(AutonomousNavConfig cfg) noexcept
    : cfg_(cfg) {}

bool AutonomousNavigator::point_in_polygon(float north_m,
                                           float east_m,
                                           const std::vector<Waypoint2D>& polygon) noexcept {
    if (polygon.size() < 3U) {
        return false;
    }
    bool inside = false;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0U, j = n - 1U; i < n; j = i++) {
        const float ni = polygon[i].north_m;
        const float ei = polygon[i].east_m;
        const float nj = polygon[j].north_m;
        const float ej = polygon[j].east_m;

        const bool straddles = ((ni > north_m) != (nj > north_m));
        if (straddles) {
            const float intersect_e = ei + ((north_m - ni) * (ej - ei)) / (nj - ni);
            if (east_m < intersect_e) {
                inside = !inside;
            }
        }
    }
    return inside;
}

std::vector<Waypoint2D> AutonomousNavigator::generate_lawnmower_route(
    const std::vector<Waypoint2D>& polygon,
    float swath_spacing_m,
    float cruise_alt_m) {
    if (polygon.size() < 3U) {
        return {};
    }
    const float spacing = std::max(0.5f, swath_spacing_m);

    float min_n = std::numeric_limits<float>::max();
    float max_n = std::numeric_limits<float>::lowest();
    for (const auto& pt : polygon) {
        min_n = std::min(min_n, pt.north_m);
        max_n = std::max(max_n, pt.north_m);
    }

    const float height = max_n - min_n;
    if (height <= 1e-3f) {
        return {};
    }

    const float margin = std::min(spacing * 0.35f, height * 0.25f);
    std::vector<float> rows;
    for (float n = min_n + margin; n <= max_n - margin + 1e-4f; n += spacing) {
        rows.push_back(n);
    }
    if (rows.empty()) {
        rows.push_back(0.5f * (min_n + max_n));
    } else if ((max_n - margin) - rows.back() > spacing * 0.25f) {
        rows.push_back(max_n - margin);
    }

    std::vector<Waypoint2D> route;
    bool left_to_right = true;
    for (float row_n : rows) {
        auto spans = scanline_spans_east(polygon, row_n);
        if (spans.empty()) {
            continue;
        }
        if (!left_to_right) {
            std::reverse(spans.begin(), spans.end());
        }
        for (const auto& span : spans) {
            const float span_len = span.second - span.first;
            const float inset = std::min(spacing * 0.20f, span_len * 0.15f);
            const float e0 = span.first + inset;
            const float e1 = span.second - inset;
            if (left_to_right) {
                route.push_back(Waypoint2D{row_n, e0, cruise_alt_m});
                if (e1 > e0 + 0.1f) {
                    route.push_back(Waypoint2D{row_n, e1, cruise_alt_m});
                }
            } else {
                route.push_back(Waypoint2D{row_n, e1, cruise_alt_m});
                if (e1 > e0 + 0.1f) {
                    route.push_back(Waypoint2D{row_n, e0, cruise_alt_m});
                }
            }
        }
        left_to_right = !left_to_right;
    }
    return route;
}

std::vector<Waypoint2D> AutonomousNavigator::generate_spiral_route(
    const std::vector<Waypoint2D>& polygon,
    float swath_spacing_m,
    float cruise_alt_m) {
    if (polygon.size() < 3U) {
        return {};
    }
    const float spacing = std::max(0.5f, swath_spacing_m);

    float min_n = std::numeric_limits<float>::max();
    float max_n = std::numeric_limits<float>::lowest();
    float min_e = std::numeric_limits<float>::max();
    float max_e = std::numeric_limits<float>::lowest();
    for (const auto& pt : polygon) {
        min_n = std::min(min_n, pt.north_m);
        max_n = std::max(max_n, pt.north_m);
        min_e = std::min(min_e, pt.east_m);
        max_e = std::max(max_e, pt.east_m);
    }

    const float init_margin = std::min(spacing * 0.35f, 0.15f * std::min(max_n - min_n, max_e - min_e));
    float lo_n = min_n + init_margin;
    float hi_n = max_n - init_margin;
    float lo_e = min_e + init_margin;
    float hi_e = max_e - init_margin;

    std::vector<Waypoint2D> route;
    auto push_if_valid = [&](float n, float e) {
        if (point_in_polygon(n, e, polygon)) {
            if (route.empty() ||
                std::hypot(n - route.back().north_m, e - route.back().east_m) > 0.25f) {
                route.push_back(Waypoint2D{n, e, cruise_alt_m});
            }
        }
    };

    while (lo_n <= hi_n && lo_e <= hi_e) {
        // Walk rectangle ring clipped cleanly into polygon spans (bottom, right, top, left)
        for (const auto& sp : scanline_spans_east(polygon, lo_n)) {
            const float a = std::max(lo_e, sp.first + 0.1f);
            const float b = std::min(hi_e, sp.second - 0.1f);
            if (b >= a) {
                push_if_valid(lo_n, a);
                push_if_valid(lo_n, b);
            }
        }
        auto right_spans = scanline_spans_north(polygon, hi_e);
        for (const auto& sp : right_spans) {
            const float a = std::max(lo_n, sp.first + 0.1f);
            const float b = std::min(hi_n, sp.second - 0.1f);
            if (b >= a) {
                push_if_valid(a, hi_e);
                push_if_valid(b, hi_e);
            }
        }
        auto top_spans = scanline_spans_east(polygon, hi_n);
        std::reverse(top_spans.begin(), top_spans.end());
        for (const auto& sp : top_spans) {
            const float a = std::max(lo_e, sp.first + 0.1f);
            const float b = std::min(hi_e, sp.second - 0.1f);
            if (b >= a) {
                push_if_valid(hi_n, b);
                push_if_valid(hi_n, a);
            }
        }
        auto left_spans = scanline_spans_north(polygon, lo_e);
        std::reverse(left_spans.begin(), left_spans.end());
        for (const auto& sp : left_spans) {
            const float a = std::max(lo_n, sp.first + 0.1f);
            const float b = std::min(hi_n, sp.second - 0.1f);
            if (b >= a) {
                push_if_valid(b, lo_e);
                push_if_valid(a, lo_e);
            }
        }

        if (hi_n - lo_n <= 0.1f && hi_e - lo_e <= 0.1f) {
            break;
        }
        lo_n += spacing;
        hi_n -= spacing;
        lo_e += spacing;
        hi_e -= spacing;

        // If shrinking crossed over in one dimension while room remains in the other, sweep centerline
        if (lo_n > hi_n && (hi_e - lo_e) > 0.2f) {
            const float mid_n = 0.5f * (lo_n + hi_n);
            for (const auto& sp : scanline_spans_east(polygon, mid_n)) {
                push_if_valid(mid_n, std::max(lo_e, sp.first + 0.1f));
                push_if_valid(mid_n, std::min(hi_e, sp.second - 0.1f));
            }
            break;
        }
        if (lo_e > hi_e && (hi_n - lo_n) > 0.2f) {
            const float mid_e = 0.5f * (lo_e + hi_e);
            for (const auto& sp : scanline_spans_north(polygon, mid_e)) {
                push_if_valid(std::max(lo_n, sp.first + 0.1f), mid_e);
                push_if_valid(std::min(hi_n, sp.second - 0.1f), mid_e);
            }
            break;
        }
    }

    if (route.empty()) {
        return generate_lawnmower_route(polygon, swath_spacing_m, cruise_alt_m);
    }
    return route;
}

double AutonomousNavigator::compute_polygon_coverage_ratio(
    const std::vector<Waypoint2D>& polygon,
    const std::vector<Waypoint2D>& route,
    float sensor_radius_m,
    float grid_step_m) {
    if (polygon.size() < 3U || route.empty()) {
        return 0.0;
    }

    float min_n = std::numeric_limits<float>::max();
    float max_n = std::numeric_limits<float>::lowest();
    float min_e = std::numeric_limits<float>::max();
    float max_e = std::numeric_limits<float>::lowest();
    for (const auto& pt : polygon) {
        min_n = std::min(min_n, pt.north_m);
        max_n = std::max(max_n, pt.north_m);
        min_e = std::min(min_e, pt.east_m);
        max_e = std::max(max_e, pt.east_m);
    }

    const float step = std::max(0.1f, grid_step_m);
    std::size_t total_cells = 0U;
    std::size_t covered_cells = 0U;

    for (float n = min_n + 0.5f * step; n <= max_n; n += step) {
        for (float e = min_e + 0.5f * step; e <= max_e; e += step) {
            if (!point_in_polygon(n, e, polygon)) {
                continue;
            }
            ++total_cells;
            float min_dist = std::numeric_limits<float>::max();
            if (route.size() == 1U) {
                min_dist = std::hypot(n - route[0].north_m, e - route[0].east_m);
            } else {
                for (std::size_t i = 0U; i + 1U < route.size(); ++i) {
                    min_dist = std::min(
                        min_dist, point_to_segment_dist(n, e, route[i], route[i + 1U]));
                }
            }
            if (min_dist <= sensor_radius_m) {
                ++covered_cells;
            }
        }
    }

    if (total_cells == 0U) {
        return 0.0;
    }
    return static_cast<double>(covered_cells) / static_cast<double>(total_cells);
}

void AutonomousNavigator::set_home(float north_m, float east_m) noexcept {
    home_ = Waypoint2D{north_m, east_m, cfg_.cruise_alt_m};
    home_latched_ = true;
}

void AutonomousNavigator::set_route(std::vector<Waypoint2D> route) {
    route_ = std::move(route);
    wp_idx_ = 0U;
    rtl_active_ = false;
    route_complete_ = route_.empty();
}

bool AutonomousNavigator::generate_coverage_mission(const std::vector<Waypoint2D>& polygon,
                                                    CoveragePattern pattern,
                                                    bool append_rtl) {
    auto pts = (pattern == CoveragePattern::Lawnmower)
                   ? generate_lawnmower_route(polygon, cfg_.swath_spacing_m, cfg_.cruise_alt_m)
                   : generate_spiral_route(polygon, cfg_.swath_spacing_m, cfg_.cruise_alt_m);
    if (pts.empty()) {
        return false;
    }
    if (append_rtl && home_latched_) {
        pts.push_back(Waypoint2D{home_.north_m, home_.east_m, cfg_.cruise_alt_m});
    }
    set_route(std::move(pts));
    return true;
}

void AutonomousNavigator::replan_from_position(float north_m, float east_m) noexcept {
    if (route_.empty() || wp_idx_ >= route_.size()) {
        route_complete_ = true;
        return;
    }

    if (route_.size() == 1U) {
        const float d0 = std::hypot(route_[0].north_m - north_m, route_[0].east_m - east_m);
        if (d0 <= cfg_.acceptance_radius_m) {
            wp_idx_ = 1U;
            route_complete_ = true;
        } else {
            wp_idx_ = 0U;
            route_complete_ = false;
        }
        return;
    }

    // Forward-only polyline projection: never backtrack to an already-passed waypoint
    // when an external pilot moves the vehicle forward during an override.
    const std::size_t start_seg = (wp_idx_ > 0U) ? (wp_idx_ - 1U) : 0U;
    std::size_t best_seg = start_seg;
    float best_t = 0.0f;
    float best_dist = std::numeric_limits<float>::max();

    for (std::size_t i = start_seg; i + 1U < route_.size(); ++i) {
        const Waypoint2D& a = route_[i];
        const Waypoint2D& b = route_[i + 1U];
        const float dn = b.north_m - a.north_m;
        const float de = b.east_m - a.east_m;
        const float len_sq = dn * dn + de * de;
        float t = 0.0f;
        if (len_sq > 1e-8f) {
            t = clamp_val(((north_m - a.north_m) * dn + (east_m - a.east_m) * de) / len_sq,
                          0.0f,
                          1.0f);
        }
        const float proj_n = a.north_m + t * dn;
        const float proj_e = a.east_m + t * de;
        const float d = std::hypot(north_m - proj_n, east_m - proj_e);

        // Prefer later segments on near-ties so shared vertices advance forward cleanly.
        if (d <= best_dist + 1e-3f) {
            best_dist = d;
            best_seg = i;
            best_t = t;
        }
    }

    std::size_t next_idx = wp_idx_;
    const float dist_to_first = std::hypot(route_[0].north_m - north_m, route_[0].east_m - east_m);
    if (best_seg == 0U && wp_idx_ == 0U && best_t <= 1e-4f &&
        dist_to_first > cfg_.acceptance_radius_m) {
        next_idx = 0U;
    } else {
        next_idx = best_seg + 1U;
    }

    next_idx = std::max(next_idx, wp_idx_);

    while (next_idx < route_.size()) {
        const float dn = route_[next_idx].north_m - north_m;
        const float de = route_[next_idx].east_m - east_m;
        if (std::hypot(dn, de) <= cfg_.acceptance_radius_m) {
            ++next_idx;
            continue;
        }
        if (next_idx + 1U < route_.size()) {
            const Waypoint2D& cur = route_[next_idx];
            const Waypoint2D& nxt = route_[next_idx + 1U];
            const float leg_dn = nxt.north_m - cur.north_m;
            const float leg_de = nxt.east_m - cur.east_m;
            const float leg_len_sq = leg_dn * leg_dn + leg_de * leg_de;
            if (leg_len_sq > 1e-8f) {
                const float dot_ahead = (north_m - cur.north_m) * leg_dn + (east_m - cur.east_m) * leg_de;
                if (dot_ahead > 0.0f) {
                    const float d_cur = std::hypot(dn, de);
                    const float d_leg = point_to_segment_dist(north_m, east_m, cur, nxt);
                    if (d_leg + 1e-3f < d_cur) {
                        ++next_idx;
                        continue;
                    }
                }
            }
        }
        break;
    }

    wp_idx_ = next_idx;
    route_complete_ = (wp_idx_ >= route_.size());
}

void AutonomousNavigator::trigger_rtl() noexcept {
    if (!home_latched_) {
        return;
    }
    route_.clear();
    route_.push_back(Waypoint2D{home_.north_m, home_.east_m, cfg_.cruise_alt_m});
    wp_idx_ = 0U;
    rtl_active_ = true;
    route_complete_ = false;
}

void AutonomousNavigator::reset() noexcept {
    route_.clear();
    wp_idx_ = 0U;
    route_complete_ = true;
    rtl_active_ = false;
}

AlgorithmCommand AutonomousNavigator::evaluate(float north_m,
                                               float east_m,
                                               float alt_m,
                                               float yaw_rad,
                                               uint64_t now_ns) noexcept {
    AlgorithmCommand cmd{};
    cmd.timestamp_ns = now_ns;
    cmd.source_capture_ns = now_ns;
    cmd.source = AlgorithmSourceId::AutonomousNav;
    cmd.dynamic_multiplier = 1.0f;
    cmd.braking_damping_factor = 1.0f;

    if (route_complete_ || wp_idx_ >= route_.size()) {
        cmd.base_score = 0.0f;
        return cmd;
    }

    while (wp_idx_ < route_.size()) {
        const Waypoint2D& target = route_[wp_idx_];
        const float dn = target.north_m - north_m;
        const float de = target.east_m - east_m;
        if (std::hypot(dn, de) <= cfg_.acceptance_radius_m) {
            ++wp_idx_;
        } else {
            break;
        }
    }

    if (wp_idx_ >= route_.size()) {
        route_complete_ = true;
        cmd.base_score = 0.0f;
        return cmd;
    }

    const Waypoint2D& wp = route_[wp_idx_];
    const float dn = wp.north_m - north_m;
    const float de = wp.east_m - east_m;
    const float dist = std::hypot(dn, de);

    float vn_des = cfg_.kp_pos * dn;
    float ve_des = cfg_.kp_pos * de;
    const float speed = std::hypot(vn_des, ve_des);
    if (speed > cfg_.cruise_speed_mps && speed > 1e-6f) {
        const float scale = cfg_.cruise_speed_mps / speed;
        vn_des *= scale;
        ve_des *= scale;
    }

    const float c = std::cos(yaw_rad);
    const float s = std::sin(yaw_rad);
    cmd.vx_mps = vn_des * c + ve_des * s;
    cmd.vy_mps = -vn_des * s + ve_des * c;

    // Positive NED vz descends
    const float alt_err_m = wp.alt_m - alt_m;
    cmd.vz_mps = clamp_val(-cfg_.kp_alt * alt_err_m, -cfg_.max_vz_mps, cfg_.max_vz_mps);

    const float target_yaw = std::atan2(de, dn);
    float yaw_err = target_yaw - yaw_rad;
    constexpr float kPi = 3.14159265358979323846f;
    while (yaw_err > kPi) {
        yaw_err -= 2.0f * kPi;
    }
    while (yaw_err < -kPi) {
        yaw_err += 2.0f * kPi;
    }
    if (dist > cfg_.acceptance_radius_m) {
        cmd.yaw_rate_dps = clamp_val(yaw_err * (180.0f / kPi) * 0.5f, -45.0f, 45.0f);
    }

    cmd.base_score = rtl_active_ ? (cfg_.base_score + 5.0f) : cfg_.base_score;
    return cmd;
}

}  // namespace gokay
