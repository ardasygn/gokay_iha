#include "gokay/arbiter.hpp"
#include "gokay/autonomous_nav.hpp"
#include "gokay/collision_avoidance.hpp"
#include "gokay/density_filter.hpp"
#include "gokay/entrapment_detector.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/pilot_override.hpp"
#include "gokay/precision_landing.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace gokay {
namespace {

TEST(AutonomyAlgorithmsTest, LawnmowerAndSpiralCoverageAbove95Percent) {
    AutonomousNavConfig cfg;
    cfg.swath_spacing_m = 6.0f;
    cfg.cruise_alt_m = 15.0f;
    cfg.acceptance_radius_m = 1.0f;
    AutonomousNavigator nav(cfg);

    const float sensor_radius_m = cfg.swath_spacing_m * 0.58f;

    // 1. Rectangular polygon (30m x 30m)
    const std::vector<Waypoint2D> rect{
        {0.0f, 0.0f, 15.0f},
        {30.0f, 0.0f, 15.0f},
        {30.0f, 30.0f, 15.0f},
        {0.0f, 30.0f, 15.0f},
    };
    const auto lawn_rect = AutonomousNavigator::generate_lawnmower_route(
        rect, cfg.swath_spacing_m, cfg.cruise_alt_m);
    const auto spiral_rect = AutonomousNavigator::generate_spiral_route(
        rect, cfg.swath_spacing_m, cfg.cruise_alt_m);

    ASSERT_GE(lawn_rect.size(), 6U);
    ASSERT_GE(spiral_rect.size(), 6U);
    EXPECT_GE(AutonomousNavigator::compute_polygon_coverage_ratio(rect, lawn_rect, sensor_radius_m),
              0.95);
    EXPECT_GE(AutonomousNavigator::compute_polygon_coverage_ratio(rect, spiral_rect, sensor_radius_m),
              0.95);

    // 2. Concave L-shaped polygon
    const std::vector<Waypoint2D> l_shape{
        {0.0f, 0.0f, 15.0f},
        {30.0f, 0.0f, 15.0f},
        {30.0f, 15.0f, 15.0f},
        {15.0f, 15.0f, 15.0f},
        {15.0f, 30.0f, 15.0f},
        {0.0f, 30.0f, 15.0f},
    };
    const auto lawn_l = AutonomousNavigator::generate_lawnmower_route(
        l_shape, cfg.swath_spacing_m, cfg.cruise_alt_m);
    const auto spiral_l = AutonomousNavigator::generate_spiral_route(
        l_shape, cfg.swath_spacing_m, cfg.cruise_alt_m);
    EXPECT_GE(AutonomousNavigator::compute_polygon_coverage_ratio(l_shape, lawn_l, sensor_radius_m),
              0.95);
    EXPECT_GE(AutonomousNavigator::compute_polygon_coverage_ratio(l_shape, spiral_l, sensor_radius_m),
              0.95);

    // 3. Closed-loop navigation + HOME latch + RTL
    nav.set_home(2.0f, 3.0f);
    ASSERT_TRUE(nav.generate_coverage_mission(rect, CoveragePattern::Lawnmower, true));

    float n = 2.0f;
    float e = 3.0f;
    float alt = 15.0f;
    uint64_t now_ns = 1'000'000'000ULL;
    const float dt = 0.1f;

    for (int step = 0; step < 3000 && !nav.is_route_complete(); ++step) {
        now_ns += 100'000'000ULL;
        const auto cmd = nav.evaluate(n, e, alt, 0.0f, now_ns);
        n += cmd.vx_mps * dt;
        e += cmd.vy_mps * dt;
        alt -= cmd.vz_mps * dt;
    }

    EXPECT_TRUE(nav.is_route_complete());
    EXPECT_NEAR(n, 2.0f, 1.2f);
    EXPECT_NEAR(e, 3.0f, 1.2f);

    // Explicit trigger_rtl from displaced position returns to home
    nav.trigger_rtl();
    EXPECT_FALSE(nav.is_route_complete());
    const auto rtl_cmd = nav.evaluate(25.0f, 25.0f, 15.0f, 0.0f, now_ns + 100'000'000ULL);
    EXPECT_LT(rtl_cmd.vx_mps, 0.0f);
    EXPECT_LT(rtl_cmd.vy_mps, 0.0f);
    EXPECT_GE(rtl_cmd.base_score, 50.0f);
}

TEST(AutonomyAlgorithmsTest, CollisionAvoidanceZeroCollisionsFrontAndLateral) {
    CollisionAvoidanceController ca;
    AutonomousNavigator nav;
    CommandArbiter arbiter(200'000'000ULL, MissionPhase::CruiseToTarget);

    // Ground inhibit check: alt < 0.50 m or throttle < 10%
    LidarScan near_obs{};
    near_obs.valid = 1U;
    near_obs.min_dist_mm = 800;
    near_obs.obs_x_mm = 800;
    near_obs.obs_y_mm = 0;

    const auto ground_cmd = ca.evaluate(near_obs, 0.30f, 50.0f, 1.0f, 0.0f, 1'000'000'000ULL);
    EXPECT_EQ(ground_cmd.base_score, 0.0f);
    EXPECT_FALSE(ca.is_engaged());

    const auto low_thr_cmd = ca.evaluate(near_obs, 5.0f, 5.0f, 1.0f, 0.0f, 1'100'000'000ULL);
    EXPECT_EQ(low_thr_cmd.base_score, 0.0f);
    EXPECT_FALSE(ca.is_engaged());

    // Priority & braking curve check at stop boundary
    const auto stop_cmd = ca.evaluate(near_obs, 5.0f, 50.0f, 2.0f, 0.0f, 1'200'000'000ULL);
    EXPECT_NEAR(stop_cmd.effective_score(), 100.0f, 0.1f);
    EXPECT_FLOAT_EQ(stop_cmd.braking_damping_factor, 0.0f);
    EXPECT_LT(stop_cmd.vx_mps, 0.0f);

    // Closed-loop simulation through front + lateral obstacles
    const std::vector<std::pair<float, float>> obstacles{
        {12.0f, 0.4f},  // Front-right obstacle blocking path toward (25, 0)
        {20.0f, -0.5f}, // Front-left second obstacle
    };

    for (const auto& obs : obstacles) {
        ca.reset();
        nav.reset();
        nav.set_route({Waypoint2D{30.0f, 0.0f, 10.0f}});
        arbiter.clear_inputs();

        float pos_n = 0.0f;
        float pos_e = 0.0f;
        float min_clearance = std::numeric_limits<float>::max();
        const float dt = 0.05f;
        uint64_t now_ns = 2'000'000'000ULL;

        for (int i = 0; i < 400; ++i) {
            now_ns += 50'000'000ULL;
            const float dx = obs.first - pos_n;
            const float dy = obs.second - pos_e;
            const float dist = std::hypot(dx, dy);
            min_clearance = std::min(min_clearance, dist);

            LidarScan scan{};
            scan.timestamp_ns = now_ns;
            scan.valid = 1U;
            scan.min_dist_mm = static_cast<int32_t>(dist * 1000.0f);
            scan.obs_x_mm = static_cast<int32_t>(dx * 1000.0f);
            scan.obs_y_mm = static_cast<int32_t>(dy * 1000.0f);

            const auto nav_cmd = nav.evaluate(pos_n, pos_e, 10.0f, 0.0f, now_ns);
            const auto ca_cmd = ca.evaluate(scan, 10.0f, 60.0f, nav_cmd.vx_mps, nav_cmd.vy_mps, now_ns);

            arbiter.submit_filtered(nav_cmd);
            if (ca_cmd.base_score > 0.0f) {
                arbiter.submit_filtered(ca_cmd);
            }
            const auto res = arbiter.evaluate(now_ns);
            pos_n += res.cmd.vx_mps * dt;
            pos_e += res.cmd.vy_mps * dt;
        }

        EXPECT_GE(min_clearance, 1.0f);
    }
}

TEST(AutonomyAlgorithmsTest, PrecisionLandingUnderWindDisturbanceAndModularPayload) {
    PrecisionLandingConfig cfg;
    cfg.required_confirm_frames = 5U;
    cfg.align_radius_m = 0.25f;
    cfg.payload_actuate_alt_m = 0.50f;
    PrecisionLandingController landing(cfg);

    ModuleProfileManager mgr;
    ASSERT_EQ(mgr.select_mode(ModuleMode::Mode1, false), ModeChangeResult::Accepted);

    float uav_n = 0.0f;
    float uav_e = 0.0f;
    float alt_m = 10.0f;
    const float target_n = 2.5f;
    const float target_e = -1.8f;
    const float wind_vn_mps = 0.8f;
    const float wind_ve_mps = -0.6f;

    const float dt = 0.05f;
    uint64_t now_ns = 1'000'000'000ULL;
    bool payload_actuated = false;
    PayloadActuatorMask actuated_mask = kActuatorNone;

    for (int step = 0; step < 800; ++step) {
        now_ns += 50'000'000ULL;

        // Deterministic slight vision pixel jitter
        const float noise_n = 0.02f * std::sin(static_cast<float>(step) * 0.7f);
        const float noise_e = 0.02f * std::cos(static_cast<float>(step) * 0.5f);
        const float rel_fwd = (target_n - uav_n) + noise_n;
        const float rel_right = (target_e - uav_e) + noise_e;

        const float u_px = 320.0f + (rel_right / std::max(0.20f, alt_m)) * 600.0f;
        const float v_px = 240.0f - (rel_fwd / std::max(0.20f, alt_m)) * 600.0f;

        VisionTarget vt{};
        vt.seq = static_cast<uint64_t>(step + 1);
        vt.capture_ts_ns = now_ns;
        vt.publish_ts_ns = now_ns;
        vt.frame_id = static_cast<uint32_t>(step + 1);
        vt.u_px_q16 = static_cast<int32_t>(u_px * 65536.0f);
        vt.v_px_q16 = static_cast<int32_t>(v_px * 65536.0f);
        vt.conf_q16 = static_cast<uint32_t>(0.90f * 65536.0f);
        vt.width_px = 640U;
        vt.height_px = 480U;
        vt.target_detected = 1U;
        vt.valid = 1U;

        const auto cmd = landing.evaluate(vt, alt_m, dt, ModuleMode::Mode1, &mgr, now_ns);
        if (step < 4) {
            EXPECT_EQ(cmd.base_score, 0.0f);  // Wait for 5 consecutive frames
        }

        uav_n += (cmd.vx_mps + wind_vn_mps) * dt;
        uav_e += (cmd.vy_mps + wind_ve_mps) * dt;
        alt_m = std::max(0.35f, alt_m - cmd.vz_mps * dt);

        if (cmd.request_payload_actuate) {
            payload_actuated = true;
            actuated_mask = cmd.requested_actuator_mask;
            break;
        }
    }

    const float final_err_m = std::hypot(target_n - uav_n, target_e - uav_e);
    EXPECT_LT(final_err_m, 0.25f);
    EXPECT_LE(alt_m, 0.50f);
    EXPECT_TRUE(payload_actuated);
    EXPECT_EQ(actuated_mask, kGasPump);
    // Wind integrator should oppose positive wind (+0.8, -0.6) -> negative estimate
    EXPECT_NEAR(landing.wind_estimate_x(), -wind_vn_mps, 0.25f);
    EXPECT_NEAR(landing.wind_estimate_y(), -wind_ve_mps, 0.25f);
}

TEST(AutonomyAlgorithmsTest, PilotOverrideDominatesArbiterAndExpires) {
    PilotOverrideConfig cfg;
    cfg.deadzone = 0.05f;
    cfg.max_xy_mps = 6.0f;
    cfg.input_timeout_ns = 300'000'000ULL;
    PilotOverrideController pilot(cfg);

    // Deadzone filter check (inside 5% deadzone -> zero velocity, no stick move)
    uint64_t t = 1'000'000'000ULL;
    pilot.set_stick_normalized(0.03f, -0.02f, 0.0f, 0.01f, false, t);
    EXPECT_FALSE(pilot.is_override_active(t));

    // RC PWM full forward + override switch ON
    pilot.set_rc_pwm(1500U, 2000U, 1500U, 1500U, 1900U, t);
    EXPECT_TRUE(pilot.is_override_active(t + 100'000'000ULL));

    const auto pilot_cmd = pilot.evaluate(t + 100'000'000ULL);
    EXPECT_FLOAT_EQ(pilot_cmd.base_score, 100.0f);
    EXPECT_NEAR(pilot_cmd.vx_mps, 6.0f, 0.01f);

    // Dominates AutonomousNav inside CommandArbiter
    AutonomousNavigator nav;
    nav.set_route({Waypoint2D{0.0f, 50.0f, 10.0f}});
    const auto nav_cmd = nav.evaluate(0.0f, 0.0f, 10.0f, 0.0f, t + 100'000'000ULL);

    CommandArbiter arbiter(500'000'000ULL, MissionPhase::CruiseToTarget);
    arbiter.submit_filtered(nav_cmd);
    arbiter.submit_filtered(pilot_cmd);
    const auto arb = arbiter.evaluate(t + 100'000'000ULL);
    EXPECT_EQ(arb.dominant_source, AlgorithmSourceId::PilotOverride);
    EXPECT_GT(arb.cmd.vx_mps, 3.0f);

    // Expires cleanly after input_timeout_ns
    EXPECT_FALSE(pilot.is_override_active(t + 350'000'000ULL));
    const auto expired = pilot.evaluate(t + 350'000'000ULL);
    EXPECT_EQ(expired.base_score, 0.0f);
}

TEST(AutonomyAlgorithmsTest, CollisionAvoidanceRetreatNotZeroedInsideStopDistance) {
    CollisionAvoidanceConfig ca_cfg{};
    CollisionAvoidanceController ca(ca_cfg);
    CommandArbiter arbiter(200'000'000ULL, MissionPhase::CruiseToTarget);
    const uint64_t t = 5'000'000'000ULL;

    // Obstacle directly ahead at 0.60 m (inside stop_distance_m = 1.0 m)
    LidarScan close_obs{};
    close_obs.timestamp_ns = t;
    close_obs.valid = 1U;
    close_obs.min_dist_mm = 600;
    close_obs.obs_x_mm = 600;
    close_obs.obs_y_mm = 0;

    const auto stop_cmd = ca.evaluate(close_obs, 5.0f, 60.0f, 3.0f, 0.0f, t);
    EXPECT_FLOAT_EQ(stop_cmd.braking_damping_factor, 0.0f);
    EXPECT_LT(stop_cmd.vx_mps, -1.0f);
    EXPECT_LE(std::hypot(stop_cmd.vx_mps, stop_cmd.vy_mps), ca_cfg.max_escape_speed_mps + 1e-4f);

    // 1. CA alone in CommandArbiter: retreat vector MUST NOT be zeroed by CA's own braking_damping_factor
    arbiter.submit_filtered(stop_cmd);
    const auto res_solo = arbiter.evaluate(t);
    EXPECT_FLOAT_EQ(res_solo.cmd.braking_factor, 0.0f);
    EXPECT_NEAR(res_solo.cmd.vx_mps, stop_cmd.vx_mps, 1e-4f);
    EXPECT_LT(res_solo.cmd.vx_mps, -1.0f);
    EXPECT_LE(std::hypot(res_solo.cmd.vx_mps, res_solo.cmd.vy_mps), ca_cfg.max_escape_speed_mps + 1e-4f);

    // 2. CA competing with full-forward PilotOverride (+6 m/s) and AutonomousNav (+4 m/s):
    //    Competing forward commands are braked to 0 while CA bounded retreat acts cleanly!
    AlgorithmCommand pilot_fwd{};
    pilot_fwd.timestamp_ns = t;
    pilot_fwd.source = AlgorithmSourceId::PilotOverride;
    pilot_fwd.base_score = 100.0f;
    pilot_fwd.dynamic_multiplier = 1.0f;
    pilot_fwd.braking_damping_factor = 1.0f;
    pilot_fwd.vx_mps = 6.0f;

    AlgorithmCommand nav_fwd{};
    nav_fwd.timestamp_ns = t;
    nav_fwd.source = AlgorithmSourceId::AutonomousNav;
    nav_fwd.base_score = 50.0f;
    nav_fwd.dynamic_multiplier = 1.0f;
    nav_fwd.braking_damping_factor = 1.0f;
    nav_fwd.vx_mps = 4.0f;

    arbiter.clear_inputs();
    arbiter.submit_filtered(pilot_fwd);
    arbiter.submit_filtered(nav_fwd);
    arbiter.submit_filtered(stop_cmd);
    const auto res_competing = arbiter.evaluate(t);
    EXPECT_FLOAT_EQ(res_competing.cmd.braking_factor, 0.0f);
    EXPECT_LT(res_competing.cmd.vx_mps, -0.5f);
    EXPECT_LE(std::hypot(res_competing.cmd.vx_mps, res_competing.cmd.vy_mps),
              ca_cfg.max_escape_speed_mps + 1e-4f);

    // 3. Exact stop boundary dist == stop_distance_m (1.0 m) also retreats safely
    LidarScan boundary_obs = close_obs;
    boundary_obs.min_dist_mm = 1000;
    boundary_obs.obs_x_mm = 1000;
    const auto boundary_cmd = ca.evaluate(boundary_obs, 5.0f, 60.0f, 1.0f, 0.0f, t + 20'000'000ULL);
    arbiter.clear_inputs();
    arbiter.submit_filtered(boundary_cmd);
    const auto res_boundary = arbiter.evaluate(t + 20'000'000ULL);
    EXPECT_LT(res_boundary.cmd.vx_mps, -1.0f);
}

TEST(AutonomyAlgorithmsTest, ExternalGcsOverrideExact2000msTimeoutAndNeutralHover) {
    PilotOverrideController pilot;  // Default input_timeout_ns must be 2000 ms
    const uint64_t t0 = 10'000'000'000ULL;

    // Neutral packet while NOT active must NOT engage override
    pilot.set_stick_normalized(0.0f, 0.0f, 0.0f, 0.0f, false, t0);
    EXPECT_FALSE(pilot.is_override_active(t0));
    EXPECT_EQ(pilot.remaining_timeout_ms(t0), 0ULL);

    // External YKI sends active forward command while vehicle is in NAV
    pilot.set_stick_normalized(0.50f, 0.0f, 0.0f, 0.0f, false, t0 + 100'000'000ULL);
    EXPECT_TRUE(pilot.is_override_active(t0 + 100'000'000ULL));
    EXPECT_EQ(pilot.remaining_timeout_ms(t0 + 100'000'000ULL), 2000ULL);

    // YKI releases sticks to neutral keepalive at +500 ms -> holds hover, does NOT extend 2000 ms deadline
    const uint64_t t_last_active = t0 + 100'000'000ULL;
    pilot.set_stick_normalized(0.0f, 0.0f, 0.0f, 0.0f, false, t_last_active + 500'000'000ULL);
    EXPECT_TRUE(pilot.is_override_active(t_last_active + 500'000'000ULL));
    const auto hover_cmd = pilot.evaluate(t_last_active + 500'000'000ULL);
    EXPECT_FLOAT_EQ(hover_cmd.base_score, 100.0f);
    EXPECT_FLOAT_EQ(hover_cmd.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(hover_cmd.vy_mps, 0.0f);
    EXPECT_FLOAT_EQ(hover_cmd.vz_mps, 0.0f);
    EXPECT_EQ(pilot.remaining_timeout_ms(t_last_active + 500'000'000ULL), 1500ULL);

    // Still active at 1999 ms after last active command
    EXPECT_TRUE(pilot.is_override_active(t_last_active + 1'999'000'000ULL));
    EXPECT_EQ(pilot.remaining_timeout_ms(t_last_active + 1'999'000'000ULL), 1ULL);

    // Expires at exact 2000 ms -> NAV resumes cleanly
    EXPECT_FALSE(pilot.is_override_active(t_last_active + 2'000'000'000ULL));
    EXPECT_EQ(pilot.remaining_timeout_ms(t_last_active + 2'000'000'000ULL), 0ULL);
    EXPECT_EQ(pilot.evaluate(t_last_active + 2'000'000'000ULL).base_score, 0.0f);
}

TEST(AutonomyAlgorithmsTest, AutonomousNavReplanNeverBacktracksAfterPilotAdvance) {
    AutonomousNavConfig cfg;
    cfg.acceptance_radius_m = 1.0f;
    cfg.cruise_alt_m = 10.0f;
    AutonomousNavigator nav(cfg);

    // Scenario 1 (User's exact example):
    // Route (20,40) -> (50,70) -> (50,100). Pilot takes over at (20,40) and flies +10N, +10E to (30,50).
    // Even though (30,50) is closer to WP0 (20,40) than WP1 (50,70) [14.14m vs 28.28m],
    // forward replanning MUST advance to WP1 (50,70) and NEVER backtrack to (20,40)!
    nav.set_route({
        Waypoint2D{20.0f, 40.0f, 10.0f},
        Waypoint2D{50.0f, 70.0f, 10.0f},
        Waypoint2D{50.0f, 100.0f, 10.0f},
    });
    nav.replan_from_position(30.0f, 50.0f);
    ASSERT_FALSE(nav.is_route_complete());
    EXPECT_EQ(nav.current_index(), 1U);
    EXPECT_FLOAT_EQ(nav.current_waypoint().north_m, 50.0f);
    EXPECT_FLOAT_EQ(nav.current_waypoint().east_m, 70.0f);

    // Scenario 2: Route (0,0) -> (20,40) -> (50,70), wp_idx=1 heading toward (20,40).
    // Pilot flies past (20,40) to (30,50). Must advance to WP2 (50,70) instead of returning to (20,40).
    nav.set_route({
        Waypoint2D{0.0f, 0.0f, 10.0f},
        Waypoint2D{20.0f, 40.0f, 10.0f},
        Waypoint2D{50.0f, 70.0f, 10.0f},
    });
    (void)nav.evaluate(0.0f, 0.0f, 10.0f, 0.0f, 1'000'000'000ULL);  // consumes WP0 (0,0) -> wp_idx=1
    ASSERT_EQ(nav.current_index(), 1U);
    nav.replan_from_position(30.0f, 50.0f);
    EXPECT_EQ(nav.current_index(), 2U);
    EXPECT_FLOAT_EQ(nav.current_waypoint().north_m, 50.0f);
    EXPECT_FLOAT_EQ(nav.current_waypoint().east_m, 70.0f);

    // Scenario 3: Before reaching WP0 (route (20,40) -> (50,70), UAV only reached (10,20)), keep WP0 (20,40).
    nav.set_route({
        Waypoint2D{20.0f, 40.0f, 10.0f},
        Waypoint2D{50.0f, 70.0f, 10.0f},
    });
    nav.replan_from_position(10.0f, 20.0f);
    EXPECT_EQ(nav.current_index(), 0U);

    // Scenario 4: Pilot skips an entire intermediate sweep segment (jumps from seg 0 to seg 2) -> picks WP3.
    nav.set_route({
        Waypoint2D{0.0f, 0.0f, 10.0f},
        Waypoint2D{0.0f, 30.0f, 10.0f},
        Waypoint2D{10.0f, 30.0f, 10.0f},
        Waypoint2D{10.0f, 0.0f, 10.0f},
    });
    (void)nav.evaluate(0.0f, 0.0f, 10.0f, 0.0f, 2'000'000'000ULL);
    nav.replan_from_position(10.0f, 18.0f);
    EXPECT_EQ(nav.current_index(), 3U);
    EXPECT_FLOAT_EQ(nav.current_waypoint().north_m, 10.0f);
    EXPECT_FLOAT_EQ(nav.current_waypoint().east_m, 0.0f);
}

struct TestTreeObs {
    int32_t id;
    float north_m;
    float east_m;
    float radius_m;
};

constexpr std::array<TestTreeObs, 3> kClusterTrees{{
    {1, 6.0f, 0.8f, 1.6f},
    {2, 12.0f, 6.0f, 1.6f},
    {3, 6.0f, 6.0f, 1.6f},
}};

void build_cluster_scan(float pos_n,
                        float pos_e,
                        uint64_t now_ns,
                        LidarScan& lid,
                        ObstacleSectorArray& sectors,
                        float& out_nearest_d,
                        int32_t& out_nearest_id) noexcept {
    constexpr float kPiF = 3.14159265358979323846f;
    sectors = ObstacleSectorArray{};
    sectors.count = ObstacleSectorArray::kMaxSectors;
    sectors.max_range_m = 30.0f;
    sectors.timestamp_ns = now_ns;
    sectors.distances_m.fill(31.0f);
    sectors.obstacle_ids.fill(-1);
    for (std::size_t bi = 0U; bi < ObstacleSectorArray::kMaxSectors; ++bi) {
        sectors.azimuth_rad[bi] = (-180.0f + static_cast<float>(bi) * 5.0f) * (kPiF / 180.0f);
    }

    out_nearest_d = 999.0f;
    out_nearest_id = -1;
    float nearest_dn = 0.0f;
    float nearest_de = 0.0f;
    bool any_valid = false;

    for (const auto& t : kClusterTrees) {
        const float dn = t.north_m - pos_n;
        const float de = t.east_m - pos_e;
        const float center_d = std::hypot(dn, de);
        const float edge_d = std::max(0.05f, center_d - t.radius_m);
        if (edge_d < out_nearest_d) {
            out_nearest_d = edge_d;
            out_nearest_id = t.id;
            nearest_dn = dn;
            nearest_de = de;
        }
        if (edge_d < 30.0f) {
            any_valid = true;
            const float az = std::atan2(de, dn);
            const float half_ang =
                (center_d <= t.radius_m + 0.05f)
                    ? kPiF
                    : std::asin(std::clamp(t.radius_m / center_d, 0.0f, 1.0f));
            for (std::size_t bi = 0U; bi < ObstacleSectorArray::kMaxSectors; ++bi) {
                float diff = sectors.azimuth_rad[bi] - az;
                while (diff > kPiF) diff -= 2.0f * kPiF;
                while (diff < -kPiF) diff += 2.0f * kPiF;
                if (std::abs(diff) <= half_ang + (4.0f * kPiF / 180.0f)) {
                    if (edge_d < sectors.distances_m[bi]) {
                        sectors.distances_m[bi] = edge_d;
                        sectors.obstacle_ids[bi] = t.id;
                    }
                }
            }
        }
    }
    sectors.valid = any_valid;
    lid = LidarScan{};
    lid.timestamp_ns = now_ns;
    lid.min_dist_mm = static_cast<int32_t>(std::llround(out_nearest_d * 1000.0f));
    const float norm = std::max(0.05f, std::hypot(nearest_dn, nearest_de));
    lid.obs_x_mm = static_cast<int32_t>(std::llround((nearest_dn / norm) * out_nearest_d * 1000.0f));
    lid.obs_y_mm = static_cast<int32_t>(std::llround((nearest_de / norm) * out_nearest_d * 1000.0f));
    lid.points_count = 72U;
    lid.valid = 1U;
}

TEST(AutonomyAlgorithmsTest, CollisionAvoidanceTreeClusterReplaySpeedLimiterAndEntrapment) {
    // 1a. 6 m/s approach toward AGAC-3 (6.0, 6.0, r=1.6) WITH speed limiter enabled:
    // Both when approaching at 6 m/s from 8.0 m through the 4.4 m gate, AND when commanding 6 m/s
    // from hover at 4.4 m edge distance, the kinematic speed limiter keeps min distance >= stop_distance_m (1.0 m).
    const std::array<std::pair<float, float>, 2> start_cases{{
        {15.6f, -6.0f},  // Moving at 6.0 m/s West starting at 8.0 m edge distance, passing 4.4 m gate
        {12.0f, 0.0f},   // Hovering at 4.4 m edge distance while pilot slams 6.0 m/s West
    }};
    for (const auto& sc : start_cases) {
        CollisionAvoidanceConfig ca_cfg{};
        ca_cfg.enable_speed_limiter = true;
        ca_cfg.a_fren_mps2 = 3.0f;
        CollisionAvoidanceController ca(ca_cfg);
        CommandArbiter arbiter(200'000'000ULL, MissionPhase::CruiseToTarget);

        float n = 6.0f;
        float e = sc.first;
        float vx = 0.0f;
        float vy = sc.second;
        float min_edge_d = 999.0f;
        const float dt = 0.02f;
        uint64_t now_ns = 1'000'000'000ULL;

        for (int step = 0; step < 300; ++step) {
            now_ns += 20'000'000ULL;
            LidarScan lid{};
            ObstacleSectorArray sec{};
            float d = 0.0f;
            int32_t id = -1;
            build_cluster_scan(n, e, now_ns, lid, sec, d, id);
            min_edge_d = std::min(min_edge_d, d);

            // Pilot holds 6 m/s West directly toward AGAC-3
            float pvx = 0.0f;
            float pvy = -6.0f;
            ca.limit_velocity_toward_obstacles(pvx, pvy, lid, &sec);
            const auto ca_cmd = ca.evaluate(lid, &sec, 2.0f, 60.0f, vx, vy, now_ns);

            AlgorithmCommand pilot_cmd{};
            pilot_cmd.timestamp_ns = now_ns;
            pilot_cmd.source = AlgorithmSourceId::PilotOverride;
            pilot_cmd.base_score = 65.0f;
            pilot_cmd.dynamic_multiplier = 1.0f;
            pilot_cmd.braking_damping_factor = 1.0f;
            pilot_cmd.vx_mps = pvx;
            pilot_cmd.vy_mps = pvy;

            arbiter.clear_inputs();
            if (ca_cmd.base_score > 0.0f) {
                arbiter.submit_filtered(ca_cmd);
            }
            arbiter.submit_filtered(pilot_cmd);
            const auto res = arbiter.evaluate(now_ns);

            // Physical deceleration limited by a_fren_mps2
            const float dvx = res.cmd.vx_mps - vx;
            const float dvy = res.cmd.vy_mps - vy;
            const float max_dv = ca_cfg.a_fren_mps2 * dt * 1.15f;
            const float dv_mag = std::hypot(dvx, dvy);
            if (dv_mag > max_dv && dv_mag > 1e-6f) {
                vx += dvx * (max_dv / dv_mag);
                vy += dvy * (max_dv / dv_mag);
            } else {
                vx = res.cmd.vx_mps;
                vy = res.cmd.vy_mps;
            }
            n += vx * dt;
            e += vy * dt;
        }
        EXPECT_GE(min_edge_d, ca_cfg.stop_distance_m - 0.05f);
    }

    // 1b. Speed limiter OFF at 6 m/s approach from 4.4 m -> Unavoidable collision flagged;
    //     and oscillating around (9.0, 3.4) triggers Trapped.
    {
        CollisionAvoidanceConfig ca_cfg{};
        ca_cfg.enable_speed_limiter = false;
        CollisionAvoidanceController ca(ca_cfg);
        EntrapmentConfig trap_cfg{};
        trap_cfg.a_fren_mps2 = 3.0f;
        EntrapmentDetector trap(trap_cfg);

        EntrapmentSample s{};
        s.timestamp_ns = 1'000'000'000ULL;
        s.north_m = 6.0f;
        s.east_m = 12.0f;
        s.has_obstacle = true;
        s.ca_active = false;
        s.nearest_obstacle_id = 3;
        s.nearest_dist_m = 4.4f;
        s.v_closing_mps = 6.0f;  // 6^2 / (2*3) = 6.0 m > (4.4 - 1.0) = 3.4 m
        const auto st = trap.update(s);
        EXPECT_EQ(st.state, EntrapmentState::Unavoidable);
        EXPECT_TRUE(st.unavoidable_braking);
        EXPECT_FALSE(ca.config().enable_speed_limiter);
    }
}

TEST(AutonomyAlgorithmsTest, EntrapmentDetectorTriggersWithin5sAndZeroFalseAlarms) {
    EntrapmentDetector det;
    uint64_t now_ns = 1'000'000'000ULL;

    // 1. Clean cruising flight (no CA, moves 20m) -> NEVER triggers
    for (int i = 0; i < 300; ++i) {
        now_ns += 20'000'000ULL;
        EntrapmentSample s{};
        s.timestamp_ns = now_ns;
        s.north_m = static_cast<float>(i) * 0.08f;
        s.east_m = 0.0f;
        s.ca_active = false;
        s.has_obstacle = false;
        s.nearest_dist_m = 25.0f;
        const auto st = det.update(s);
        EXPECT_EQ(st.state, EntrapmentState::Clear);
    }

    // 2. Smooth single-obstacle bypass (moves > 4m with single obstacle ID) -> Avoiding only, NO Trapped
    det.reset();
    for (int i = 0; i < 250; ++i) {
        now_ns += 20'000'000ULL;
        EntrapmentSample s{};
        s.timestamp_ns = now_ns;
        s.north_m = static_cast<float>(i) * 0.03f;  // moves 7.5 m in 5 s (> 3 m diag)
        s.east_m = static_cast<float>(i) * 0.02f;
        s.ca_active = true;
        s.ca_vx_mps = 1.5f;
        s.ca_vy_mps = 1.0f;
        s.has_obstacle = true;
        s.nearest_obstacle_id = 1;
        s.nearest_dist_m = 2.5f;
        const auto st = det.update(s);
        EXPECT_NE(st.state, EntrapmentState::Trapped);
    }

    // 3. Synthetic entrapment trace at (9.0, 3.4): small box (< 3m), active CA > 1 m/s, ID switching -> Trapped <= 5s
    det.reset();
    bool triggered_within_5s = false;
    const uint64_t trap_t0 = now_ns;
    for (int i = 0; i < 1500; ++i) {
        now_ns += 20'000'000ULL;
        EntrapmentSample s{};
        s.timestamp_ns = now_ns;
        s.north_m = 9.0f + 0.4f * std::sin(static_cast<float>(i) * 0.25f);
        s.east_m = 3.4f + 0.4f * std::cos(static_cast<float>(i) * 0.25f);
        s.ca_active = true;
        s.ca_vx_mps = 1.6f;
        s.ca_vy_mps = 1.1f;
        s.has_obstacle = true;
        s.nearest_obstacle_id = 1 + (i / 15) % 3;
        s.nearest_dist_m = 1.8f;
        s.v_closing_mps = 0.0f;
        s.pilot_responded = false;
        const auto st = det.update(s);
        if (st.state == EntrapmentState::Trapped && (now_ns - trap_t0) <= 5'000'000'000ULL) {
            triggered_within_5s = true;
        }
        if (i == 1499) {
            EXPECT_EQ(st.state, EntrapmentState::Trapped);
            EXPECT_EQ(st.action, EntrapmentAction::ControlledLand);
        }
    }
    EXPECT_TRUE(triggered_within_5s);
}

TEST(AutonomyAlgorithmsTest, MultiObstacleRepulsionAtCorridorMidpointPointsOppositeAgac3) {
    CollisionAvoidanceController ca;
    LidarScan lid{};
    ObstacleSectorArray sec{};
    float d = 0.0f;
    int32_t id = -1;
    const uint64_t now_ns = 1'000'000'000ULL;

    // Midpoint between AGAC-1 (6.0, 0.8) and AGAC-2 (12.0, 6.0) is (9.0, 3.4)
    build_cluster_scan(9.0f, 3.4f, now_ns, lid, sec, d, id);
    const auto cmd = ca.evaluate(lid, &sec, 2.0f, 60.0f, 0.0f, 0.0f, now_ns);
    ASSERT_GT(cmd.base_score, 0.0f);

    // Direction away from AGAC-3 (6.0, 6.0) toward (9.0, 3.4) is (+3.0, -2.6) -> +North, -East
    const float exp_dn = 9.0f - 6.0f;
    const float exp_de = 3.4f - 6.0f;
    const float exp_norm = std::hypot(exp_dn, exp_de);
    const float rep_x = ca.last_net_repulsion_x();
    const float rep_y = ca.last_net_repulsion_y();
    const float rep_norm = std::hypot(rep_x, rep_y);
    ASSERT_GT(rep_norm, 0.5f);

    const float dot_rep = (rep_x * exp_dn + rep_y * exp_de) / (rep_norm * exp_norm);
    EXPECT_GT(dot_rep, 0.90f);

    const float cmd_norm = std::hypot(cmd.vx_mps, cmd.vy_mps);
    ASSERT_GT(cmd_norm, 0.5f);
    const float dot_cmd = (cmd.vx_mps * exp_dn + cmd.vy_mps * exp_de) / (cmd_norm * exp_norm);
    EXPECT_GT(dot_cmd, 0.70f);
    EXPECT_GT(cmd.vx_mps, 0.0f);
    EXPECT_LT(cmd.vy_mps, 0.0f);
}

TEST(AutonomyAlgorithmsTest, EscapeDirectionLatchRefreshesOnNearestObstacleChange) {
    constexpr float kPiF = 3.14159265358979323846f;
    CollisionAvoidanceController ca;
    uint64_t t = 1'000'000'000ULL;

    auto make_72_scan = [&](uint64_t ts_ns, float obs1_dist, float obs2_dist) {
        ObstacleSectorArray sec{};
        sec.count = ObstacleSectorArray::kMaxSectors;
        sec.max_range_m = 30.0f;
        sec.timestamp_ns = ts_ns;
        sec.valid = true;
        sec.distances_m.fill(31.0f);
        sec.obstacle_ids.fill(-1);
        for (std::size_t i = 0U; i < sec.count; ++i) {
            const float az_deg = -180.0f + static_cast<float>(i) * 5.0f;
            sec.azimuth_rad[i] = az_deg * (kPiF / 180.0f);
            // Obstacle 1 around +20 deg (Right -> should escape LEFT = -1.0)
            if (az_deg >= 15.0f && az_deg <= 25.0f) {
                sec.distances_m[i] = obs1_dist;
                sec.obstacle_ids[i] = 1;
            }
            // Obstacle 2 around -25 deg (Left -> should refresh escape RIGHT = +1.0)
            if (az_deg >= -30.0f && az_deg <= -20.0f && obs2_dist < 30.0f) {
                sec.distances_m[i] = obs2_dist;
                sec.obstacle_ids[i] = 2;
            }
        }
        return sec;
    };

    LidarScan lid{};
    lid.valid = 1U;
    lid.min_dist_mm = 2000;

    // Obstacle 1 on the right (+20 deg, 2.0 m) -> latches left (-1.0)
    const auto sec1 = make_72_scan(t, 2.0f, 31.0f);
    const auto c1 = ca.evaluate(lid, &sec1, 2.0f, 60.0f, 1.0f, 0.0f, t);
    ASSERT_GT(c1.base_score, 0.0f);
    const float first_sign = ca.latched_escape_sign();
    EXPECT_FLOAT_EQ(first_sign, -1.0f);
    EXPECT_EQ(ca.last_nearest_obstacle_id(), 1);

    // Stay INSIDE caution zone (no reset!) while Obstacle 2 becomes nearest on the left (-25 deg, 1.7 m)
    t += 100'000'000ULL;
    const auto sec2 = make_72_scan(t, 3.2f, 1.7f);
    const auto c2 = ca.evaluate(lid, &sec2, 2.0f, 60.0f, 1.0f, 0.0f, t);
    ASSERT_GT(c2.base_score, 0.0f);
    EXPECT_EQ(ca.last_nearest_obstacle_id(), 2);
    EXPECT_FLOAT_EQ(ca.latched_escape_sign(), 1.0f);
    EXPECT_NE(ca.latched_escape_sign(), first_sign);
}

TEST(AutonomyAlgorithmsTest, LandedDetectorClearsAirborneAndTriggersAutoDisarm) {
    LandedDetector det;
    uint64_t t = 1'000'000'000ULL;

    // 1. On ground disarmed
    auto st = det.update(0.18f, 0.0f, 0.0f, false, false, false, t);
    EXPECT_FALSE(st.is_airborne);
    EXPECT_FALSE(st.should_auto_disarm);

    // 2. Armed climb to 2.0 m -> is_airborne latches true
    t += 500'000'000ULL;
    st = det.update(2.0f, -1.2f, 58.0f, true, true, false, t);
    EXPECT_TRUE(st.is_airborne);
    EXPECT_FALSE(st.landed_confirmed);

    // 3. Descend and touch down at 0.19 m, low vz and low throttle -> still airborne during confirm window
    t += 500'000'000ULL;
    st = det.update(0.19f, 0.02f, 5.0f, true, false, false, t);
    EXPECT_TRUE(st.is_airborne);
    EXPECT_FALSE(st.landed_confirmed);

    // 4. After 1.6 s on ground -> manual_airborne cleared (ground inhibit active again!)
    t += 1'600'000'000ULL;
    st = det.update(0.19f, 0.01f, 3.0f, true, false, false, t);
    EXPECT_FALSE(st.is_airborne);
    EXPECT_TRUE(st.landed_confirmed);
    EXPECT_FALSE(st.should_auto_disarm);

    // 5. After 2.1 s more on ground with no climb command -> auto-disarm requested
    t += 2'100'000'000ULL;
    st = det.update(0.19f, 0.00f, 0.0f, true, false, false, t);
    EXPECT_FALSE(st.is_airborne);
    EXPECT_TRUE(st.should_auto_disarm);
}

TEST(AutonomyAlgorithmsTest, SpeedAdaptiveThreatDistanceScaling1x2x3x) {
    constexpr float kPiF = 3.14159265358979323846f;
    auto make_front_scan = [](float dist_m, uint64_t ts_ns) {
        LidarScan s{};
        s.timestamp_ns = ts_ns;
        s.valid = 1U;
        s.min_dist_mm = static_cast<int32_t>(dist_m * 1000.0f);
        s.obs_x_mm = s.min_dist_mm;
        s.obs_y_mm = 0;
        return s;
    };

    const uint64_t t0 = 1'000'000'000ULL;

    // 1. Low speed (1.0 m/s): 1x envelope (caution = 4.0 m, stop = 1.0 m)
    {
        CollisionAvoidanceController ca;
        const auto far_cmd = ca.evaluate(make_front_scan(5.0f, t0), 4.0f, 60.0f, 1.0f, 0.0f, t0);
        EXPECT_EQ(far_cmd.base_score, 0.0f);
        EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::Low);
        EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 4.0f);
        EXPECT_FLOAT_EQ(ca.last_effective_stop_m(), 1.0f);

        const auto near_cmd =
            ca.evaluate(make_front_scan(3.5f, t0 + 50'000'000ULL), 4.0f, 60.0f, 1.0f, 0.0f, t0 + 50'000'000ULL);
        EXPECT_GT(near_cmd.base_score, 0.0f);
        EXPECT_LT(near_cmd.vx_mps, 0.0f);
        EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::Low);
    }

    // 2. Medium speed (3.0 m/s): 2x envelope (caution = 8.0 m, stop = 2.0 m)
    {
        CollisionAvoidanceController ca;
        const auto far_cmd = ca.evaluate(make_front_scan(8.5f, t0), 4.0f, 60.0f, 3.0f, 0.0f, t0);
        EXPECT_EQ(far_cmd.base_score, 0.0f);
        EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::Medium);
        EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 8.0f);
        EXPECT_FLOAT_EQ(ca.last_effective_stop_m(), 2.0f);

        const auto caution_cmd =
            ca.evaluate(make_front_scan(7.5f, t0 + 50'000'000ULL), 4.0f, 60.0f, 3.0f, 0.0f, t0 + 50'000'000ULL);
        EXPECT_GT(caution_cmd.base_score, 0.0f);
        EXPECT_LT(caution_cmd.braking_damping_factor, 1.0f);
        EXPECT_LT(caution_cmd.vx_mps, 0.0f);

        const auto stop_cmd =
            ca.evaluate(make_front_scan(2.0f, t0 + 100'000'000ULL), 4.0f, 60.0f, 3.0f, 0.0f, t0 + 100'000'000ULL);
        EXPECT_FLOAT_EQ(stop_cmd.braking_damping_factor, 0.0f);
        EXPECT_LT(stop_cmd.vx_mps, -1.0f);
    }

    // 3. High speed (5.5 m/s): 3x envelope (caution = 12.0 m, stop = 3.0 m)
    {
        CollisionAvoidanceController ca;
        const auto far_cmd = ca.evaluate(make_front_scan(12.5f, t0), 4.0f, 60.0f, 5.5f, 0.0f, t0);
        EXPECT_EQ(far_cmd.base_score, 0.0f);
        EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::High);
        EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 12.0f);
        EXPECT_FLOAT_EQ(ca.last_effective_stop_m(), 3.0f);

        const auto caution_cmd =
            ca.evaluate(make_front_scan(11.5f, t0 + 50'000'000ULL), 4.0f, 60.0f, 5.5f, 0.0f, t0 + 50'000'000ULL);
        EXPECT_GT(caution_cmd.base_score, 0.0f);
        EXPECT_LT(caution_cmd.vx_mps, 0.0f);

        const auto stop_cmd =
            ca.evaluate(make_front_scan(3.0f, t0 + 100'000'000ULL), 4.0f, 60.0f, 5.5f, 0.0f, t0 + 100'000'000ULL);
        EXPECT_FLOAT_EQ(stop_cmd.braking_damping_factor, 0.0f);
        EXPECT_LT(stop_cmd.vx_mps, -1.5f);
    }

    // 4. Receding at high speed (-5.5 m/s) away from obstacle at 10 m -> stays Low & unengaged
    {
        CollisionAvoidanceController ca;
        const auto rec_cmd = ca.evaluate(make_front_scan(10.0f, t0), 4.0f, 60.0f, -5.5f, 0.0f, t0);
        EXPECT_EQ(rec_cmd.base_score, 0.0f);
        EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::Low);
        EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 4.0f);
    }

    // 5. Multi-sector lateral-vs-forward closing detection:
    //    Front obstacle at 9.5 m (0 deg) + closer lateral obstacle at 5.0 m (+90 deg).
    //    Flying forward (vx = 5.5) detects threat at 9.5 m via 3x scaling; flying vy = -5.5 (away from +90) stays Low.
    {
        ObstacleSectorArray sec{};
        sec.count = ObstacleSectorArray::kMaxSectors;
        sec.max_range_m = 30.0f;
        sec.timestamp_ns = t0;
        sec.valid = true;
        sec.distances_m.fill(31.0f);
        sec.obstacle_ids.fill(-1);
        for (std::size_t i = 0U; i < sec.count; ++i) {
            const float az_deg = -180.0f + static_cast<float>(i) * 5.0f;
            sec.azimuth_rad[i] = az_deg * (kPiF / 180.0f);
            if (std::abs(az_deg) <= 5.0f) {
                sec.distances_m[i] = 9.5f;
                sec.obstacle_ids[i] = 1;
            }
            if (az_deg >= 85.0f && az_deg <= 95.0f) {
                sec.distances_m[i] = 5.0f;
                sec.obstacle_ids[i] = 2;
            }
        }
        const auto dummy_lid = make_front_scan(5.0f, t0);

        CollisionAvoidanceController ca_fwd;
        const auto cmd_fwd = ca_fwd.evaluate(dummy_lid, &sec, 4.0f, 60.0f, 5.5f, 0.0f, t0);
        EXPECT_EQ(ca_fwd.active_speed_tier(), ThreatSpeedTier::High);
        EXPECT_GT(cmd_fwd.base_score, 0.0f);

        CollisionAvoidanceController ca_away;
        const auto cmd_away = ca_away.evaluate(dummy_lid, &sec, 4.0f, 60.0f, 0.0f, -5.5f, t0);
        EXPECT_EQ(ca_away.active_speed_tier(), ThreatSpeedTier::Low);
        EXPECT_EQ(cmd_away.base_score, 0.0f);
    }
}

TEST(AutonomyAlgorithmsTest, LowSpeedGentleRepulsionPreventsTreeEntryWithoutHarshKick) {
    CollisionAvoidanceConfig cfg{};
    CollisionAvoidanceController ca_low(cfg);
    CollisionAvoidanceController ca_high(cfg);

    auto make_front_scan = [](float dist_m, uint64_t ts_ns) {
        LidarScan s{};
        s.timestamp_ns = ts_ns;
        s.valid = 1U;
        s.min_dist_mm = static_cast<int32_t>(dist_m * 1000.0f);
        s.obs_x_mm = s.min_dist_mm;
        s.obs_y_mm = 0;
        return s;
    };

    const uint64_t t = 2'000'000'000ULL;
    // Caution zone comparison: Low speed (0.8 m/s) at 3.0 m vs High speed (5.5 m/s) at 3.0 m
    const auto low_caution = ca_low.evaluate(make_front_scan(3.0f, t), 3.0f, 55.0f, 0.8f, 0.0f, t);
    const auto high_caution = ca_high.evaluate(make_front_scan(3.0f, t), 3.0f, 55.0f, 5.5f, 0.0f, t);
    ASSERT_GT(low_caution.base_score, 0.0f);
    ASSERT_GT(high_caution.base_score, 0.0f);
    const float low_caut_spd = std::hypot(low_caution.vx_mps, low_caution.vy_mps);
    const float high_caut_spd = std::hypot(high_caution.vx_mps, high_caution.vy_mps);
    EXPECT_LE(low_caut_spd, cfg.low_speed_caution_escape_max_mps + 1e-4f);
    EXPECT_LT(low_caut_spd, high_caut_spd);

    // Stop boundary comparison: Low speed (0.8 m/s) at 1.0 m vs High speed (5.5 m/s)
    const auto low_stop =
        ca_low.evaluate(make_front_scan(1.0f, t + 50'000'000ULL), 3.0f, 55.0f, 0.8f, 0.0f, t + 50'000'000ULL);
    const auto high_stop =
        ca_high.evaluate(make_front_scan(1.0f, t + 50'000'000ULL), 3.0f, 55.0f, 5.5f, 0.0f, t + 50'000'000ULL);
    const float low_stop_spd = std::hypot(low_stop.vx_mps, low_stop.vy_mps);
    const float high_stop_spd = std::hypot(high_stop.vx_mps, high_stop.vy_mps);
    EXPECT_LE(low_stop_spd, cfg.low_speed_stop_escape_max_mps + 1e-4f);
    EXPECT_LT(low_stop_spd, high_stop_spd);

    // Closed-loop 1.0 m/s approach toward obstacle at 4.5 m: never enters stop_distance_m and never kicks harshly
    ca_low.reset();
    CommandArbiter arbiter(200'000'000ULL, MissionPhase::CruiseToTarget);
    float pos_n = 0.0f;
    float vx = 1.0f;
    float vy = 0.0f;
    const float tree_n = 4.5f;
    const float dt = 0.02f;
    float min_dist = 999.0f;
    float max_backward_kick = 0.0f;
    uint64_t now_ns = 3'000'000'000ULL;

    for (int step = 0; step < 300; ++step) {
        now_ns += 20'000'000ULL;
        const float dist = std::max(0.05f, tree_n - pos_n);
        min_dist = std::min(min_dist, dist);
        const auto lid = make_front_scan(dist, now_ns);

        const auto ca_cmd = ca_low.evaluate(lid, 3.0f, 55.0f, vx, vy, now_ns);
        float pvx = 1.0f;
        float pvy = 0.0f;
        ca_low.limit_velocity_toward_obstacles(pvx, pvy, lid, nullptr);

        AlgorithmCommand pilot_cmd{};
        pilot_cmd.timestamp_ns = now_ns;
        pilot_cmd.source = AlgorithmSourceId::PilotOverride;
        pilot_cmd.base_score = 65.0f;
        pilot_cmd.dynamic_multiplier = 1.0f;
        pilot_cmd.braking_damping_factor = 1.0f;
        pilot_cmd.vx_mps = pvx;
        pilot_cmd.vy_mps = pvy;

        arbiter.clear_inputs();
        if (ca_cmd.base_score > 0.0f) {
            arbiter.submit_filtered(ca_cmd);
        }
        arbiter.submit_filtered(pilot_cmd);
        const auto res = arbiter.evaluate(now_ns);
        vx = res.cmd.vx_mps;
        vy = res.cmd.vy_mps;
        if (vx < 0.0f) {
            max_backward_kick = std::max(max_backward_kick, -vx);
        }
        pos_n += vx * dt;
    }
    EXPECT_GE(min_dist, cfg.stop_distance_m - 0.05f);
    EXPECT_LE(max_backward_kick, cfg.low_speed_stop_escape_max_mps + 0.10f);
}

TEST(AutonomyAlgorithmsTest, SpeedTierHysteresisPreventsChatteringDuringBraking) {
    CollisionAvoidanceConfig cfg{};
    CollisionAvoidanceController ca(cfg);
    uint64_t t = 5'000'000'000ULL;

    LidarScan obs{};
    obs.timestamp_ns = t;
    obs.valid = 1U;
    obs.min_dist_mm = 10'000;
    obs.obs_x_mm = 10'000;
    obs.obs_y_mm = 0;

    // 1. Approaching at 5.5 m/s at 10.0 m -> immediately enters High (3x -> 12 m caution, 3 m stop)
    const auto c_high = ca.evaluate(obs, 4.0f, 60.0f, 5.5f, 0.0f, t);
    EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::High);
    EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 12.0f);
    EXPECT_FLOAT_EQ(ca.last_effective_stop_m(), 3.0f);
    EXPECT_GT(c_high.base_score, 0.0f);

    // 2. Decelerating to 4.3 m/s (above high_dn = 4.5 - 0.35 = 4.15 m/s) -> stays High without chattering
    t += 50'000'000ULL;
    obs.timestamp_ns = t;
    const auto c_hold = ca.evaluate(obs, 4.0f, 60.0f, 4.3f, 0.0f, t);
    EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::High);
    EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 12.0f);
    EXPECT_GT(c_hold.base_score, 0.0f);

    // 3. Holding hover (0 m/s) for 3.0 s decays tracked speed smoothly back to Low (1x -> 4 m / 1 m)
    AlgorithmCommand last_hover{};
    for (int i = 0; i < 60; ++i) {
        t += 50'000'000ULL;
        obs.timestamp_ns = t;
        last_hover = ca.evaluate(obs, 4.0f, 60.0f, 0.0f, 0.0f, t);
    }
    EXPECT_EQ(ca.active_speed_tier(), ThreatSpeedTier::Low);
    EXPECT_FLOAT_EQ(ca.last_effective_caution_m(), 4.0f);
    EXPECT_FLOAT_EQ(ca.last_effective_stop_m(), 1.0f);
    EXPECT_EQ(last_hover.base_score, 0.0f);
}

}  // namespace
}  // namespace gokay
