#include "gokay/arbiter.hpp"
#include "gokay/autonomous_nav.hpp"
#include "gokay/collision_avoidance.hpp"
#include "gokay/density_filter.hpp"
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

}  // namespace
}  // namespace gokay
