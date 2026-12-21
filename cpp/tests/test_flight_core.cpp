#include "gokay/flight_core.hpp"
#include "gokay/clock.hpp"
#include "gokay/shm_bus.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <string>

namespace {

using namespace gokay;

std::string unique_prefix(const char* tag) {
    return "/" + std::string(tag) + "_" + std::to_string(static_cast<long>(::getpid()));
}

FlightCoreShmConfig make_shm_cfg(const std::string& p) {
    FlightCoreShmConfig c;
    c.shm_safety_state = p + "_st";
    c.shm_safety_status = p + "_ss";
    c.shm_final_cmd = p + "_cmd";
    c.shm_sensor_gps = p + "_gps";
    c.shm_sensor_radar = p + "_rad";
    c.shm_sensor_motors = p + "_mot";
    c.shm_sensor_lidar = p + "_lid";
    c.shm_vision_target = p + "_vis";
    c.shm_module_id = p + "_mod";
    c.shm_mavlink_hb = p + "_hb";
    c.shm_battery_status = p + "_bat";
    return c;
}

void cleanup_shm_cfg(const FlightCoreShmConfig& c) {
    unlink_shm_object(c.shm_safety_state);
    unlink_shm_object(c.shm_safety_status);
    unlink_shm_object(c.shm_final_cmd);
    unlink_shm_object(c.shm_sensor_gps);
    unlink_shm_object(c.shm_sensor_radar);
    unlink_shm_object(c.shm_sensor_motors);
    unlink_shm_object(c.shm_sensor_lidar);
    unlink_shm_object(c.shm_vision_target);
    unlink_shm_object(c.shm_module_id);
    unlink_shm_object(c.shm_mavlink_hb);
    unlink_shm_object(c.shm_battery_status);
}

SyncedSensorBundle make_nominal_bundle(uint64_t ts_ns,
                                       double north_m = 10.0,
                                       double east_m = 5.0,
                                       double alt_m = 5.0,
                                       double roll_deg = 1.0,
                                       double pitch_deg = 1.0,
                                       double yaw_deg = 0.0) {
    SyncedSensorBundle b{};
    b.bundle_id = 1ULL;
    b.sync_timestamp_ns = ts_ns;
    b.gps.timestamp_ns = ts_ns;
    b.gps.north_mm = static_cast<int64_t>(std::llround(north_m * 1000.0));
    b.gps.east_mm = static_cast<int64_t>(std::llround(east_m * 1000.0));
    b.gps.down_mm = static_cast<int32_t>(std::llround(-alt_m * 1000.0));
    b.gps.hdop_cm = 45U;
    b.gps.fix_type = 6U;
    b.gps.valid = 1U;

    b.radar.timestamp_ns = ts_ns;
    b.radar.surface_dist_mm = static_cast<int32_t>(std::llround(alt_m * 1000.0));
    b.radar.vertical_vel_mmps = 50;
    b.radar.signal_quality_pct = 98U;
    b.radar.valid = 1U;

    b.motors.timestamp_ns = ts_ns;
    b.motors.motor_count = 4U;
    b.motors.throttle_cpct = 6600U;
    b.motors.roll_cdeg = static_cast<int16_t>(std::llround(roll_deg * 100.0));
    b.motors.pitch_cdeg = static_cast<int16_t>(std::llround(pitch_deg * 100.0));
    b.motors.yaw_cdeg = static_cast<uint16_t>(std::llround(yaw_deg * 100.0));
    b.motors.armed = 1U;
    b.motors.valid = 1U;

    b.centroid_ned_m = {north_m, east_m, -alt_m};
    b.centroid_altitude_agl_m = alt_m;
    return b;
}

TEST(FlightCoreTest, DensityFilterOutlierSuppressionAndMajorityFailClosed) {
    DensityConsensusFilter filter;
    uint64_t t = 1'000'000'000ULL;

    for (int i = 0; i < 4; ++i) {
        AlgorithmCommand c{};
        c.timestamp_ns = t + static_cast<uint64_t>(i) * 10'000'000ULL;
        c.source = AlgorithmSourceId::AutonomousNav;
        c.base_score = 50.0f;
        c.vx_mps = 2.0f;
        c.request_payload_actuate = false;
        (void)filter.filter(c);
    }

    // Transient spike at 9.5 m/s must be rejected by dominant 2.0 m/s bin
    AlgorithmCommand spike{};
    spike.timestamp_ns = t + 45'000'000ULL;
    spike.source = AlgorithmSourceId::AutonomousNav;
    spike.base_score = 50.0f;
    spike.vx_mps = 9.5f;
    const auto out = filter.filter(spike);
    EXPECT_NEAR(out.vx_mps, 2.0f, 0.05f);

    // Majority vote fail-closed on tie
    DensityConsensusFilter vote_filter;
    AlgorithmCommand v1{};
    v1.timestamp_ns = 2'000'000'000ULL;
    v1.source = AlgorithmSourceId::PrecisionLanding;
    v1.request_payload_actuate = true;
    EXPECT_TRUE(vote_filter.filter(v1).request_payload_actuate);

    AlgorithmCommand v2 = v1;
    v2.timestamp_ns += 10'000'000ULL;
    v2.request_payload_actuate = false; // 1 true, 1 false tie -> false!
    EXPECT_FALSE(vote_filter.filter(v2).request_payload_actuate);
}

TEST(FlightCoreTest, CommandArbiterPriorityWeightingAndBrakingDamping) {
    CommandArbiter arbiter(150'000'000ULL, MissionPhase::CruiseToTarget);
    const uint64_t now_ns = 5'000'000'000ULL;

    AlgorithmCommand nav{};
    nav.timestamp_ns = now_ns;
    nav.source = AlgorithmSourceId::AutonomousNav;
    nav.base_score = 50.0f;
    nav.dynamic_multiplier = 1.0f;
    nav.braking_damping_factor = 1.0f;
    nav.vx_mps = 4.0f;

    AlgorithmCommand pilot{};
    pilot.timestamp_ns = now_ns;
    pilot.source = AlgorithmSourceId::PilotOverride;
    pilot.base_score = 100.0f;
    pilot.dynamic_multiplier = 1.0f;
    pilot.braking_damping_factor = 1.0f;
    pilot.vx_mps = 5.0f;

    AlgorithmCommand col{};
    col.timestamp_ns = now_ns;
    col.source = AlgorithmSourceId::CollisionAvoidance;
    col.base_score = 90.0f;
    col.dynamic_multiplier = 1.1f; // effective 99.0
    col.braking_damping_factor = 0.2f;
    col.vx_mps = 0.0f;

    arbiter.submit_filtered(nav);
    arbiter.submit_filtered(pilot);
    arbiter.submit_filtered(col);

    const auto res = arbiter.evaluate(now_ns);
    EXPECT_EQ(res.dominant_source, AlgorithmSourceId::PilotOverride);
    EXPECT_NEAR(res.cmd.braking_factor, 0.2f, 1e-4f);
    // Weighted avg ~ (50*4 + 100*5 + 99*0)/(50+100+99) * 0.2 = 700/249 * 0.2 = 0.5622
    EXPECT_NEAR(res.cmd.vx_mps, 0.5622f, 0.02f);

    // Purging stale inputs falls back to safe zero velocity
    const auto stale_res = arbiter.evaluate(now_ns + 200'000'000ULL);
    EXPECT_EQ(stale_res.dominant_source, AlgorithmSourceId::None);
    EXPECT_FLOAT_EQ(stale_res.cmd.vx_mps, 0.0f);
}

TEST(FlightCoreTest, SensorHealthAndFaultMonitorBomLidarGpsSpoofAndBattery) {
    SensorHealthEvaluator health;
    SystemFaultMonitor faults; // lidar_installed defaults to false (BOM-aligned)

    uint64_t t = 10'000'000'000ULL;
    auto b1 = make_nominal_bundle(t, 10.0, 5.0, 4.0);
    faults.evaluate_bundle(b1);
    auto snap = health.evaluate(b1, faults.gps_spoof_active(), false);
    EXPECT_FLOAT_EQ(snap.lidar_score, 1.0f);
    EXPECT_EQ(snap.mode, DegradationMode::Nominal);
    EXPECT_FALSE(faults.lidar_fault_active());
    EXPECT_EQ(faults.counts().lidar_blinded, 0ULL);

    // GPS spoof jump (40 m in 100 ms) -> GPS_SPOOF + EmergencyHold
    t += 100'000'000ULL;
    auto b_spoof = make_nominal_bundle(t, 50.0, 5.0, 4.0);
    faults.evaluate_bundle(b_spoof);
    EXPECT_TRUE(faults.gps_spoof_active());
    snap = health.evaluate(b_spoof, faults.gps_spoof_active(), false);
    EXPECT_EQ(snap.mode, DegradationMode::EmergencyHold);

    // Recover GPS position
    t += 100'000'000ULL;
    auto b_rec = make_nominal_bundle(t, 10.2, 5.1, 4.0);
    faults.evaluate_bundle(b_rec);
    EXPECT_FALSE(faults.gps_spoof_active());

    // 12S8P Battery warning (<= 43.2 V) -> ReturnToHome; critical (<= 41.4 V) -> vertical LAND
    FlightCommand cmd{};
    cmd.vx_mps = 3.0f;
    cmd.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);
    cmd.payload_act_approved = 1U;

    EXPECT_TRUE(faults.evaluate_battery(43.0f, 70.0f, 19.0f, 38.0f));
    EXPECT_EQ(faults.battery_state(), BatteryHealthState::Warning);
    auto safe_warn = faults.enforce_command(cmd);
    EXPECT_EQ(safe_warn.mission_phase, static_cast<uint8_t>(MissionPhase::ReturnToHome));
    EXPECT_EQ(safe_warn.payload_act_approved, 0U);

    EXPECT_TRUE(faults.evaluate_battery(41.2f, 70.0f, 9.0f, 38.0f));
    EXPECT_EQ(faults.battery_state(), BatteryHealthState::Critical);
    auto safe_crit = faults.enforce_command(cmd);
    EXPECT_FLOAT_EQ(safe_crit.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(safe_crit.vz_mps, 0.35f);
    EXPECT_EQ(safe_crit.mission_phase, static_cast<uint8_t>(MissionPhase::PrecisionLanding));
}

TEST(FlightCoreTest, MissionFsmPayloadExecuteProfileGateAndLockout) {
    EXPECT_EQ(fsm_phase_name(kPayloadExecutePhase), "PAYLOAD_EXECUTE");

    ModuleProfileManager profiles;
    MissionFsmConfig fsm_cfg{};
    uint64_t t = 1'000'000'000ULL;
    MissionStateMachine fsm(profiles, fsm_cfg, MissionPhase::Idle, t);

    MissionInputs in{};
    in.is_armed = true;
    in.watchdog_ok = true;
    in.sensors_healthy = true;
    in.geofence_ok = true;

    // 1. Idle -> Takeoff -> CruiseToTarget
    t += 50'000'000ULL;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 0.0, 0.0, 0.5), in), MissionPhase::Takeoff);
    t += 50'000'000ULL;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 0.0, 0.0, 3.0), in), MissionPhase::CruiseToTarget);

    // 2. Vision candidate -> TargetVerify -> DescendAndAlign -> PAYLOAD_EXECUTE
    t += 50'000'000ULL;
    auto b_cand = make_nominal_bundle(t, 10.0, 0.0, 4.0);
    b_cand.vision_available = true;
    b_cand.vision.valid = 1U;
    b_cand.vision.target_detected = 1U;
    b_cand.vision.conf_q16 = static_cast<uint32_t>(0.90f * 65536.0f);
    EXPECT_EQ(fsm.evaluate_bundle(b_cand, in), MissionPhase::TargetVerify);

    t += 50'000'000ULL;
    in.target_verified = true;
    auto b_ver = make_nominal_bundle(t, 10.0, 0.0, 3.0);
    b_ver.target_offset_from_centroid_m = Vec3d{1.0, 0.0, 0.0};
    EXPECT_EQ(fsm.evaluate_bundle(b_ver, in), MissionPhase::DescendAndAlign);

    t += 50'000'000ULL;
    auto b_align = make_nominal_bundle(t, 10.0, 0.0, 2.0);
    b_align.target_offset_from_centroid_m = Vec3d{0.10, 0.05, 0.0};
    EXPECT_EQ(fsm.evaluate_bundle(b_align, in), kPayloadExecutePhase);

    // SafeIdle (ModuleMode::None) rejects payload execution even when armed & commanded
    in.actuation_commanded = true;
    in.payload_execution_confirmed = true;
    t += 20'000'000ULL;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 10.0, 0.0, 2.0), in), kPayloadExecutePhase);
    EXPECT_FALSE(fsm.last_execution_report().profile_allowed);
    EXPECT_FALSE(fsm.execution_confirmed());

    // Select Mode2 (Agricultural Spray: alt 1..10 m, tilt <= 15, |vz| <= 1.0) -> confirms & RTH!
    ASSERT_EQ(profiles.select_mode(ModuleMode::Mode2, false), ModeChangeResult::Accepted);
    t += 20'000'000ULL;
    in.requested_actuator_mask = kSprayPumpMosfet;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 10.0, 0.0, 2.0), in), MissionPhase::ReturnToHome);
    EXPECT_TRUE(fsm.execution_confirmed());

    // Home arrival -> PrecisionLanding -> Completed
    t += 50'000'000ULL;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 0.5, 0.2, 0.8), in), MissionPhase::PrecisionLanding);
    t += 50'000'000ULL;
    EXPECT_EQ(fsm.evaluate_bundle(make_nominal_bundle(t, 0.1, 0.1, 0.15), in), MissionPhase::Completed);

    // Single-attempt lockout on failed separation/execution timeout
    ModuleProfileManager prof2;
    ASSERT_EQ(prof2.select_mode(ModuleMode::Mode3, false), ModeChangeResult::Accepted);
    uint64_t t2 = 10'000'000'000ULL;
    MissionStateMachine fsm2(prof2, fsm_cfg, kPayloadExecutePhase, t2);
    MissionInputs in2{};
    in2.is_armed = true;
    in2.watchdog_ok = true;
    in2.sensors_healthy = true;
    in2.geofence_ok = true;
    in2.actuation_commanded = true;
    in2.payload_execution_confirmed = false;
    (void)fsm2.evaluate_bundle(make_nominal_bundle(t2, 0.0, 0.0, 2.0), in2);
    EXPECT_EQ(fsm2.current_phase(), kPayloadExecutePhase);
    // Advance > 1500 ms without confirmation -> lockout + Rtl
    t2 += 1'600'000'000ULL;
    EXPECT_EQ(fsm2.evaluate_bundle(make_nominal_bundle(t2, 0.0, 0.0, 2.0), in2), MissionPhase::Rtl);
    EXPECT_TRUE(fsm2.execution_lockout());
    // Re-entry to PAYLOAD_EXECUTE denied and redirected to Rtl
    EXPECT_TRUE(fsm2.transition_to(kPayloadExecutePhase, t2 + 10'000'000ULL) || fsm2.current_phase() == MissionPhase::Rtl);
    EXPECT_EQ(fsm2.current_phase(), MissionPhase::Rtl);
}

TEST(FlightCoreTest, SafetySupervisorEnvelopeLimitsMavlinkRtlAndSafetydTrip) {
    ModuleProfileManager profiles;
    SystemFaultMonitor faults;
    MissionStateMachine fsm(profiles, {}, MissionPhase::CruiseToTarget, 0ULL);
    SafetySupervisor sup(profiles, faults, &fsm);

    uint64_t t = 5'000'000'000ULL;
    FlightCommand raw{};
    raw.vx_mps = 20.0f;
    raw.vy_mps = 0.0f;
    raw.vz_mps = -10.0f; // aggressive climb
    raw.yaw_rate_dps = 120.0f;
    raw.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::PilotOverride);
    raw.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);

    // 1. Nominal speed/climb/yaw clamp + altitude ceiling + geofence radial clamp
    auto b_edge = make_nominal_bundle(t, 125.0, 0.0, 46.0);
    SensorHealthSnapshot h{};
    h.mode = DegradationMode::Nominal;
    h.radar_score = 1.0f;

    SupervisorInputContext ctx{};
    ctx.bundle = &b_edge;
    ctx.health = &h;
    ctx.safetyd_link_ok = true;
    ctx.mavlink_connected = true;
    ctx.now_ns = t;

    const auto clamped = sup.enforce(raw, ctx);
    EXPECT_FLOAT_EQ(clamped.vx_mps, 0.0f); // Northward outward velocity blocked at 125m geofence
    EXPECT_FLOAT_EQ(clamped.vz_mps, 0.0f); // Climb blocked at 46m > 45m ceiling
    EXPECT_FLOAT_EQ(clamped.yaw_rate_dps, 60.0f);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kGeofenceLimit, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kAltitudeCeiling, 0U);

    // 2. Tilt > 35 deg zeroes horizontal velocity
    auto b_tilt = make_nominal_bundle(t, 0.0, 0.0, 5.0, 38.0, 0.0, 0.0);
    ctx.bundle = &b_tilt;
    const auto tilt_safe = sup.enforce(raw, ctx);
    EXPECT_FLOAT_EQ(tilt_safe.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(tilt_safe.yaw_rate_dps, 0.0f);

    // 3. Degraded speed limit (1.2 m/s)
    auto b_nom = make_nominal_bundle(t, 10.0, 0.0, 5.0);
    ctx.bundle = &b_nom;
    h.mode = DegradationMode::DegradedCautious;
    const auto deg_safe = sup.enforce(raw, ctx);
    EXPECT_NEAR(deg_safe.vx_mps, 1.2f, 1e-3f);

    // 4. MAVLink disconnect >= 1500 ms -> RTL latched
    h.mode = DegradationMode::Nominal;
    ctx.mavlink_connected = false;
    (void)sup.enforce(raw, ctx);
    EXPECT_FALSE(sup.mavlink_rtl_latched());
    ctx.now_ns = t + 1'550'000'000ULL;
    const auto mav_rtl = sup.enforce(raw, ctx);
    EXPECT_TRUE(sup.mavlink_rtl_latched());
    EXPECT_EQ(mav_rtl.mission_phase, static_cast<uint8_t>(MissionPhase::Rtl));
    EXPECT_EQ(fsm.current_phase(), MissionPhase::Rtl);

    // 5. gokay_safetyd trip -> EmergencyHold
    ctx.mavlink_connected = true;
    SafetyStatus ss{};
    ss.watchdog_tripped = 1U;
    ctx.safetyd_status = &ss;
    const auto wd_safe = sup.enforce(raw, ctx);
    EXPECT_EQ(wd_safe.watchdog_tripped, 1U);
    EXPECT_EQ(wd_safe.mission_phase, static_cast<uint8_t>(MissionPhase::EmergencyHold));
}

TEST(FlightCoreTest, Standby5HzSixtySecondsZeroFalseStaleDrops) {
    const std::string p = unique_prefix("fc_5hz");
    const auto shm_cfg = make_shm_cfg(p);
    cleanup_shm_cfg(shm_cfg);

    ShmTripleWriter<SafetyStatus> ss_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ASSERT_TRUE(ss_w.open(shm_cfg.shm_safety_status, ChannelId::SafetyStatus));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));

    FlightCoreConfig cfg{};
    cfg.standby_5hz = true;
    FlightCore core(cfg);
    ASSERT_EQ(core.profile_manager().select_mode(ModuleMode::Mode1, false), ModeChangeResult::Accepted);
    ASSERT_TRUE(core.open_shm(shm_cfg));

    uint64_t t_ns = 1'000'000'000ULL;
    // Simulate 60 seconds (300 ticks @ 200 ms = 5 Hz) without Vision or LiDAR SHM writers
    for (uint64_t tick = 1U; tick <= 300U; ++tick) {
        SafetyStatus ss{};
        ss.seq = tick;
        ss.timestamp_ns = t_ns;
        ASSERT_TRUE(ss_w.publish(ss));

        MavlinkHeartbeat hb{};
        hb.seq = tick;
        hb.timestamp_ns = t_ns;
        hb.pixhawk_connected = 1U;
        ASSERT_TRUE(hb_w.publish(hb));

        GpsRtk gps{};
        gps.seq = tick;
        gps.timestamp_ns = t_ns;
        gps.hdop_cm = 45U;
        gps.fix_type = 6U;
        gps.valid = 1U;
        ASSERT_TRUE(gps_w.publish(gps));

        RadarAlt rad{};
        rad.seq = tick;
        rad.timestamp_ns = t_ns;
        rad.surface_dist_mm = 0;
        rad.signal_quality_pct = 98U;
        rad.valid = 1U;
        ASSERT_TRUE(rad_w.publish(rad));

        MotorImu mot{};
        mot.seq = tick;
        mot.timestamp_ns = t_ns;
        mot.motor_count = 4U;
        mot.valid = 1U;
        ASSERT_TRUE(mot_w.publish(mot));

        const auto res = core.step(t_ns);
        ASSERT_TRUE(res.synced_bundle_ok);
        EXPECT_FALSE(res.vision_available);
        EXPECT_EQ(res.degradation_mode, DegradationMode::Nominal);

        // Emit keepalive during 5 Hz sleep interval so safetyd never times out at 200 ms
        core.publish_watchdog_keepalive(t_ns + 50'000'000ULL);
        core.publish_watchdog_keepalive(t_ns + 100'000'000ULL);
        core.publish_watchdog_keepalive(t_ns + 150'000'000ULL);
        t_ns += 200'000'000ULL;
    }

    const auto stats = core.time_sync().stats();
    EXPECT_EQ(stats.synced_bundles, 300ULL);
    EXPECT_EQ(stats.dropped_stale_or_missing, 0ULL);
    EXPECT_EQ(stats.dropped_skew, 0ULL);
    EXPECT_EQ(core.fault_monitor().counts().lidar_blinded, 0ULL);

    core.close(true);
    ss_w.close(true);
    hb_w.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    cleanup_shm_cfg(shm_cfg);
}

TEST(FlightCoreTest, EmptyAndStaleVision30sNeverBlocksAndMaintainsConstantCadence) {
    const std::string p = unique_prefix("fc_novis");
    const auto shm_cfg = make_shm_cfg(p);
    cleanup_shm_cfg(shm_cfg);

    ShmTripleWriter<SafetyStatus> ss_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ShmTripleWriter<VisionTarget> vis_w;
    ASSERT_TRUE(ss_w.open(shm_cfg.shm_safety_status, ChannelId::SafetyStatus));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));
    ASSERT_TRUE(vis_w.open(shm_cfg.shm_vision_target, ChannelId::VisionTarget));

    FlightCore core;
    ASSERT_TRUE(core.open_shm(shm_cfg));

    ShmRingReader<FlightCommand> cmd_r;
    ASSERT_TRUE(cmd_r.open(shm_cfg.shm_final_cmd, ChannelId::FinalFlightCmd, 16U));

    uint64_t t_ns = 10'000'000'000ULL;
    const auto wall_start = std::chrono::steady_clock::now();

    // 1500 ticks @ 50 Hz (20 ms step) = 30 seconds simulated flight
    // Vision SHM is completely empty for first 15s, then 1 frozen stale frame for last 15s
    for (uint64_t tick = 1U; tick <= 1500U; ++tick) {
        SafetyStatus ss{};
        ss.seq = tick;
        ss.timestamp_ns = t_ns;
        ASSERT_TRUE(ss_w.publish(ss));

        MavlinkHeartbeat hb{};
        hb.seq = tick;
        hb.timestamp_ns = t_ns;
        hb.pixhawk_connected = 1U;
        ASSERT_TRUE(hb_w.publish(hb));

        GpsRtk gps{};
        gps.seq = tick;
        gps.timestamp_ns = t_ns;
        gps.hdop_cm = 45U;
        gps.fix_type = 6U;
        gps.valid = 1U;
        ASSERT_TRUE(gps_w.publish(gps));

        RadarAlt rad{};
        rad.seq = tick;
        rad.timestamp_ns = t_ns;
        rad.surface_dist_mm = 4000;
        rad.signal_quality_pct = 98U;
        rad.valid = 1U;
        ASSERT_TRUE(rad_w.publish(rad));

        MotorImu mot{};
        mot.seq = tick;
        mot.timestamp_ns = t_ns;
        mot.motor_count = 4U;
        mot.armed = 1U;
        mot.valid = 1U;
        ASSERT_TRUE(mot_w.publish(mot));

        if (tick == 750U) {
            // Publish one single frozen vision frame that becomes stale > 150 ms afterward
            VisionTarget vt{};
            vt.seq = 1U;
            vt.capture_ts_ns = t_ns - 500'000'000ULL;
            vt.publish_ts_ns = t_ns - 500'000'000ULL;
            vt.target_detected = 1U;
            vt.valid = 1U;
            ASSERT_TRUE(vis_w.publish(vt));
        }

        const auto res = core.step(t_ns);
        ASSERT_TRUE(res.synced_bundle_ok);
        EXPECT_FALSE(res.vision_available);

        FlightCommand out_cmd{};
        EXPECT_EQ(cmd_r.pop(out_cmd, 0ULL, t_ns, false), ShmReadStatus::Ok);
        t_ns += 20'000'000ULL;
    }

    const auto wall_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - wall_start).count();
    // 1500 control ticks must complete in well under 2000 ms (non-blocking bounded)
    EXPECT_LT(wall_elapsed_ms, 2000);
    EXPECT_EQ(core.time_sync().stats().synced_bundles, 1500ULL);
    EXPECT_EQ(core.time_sync().stats().dropped_stale_or_missing, 0ULL);

    cmd_r.close();
    core.close(true);
    ss_w.close(true);
    hb_w.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    vis_w.close(true);
    cleanup_shm_cfg(shm_cfg);
}

TEST(FlightCoreTest, SafetySupervisorBundleNullptrAndHealthNullptrFailClosed) {
    ModuleProfileManager profiles;
    ASSERT_EQ(profiles.select_mode(ModuleMode::Mode1, false), ModeChangeResult::Accepted);
    SystemFaultMonitor faults;
    SafetySupervisor sup(profiles, faults, nullptr);

    const uint64_t t = 5'000'000'000ULL;
    FlightCommand raw{};
    raw.vx_mps = 20.0f;
    raw.vy_mps = 0.0f;
    raw.vz_mps = -10.0f;
    raw.yaw_rate_dps = 120.0f;
    raw.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::PilotOverride);
    raw.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);

    // 1. bundle == nullptr MUST STILL enforce degraded speed, climb, descent, yaw clamps & deny payload
    SupervisorInputContext ctx_null{};
    ctx_null.bundle = nullptr;
    ctx_null.health = nullptr;
    ctx_null.safetyd_link_ok = true;
    ctx_null.mavlink_connected = true;
    ctx_null.is_armed = true;
    ctx_null.geofence_ok = true;
    ctx_null.payload_act_requested = true;
    ctx_null.requested_actuator_mask = kGasPump;
    ctx_null.now_ns = t;

    const auto clamped = sup.enforce(raw, ctx_null);
    EXPECT_EQ(clamped.payload_act_approved, 0U);
    EXPECT_NEAR(clamped.vx_mps, config::kSupervisorDegradedSpeedMps, 1e-3f);
    EXPECT_NEAR(clamped.vz_mps, -config::kSupervisorMaxClimbSpeedMps, 1e-3f);
    EXPECT_NEAR(clamped.yaw_rate_dps, config::kSupervisorMaxYawRateDps, 1e-3f);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kSensorLossFailsafe, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kSpeedClamp, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kClimbClamp, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kYawClamp, 0U);

    // 2. bundle != nullptr && health == nullptr MUST NOT fail-open payload actuation!
    auto b_ok = make_nominal_bundle(t, 0.0, 0.0, 2.0);
    SupervisorInputContext ctx_no_health = ctx_null;
    ctx_no_health.bundle = &b_ok;
    ctx_no_health.health = nullptr;
    const auto denied_no_health = sup.enforce(raw, ctx_no_health);
    EXPECT_EQ(denied_no_health.payload_act_approved, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kProfileGateDenied, 0U);
}

TEST(FlightCoreTest, SensorLossFailsafeClampsAndZeroesPayloadSafetyMask) {
    const std::string p = unique_prefix("fc_sloss");
    const auto shm_cfg = make_shm_cfg(p);
    cleanup_shm_cfg(shm_cfg);

    ShmTripleWriter<SafetyStatus> ss_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ShmTripleWriter<gokay_battery_status_t> bat_w;
    ASSERT_TRUE(ss_w.open(shm_cfg.shm_safety_status, ChannelId::SafetyStatus));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));
    ASSERT_TRUE(bat_w.open(shm_cfg.shm_battery_status,
                           static_cast<ChannelId>(GOKAY_SHM_BATTERY_STATUS)));

    FlightCore core;
    ASSERT_EQ(core.profile_manager().select_mode(ModuleMode::Mode1, false),
              ModeChangeResult::Accepted);
    ASSERT_TRUE(core.open_shm(shm_cfg));

    uint64_t t_ns = 20'000'000'000ULL;
    auto publish_all = [&](uint64_t seq, uint64_t ts) {
        SafetyStatus ss{};
        ss.seq = seq;
        ss.timestamp_ns = ts;
        ASSERT_TRUE(ss_w.publish(ss));

        MavlinkHeartbeat hb{};
        hb.seq = seq;
        hb.timestamp_ns = ts;
        hb.pixhawk_connected = 1U;
        ASSERT_TRUE(hb_w.publish(hb));

        GpsRtk gps{};
        gps.seq = seq;
        gps.timestamp_ns = ts;
        gps.hdop_cm = 45U;
        gps.fix_type = 6U;
        gps.valid = 1U;
        ASSERT_TRUE(gps_w.publish(gps));

        RadarAlt rad{};
        rad.seq = seq;
        rad.timestamp_ns = ts;
        rad.surface_dist_mm = 3000;
        rad.signal_quality_pct = 98U;
        rad.valid = 1U;
        ASSERT_TRUE(rad_w.publish(rad));

        MotorImu mot{};
        mot.seq = seq;
        mot.timestamp_ns = ts;
        mot.motor_count = 4U;
        mot.armed = 1U;
        mot.valid = 1U;
        ASSERT_TRUE(mot_w.publish(mot));

        gokay_battery_status_t bat{};
        bat.seq = seq;
        bat.timestamp_ns = ts;
        bat.hw_timestamp_ns = ts;
        bat.voltage_mv = 48000U;
        bat.current_ma = 25000;
        bat.pdb_temp_cdeg = 3500;
        bat.remaining_pct = 85U;
        bat.cells_count = 12U;
        bat.valid = 1U;
        ASSERT_TRUE(bat_w.publish(bat));
    };

    // Nominal step -> all 4 payload safety bits set (0x0F)
    publish_all(1U, t_ns);
    const auto nom = core.step(t_ns);
    ASSERT_TRUE(nom.synced_bundle_ok);
    EXPECT_FALSE(nom.sensor_loss_failsafe);
    EXPECT_EQ(nom.consecutive_sensor_loss_ticks, 0ULL);
    EXPECT_TRUE(nom.battery_ok);
    EXPECT_EQ(nom.safety_state.payload_safety_ok_mask, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK);

    // Advance 500 ms with ONLY safetyd+mavlink alive (GPS/Radar/Motors stale!) + fast Pilot command
    t_ns += 500'000'000ULL;
    SafetyStatus ss{};
    ss.seq = 2U;
    ss.timestamp_ns = t_ns;
    ASSERT_TRUE(ss_w.publish(ss));
    MavlinkHeartbeat hb{};
    hb.seq = 2U;
    hb.timestamp_ns = t_ns;
    hb.pixhawk_connected = 1U;
    ASSERT_TRUE(hb_w.publish(hb));

    AlgorithmCommand fast_pilot{};
    fast_pilot.timestamp_ns = t_ns;
    fast_pilot.source = AlgorithmSourceId::PilotOverride;
    fast_pilot.base_score = 100.0f;
    fast_pilot.vx_mps = 5.5f;
    fast_pilot.vy_mps = 2.0f;
    fast_pilot.vz_mps = -1.5f;
    fast_pilot.yaw_rate_dps = 30.0f;
    fast_pilot.request_payload_actuate = true;
    core.submit_raw_command(fast_pilot, t_ns);

    const auto loss = core.step(t_ns);
    EXPECT_FALSE(loss.synced_bundle_ok);
    EXPECT_TRUE(loss.sensor_loss_failsafe);
    EXPECT_EQ(loss.consecutive_sensor_loss_ticks, 1ULL);
    EXPECT_EQ(loss.phase, MissionPhase::EmergencyHold);
    EXPECT_EQ(loss.degradation_mode, DegradationMode::EmergencyHold);
    EXPECT_NE(loss.supervisor_reason_flags & supervisor_reason::kSensorLossFailsafe, 0U);
    EXPECT_FLOAT_EQ(loss.final_cmd.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(loss.final_cmd.vy_mps, 0.0f);
    EXPECT_FLOAT_EQ(loss.final_cmd.vz_mps, 0.0f);
    EXPECT_FLOAT_EQ(loss.final_cmd.yaw_rate_dps, 0.0f);
    EXPECT_EQ(loss.final_cmd.payload_act_approved, 0U);
    EXPECT_EQ(loss.safety_state.payload_safety_ok_mask, 0U);
    EXPECT_EQ(loss.safety_state.request_payload_actuate, 0U);

    // Second missing tick increments consecutive counter
    t_ns += 20'000'000ULL;
    ss.seq = 3U;
    ss.timestamp_ns = t_ns;
    ASSERT_TRUE(ss_w.publish(ss));
    hb.seq = 3U;
    hb.timestamp_ns = t_ns;
    ASSERT_TRUE(hb_w.publish(hb));
    const auto loss2 = core.step(t_ns);
    EXPECT_EQ(loss2.consecutive_sensor_loss_ticks, 2ULL);
    EXPECT_EQ(loss2.safety_state.payload_safety_ok_mask, 0U);

    core.close(true);
    ss_w.close(true);
    hb_w.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    bat_w.close(true);
    cleanup_shm_cfg(shm_cfg);
}

TEST(FlightCoreTest, BatteryShmLiveStaleLowVoltAndRateLimitedOpenRetry) {
    const std::string p = unique_prefix("fc_bat");
    const auto shm_cfg = make_shm_cfg(p);
    cleanup_shm_cfg(shm_cfg);

    ShmTripleWriter<SafetyStatus> ss_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ShmTripleWriter<gokay_battery_status_t> bat_w;
    ASSERT_TRUE(ss_w.open(shm_cfg.shm_safety_status, ChannelId::SafetyStatus));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));
    ASSERT_TRUE(bat_w.open(shm_cfg.shm_battery_status,
                           static_cast<ChannelId>(GOKAY_SHM_BATTERY_STATUS)));

    FlightCore core;
    ASSERT_EQ(core.profile_manager().select_mode(ModuleMode::Mode2, false),
              ModeChangeResult::Accepted);
    ASSERT_TRUE(core.open_shm(shm_cfg));

    uint64_t t_ns = 30'000'000'000ULL;
    auto pub_sensors = [&](uint64_t seq, uint64_t ts) {
        SafetyStatus ss{};
        ss.seq = seq;
        ss.timestamp_ns = ts;
        ASSERT_TRUE(ss_w.publish(ss));

        MavlinkHeartbeat hb{};
        hb.seq = seq;
        hb.timestamp_ns = ts;
        hb.pixhawk_connected = 1U;
        ASSERT_TRUE(hb_w.publish(hb));

        GpsRtk gps{};
        gps.seq = seq;
        gps.timestamp_ns = ts;
        gps.hdop_cm = 45U;
        gps.fix_type = 6U;
        gps.valid = 1U;
        ASSERT_TRUE(gps_w.publish(gps));

        RadarAlt rad{};
        rad.seq = seq;
        rad.timestamp_ns = ts;
        rad.surface_dist_mm = 3000;
        rad.signal_quality_pct = 98U;
        rad.valid = 1U;
        ASSERT_TRUE(rad_w.publish(rad));

        MotorImu mot{};
        mot.seq = seq;
        mot.timestamp_ns = ts;
        mot.motor_count = 4U;
        mot.armed = 1U;
        mot.valid = 1U;
        ASSERT_TRUE(mot_w.publish(mot));
    };

    // 1. Before any battery sample -> battery_ok == false, bit 3 cleared (0x07)
    pub_sensors(1U, t_ns);
    const auto r_nobat = core.step(t_ns);
    EXPECT_FALSE(r_nobat.battery_ok);
    EXPECT_EQ(r_nobat.safety_state.payload_safety_ok_mask, 0x07U);

    // 2. Live healthy 12S8P battery -> battery_ok == true, mask == 0x0F
    t_ns += 20'000'000ULL;
    pub_sensors(2U, t_ns);
    gokay_battery_status_t bat{};
    bat.seq = 1U;
    bat.timestamp_ns = t_ns;
    bat.hw_timestamp_ns = t_ns;
    bat.voltage_mv = 48500U;
    bat.current_ma = 30000;
    bat.pdb_temp_cdeg = 3200;
    bat.remaining_pct = 90U;
    bat.cells_count = 12U;
    bat.valid = 1U;
    ASSERT_TRUE(bat_w.publish(bat));

    const auto r_ok = core.step(t_ns);
    EXPECT_TRUE(r_ok.battery_ok);
    EXPECT_FALSE(r_ok.battery_stale);
    EXPECT_EQ(r_ok.safety_state.payload_safety_ok_mask, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK);

    // 3. Rate-limited open retry check over 25 ticks (500 ms) with 3 absent optional channels (lidar/vision/module_id)
    const uint64_t retries_before = core.shm_open_retry_attempts();
    for (uint64_t tick = 3U; tick < 28U; ++tick) {
        t_ns += 20'000'000ULL;
        pub_sensors(tick, t_ns);
        (void)core.step(t_ns);
    }
    // No retries should happen inside the 1-second cooldown window!
    EXPECT_EQ(core.shm_open_retry_attempts(), retries_before);

    // 4. Advance past 2000 ms battery max age without publishing battery -> battery_stale == true, bit 3 cleared!
    t_ns += 2'100'000'000ULL;
    pub_sensors(30U, t_ns);
    const auto r_stale = core.step(t_ns);
    EXPECT_TRUE(r_stale.battery_stale);
    EXPECT_FALSE(r_stale.battery_ok);
    EXPECT_EQ(r_stale.safety_state.payload_safety_ok_mask & GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK, 0U);

    // 5. Publish critical low-voltage battery (40.8 V, 8%) -> Critical fault + bit 3 cleared + vertical landing
    t_ns += 20'000'000ULL;
    pub_sensors(31U, t_ns);
    bat.seq = 2U;
    bat.timestamp_ns = t_ns;
    bat.hw_timestamp_ns = t_ns;
    bat.voltage_mv = 40800U;
    bat.remaining_pct = 8U;
    bat.valid = 1U;
    ASSERT_TRUE(bat_w.publish(bat));

    const auto r_crit = core.step(t_ns);
    EXPECT_FALSE(r_crit.battery_stale);
    EXPECT_FALSE(r_crit.battery_ok);
    EXPECT_EQ(core.fault_monitor().battery_state(), BatteryHealthState::Critical);
    EXPECT_EQ(r_crit.safety_state.payload_safety_ok_mask & GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK, 0U);
    EXPECT_EQ(r_crit.final_cmd.mission_phase, static_cast<uint8_t>(MissionPhase::PrecisionLanding));
    EXPECT_FLOAT_EQ(r_crit.final_cmd.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(r_crit.final_cmd.vz_mps, 0.35f);

    core.close(true);
    ss_w.close(true);
    hb_w.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    bat_w.close(true);
    cleanup_shm_cfg(shm_cfg);
}

TEST(FlightCoreTest, EmergencyHoldTransientRecoveryAndSafetydPermanentLatchEndToEnd) {
    const std::string p = unique_prefix("fc_emgrec");
    const auto shm_cfg = make_shm_cfg(p);
    cleanup_shm_cfg(shm_cfg);

    ShmTripleWriter<SafetyStatus> ss_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ASSERT_TRUE(ss_w.open(shm_cfg.shm_safety_status, ChannelId::SafetyStatus));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));

    FlightCore core;
    ASSERT_TRUE(core.open_shm(shm_cfg));

    uint64_t t_ns = 40'000'000'000ULL;
    uint64_t seq = 0ULL;
    auto pub_tick = [&](uint64_t ts,
                        uint8_t gps_fix,
                        uint16_t gps_hdop_cm,
                        uint8_t safetyd_trip,
                        bool publish_sensors = true) {
        ++seq;
        SafetyStatus ss{};
        ss.seq = seq;
        ss.timestamp_ns = ts;
        ss.watchdog_tripped = safetyd_trip;
        ASSERT_TRUE(ss_w.publish(ss));

        MavlinkHeartbeat hb{};
        hb.seq = seq;
        hb.timestamp_ns = ts;
        hb.pixhawk_connected = 1U;
        ASSERT_TRUE(hb_w.publish(hb));

        if (publish_sensors) {
            GpsRtk gps{};
            gps.seq = seq;
            gps.timestamp_ns = ts;
            gps.north_mm = 10000;
            gps.east_mm = 0;
            gps.down_mm = -4000;
            gps.hdop_cm = gps_hdop_cm;
            gps.fix_type = gps_fix;
            gps.valid = (gps_fix >= 3U) ? 1U : 0U;
            ASSERT_TRUE(gps_w.publish(gps));

            RadarAlt rad{};
            rad.seq = seq;
            rad.timestamp_ns = ts;
            rad.surface_dist_mm = 4000;
            rad.signal_quality_pct = 98U;
            rad.valid = 1U;
            ASSERT_TRUE(rad_w.publish(rad));

            MotorImu mot{};
            mot.seq = seq;
            mot.timestamp_ns = ts;
            mot.motor_count = 4U;
            mot.throttle_cpct = 6000U;
            mot.rpm[0] = 4200U;
            mot.rpm[1] = 4200U;
            mot.rpm[2] = 4200U;
            mot.rpm[3] = 4200U;
            mot.armed = 1U;
            mot.valid = 1U;
            ASSERT_TRUE(mot_w.publish(mot));
        }

        AlgorithmCommand nav{};
        nav.timestamp_ns = ts;
        nav.source = AlgorithmSourceId::AutonomousNav;
        nav.base_score = 50.0f;
        nav.vx_mps = 3.0f;
        core.submit_raw_command(nav, ts);
    };

    // 1. Climb cleanly into CruiseToTarget (Idle -> Takeoff -> CruiseToTarget)
    pub_tick(t_ns, 6U, 45U, 0U);
    EXPECT_EQ(core.step(t_ns).phase, MissionPhase::Takeoff);
    t_ns += 20'000'000ULL;
    pub_tick(t_ns, 6U, 45U, 0U);
    const auto cruise = core.step(t_ns);
    EXPECT_EQ(cruise.phase, MissionPhase::CruiseToTarget);
    EXPECT_FLOAT_EQ(cruise.final_cmd.vx_mps, 3.0f);

    // 2. Transient GPS fix loss -> EmergencyHold (not latched) with zero velocity
    t_ns += 20'000'000ULL;
    pub_tick(t_ns, 0U, 650U, 0U);
    const auto gps_lost = core.step(t_ns);
    EXPECT_EQ(gps_lost.phase, MissionPhase::EmergencyHold);
    EXPECT_FALSE(gps_lost.emergency_latched);
    EXPECT_EQ(gps_lost.emergency_cause, EmergencyHoldCause::TransientFault);
    EXPECT_FLOAT_EQ(gps_lost.final_cmd.vx_mps, 0.0f);

    // 3. Healthy ticks for 1.0 s -> still in EmergencyHold with zero velocity
    for (int i = 0; i < 50; ++i) {
        t_ns += 20'000'000ULL;
        pub_tick(t_ns, 6U, 45U, 0U);
        const auto r = core.step(t_ns);
        EXPECT_EQ(r.phase, MissionPhase::EmergencyHold);
        EXPECT_FLOAT_EQ(r.final_cmd.vx_mps, 0.0f);
    }
    EXPECT_EQ(core.mission_fsm().emergency_recovery_samples(), 50U);

    // 4. Single GPS HDOP spike resets debounce window
    t_ns += 20'000'000ULL;
    pub_tick(t_ns, 6U, 400U, 0U);
    const auto glitch = core.step(t_ns);
    EXPECT_EQ(glitch.phase, MissionPhase::EmergencyHold);
    EXPECT_EQ(glitch.emergency_recovery_samples, 0U);

    // 5. Healthy for 1.98 s -> still EmergencyHold; at 2.00 s -> cleanly resumes CruiseToTarget
    for (int i = 0; i < 100; ++i) {
        t_ns += 20'000'000ULL;
        pub_tick(t_ns, 6U, 45U, 0U);
        const auto r = core.step(t_ns);
        EXPECT_EQ(r.phase, MissionPhase::EmergencyHold);
        EXPECT_FLOAT_EQ(r.final_cmd.vx_mps, 0.0f);
    }
    t_ns += 20'000'000ULL;
    pub_tick(t_ns, 6U, 45U, 0U);
    const auto resumed = core.step(t_ns);
    EXPECT_EQ(resumed.phase, MissionPhase::CruiseToTarget);
    EXPECT_FLOAT_EQ(resumed.final_cmd.vx_mps, 3.0f);

    // 6. Transient sensor dropout -> EmergencyHold -> upgraded to permanent latch by safetyd trip!
    t_ns += 400'000'000ULL;
    pub_tick(t_ns, 6U, 45U, 0U, false);
    const auto sloss = core.step(t_ns);
    EXPECT_EQ(sloss.phase, MissionPhase::EmergencyHold);
    EXPECT_FALSE(sloss.emergency_latched);

    t_ns += 20'000'000ULL;
    pub_tick(t_ns, 6U, 45U, 1U, true);
    const auto wd_trip = core.step(t_ns);
    EXPECT_EQ(wd_trip.phase, MissionPhase::EmergencyHold);
    EXPECT_TRUE(wd_trip.emergency_latched);
    EXPECT_EQ(wd_trip.emergency_cause, EmergencyHoldCause::PermanentSafetyDaemon);
    EXPECT_EQ(wd_trip.final_cmd.watchdog_tripped, 1U);

    // 7. 5.2 s of healthy ticks after safetyd clears -> remains permanently latched!
    for (int i = 0; i < 260; ++i) {
        t_ns += 20'000'000ULL;
        pub_tick(t_ns, 6U, 45U, 0U, true);
        const auto r = core.step(t_ns);
        EXPECT_EQ(r.phase, MissionPhase::EmergencyHold);
        EXPECT_TRUE(r.emergency_latched);
        EXPECT_FLOAT_EQ(r.final_cmd.vx_mps, 0.0f);
    }

    core.close(true);
    ss_w.close(true);
    hb_w.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    cleanup_shm_cfg(shm_cfg);
}

}  // namespace
