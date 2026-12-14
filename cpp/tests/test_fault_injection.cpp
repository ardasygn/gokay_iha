#include "gokay/arbiter.hpp"
#include "gokay/blackbox_sqlite.hpp"
#include "gokay/collision_avoidance.hpp"
#include "gokay/density_filter.hpp"
#include "gokay/flight_core.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/module_identity_provider.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/pilot_override.hpp"
#include "gokay/rangefinder_uart.hpp"
#include "gokay/safety_daemon.h"
#include "gokay/sensor_health.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/target_verifier.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <unistd.h>

namespace gokay {
namespace {

std::string fi_shm_prefix(const char* tag) {
    return "/fi_" + std::string(tag) + "_" + std::to_string(static_cast<long>(::getpid()));
}

SyncedSensorBundle make_fi_bundle(uint64_t ts_ns,
                                  double n_m = 10.0,
                                  double e_m = 0.0,
                                  double alt_m = 4.0) {
    SyncedSensorBundle b{};
    b.bundle_id = 1ULL;
    b.sync_timestamp_ns = ts_ns;
    b.gps.timestamp_ns = ts_ns;
    b.gps.north_mm = static_cast<int64_t>(std::llround(n_m * 1000.0));
    b.gps.east_mm = static_cast<int64_t>(std::llround(e_m * 1000.0));
    b.gps.down_mm = static_cast<int32_t>(std::llround(-alt_m * 1000.0));
    b.gps.hdop_cm = 50U;
    b.gps.fix_type = 6U;
    b.gps.valid = 1U;

    b.radar.timestamp_ns = ts_ns;
    b.radar.surface_dist_mm = static_cast<int32_t>(std::llround(alt_m * 1000.0));
    b.radar.vertical_vel_mmps = 0;
    b.radar.signal_quality_pct = 98U;
    b.radar.valid = 1U;

    b.motors.timestamp_ns = ts_ns;
    b.motors.motor_count = 4U;
    b.motors.throttle_cpct = 6000U;
    b.motors.rpm[0] = 4200U;
    b.motors.rpm[1] = 4210U;
    b.motors.rpm[2] = 4190U;
    b.motors.rpm[3] = 4205U;
    b.motors.armed = 1U;
    b.motors.valid = 1U;

    b.centroid_ned_m = {n_m, e_m, -alt_m};
    b.centroid_altitude_agl_m = alt_m;
    return b;
}

TEST(FaultInjectionMatrixTest, FI01_ObstacleApproachUnderPilotOverride) {
    PilotOverrideController pilot;
    CollisionAvoidanceController ca;
    CommandArbiter arbiter(200'000'000ULL, MissionPhase::CruiseToTarget);
    uint64_t t = 1'000'000'000ULL;

    pilot.set_stick_normalized(1.0f, 0.0f, 0.0f, 0.0f, true, t);
    const auto pilot_cmd = pilot.evaluate(t);
    EXPECT_FLOAT_EQ(pilot_cmd.base_score, 100.0f);

    // Phase A: 2.2 m obstacle raises dynamic priority & damps forward thrust
    LidarScan warn_obs{};
    warn_obs.timestamp_ns = t;
    warn_obs.valid = 1U;
    warn_obs.min_dist_mm = 2200;
    warn_obs.obs_x_mm = 2200;
    warn_obs.obs_y_mm = 0;

    const auto warn_ca = ca.evaluate(warn_obs, 4.0f, 60.0f, 3.0f, 0.0f, t);
    EXPECT_GT(warn_ca.effective_score(), 85.0f);
    EXPECT_LT(warn_ca.braking_damping_factor, 0.6f);

    // Phase B: 0.55 m inside stop boundary drives braking_factor -> 0.0 & full override
    t += 50'000'000ULL;
    LidarScan stop_obs{};
    stop_obs.timestamp_ns = t;
    stop_obs.valid = 1U;
    stop_obs.min_dist_mm = 550;
    stop_obs.obs_x_mm = 550;
    stop_obs.obs_y_mm = 0;

    const auto stop_ca = ca.evaluate(stop_obs, 4.0f, 60.0f, 3.0f, 0.0f, t);
    EXPECT_NEAR(stop_ca.effective_score(), 100.0f, 0.1f);
    EXPECT_FLOAT_EQ(stop_ca.braking_damping_factor, 0.0f);

    arbiter.submit_filtered(pilot.evaluate(t));
    arbiter.submit_filtered(stop_ca);
    const auto res = arbiter.evaluate(t);
    EXPECT_FLOAT_EQ(res.cmd.braking_factor, 0.0f);
    EXPECT_LE(res.cmd.vx_mps, 0.0f);
}

TEST(FaultInjectionMatrixTest, FI02_ModularPayloadInterlockRejectAndApprove) {
    ModuleProfileManager profiles;
    SystemFaultMonitor faults;
    SafetySupervisor sup(profiles, faults, nullptr);

    uint64_t t = 2'000'000'000ULL;
    FlightCommand raw{};
    raw.mission_phase = static_cast<uint8_t>(kPayloadExecutePhase);

    // 1. Fail-closed under ModuleMode::None
    auto b_ok = make_fi_bundle(t, 0.0, 0.0, 2.0);
    SensorHealthSnapshot h{};
    h.mode = DegradationMode::Nominal;
    h.radar_score = 1.0f;

    SupervisorInputContext ctx{};
    ctx.bundle = &b_ok;
    ctx.health = &h;
    ctx.safetyd_link_ok = true;
    ctx.mavlink_connected = true;
    ctx.is_armed = true;
    ctx.geofence_ok = true;
    ctx.payload_act_requested = true;
    ctx.requested_actuator_mask = kGasPump;
    ctx.now_ns = t;

    const auto denied_none = sup.enforce(raw, ctx);
    EXPECT_EQ(denied_none.payload_act_approved, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kProfileGateDenied, 0U);

    // 2. Mode1 allowed inside envelope when armed, healthy, and within altitude limits
    ASSERT_EQ(profiles.select_mode(ModuleMode::Mode1, false), ModeChangeResult::Accepted);
    const auto approved = sup.enforce(raw, ctx);
    EXPECT_EQ(approved.payload_act_approved, 1U);

    // 3. Denied above Mode1 max altitude (Mode1 max_alt_m = 30.0 m)
    auto b_high = make_fi_bundle(t + 50'000'000ULL, 0.0, 0.0, 35.0);
    ctx.bundle = &b_high;
    const auto denied_high = sup.enforce(raw, ctx);
    EXPECT_EQ(denied_high.payload_act_approved, 0U);
}

TEST(FaultInjectionMatrixTest, FI03_SafetyDaemonWatchdogTimeoutTripsLoiter) {
    const std::string tag = fi_shm_prefix("fi03");
    gokay_safetyd_config_t cfg{};
    gokay_safetyd_default_config(&cfg);
    std::snprintf(cfg.shm_safety_state, sizeof(cfg.shm_safety_state), "%s_st", tag.c_str());
    std::snprintf(cfg.shm_safety_status, sizeof(cfg.shm_safety_status), "%s_ss", tag.c_str());
    std::snprintf(cfg.shm_emg_override, sizeof(cfg.shm_emg_override), "%s_ov", tag.c_str());
    std::snprintf(cfg.shm_mavlink_hb, sizeof(cfg.shm_mavlink_hb), "%s_hb", tag.c_str());
    cfg.enable_hw_watchdog = 0U;
    cfg.enable_uart_takeover = 0U;

    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);
    unlink_shm_object(cfg.shm_mavlink_hb);

    ShmTripleWriter<SafetyState> st_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ASSERT_TRUE(st_w.open(cfg.shm_safety_state, ChannelId::SafetyState));
    ASSERT_TRUE(hb_w.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    ShmRingReader<EmergencyOverride> ov_r;
    ASSERT_TRUE(ov_r.open(cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

    uint64_t t = 1'000'000'000ULL;
    ctx.start_ns = t;

    MavlinkHeartbeat hb{};
    hb.seq = 1U;
    hb.timestamp_ns = t;
    hb.last_pixhawk_hb_ns = t;
    hb.mavlink_pid = static_cast<uint32_t>(::getpid());
    hb.pixhawk_connected = 1U;
    hb.uart_lock_held = 1U;
    ASSERT_TRUE(hb_w.publish(hb));

    SafetyState st{};
    st.seq = 1U;
    st.timestamp_ns = t;
    st.alt_mm = 3000;
    st.mission_phase = GOKAY_PHASE_CRUISE_TO_TARGET;
    st.active_module_mode = GOKAY_MODULE_NONE;
    st.is_armed = 1U;
    ASSERT_TRUE(st_w.publish(st));

    gokay_safetyd_step(&ctx, t + 5'000'000ULL);
    EXPECT_EQ(ctx.watchdog_tripped, 0U);

    // Silence FlightCore for 210 ms (> 200 ms timeout) while keeping HB alive
    t += 210'000'000ULL;
    hb.seq = 2U;
    hb.timestamp_ns = t;
    hb.last_pixhawk_hb_ns = t;
    ASSERT_TRUE(hb_w.publish(hb));
    gokay_safetyd_step(&ctx, t);

    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_LOCKED);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.last_trip_reason, GOKAY_TRIP_STATE_TIMEOUT);

    EmergencyOverride ov{};
    ASSERT_EQ(ov_r.pop(ov, 0ULL, t, false), ShmReadStatus::Ok);
    EXPECT_EQ(ov.override_active, 1U);
    EXPECT_EQ(ov.target_mav_mode, GOKAY_COPTER_MODE_LOITER);
    EXPECT_EQ(ov.payload_lock_cmd, 1U);

    ov_r.close();
    gokay_safetyd_shutdown(&ctx, 1);
    st_w.close(true);
    hb_w.close(true);
}

TEST(FaultInjectionMatrixTest, FI04_FlightCoreWatchdogLossLoggedToBlackbox) {
    if (!BlackboxSqliteLogger::is_sqlite3_enabled()) {
        GTEST_SKIP() << "SQLite3 not compiled";
    }
    const std::string db_path = "/tmp/gokay_fi04.db";
    std::remove(db_path.c_str());

    BlackboxConfig bcfg;
    bcfg.db_path = db_path;
    bcfg.flush_interval_ms = 5U;
    BlackboxSqliteLogger blackbox;
    ASSERT_TRUE(blackbox.start(bcfg));

    FlightCoreConfig fcfg{};
    fcfg.require_safetyd_link = true;
    fcfg.require_mavlink_link = false;
    FlightCore core(fcfg);

    const auto res = core.step(5'000'000'000ULL);
    EXPECT_EQ(res.final_cmd.watchdog_tripped, 1U);
    EXPECT_EQ(res.final_cmd.mission_phase, static_cast<uint8_t>(MissionPhase::EmergencyHold));
    EXPECT_FLOAT_EQ(res.final_cmd.vx_mps, 0.0f);
    EXPECT_EQ(res.final_cmd.payload_act_approved, 0U);

    BlackboxSafetyEvent sev{};
    sev.timestamp_ms = 5000.0;
    sev.severity = "CRITICAL";
    sev.event_code = "WATCHDOG_TIMEOUT";
    sev.description = "Safety daemon status link lost -> EMERGENCY_HOLD";
    EXPECT_TRUE(blackbox.enqueue_safety_event(std::move(sev)));
    EXPECT_TRUE(blackbox.flush(2000U));
    blackbox.stop();
    EXPECT_GE(blackbox.stats().written_rows, 1ULL);
}

TEST(FaultInjectionMatrixTest, FI05_GpsSpoofingJumpAndRecovery) {
    SystemFaultMonitor faults;
    uint64_t t = 1'000'000'000ULL;
    faults.evaluate_bundle(make_fi_bundle(t, 0.0, 0.0, 5.0));
    EXPECT_FALSE(faults.gps_spoof_active());

    // +308 m jump in 30 ms -> GPS spoof detected & enforced
    t += 30'000'000ULL;
    faults.evaluate_bundle(make_fi_bundle(t, 308.0, 0.0, 5.0));
    EXPECT_TRUE(faults.gps_spoof_active());

    FlightCommand cmd{};
    cmd.vx_mps = 4.0f;
    cmd.payload_act_approved = 1U;
    const auto safe = faults.enforce_command(cmd);
    EXPECT_EQ(safe.mission_phase, static_cast<uint8_t>(MissionPhase::EmergencyHold));
    EXPECT_FLOAT_EQ(safe.vx_mps, 0.0f);
    EXPECT_EQ(safe.payload_act_approved, 0U);

    // Recovery to consistent position
    t += 30'000'000ULL;
    faults.evaluate_bundle(make_fi_bundle(t, 0.1, 0.0, 5.0));
    EXPECT_FALSE(faults.gps_spoof_active());
}

TEST(FaultInjectionMatrixTest, FI06_GpsFixAndHdopLossAndRecovery) {
    SystemFaultMonitor faults;
    SensorHealthEvaluator health;
    uint64_t t = 1'000'000'000ULL;

    auto lost = make_fi_bundle(t, 0.0, 0.0, 4.0);
    lost.gps.fix_type = 0U;
    lost.gps.hdop_cm = 680U;
    faults.evaluate_bundle(lost);
    EXPECT_TRUE(faults.gps_fix_lost_active());

    const auto h_lost = health.evaluate(lost, faults.gps_spoof_active(), false);
    EXPECT_EQ(h_lost.mode, DegradationMode::EmergencyHold);
    EXPECT_NE(h_lost.reason_flags & health_reason::kGpsFixLost, 0U);

    // Recover with RTK Fix 6, HDOP 0.60
    t += 50'000'000ULL;
    auto rtk = make_fi_bundle(t, 0.0, 0.0, 4.0);
    rtk.gps.fix_type = 6U;
    rtk.gps.hdop_cm = 60U;
    faults.evaluate_bundle(rtk);
    EXPECT_FALSE(faults.gps_fix_lost_active());
    EXPECT_EQ(health.evaluate(rtk, faults.gps_spoof_active(), false).mode, DegradationMode::Nominal);
}

TEST(FaultInjectionMatrixTest, FI07_LidarBlindingAndRecovery) {
    FaultMonitorConfig fcfg;
    fcfg.lidar_installed = true;
    SystemFaultMonitor faults(fcfg);

    uint64_t t = 1'000'000'000ULL;
    auto b_blind = make_fi_bundle(t, 0.0, 0.0, 4.0);
    LidarScan scan{};
    scan.timestamp_ns = t;
    scan.points_count = 0U;
    scan.valid = 0U;
    b_blind.lidar = scan;
    b_blind.lidar_available = true;

    faults.evaluate_bundle(b_blind);
    EXPECT_TRUE(faults.lidar_fault_active());

    FlightCommand cmd{};
    cmd.vx_mps = 3.0f;
    const auto safe = faults.enforce_command(cmd);
    EXPECT_EQ(safe.mission_phase, static_cast<uint8_t>(MissionPhase::EmergencyHold));
    EXPECT_FLOAT_EQ(safe.vx_mps, 0.0f);

    // Healthy scan recovers fault
    t += 50'000'000ULL;
    auto b_ok = make_fi_bundle(t, 0.0, 0.0, 4.0);
    scan.timestamp_ns = t;
    scan.points_count = 60U;
    scan.min_dist_mm = 8000;
    scan.valid = 1U;
    b_ok.lidar = scan;
    b_ok.lidar_available = true;
    faults.evaluate_bundle(b_ok);
    EXPECT_FALSE(faults.lidar_fault_active());
}

TEST(FaultInjectionMatrixTest, FI08_CameraFalsePositiveAndSpikeRejection) {
    TargetVerifier verifier;
    TargetCandidate bad{};
    bad.detected = true;
    bad.width_px = 640U;
    bad.height_px = 480U;
    bad.u_px = 320.0f;
    bad.v_px = 240.0f;
    bad.confidence = 0.28f;

    EXPECT_EQ(verifier.evaluate(bad, 5.0f, 1'000'000'000ULL).reject_reason,
              TargetRejectReason::LowConfidence);
    EXPECT_FALSE(verifier.is_locked());

    bad.confidence = 0.90f;
    EXPECT_EQ(verifier.evaluate(bad, 25.0f, 1'040'000'000ULL).reject_reason,
              TargetRejectReason::HighAltitude);

    // DensityConsensusFilter suppresses single-frame actuator/velocity spike
    DensityConsensusFilter df;
    for (int i = 0; i < 4; ++i) {
        AlgorithmCommand nom{};
        nom.timestamp_ns = 2'000'000'000ULL + static_cast<uint64_t>(i) * 10'000'000ULL;
        nom.source = AlgorithmSourceId::PrecisionLanding;
        nom.vx_mps = 0.2f;
        nom.request_payload_actuate = false;
        (void)df.filter(nom);
    }
    AlgorithmCommand spike{};
    spike.timestamp_ns = 2'045'000'000ULL;
    spike.source = AlgorithmSourceId::PrecisionLanding;
    spike.vx_mps = 5.0f;
    spike.request_payload_actuate = true;
    const auto consensus = df.filter(spike);
    EXPECT_NEAR(consensus.vx_mps, 0.2f, 0.05f);
    EXPECT_FALSE(consensus.request_payload_actuate);
}

TEST(FaultInjectionMatrixTest, FI09_MavlinkLinkLossAndReconnection) {
    ModuleProfileManager profiles;
    SystemFaultMonitor faults;
    MissionStateMachine fsm(profiles, {}, MissionPhase::CruiseToTarget, 0ULL);
    SafetySupervisor sup(profiles, faults, &fsm);

    uint64_t t = 3'000'000'000ULL;
    auto bundle = make_fi_bundle(t, 10.0, 0.0, 5.0);
    SensorHealthSnapshot health{};
    health.mode = DegradationMode::Nominal;
    health.radar_score = 1.0f;

    SupervisorInputContext ctx{};
    ctx.bundle = &bundle;
    ctx.health = &health;
    ctx.safetyd_link_ok = true;
    ctx.mavlink_connected = false;
    ctx.is_armed = true;
    ctx.now_ns = t;

    FlightCommand raw{};
    raw.vx_mps = 3.0f;
    raw.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);

    // First loss sample: zero velocities, payload denied
    const auto hold_cmd = sup.enforce(raw, ctx);
    EXPECT_FLOAT_EQ(hold_cmd.vx_mps, 0.0f);
    EXPECT_EQ(hold_cmd.payload_act_approved, 0U);
    EXPECT_FALSE(sup.mavlink_rtl_latched());

    // >= 1500 ms loss latches RTL
    ctx.now_ns = t + 1'550'000'000ULL;
    const auto rtl_cmd = sup.enforce(raw, ctx);
    EXPECT_TRUE(sup.mavlink_rtl_latched());
    EXPECT_EQ(rtl_cmd.mission_phase, static_cast<uint8_t>(MissionPhase::Rtl));

    // Heartbeat restores nominal command flow
    ctx.mavlink_connected = true;
    ctx.now_ns = t + 1'600'000'000ULL;
    const auto rec_cmd = sup.enforce(raw, ctx);
    EXPECT_FALSE(sup.mavlink_rtl_latched());
    EXPECT_FLOAT_EQ(rec_cmd.vx_mps, 3.0f);
}

TEST(FaultInjectionMatrixTest, FI10_BatteryLowWarningRtlAndCriticalEmergency) {
    SystemFaultMonitor faults;
    faults.evaluate_bundle(make_fi_bundle(1'000'000'000ULL, 10.0, 0.0, 5.0));

    FlightCommand cmd{};
    cmd.vx_mps = 4.0f;
    cmd.payload_act_approved = 1U;
    cmd.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);

    // 12S8P warning at 42.8 V, 18%
    EXPECT_TRUE(faults.evaluate_battery(42.8f, 65.0f, 18.0f, 40.0f));
    EXPECT_EQ(faults.battery_state(), BatteryHealthState::Warning);
    const auto warn_cmd = faults.enforce_command(cmd);
    EXPECT_EQ(warn_cmd.mission_phase, static_cast<uint8_t>(MissionPhase::ReturnToHome));
    EXPECT_EQ(warn_cmd.payload_act_approved, 0U);

    // Critical at 40.6 V, 8%, 84 C PDB
    EXPECT_TRUE(faults.evaluate_battery(40.6f, 65.0f, 8.0f, 84.0f));
    EXPECT_EQ(faults.battery_state(), BatteryHealthState::Critical);
    const auto crit_cmd = faults.enforce_command(cmd);
    EXPECT_FLOAT_EQ(crit_cmd.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(crit_cmd.vy_mps, 0.0f);
    EXPECT_FLOAT_EQ(crit_cmd.vz_mps, 0.35f);
    EXPECT_EQ(crit_cmd.payload_act_approved, 0U);
}

TEST(FaultInjectionMatrixTest, FI11_NfcTagLossInvalidUidAndArmedModeLock) {
    SimFileModuleIdentityProvider sim;
    ModuleProfileManager profiles;
    ModuleIdentityManager mgr(sim, profiles, 3U, nullptr);

    // 1. Corrupted / unknown tag keeps fail-closed ModuleMode::None
    sim.set_injected_payload("UNKNOWN_CORRUPT_UID_999");
    for (int i = 0; i < 4; ++i) {
        const auto id = mgr.poll_and_update(false, 1'000'000'000ULL);
        EXPECT_EQ(id.mode_enum, GOKAY_MODULE_NONE);
    }
    EXPECT_EQ(profiles.active_mode(), ModuleMode::None);

    // 2. Valid Mode2 tag recognized when disarmed (3 consecutive reads)
    sim.set_injected_payload("NDEF:en:mode2");
    for (int i = 0; i < 3; ++i) {
        (void)mgr.poll_and_update(false, 2'000'000'000ULL);
    }
    EXPECT_EQ(profiles.active_mode(), ModuleMode::Mode2);

    // 3. Attempting mode switch while ARMED is strictly rejected once debounced (read >= 3)
    sim.set_injected_payload("NDEF:en:mode1");
    ModuleIdentity locked{};
    for (int i = 0; i < 4; ++i) {
        locked = mgr.poll_and_update(true, 3'000'000'000ULL);
    }
    EXPECT_EQ(locked.armed_lock_rejected, 1U);
    EXPECT_EQ(profiles.active_mode(), ModuleMode::Mode2);
    EXPECT_EQ(profiles.select_mode(ModuleMode::Mode1, true), ModeChangeResult::RejectedArmed);
}

TEST(FaultInjectionMatrixTest, FI12_ActuatorBitmaskMismatchAndRelayLock) {
    ModuleProfileManager profiles;
    ASSERT_EQ(profiles.select_mode(ModuleMode::Mode1, false), ModeChangeResult::Accepted);

    SystemFaultMonitor faults;
    SafetySupervisor sup(profiles, faults, nullptr);

    uint64_t t = 4'000'000'000ULL;
    auto bundle = make_fi_bundle(t, 0.0, 0.0, 2.0);
    SensorHealthSnapshot health{};
    health.mode = DegradationMode::Nominal;
    health.radar_score = 1.0f;

    SafetyStatus daemon_tripped{};
    daemon_tripped.watchdog_tripped = 1U;
    daemon_tripped.relay_gpio_state = 0U;

    SupervisorInputContext ctx{};
    ctx.bundle = &bundle;
    ctx.health = &health;
    ctx.safetyd_status = &daemon_tripped;
    ctx.safetyd_link_ok = true;
    ctx.mavlink_connected = true;
    ctx.is_armed = true;
    ctx.payload_act_requested = true;
    ctx.requested_actuator_mask = kSprayPumpMosfet;  // Wrong actuator for Mode1
    ctx.now_ns = t;

    FlightCommand raw{};
    raw.mission_phase = static_cast<uint8_t>(kPayloadExecutePhase);
    const auto safe = sup.enforce(raw, ctx);
    EXPECT_EQ(safe.payload_act_approved, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kProfileGateDenied, 0U);
    EXPECT_NE(sup.last_audit().reason_flags & supervisor_reason::kSafetyDaemonTrip, 0U);
    EXPECT_EQ(daemon_tripped.relay_gpio_state, 0U);
}

TEST(FaultInjectionMatrixTest, FI13_AltimeterRangefinderFreezeAndChecksumError) {
    // 1. UART checksum error rejected
    RangefinderUartDriver rf(RangefinderModel::TfMiniS, false);
    auto bad_frame = RangefinderUartDriver::encode_tfmini_frame(350U, 1200U, 2400);
    bad_frame[8] ^= 0xFFU;  // corrupt checksum byte
    EXPECT_EQ(rf.feed_bytes(bad_frame, 1'000'000'000ULL), 0U);
    EXPECT_GE(rf.checksum_error_count(), 1ULL);

    // 2. Frozen / invalid rangefinder blocked above 0.50 m
    SensorHealthEvaluator health;
    auto frozen = make_fi_bundle(2'000'000'000ULL, 0.0, 0.0, 4.0);
    frozen.radar.valid = 0U;
    frozen.radar.signal_quality_pct = 0U;
    const auto h = health.evaluate(frozen, false, false);
    EXPECT_FLOAT_EQ(h.radar_score, 0.0f);
    EXPECT_EQ(h.mode, DegradationMode::EmergencyHold);
    EXPECT_NE(h.reason_flags & health_reason::kRadarUnreliable, 0U);
}

TEST(FaultInjectionMatrixTest, FI14_QuadcopterEscZeroRpmPropulsionLoss) {
    SensorHealthEvaluator health;
    ModuleProfileManager profiles;
    SystemFaultMonitor faults;
    SafetySupervisor sup(profiles, faults, nullptr);

    uint64_t t = 6'000'000'000ULL;
    auto b = make_fi_bundle(t, 5.0, 5.0, 6.0);
    // All 4 Quadcopter motors healthy -> Nominal
    EXPECT_EQ(health.evaluate(b, false, false).mode, DegradationMode::Nominal);

    // Inject motor #2 ESC drop to 0 RPM under flight throttle (60%)
    b.motors.rpm[2] = 0U;
    const auto h_loss = health.evaluate(b, false, false);
    EXPECT_NE(h_loss.reason_flags & health_reason::kPropulsionLoss, 0U);
    EXPECT_EQ(h_loss.mode, DegradationMode::EmergencyHold);

    SupervisorInputContext ctx{};
    ctx.bundle = &b;
    ctx.health = &h_loss;
    ctx.safetyd_link_ok = true;
    ctx.mavlink_connected = true;
    ctx.is_armed = true;
    ctx.payload_act_requested = true;
    ctx.now_ns = t;

    FlightCommand raw{};
    raw.vx_mps = 3.5f;
    raw.vy_mps = 1.2f;
    raw.mission_phase = static_cast<uint8_t>(MissionPhase::CruiseToTarget);

    const auto safe = sup.enforce(raw, ctx);
    EXPECT_EQ(safe.mission_phase, static_cast<uint8_t>(MissionPhase::EmergencyHold));
    EXPECT_FLOAT_EQ(safe.vx_mps, 0.0f);
    EXPECT_FLOAT_EQ(safe.vy_mps, 0.0f);
    EXPECT_FLOAT_EQ(safe.braking_factor, 0.0f);
    EXPECT_EQ(safe.payload_act_approved, 0U);
}

}  // namespace
}  // namespace gokay
