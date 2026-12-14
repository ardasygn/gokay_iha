/*
 * GOKAY UAV - Desktop SITL / HIL End-to-End Loopback Verification (Issue #18)
 *
 * NOTE (Compliance Gate): Desktop / SITL passing validates C11/C++20 IPC, state machine,
 * MAVLink encoding, Vision lock, and safety daemon timing; physical Raspberry Pi 4 and
 * flight airworthiness are strictly gated by on-hardware benchmarks and field tests (#19).
 */

#include "gokay/autonomous_nav.hpp"
#include "gokay/blackbox_sqlite.hpp"
#include "gokay/flight_core.hpp"
#include "gokay/gcs_gateway.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/precision_landing.hpp"
#include "gokay/safety_daemon.h"
#include "gokay/shm_bus.hpp"
#include "gokay/target_verifier.hpp"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace gokay {
namespace {

std::string sitl_prefix(const char* tag) {
    return "/sitl_" + std::string(tag) + "_" + std::to_string(static_cast<long>(::getpid()));
}

FlightCoreShmConfig build_sitl_shm_cfg(const std::string& p) {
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
    return c;
}

void cleanup_sitl_shm(const FlightCoreShmConfig& c, const std::string& ov_name) {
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
    unlink_shm_object(ov_name);
}

TEST(SitlHilTest, FullMissionLifecycleOverPosixShmAndUdpMavlink) {
    const std::string p = sitl_prefix("life");
    const auto shm_cfg = build_sitl_shm_cfg(p);
    const std::string ov_name = p + "_ov";
    cleanup_sitl_shm(shm_cfg, ov_name);

    // 1. Open Sensor + MAVLink writers
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ShmTripleWriter<MavlinkHeartbeat> sd_hb_w;
    ASSERT_TRUE(gps_w.open(shm_cfg.shm_sensor_gps, ChannelId::SensorGps));
    ASSERT_TRUE(rad_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));
    ASSERT_TRUE(mot_w.open(shm_cfg.shm_sensor_motors, ChannelId::SensorMotorsImu));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));
    const std::string sd_hb_name = p + "_sd_hb";
    unlink_shm_object(sd_hb_name);
    ASSERT_TRUE(sd_hb_w.open(sd_hb_name, ChannelId::MavlinkHeartbeat));

    // 2. Initialize FlightCore (Core 3) + gokay_safetyd (Core 3 C11)
    FlightCoreConfig fc_cfg{};
    fc_cfg.standby_5hz = false;
    FlightCore core(fc_cfg);
    ASSERT_EQ(core.profile_manager().select_mode(ModuleMode::Mode1, false),
              ModeChangeResult::Accepted);
    ASSERT_TRUE(core.open_shm(shm_cfg));

    gokay_safetyd_config_t sd_cfg{};
    gokay_safetyd_default_config(&sd_cfg);
    std::snprintf(sd_cfg.shm_safety_state, sizeof(sd_cfg.shm_safety_state), "%s",
                  shm_cfg.shm_safety_state.c_str());
    std::snprintf(sd_cfg.shm_safety_status, sizeof(sd_cfg.shm_safety_status), "%s",
                  shm_cfg.shm_safety_status.c_str());
    std::snprintf(sd_cfg.shm_emg_override, sizeof(sd_cfg.shm_emg_override), "%s",
                  ov_name.c_str());
    std::snprintf(sd_cfg.shm_mavlink_hb, sizeof(sd_cfg.shm_mavlink_hb), "%s",
                  sd_hb_name.c_str());
    sd_cfg.enable_hw_watchdog = 0U;
    sd_cfg.enable_uart_takeover = 0U;

    gokay_safetyd_ctx_t sd_ctx{};
    ASSERT_EQ(gokay_safetyd_init(&sd_ctx, &sd_cfg), 0);

    // 3. VisionPipelineRunner (0x09 SHM), GCS Gateway (UDP), Blackbox WAL DB
    NcnnYoloConfig ycfg{};
    ycfg.keyframe_interval = 4U;
    VisionPipelineRunner vision_runner(ycfg);
    ASSERT_TRUE(vision_runner.open_shm_writer(shm_cfg.shm_vision_target));

    GcsGatewayConfig gcfg{};
    gcfg.bind_ip = "127.0.0.1";
    gcfg.udp_port = 0U;
    GcsGateway gcs(gcfg);
    ASSERT_TRUE(gcs.open());

    const int gcs_client_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(gcs_client_fd, 0);
    const int flags = ::fcntl(gcs_client_fd, F_GETFL, 0);
    ASSERT_GE(flags, 0);
    ASSERT_EQ(::fcntl(gcs_client_fd, F_SETFL, flags | O_NONBLOCK), 0);
    sockaddr_in cl_addr{};
    cl_addr.sin_family = AF_INET;
    cl_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    cl_addr.sin_port = htons(0);
    ASSERT_EQ(::bind(gcs_client_fd, reinterpret_cast<const sockaddr*>(&cl_addr), sizeof(cl_addr)), 0);
    socklen_t cl_len = sizeof(cl_addr);
    ASSERT_EQ(::getsockname(gcs_client_fd, reinterpret_cast<sockaddr*>(&cl_addr), &cl_len), 0);
    gcs.add_peer("127.0.0.1", ntohs(cl_addr.sin_port));

    BlackboxSqliteLogger blackbox;
    const std::string db_path = "/tmp/gokay_sitl_mission.db";
    std::remove(db_path.c_str());
    if (BlackboxSqliteLogger::is_sqlite3_enabled()) {
        BlackboxConfig bcfg{};
        bcfg.db_path = db_path;
        bcfg.flush_interval_ms = 5U;
        ASSERT_TRUE(blackbox.start(bcfg));
    }

    // Simulated quadcopter + target at (6.0, 2.0)
    const double target_n = 6.0;
    const double target_e = 2.0;
    double uav_n = 0.0;
    double uav_e = 0.0;
    double alt_m = 3.0;

    AutonomousNavConfig nav_cfg{};
    nav_cfg.cruise_alt_m = 3.0f;
    nav_cfg.acceptance_radius_m = 0.8f;
    AutonomousNavigator nav(nav_cfg);
    nav.set_home(0.0f, 0.0f);
    nav.set_route({Waypoint2D{static_cast<float>(target_n), static_cast<float>(target_e), 3.0f}});

    vision_runner.detector().set_detector_hook([&](const CameraFrame&) -> std::vector<YoloDetection> {
        const double dist = std::hypot(target_n - uav_n, target_e - uav_e);
        if (dist > 6.5) {
            return {};
        }
        const float u_px = 320.0f + static_cast<float>((target_e - uav_e) / std::max(0.5, alt_m) * 600.0);
        const float v_px = 240.0f - static_cast<float>((target_n - uav_n) / std::max(0.5, alt_m) * 600.0);
        if (u_px < 20.0f || u_px > 620.0f || v_px < 20.0f || v_px > 460.0f) {
            return {};
        }
        YoloDetection det{};
        det.x = u_px - 30.0f;
        det.y = v_px - 30.0f;
        det.w = 60.0f;
        det.h = 60.0f;
        det.confidence = 0.90f;
        det.class_id = 2;
        det.target_class = GOKAY_TARGET_CLASS_VEHICLE;
        return {det};
    });

    PrecisionLandingConfig land_cfg{};
    land_cfg.kp_xy = 0.80f;
    land_cfg.kd_xy = 0.0f;
    land_cfg.ki_wind = 0.0f;
    land_cfg.descent_rate_mps = 0.60f;
    land_cfg.required_confirm_frames = 3U;
    land_cfg.align_radius_m = 0.35f;
    land_cfg.payload_actuate_alt_m = 2.90f;
    land_cfg.slow_descent_rate_mps = 0.40f;
    PrecisionLandingController landing(land_cfg);

    uint64_t t_ns = 1'000'000'000ULL;
    sd_ctx.start_ns = t_ns;

    bool saw_target_verify = false;
    bool saw_payload_execute = false;
    bool saw_rth = false;
    bool saw_completed = false;
    bool payload_confirmed = false;

    const double dt = 0.02;  // 50 Hz FlightCore
    for (int step = 1; step <= 900; ++step) {
        t_ns += 20'000'000ULL;

        GpsRtk gps{};
        gps.seq = static_cast<uint64_t>(step);
        gps.timestamp_ns = t_ns;
        gps.north_mm = static_cast<int64_t>(std::llround(uav_n * 1000.0));
        gps.east_mm = static_cast<int64_t>(std::llround(uav_e * 1000.0));
        gps.down_mm = static_cast<int32_t>(std::llround(-alt_m * 1000.0));
        gps.fix_type = 6U;
        gps.hdop_cm = 45U;
        gps.valid = 1U;
        ASSERT_TRUE(gps_w.publish(gps));

        RadarAlt rad{};
        rad.seq = static_cast<uint64_t>(step);
        rad.timestamp_ns = t_ns;
        rad.surface_dist_mm = static_cast<int32_t>(std::llround(alt_m * 1000.0));
        rad.signal_quality_pct = 98U;
        rad.valid = 1U;
        ASSERT_TRUE(rad_w.publish(rad));

        MotorImu mot{};
        mot.seq = static_cast<uint64_t>(step);
        mot.timestamp_ns = t_ns;
        mot.motor_count = 4U;
        mot.throttle_cpct = 5800U;
        mot.rpm[0] = 4100U;
        mot.rpm[1] = 4120U;
        mot.rpm[2] = 4105U;
        mot.rpm[3] = 4115U;
        mot.armed = 1U;
        mot.valid = 1U;
        ASSERT_TRUE(mot_w.publish(mot));

        MavlinkHeartbeat hb{};
        hb.seq = static_cast<uint64_t>(step);
        hb.timestamp_ns = t_ns;
        hb.last_pixhawk_hb_ns = t_ns;
        hb.mavlink_pid = static_cast<uint32_t>(::getpid());
        hb.pixhawk_connected = 1U;
        hb.uart_lock_held = 1U;
        ASSERT_TRUE(hb_w.publish(hb));
        ASSERT_TRUE(sd_hb_w.publish(hb));

        // 4 x 5 ms C11 safety daemon ticks per 20 ms FlightCore step (200 Hz)
        for (int s = 0; s < 4; ++s) {
            gokay_safetyd_step(&sd_ctx, t_ns - 15'000'000ULL + static_cast<uint64_t>(s) * 5'000'000ULL);
        }

        CameraFrame frame{};
        frame.frame_id = static_cast<uint64_t>(step);
        frame.capture_ts_ns = t_ns;
        frame.width = 640;
        frame.height = 480;
        frame.channels = 3;
        const auto vres = vision_runner.process_frame(frame, static_cast<float>(alt_m),
                                                      static_cast<float>(dt), t_ns);

        const auto phase_now = core.mission_fsm().current_phase();
        bool req_act = false;
        if (phase_now == MissionPhase::ReturnToHome || phase_now == MissionPhase::Rtl) {
            nav.trigger_rtl();
            core.submit_raw_command(nav.evaluate(static_cast<float>(uav_n), static_cast<float>(uav_e),
                                                 static_cast<float>(alt_m), 0.0f, t_ns),
                                    t_ns);
        } else if (phase_now == MissionPhase::PrecisionLanding) {
            AlgorithmCommand touch{};
            touch.timestamp_ns = t_ns;
            touch.source = AlgorithmSourceId::AutonomousNav;
            touch.base_score = 50.0f;
            touch.vz_mps = 0.6f;
            core.submit_raw_command(touch, t_ns);
        } else if (vres.verification.is_locked) {
            const auto lcmd = landing.evaluate(
                vres.shm_slot, static_cast<float>(alt_m), static_cast<float>(dt),
                ModuleMode::Mode1, &core.profile_manager(), t_ns);
            if (lcmd.request_payload_actuate && phase_now == kPayloadExecutePhase) {
                req_act = true;
                payload_confirmed = true;
            }
            core.submit_raw_command(lcmd, t_ns);
        } else {
            core.submit_raw_command(nav.evaluate(static_cast<float>(uav_n), static_cast<float>(uav_e),
                                                 static_cast<float>(alt_m), 0.0f, t_ns),
                                    t_ns);
        }

        MissionInputs minp{};
        minp.is_armed = true;
        minp.watchdog_ok = true;
        minp.sensors_healthy = true;
        minp.geofence_ok = true;
        minp.target_verified = vres.verification.is_locked;
        minp.actuation_commanded = req_act;
        minp.payload_execution_confirmed = payload_confirmed;
        minp.requested_actuator_mask = kGasPump;
        core.set_mission_inputs(minp);

        const auto fstep = core.step(t_ns);
        ASSERT_TRUE(fstep.synced_bundle_ok);
        EXPECT_NE(fstep.phase, MissionPhase::EmergencyHold);

        if (fstep.phase == MissionPhase::TargetVerify) saw_target_verify = true;
        if (fstep.phase == kPayloadExecutePhase) saw_payload_execute = true;
        if (fstep.phase == MissionPhase::ReturnToHome) saw_rth = true;
        if (fstep.phase == MissionPhase::Completed) saw_completed = true;

        if ((step % 10) == 0) {
            GcsTelemetrySnapshot snap{};
            snap.alt_m = static_cast<float>(alt_m);
            snap.altimeter_distance_cm = static_cast<uint16_t>(alt_m * 100.0);
            snap.armed = true;
            snap.phase = fstep.phase;
            snap.module_mode = ModuleMode::Mode1;
            EXPECT_GT(gcs.send_telemetry(snap), 0U);
        }
        if (BlackboxSqliteLogger::is_sqlite3_enabled() && (step % 10) == 0) {
            BlackboxDecisionAudit aud{};
            aud.timestamp_ms = static_cast<double>(t_ns) * 1e-6;
            aud.mission_phase = std::string(fsm_phase_name(fstep.phase));
            aud.dominant_source = "SITL";
            aud.altitude_agl_m = alt_m;
            (void)blackbox.enqueue_decision_audit(std::move(aud));
        }

        // Advance simple kinematics
        uav_n += static_cast<double>(fstep.final_cmd.vx_mps) * dt;
        uav_e += static_cast<double>(fstep.final_cmd.vy_mps) * dt;
        alt_m = std::max(0.08, alt_m - static_cast<double>(fstep.final_cmd.vz_mps) * dt);

        if ((fstep.phase == MissionPhase::ReturnToHome || fstep.phase == MissionPhase::Rtl) &&
            std::hypot(uav_n, uav_e) < 1.5 && alt_m > 0.6) {
            alt_m = std::max(0.08, alt_m - 0.15);
        }
        if (saw_completed) {
            break;
        }
    }

    EXPECT_TRUE(saw_target_verify);
    EXPECT_TRUE(saw_payload_execute);
    EXPECT_TRUE(saw_rth);
    EXPECT_TRUE(saw_completed);

    // Confirm UDP telemetry frames arrived cleanly
    uint8_t rx[1024]{};
    gokay_mavlink_parser_t parser;
    gokay_mavlink_parser_init(&parser);
    int mav_msgs = 0;
    for (int i = 0; i < 20; ++i) {
        const ssize_t n = ::recv(gcs_client_fd, rx, sizeof(rx), 0);
        if (n <= 0) {
            break;
        }
        gokay_mavlink_msg_t msg{};
        for (ssize_t k = 0; k < n; ++k) {
            if (gokay_mavlink_parse_byte(&parser, rx[k], &msg) == 1) {
                ++mav_msgs;
            }
        }
    }
    EXPECT_GT(mav_msgs, 0);

    if (BlackboxSqliteLogger::is_sqlite3_enabled()) {
        EXPECT_TRUE(blackbox.flush(2000U));
        blackbox.stop();
        EXPECT_GT(blackbox.stats().written_rows, 0ULL);
    }

    ::close(gcs_client_fd);
    gcs.close();
    vision_runner.close_shm(true);
    gokay_safetyd_shutdown(&sd_ctx, 1);
    core.close(true);
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    hb_w.close(true);
    sd_hb_w.close(true);
    cleanup_sitl_shm(shm_cfg, ov_name);
}

TEST(SitlHilTest, MidFlightCoreFreezeSafetyDaemonTakeoverWithin200ms) {
    const std::string p = sitl_prefix("takeover");
    const auto shm_cfg = build_sitl_shm_cfg(p);
    const std::string ov_name = p + "_ov";
    cleanup_sitl_shm(shm_cfg, ov_name);

    ShmTripleWriter<SafetyState> st_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_w;
    ASSERT_TRUE(st_w.open(shm_cfg.shm_safety_state, ChannelId::SafetyState));
    ASSERT_TRUE(hb_w.open(shm_cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_config_t sd_cfg{};
    gokay_safetyd_default_config(&sd_cfg);
    std::snprintf(sd_cfg.shm_safety_state, sizeof(sd_cfg.shm_safety_state), "%s",
                  shm_cfg.shm_safety_state.c_str());
    std::snprintf(sd_cfg.shm_safety_status, sizeof(sd_cfg.shm_safety_status), "%s",
                  shm_cfg.shm_safety_status.c_str());
    std::snprintf(sd_cfg.shm_emg_override, sizeof(sd_cfg.shm_emg_override), "%s",
                  ov_name.c_str());
    std::snprintf(sd_cfg.shm_mavlink_hb, sizeof(sd_cfg.shm_mavlink_hb), "%s",
                  shm_cfg.shm_mavlink_hb.c_str());
    sd_cfg.enable_hw_watchdog = 0U;
    sd_cfg.enable_uart_takeover = 0U;

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &sd_cfg), 0);

    ShmRingReader<EmergencyOverride> ov_r;
    ASSERT_TRUE(ov_r.open(ov_name, ChannelId::EmergencyOverride, 8U));

    uint64_t t_ns = 10'000'000'000ULL;
    ctx.start_ns = t_ns;

    SafetyState st{};
    st.seq = 1U;
    st.timestamp_ns = t_ns;
    st.alt_mm = 6000;
    st.is_armed = 1U;
    ASSERT_TRUE(st_w.publish(st));

    MavlinkHeartbeat hb{};
    hb.seq = 1U;
    hb.timestamp_ns = t_ns;
    hb.last_pixhawk_hb_ns = t_ns;
    hb.mavlink_pid = static_cast<uint32_t>(::getpid());
    hb.pixhawk_connected = 1U;
    hb.uart_lock_held = 1U;
    ASSERT_TRUE(hb_w.publish(hb));

    gokay_safetyd_step(&ctx, t_ns + 5'000'000ULL);
    EXPECT_EQ(ctx.watchdog_tripped, 0U);

    // Simulate FlightCore process freeze while safetyd ticks at 200 Hz (every 5 ms)
    const uint64_t freeze_start = t_ns;
    uint64_t tripped_elapsed_ms = 9999ULL;
    for (int tick = 1; tick <= 50; ++tick) {
        t_ns = freeze_start + static_cast<uint64_t>(tick) * 5'000'000ULL;
        gokay_safetyd_step(&ctx, t_ns);
        if (ctx.watchdog_tripped != 0U) {
            tripped_elapsed_ms = (t_ns - freeze_start) / 1'000'000ULL;
            break;
        }
    }

    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_LE(tripped_elapsed_ms, 210ULL);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_LOCKED);

    EmergencyOverride ov{};
    ASSERT_EQ(ov_r.pop(ov, 0ULL, t_ns, false), ShmReadStatus::Ok);
    EXPECT_EQ(ov.override_active, 1U);
    EXPECT_EQ(ov.target_mav_mode, GOKAY_COPTER_MODE_LOITER);
    EXPECT_EQ(ov.payload_lock_cmd, 1U);

    ov_r.close();
    gokay_safetyd_shutdown(&ctx, 1);
    st_w.close(true);
    hb_w.close(true);
    cleanup_sitl_shm(shm_cfg, ov_name);
}

}  // namespace
}  // namespace gokay
