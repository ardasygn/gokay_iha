#include "gokay/flight_core.hpp"
#include "gokay/mavlink_bridge.hpp"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <array>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdlib.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace {

using namespace gokay;

std::string unique_shm(const char* base) {
    return "/" + std::string(base) + "_" + std::to_string(static_cast<long>(::getpid()));
}

BridgeShmConfig make_bridge_shm_cfg(const std::string& tag) {
    BridgeShmConfig c;
    c.shm_final_cmd = tag + "_cmd";
    c.shm_emg_override = tag + "_ovrd";
    c.shm_mavlink_hb = tag + "_hb";
    c.shm_sensor_gps = tag + "_gps";
    c.shm_sensor_radar = tag + "_radar";
    c.shm_sensor_motors = tag + "_motors";
    c.shm_sensor_lidar = tag + "_lidar";
    c.shm_battery_status = tag + "_battery";
    return c;
}

void cleanup_bridge_shm(const BridgeShmConfig& c) {
    unlink_shm_object(c.shm_final_cmd);
    unlink_shm_object(c.shm_emg_override);
    unlink_shm_object(c.shm_mavlink_hb);
    unlink_shm_object(c.shm_sensor_gps);
    unlink_shm_object(c.shm_sensor_radar);
    unlink_shm_object(c.shm_sensor_motors);
    unlink_shm_object(c.shm_sensor_lidar);
    unlink_shm_object(c.shm_battery_status);
}

TEST(PixhawkMavlinkTest, UdpSitlLoopbackTelemetryTimesyncAndModeTransitions) {
    const std::string tag = unique_shm("mav_udp");
    const auto shm_cfg = make_bridge_shm_cfg(tag);
    cleanup_bridge_shm(shm_cfg);

    // Mock autopilot UDP peer on ephemeral localhost port
    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);
    sockaddr_in ap_addr{};
    ap_addr.sin_family = AF_INET;
    ap_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ap_addr.sin_port = 0;
    ASSERT_EQ(::bind(ap_fd, reinterpret_cast<const sockaddr*>(&ap_addr), sizeof(ap_addr)), 0);
    socklen_t alen = sizeof(ap_addr);
    ASSERT_EQ(::getsockname(ap_fd, reinterpret_cast<sockaddr*>(&ap_addr), &alen), 0);
    const uint16_t ap_port = ntohs(ap_addr.sin_port);

    PixhawkMavlinkBridge bridge;
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));
    ASSERT_TRUE(bridge.open_shm(shm_cfg, true));

    sockaddr_in bridge_addr{};
    bridge_addr.sin_family = AF_INET;
    bridge_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bridge_addr.sin_port = htons(bridge.local_udp_port());

    auto send_ap_bytes = [&](const uint8_t* data, std::size_t n) {
        ASSERT_EQ(::sendto(ap_fd,
                           data,
                           n,
                           0,
                           reinterpret_cast<const sockaddr*>(&bridge_addr),
                           sizeof(bridge_addr)),
                  static_cast<ssize_t>(n));
    };

    // 1. Send HEARTBEAT (ARMED + GUIDED mode 4), RC_CHANNELS, GPS_RAW_INT, BATTERY_STATUS (PDB temp), ESC_TELEMETRY
    uint8_t buf[GOKAY_MAV_MAX_FRAME_LEN];
    std::size_t flen = gokay_mavlink_encode_heartbeat(
        buf, sizeof(buf), 1U, 1U, 1U, GOKAY_MAV_TYPE_QUADROTOR, GOKAY_MAV_AUTOPILOT_ARDUPILOT,
        GOKAY_MAV_MODE_FLAG_CUSTOM | GOKAY_MAV_MODE_FLAG_ARMED, GOKAY_COPTER_MODE_GUIDED,
        GOKAY_MAV_STATE_ACTIVE);
    send_ap_bytes(buf, flen);

    gokay_mav_rc_channels_t rc{};
    rc.time_boot_ms = 1234U;
    rc.chancount = 8U;
    rc.rssi = 92U;
    rc.chan_raw[0] = 1500U;
    rc.chan_raw[2] = 1620U;
    rc.chan_raw[7] = 1100U;
    flen = gokay_mavlink_encode_rc_channels(buf, sizeof(buf), 1U, 1U, 2U, &rc);
    send_ap_bytes(buf, flen);

    gokay_mav_gps_raw_t gps{};
    gps.time_usec = 500000ULL;
    gps.lat_1e7 = 399334000;
    gps.lon_1e7 = 328597000;
    gps.alt_mm = 860000;
    gps.eph = 45U;
    gps.fix_type = 6U;
    gps.satellites_visible = 18U;
    flen = gokay_mavlink_encode_gps_raw_int(buf, sizeof(buf), 1U, 1U, 3U, &gps);
    send_ap_bytes(buf, flen);

    gokay_mav_battery_status_t batt{};
    batt.temperature_cdeg = 4250; /* 42.50 C PDB temp */
    batt.voltages_mv[0] = 44400U;
    batt.current_battery_ca = 7200; /* 72.0 A */
    batt.battery_remaining = 82;
    flen = gokay_mavlink_encode_battery_status(buf, sizeof(buf), 1U, 1U, 4U, &batt);
    send_ap_bytes(buf, flen);

    gokay_mav_esc_telemetry_t esc{};
    for (int i = 0; i < 4; ++i) {
        esc.rpm[i] = static_cast<uint16_t>(3450 + i * 10);
        esc.current_ca[i] = 1800U;
    }
    flen = gokay_mavlink_encode_esc_telemetry(buf, sizeof(buf), 1U, 1U, 5U, &esc);
    send_ap_bytes(buf, flen);

    ASSERT_EQ(bridge.poll_telemetry(), 5U);
    EXPECT_EQ(bridge.crc_error_count(), 0U);
    EXPECT_TRUE(bridge.pixhawk_connected());
    EXPECT_TRUE(bridge.autopilot_armed());
    EXPECT_EQ(bridge.autopilot_custom_mode(), GOKAY_COPTER_MODE_GUIDED);
    ASSERT_TRUE(bridge.rc_channels_valid());
    EXPECT_EQ(bridge.last_rc_channels().chan_raw[2], 1620U);
    EXPECT_TRUE(bridge.last_gps_slot().valid);
    EXPECT_EQ(bridge.last_gps_slot().fix_type, 6U);
    EXPECT_TRUE(bridge.last_battery().valid);
    EXPECT_NEAR(bridge.last_battery().voltage_v, 44.4f, 0.05f);
    EXPECT_NEAR(bridge.last_battery().pdb_temp_c, 42.5f, 0.05f);
    EXPECT_EQ(bridge.last_motor_slot().motor_count, 4U);
    EXPECT_EQ(bridge.last_motor_slot().rpm[3], 3480U);

    // 2. TIMESYNC RTT measurement over real UDP loopback + mode transition check
    gokay_mavlink_parser_t ap_parser{};
    gokay_mavlink_parser_init(&ap_parser);
    for (int i = 0; i < 5; ++i) {
        ASSERT_TRUE(bridge.send_timesync_ping());
        uint8_t rx_buf[256];
        for (int spin = 0; spin < 50; ++spin) {
            const ssize_t rn = ::recv(ap_fd, rx_buf, sizeof(rx_buf), 0);
            if (rn > 0) {
                for (ssize_t k = 0; k < rn; ++k) {
                    gokay_mavlink_msg_t m{};
                    if (gokay_mavlink_parse_byte(&ap_parser, rx_buf[k], &m) != 0) {
                        gokay_mav_timesync_t ping{};
                        if (gokay_mavlink_decode_timesync(&m, &ping) != 0) {
                            flen = gokay_mavlink_encode_timesync(
                                buf, sizeof(buf), 1U, 1U, 10U + static_cast<uint8_t>(i),
                                static_cast<int64_t>(monotonic_now_ns()), ping.ts1);
                            send_ap_bytes(buf, flen);
                        }
                    }
                }
                break;
            }
            ::usleep(100);
        }
        (void)bridge.poll_telemetry();
    }
    const auto rtt = bridge.timesync_rtt_stats();
    EXPECT_EQ(rtt.sample_count, 5U);
    EXPECT_LT(rtt.p95_ms, 15.0);

    // 3. Mode transition DO_SET_MODE (LOITER) + safe ARM without magic 21196
    ASSERT_TRUE(bridge.send_set_mode(GOKAY_COPTER_MODE_LOITER));
    ASSERT_TRUE(bridge.send_arm(true)); /* force_magic defaults to false */
    ::usleep(2000);
    bool got_set_mode = false;
    bool got_safe_arm = false;
    uint8_t rx_buf[512];
    ssize_t total_rn = 0;
    for (int pkt = 0; pkt < 32; ++pkt) {
        const ssize_t rn = ::recv(ap_fd, rx_buf, sizeof(rx_buf), 0);
        if (rn <= 0) {
            break;
        }
        total_rn += rn;
        for (ssize_t k = 0; k < rn; ++k) {
            gokay_mavlink_msg_t m{};
            if (gokay_mavlink_parse_byte(&ap_parser, rx_buf[k], &m) != 0) {
                if (m.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
                    gokay_mav_command_long_t cl{};
                    ASSERT_EQ(gokay_mavlink_decode_command_long(&m, &cl), 1);
                    if (cl.command == GOKAY_MAV_CMD_DO_SET_MODE) {
                        EXPECT_FLOAT_EQ(cl.param1, static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM));
                        EXPECT_FLOAT_EQ(cl.param2, static_cast<float>(GOKAY_COPTER_MODE_LOITER));
                        got_set_mode = true;
                    } else if (cl.command == GOKAY_MAV_CMD_ARM_DISARM) {
                        EXPECT_FLOAT_EQ(cl.param2, 0.0f); /* MUST NOT pass 21196 by default */
                        got_safe_arm = true;
                    }
                }
            }
        }
    }
    ASSERT_GT(total_rn, 0);
    EXPECT_EQ(ap_parser.crc_errors, 0U);
    EXPECT_TRUE(got_set_mode);
    EXPECT_TRUE(got_safe_arm);

    ::close(ap_fd);
    bridge.close(true);
    cleanup_bridge_shm(shm_cfg);
}

TEST(PixhawkMavlinkTest, ObstacleDistancePreservesLateralSectorAnglesAndDistances) {
    // Front (+0 deg, index 0) = 8.0 m, Right (+90 deg, index 18) = 2.5 m, Left (270 deg, index 54) = 1.8 m
    const std::array<ObstacleSectorInput, 3> sectors{{
        {0.0f, 800U},
        {90.0f, 250U},
        {270.0f, 180U},
    }};
    const auto msg_struct = PixhawkMavlinkBridge::build_obstacle_distance_msg(sectors, 1000ULL);
    EXPECT_EQ(msg_struct.distances[0], 800U);
    EXPECT_EQ(msg_struct.distances[18], 250U);
    EXPECT_EQ(msg_struct.distances[54], 180U);
    EXPECT_EQ(msg_struct.distances[10], 65535U); /* unmeasured stays invalid, not 0 */

    // Roundtrip through wire codec + bridge UDP poll -> true lateral FRD vector (obs_y_mm = -1800)
    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);

    PixhawkMavlinkBridge bridge;
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", 19999U));

    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t flen = gokay_mavlink_encode_obstacle_distance(
        frame, sizeof(frame), 1U, 1U, 1U, &msg_struct);
    ASSERT_GT(flen, 0U);

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(bridge.local_udp_port());
    ASSERT_EQ(::sendto(ap_fd, frame, flen, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)),
              static_cast<ssize_t>(flen));

    ASSERT_EQ(bridge.poll_telemetry(), 1U);
    ASSERT_TRUE(bridge.obstacle_distance_valid());
    EXPECT_EQ(bridge.last_obstacle_distance().distances[18], 250U);
    EXPECT_EQ(bridge.last_obstacle_distance().distances[54], 180U);
    EXPECT_EQ(bridge.last_lidar_slot().min_dist_mm, 1800);
    // 270 deg (left side of vehicle) -> obs_x_mm ~ 0, obs_y_mm == -1800
    EXPECT_LE(std::abs(bridge.last_lidar_slot().obs_x_mm), 2);
    EXPECT_NEAR(bridge.last_lidar_slot().obs_y_mm, -1800, 2);

    ::close(ap_fd);
    bridge.close(false);
}

TEST(PixhawkMavlinkTest, SelfFailsafeAfter200msAndChangeOnlyActuatorAndOverridePreemption) {
    const std::string tag = unique_shm("mav_fs");
    const auto shm_cfg = make_bridge_shm_cfg(tag);
    cleanup_bridge_shm(shm_cfg);

    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);
    sockaddr_in ap_addr{};
    ap_addr.sin_family = AF_INET;
    ap_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ap_addr.sin_port = 0;
    ASSERT_EQ(::bind(ap_fd, reinterpret_cast<const sockaddr*>(&ap_addr), sizeof(ap_addr)), 0);
    socklen_t alen = sizeof(ap_addr);
    ASSERT_EQ(::getsockname(ap_fd, reinterpret_cast<sockaddr*>(&ap_addr), &alen), 0);

    ShmRingWriter<FlightCommand> cmd_writer;
    ASSERT_TRUE(cmd_writer.open(shm_cfg.shm_final_cmd, ChannelId::FinalFlightCmd, 16U));
    ShmRingWriter<EmergencyOverride> ovrd_writer;
    ASSERT_TRUE(ovrd_writer.open(shm_cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

    MavlinkBridgeConfig cfg{};
    cfg.cmd_timeout_ns = 200'000'000ULL;
    PixhawkMavlinkBridge bridge(cfg);
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ntohs(ap_addr.sin_port)));
    ASSERT_TRUE(bridge.open_shm(shm_cfg, false));

    uint64_t t_ns = 10'000'000'000ULL;
    auto push_cmd = [&](uint64_t seq, float vx, uint8_t approved) {
        FlightCommand c{};
        c.seq = seq;
        c.timestamp_ns = t_ns;
        c.vx_mps = vx;
        c.mission_phase = GOKAY_PHASE_CRUISE_TO_TARGET;
        c.active_module_mode = GOKAY_MODULE_MODE2;
        c.payload_act_approved = approved;
        ASSERT_TRUE(cmd_writer.push(c));
    };

    // Push 3 commands with approved=1: DO_SET_SERVO should transmit ONCE (change-only)
    push_cmd(1U, 2.0f, 1U);
    bridge.step(t_ns);
    t_ns += 20'000'000ULL;
    push_cmd(2U, 2.0f, 1U);
    bridge.step(t_ns);
    t_ns += 20'000'000ULL;
    push_cmd(3U, 2.0f, 1U);
    bridge.step(t_ns);
    EXPECT_FALSE(bridge.self_failsafe_active());
    EXPECT_EQ(bridge.actuator_tx_count(), 1ULL);
    EXPECT_EQ(bridge.last_actuator_pwm(), 1900U);

    // Advance clock > 200 ms without any new command -> autonomous 200ms self-failsafe!
    t_ns += 205'000'000ULL;
    bridge.step(t_ns);
    EXPECT_TRUE(bridge.self_failsafe_active());
    EXPECT_EQ(bridge.last_actuator_pwm(), 1100U);

    // Confirm UDP peer received velocity=0 + DO_SET_SERVO(1100) + DO_SET_MODE(LOITER)
    gokay_mavlink_parser_t ap_parser{};
    gokay_mavlink_parser_init(&ap_parser);
    bool got_zero_vel = false;
    bool got_loiter = false;
    uint8_t rx_buf[512];
    ssize_t total_rn = 0;
    for (int pkt = 0; pkt < 64; ++pkt) {
        const ssize_t rn = ::recv(ap_fd, rx_buf, sizeof(rx_buf), 0);
        if (rn <= 0) {
            break;
        }
        total_rn += rn;
        for (ssize_t k = 0; k < rn; ++k) {
            gokay_mavlink_msg_t m{};
            if (gokay_mavlink_parse_byte(&ap_parser, rx_buf[k], &m) != 0) {
                if (m.msgid == GOKAY_MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
                    float vx = 99.0f;
                    std::memcpy(&vx, m.payload + 16, sizeof(vx));
                    if (vx == 0.0f) {
                        got_zero_vel = true;
                    }
                } else if (m.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
                    gokay_mav_command_long_t cl{};
                    ASSERT_EQ(gokay_mavlink_decode_command_long(&m, &cl), 1);
                    EXPECT_NE(cl.command, GOKAY_MAV_CMD_NAV_LOITER_UNLIM);
                    if (cl.command == GOKAY_MAV_CMD_DO_SET_MODE &&
                        cl.param1 == static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM) &&
                        cl.param2 == static_cast<float>(GOKAY_COPTER_MODE_LOITER)) {
                        got_loiter = true;
                    }
                }
            }
        }
    }
    ASSERT_GT(total_rn, 0);
    EXPECT_EQ(ap_parser.crc_errors, 0U);
    EXPECT_TRUE(got_zero_vel);
    EXPECT_TRUE(got_loiter);

    // Resume normal commands, then inject 0x04 emergency override -> must preempt 0x03!
    t_ns += 20'000'000ULL;
    push_cmd(4U, 3.0f, 1U);
    bridge.step(t_ns);
    EXPECT_FALSE(bridge.self_failsafe_active());

    EmergencyOverride ov{};
    ov.seq = 1U;
    ov.timestamp_ns = t_ns + 5'000'000ULL;
    ov.override_active = 1U;
    ov.target_mav_mode = GOKAY_COPTER_MODE_LOITER;
    ov.payload_lock_cmd = 1U;
    ASSERT_TRUE(ovrd_writer.push(ov));
    push_cmd(5U, 4.0f, 1U);
    bridge.step(t_ns + 5'000'000ULL);
    EXPECT_TRUE(bridge.emergency_override_active());
    EXPECT_EQ(bridge.last_actuator_pwm(), 1100U);

    // PTY single-writer lock contention test: second open_serial on same PTY must fail with EAGAIN/EWOULDBLOCK
    const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    ASSERT_GE(pty_master, 0);
    ASSERT_EQ(::grantpt(pty_master), 0);
    ASSERT_EQ(::unlockpt(pty_master), 0);
    char slave_name[128]{};
    ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

    PixhawkMavlinkBridge b1;
    PixhawkMavlinkBridge b2;
    EXPECT_TRUE(b1.open_serial(slave_name, 921600));
    EXPECT_TRUE(b1.uart_lock_held());
    EXPECT_FALSE(b2.open_serial(slave_name, 921600));

    b1.close(false);
    EXPECT_TRUE(b2.open_serial(slave_name, 921600));
    b2.close(false);
    ::close(pty_master);

    ::close(ap_fd);
    bridge.close(true);
    cmd_writer.close(true);
    ovrd_writer.close(true);
    cleanup_bridge_shm(shm_cfg);
}

TEST(PixhawkMavlinkTest, BatteryCallbackOpticalFlowRadAndDefaultOpenShmNoSensorCollision) {
    const std::string tag = unique_shm("mav_cb_flow");
    const auto shm_cfg = make_bridge_shm_cfg(tag);
    cleanup_bridge_shm(shm_cfg);

    // 1. Standalone sensor writer owns 0x06 RadarAlt SHM; default open_shm(shm_cfg) MUST default
    //    to create_sensor_writers == false and NOT collide with standalone sensor drivers.
    ShmTripleWriter<RadarAlt> standalone_radar_w;
    ASSERT_TRUE(standalone_radar_w.open(shm_cfg.shm_sensor_radar, ChannelId::SensorRadar));

    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);

    PixhawkMavlinkBridge bridge;
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", 19998U));
    ASSERT_TRUE(bridge.open_shm(shm_cfg));  // default create_sensor_writers = false
    EXPECT_FALSE(bridge.owns_sensor_writers());

    // Explicitly requesting create_sensor_writers = true while standalone owns radar MUST fail
    {
        PixhawkMavlinkBridge colliding_bridge;
        BridgeShmConfig col_cfg = shm_cfg;
        col_cfg.shm_mavlink_hb = tag + "_hb_col";
        unlink_shm_object(col_cfg.shm_mavlink_hb);
        EXPECT_FALSE(colliding_bridge.open_shm(col_cfg, true));
        EXPECT_FALSE(colliding_bridge.owns_sensor_writers());
        unlink_shm_object(col_cfg.shm_mavlink_hb);
    }

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(bridge.local_udp_port());

    auto send_frame = [&](const uint8_t* data, std::size_t len) {
        ASSERT_EQ(::sendto(ap_fd, data, len, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)),
                  static_cast<ssize_t>(len));
    };

    // 2. Battery callback invoked on both SYS_STATUS and BATTERY_STATUS with monotonic timestamp_ns
    std::vector<BatteryTelemetry> cb_events;
    bridge.set_battery_callback([&](const BatteryTelemetry& b) { cb_events.push_back(b); });

    uint8_t buf[GOKAY_MAV_MAX_FRAME_LEN];
    gokay_mav_sys_status_t sys{};
    sys.voltage_mv = 45600U;   // 45.6 V
    sys.current_ca = 3150;     // 31.5 A
    sys.battery_remaining = 76;
    std::size_t flen = gokay_mavlink_encode_sys_status(buf, sizeof(buf), 1U, 1U, 1U, &sys);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(1'000'000'000ULL), 1U);

    ASSERT_EQ(cb_events.size(), 1U);
    EXPECT_TRUE(cb_events[0].valid);
    EXPECT_NEAR(cb_events[0].voltage_v, 45.6f, 0.05f);
    EXPECT_NEAR(cb_events[0].current_a, 31.5f, 0.05f);
    EXPECT_NEAR(cb_events[0].remaining_pct, 76.0f, 0.1f);
    EXPECT_EQ(cb_events[0].timestamp_ns, 1'000'000'000ULL);

    gokay_mav_battery_status_t batt{};
    batt.voltages_mv[0] = 44800U;
    batt.current_battery_ca = 4200;
    batt.battery_remaining = 70;
    batt.temperature_cdeg = 3850;  // 38.5 C
    flen = gokay_mavlink_encode_battery_status(buf, sizeof(buf), 1U, 1U, 2U, &batt);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(1'500'000'000ULL), 1U);

    ASSERT_EQ(cb_events.size(), 2U);
    EXPECT_TRUE(cb_events[1].valid);
    EXPECT_NEAR(cb_events[1].voltage_v, 44.8f, 0.05f);
    EXPECT_NEAR(cb_events[1].pdb_temp_c, 38.5f, 0.05f);
    EXPECT_GT(cb_events[1].timestamp_ns, cb_events[0].timestamp_ns);
    EXPECT_EQ(bridge.last_battery().timestamp_ns, 1'500'000'000ULL);

    // 3. OPTICAL_FLOW_RAD decoding: valid gyro-compensated velocity vs invalid/absent distance
    auto encode_flow_rad = [](uint8_t* out,
                              std::size_t cap,
                              uint8_t seq,
                              uint32_t integ_us,
                              float ix,
                              float iy,
                              float ixg,
                              float iyg,
                              float dist_m,
                              uint8_t qual) -> std::size_t {
        uint8_t payload[44]{};
        std::memcpy(payload + 8, &integ_us, sizeof(integ_us));
        std::memcpy(payload + 12, &ix, sizeof(ix));
        std::memcpy(payload + 16, &iy, sizeof(iy));
        std::memcpy(payload + 20, &ixg, sizeof(ixg));
        std::memcpy(payload + 24, &iyg, sizeof(iyg));
        std::memcpy(payload + 36, &dist_m, sizeof(dist_m));
        payload[43] = qual;
        const int crc_extra = gokay_mavlink_crc_extra(GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD);
        return gokay_mavlink_encode_frame(out,
                                          cap,
                                          1U,
                                          1U,
                                          seq,
                                          GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD,
                                          payload,
                                          static_cast<uint8_t>(sizeof(payload)),
                                          static_cast<uint8_t>(crc_extra));
    };

    // Valid OPTICAL_FLOW_RAD: dt = 0.1 s, rate_x = (0.05 - 0.01)/0.1 = 0.4 rad/s * 2.5 m = 1.0 m/s
    //                         rate_y = (-0.02 - 0.0)/0.1 = -0.2 rad/s * 2.5 m = -0.5 m/s
    flen = encode_flow_rad(buf, sizeof(buf), 3U, 100'000U, 0.05f, -0.02f, 0.01f, 0.0f, 2.5f, 220U);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(2'000'000'000ULL), 1U);
    EXPECT_TRUE(bridge.last_optical_flow().valid);
    EXPECT_NEAR(bridge.last_optical_flow().flow_comp_m_x, 1.0f, 1e-3f);
    EXPECT_NEAR(bridge.last_optical_flow().flow_comp_m_y, -0.5f, 1e-3f);
    EXPECT_NEAR(bridge.last_optical_flow().ground_distance_m, 2.5f, 1e-3f);
    EXPECT_EQ(bridge.last_optical_flow().quality, 220U);
    EXPECT_EQ(bridge.last_optical_flow().timestamp_ns, 2'000'000'000ULL);

    // Invalid OPTICAL_FLOW_RAD (negative distance = absent): must mark valid=false & zero velocity
    flen = encode_flow_rad(buf, sizeof(buf), 4U, 100'000U, 0.05f, -0.02f, 0.0f, 0.0f, -1.0f, 180U);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(2'100'000'000ULL), 1U);
    EXPECT_FALSE(bridge.last_optical_flow().valid);
    EXPECT_FLOAT_EQ(bridge.last_optical_flow().flow_comp_m_x, 0.0f);
    EXPECT_FLOAT_EQ(bridge.last_optical_flow().flow_comp_m_y, 0.0f);
    EXPECT_FLOAT_EQ(bridge.last_optical_flow().ground_distance_m, 0.0f);

    // Invalid OPTICAL_FLOW_RAD (integration_time_us == 0): must mark valid=false & zero velocity
    flen = encode_flow_rad(buf, sizeof(buf), 5U, 0U, 0.05f, -0.02f, 0.0f, 0.0f, 2.0f, 180U);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(2'200'000'000ULL), 1U);
    EXPECT_FALSE(bridge.last_optical_flow().valid);
    EXPECT_FLOAT_EQ(bridge.last_optical_flow().flow_comp_m_x, 0.0f);
    EXPECT_FLOAT_EQ(bridge.last_optical_flow().flow_comp_m_y, 0.0f);

    ::close(ap_fd);
    bridge.close(true);
    standalone_radar_w.close(true);
    cleanup_bridge_shm(shm_cfg);
}

TEST(PixhawkMavlinkTest, EndToEndBatteryShm0x0DToFlightCoreFaultMonitor) {
    const std::string tag = unique_shm("mav_bat_e2e");
    const auto br_shm = make_bridge_shm_cfg(tag);
    cleanup_bridge_shm(br_shm);

    FlightCoreShmConfig fc_shm{};
    fc_shm.shm_safety_state = tag + "_fc_safety_state";
    fc_shm.shm_safety_status = tag + "_fc_safety_status";
    fc_shm.shm_final_cmd = br_shm.shm_final_cmd;
    fc_shm.shm_sensor_gps = br_shm.shm_sensor_gps;
    fc_shm.shm_sensor_radar = br_shm.shm_sensor_radar;
    fc_shm.shm_sensor_motors = br_shm.shm_sensor_motors;
    fc_shm.shm_sensor_lidar = br_shm.shm_sensor_lidar;
    fc_shm.shm_vision_target = tag + "_fc_vision";
    fc_shm.shm_module_id = tag + "_fc_mod";
    fc_shm.shm_mavlink_hb = br_shm.shm_mavlink_hb;
    fc_shm.shm_battery_status = br_shm.shm_battery_status;
    unlink_shm_object(fc_shm.shm_safety_state);
    unlink_shm_object(fc_shm.shm_safety_status);
    unlink_shm_object(fc_shm.shm_vision_target);
    unlink_shm_object(fc_shm.shm_module_id);

    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);

    PixhawkMavlinkBridge bridge;
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", 19997U));
    // Dedicated 0x0D battery writer works even when create_sensor_writers == false
    ASSERT_TRUE(bridge.open_shm(br_shm, false, true));
    EXPECT_FALSE(bridge.owns_sensor_writers());
    EXPECT_TRUE(bridge.owns_battery_writer());

    FlightCoreConfig fc_cfg{};
    fc_cfg.require_safetyd_link = false;
    fc_cfg.require_mavlink_link = false;
    FlightCore core(fc_cfg);
    ASSERT_TRUE(core.open_shm(fc_shm));

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(bridge.local_udp_port());

    auto send_frame = [&](const uint8_t* data, std::size_t len) {
        ASSERT_EQ(::sendto(ap_fd, data, len, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)),
                  static_cast<ssize_t>(len));
    };

    uint64_t t_ns = 100'000'000'000ULL;
    uint8_t buf[GOKAY_MAV_MAX_FRAME_LEN];

    // 1. Nominal 12S SYS_STATUS -> SHM 0x0D -> FlightCore::step() -> Nominal FaultMonitor
    gokay_mav_sys_status_t sys{};
    sys.voltage_mv = 46800U;   // 46.8 V (3.90 V/cell)
    sys.current_ca = 4500;     // 45.0 A
    sys.battery_remaining = 80;
    std::size_t flen = gokay_mavlink_encode_sys_status(buf, sizeof(buf), 1U, 1U, 1U, &sys);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(t_ns), 1U);
    EXPECT_EQ(bridge.last_battery_slot().voltage_mv, 46800U);
    EXPECT_EQ(bridge.last_battery_slot().valid, 1U);

    const auto res_nom = core.step(t_ns + 10'000'000ULL);
    EXPECT_TRUE(res_nom.battery_ok);
    EXPECT_FALSE(res_nom.battery_stale);
    EXPECT_EQ(core.fault_monitor().battery_state(), BatteryHealthState::Nominal);

    // 2. Critical low-voltage + high PDB temp BATTERY_STATUS -> SHM 0x0D -> FaultMonitor::Critical
    t_ns += 50'000'000ULL;
    gokay_mav_battery_status_t batt{};
    batt.voltages_mv[0] = 40800U;  // 40.8 V (< 41.4 V critical threshold)
    batt.current_battery_ca = 8500;
    batt.battery_remaining = 8;
    batt.temperature_cdeg = 8500;  // 85.0 C (> 80 C max PDB temp)
    flen = gokay_mavlink_encode_battery_status(buf, sizeof(buf), 1U, 1U, 2U, &batt);
    ASSERT_GT(flen, 0U);
    send_frame(buf, flen);
    ASSERT_EQ(bridge.poll_telemetry(t_ns), 1U);
    EXPECT_EQ(bridge.last_battery_slot().voltage_mv, 40800U);
    EXPECT_EQ(bridge.last_battery_slot().pdb_temp_cdeg, 8500);

    const auto res_crit = core.step(t_ns + 10'000'000ULL);
    EXPECT_FALSE(res_crit.battery_ok);
    EXPECT_EQ(core.fault_monitor().battery_state(), BatteryHealthState::Critical);

    ::close(ap_fd);
    core.close(true);
    bridge.close(true);
    cleanup_bridge_shm(br_shm);
    unlink_shm_object(fc_shm.shm_safety_state);
    unlink_shm_object(fc_shm.shm_safety_status);
    unlink_shm_object(fc_shm.shm_vision_target);
    unlink_shm_object(fc_shm.shm_module_id);
}

TEST(PixhawkMavlinkTest, SafetydUartOwnershipGuardPreventsDualWriterAndAllowsCleanHandoff) {
    const std::string status_shm = unique_shm("mav_guard_status");
    unlink_shm_object(status_shm);

    const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    ASSERT_GE(pty_master, 0);
    ASSERT_EQ(::grantpt(pty_master), 0);
    ASSERT_EQ(::unlockpt(pty_master), 0);
    char slave_name[128]{};
    ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

    const uint64_t now_ns = 200'000'000'000ULL;

    // 1. Absent SHM_SAFETY_STATUS is non-fatal and does not block open.
    EXPECT_FALSE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));

    ShmTripleWriter<SafetyStatus> status_writer;
    ASSERT_TRUE(status_writer.open(status_shm, ChannelId::SafetyStatus));

    auto publish_status = [&](uint8_t owner, uint32_t pid, uint64_t ts_ns, uint64_t seq) {
        SafetyStatus s{};
        s.seq = seq;
        s.timestamp_ns = ts_ns;
        s.daemon_alive_seq = seq;
        s.daemon_pid = pid;
        s.uart_owner_state = owner;
        ASSERT_TRUE(status_writer.publish(s));
    };

    const uint32_t live_pid = static_cast<uint32_t>(::getpid());
    ASSERT_GT(live_pid, 1U);

    // 2. Active safetyd holding UART (live PID + fresh timestamp) -> refuse with EBUSY.
    publish_status(GOKAY_UART_OWNER_SAFETYD, live_pid, now_ns, 1U);
    EXPECT_TRUE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));
    // Calling twice must stay true (non-destructive peek must not consume FRESH bit).
    EXPECT_TRUE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));

    // Verify single-reader triple buffer FRESH bit is still intact for flight_core.
    {
        ShmTripleReader<SafetyStatus> fc_reader;
        ASSERT_TRUE(fc_reader.open(status_shm, ChannelId::SafetyStatus));
        SafetyStatus read_back{};
        EXPECT_EQ(fc_reader.read(read_back, 500'000'000ULL, now_ns, false), ShmReadStatus::Ok);
        EXPECT_EQ(read_back.uart_owner_state, GOKAY_UART_OWNER_SAFETYD);
    }

    PixhawkMavlinkBridge bridge;
    EXPECT_FALSE(bridge.open_serial_guarded(slave_name, 921600, status_shm, now_ns));
    EXPECT_EQ(bridge.last_errno(), EBUSY);
    EXPECT_FALSE(bridge.is_transport_open());
    EXPECT_FALSE(bridge.uart_lock_held());

    // 3. safetyd switches ownership to GOKAY_UART_OWNER_MAVLINK, but PTY flock is still held.
    const int held_fd = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    ASSERT_GE(held_fd, 0);
    ASSERT_EQ(::flock(held_fd, LOCK_EX | LOCK_NB), 0);

    publish_status(GOKAY_UART_OWNER_MAVLINK, live_pid, now_ns + 10'000'000ULL, 2U);
    EXPECT_FALSE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns + 10'000'000ULL));
    EXPECT_FALSE(bridge.open_serial_guarded(slave_name, 921600, status_shm, now_ns + 10'000'000ULL));
    EXPECT_FALSE(bridge.is_transport_open());

    // Release PTY lock -> guarded open succeeds and acquires exclusive lock cleanly.
    ASSERT_EQ(::flock(held_fd, LOCK_UN), 0);
    ASSERT_EQ(::close(held_fd), 0);
    EXPECT_TRUE(bridge.open_serial_guarded(slave_name, 921600, status_shm, now_ns + 20'000'000ULL));
    EXPECT_TRUE(bridge.is_transport_open());
    EXPECT_TRUE(bridge.uart_lock_held());
    bridge.close(false);

    // 4. Stale timestamp must NOT permanently block open_serial_guarded.
    publish_status(GOKAY_UART_OWNER_SAFETYD, live_pid, now_ns - 600'000'000ULL, 3U);
    EXPECT_FALSE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));
    EXPECT_TRUE(bridge.open_serial_guarded(slave_name, 921600, status_shm, now_ns));
    bridge.close(false);

    // 5. Dead daemon PID must NOT permanently block open_serial_guarded.
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ::_exit(0);
    }
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    const uint32_t dead_pid = static_cast<uint32_t>(child);

    publish_status(GOKAY_UART_OWNER_SAFETYD, dead_pid, now_ns, 4U);
    EXPECT_FALSE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));
    EXPECT_TRUE(bridge.open_serial_guarded(slave_name, 921600, status_shm, now_ns));
    bridge.close(false);

    // 6. Invalid daemon_pid (<= 1) must NOT block open_serial_guarded.
    publish_status(GOKAY_UART_OWNER_SAFETYD, 1U, now_ns, 5U);
    EXPECT_FALSE(PixhawkMavlinkBridge::is_safetyd_holding_uart(status_shm, now_ns));

    status_writer.close(true);
    unlink_shm_object(status_shm);
    ::close(pty_master);
}

TEST(PixhawkMavlinkTest, Issue22VelocityYawRateTypemaskClearsForceSetBitOnWire) {
    // Bit breakdown: ignore pos (0x0007) | ignore accel (0x01C0) | ignore yaw (0x0400) = 0x05C7
    // Bit 9 (FORCE_SET = 0x0200) MUST be 0.
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE, 0x05C7U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x0200U, 0U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x0007U, 0x0007U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x0038U, 0U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x01C0U, 0x01C0U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x0400U, 0x0400U);
    EXPECT_EQ(GOKAY_MAV_TYPEMASK_VEL_YAWRATE & 0x0800U, 0U);

    const int ap_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(ap_fd, 0);
    sockaddr_in ap_addr{};
    ap_addr.sin_family = AF_INET;
    ap_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ap_addr.sin_port = 0;
    ASSERT_EQ(::bind(ap_fd, reinterpret_cast<const sockaddr*>(&ap_addr), sizeof(ap_addr)), 0);
    socklen_t alen = sizeof(ap_addr);
    ASSERT_EQ(::getsockname(ap_fd, reinterpret_cast<sockaddr*>(&ap_addr), &alen), 0);

    PixhawkMavlinkBridge bridge;
    ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ntohs(ap_addr.sin_port)));
    ASSERT_TRUE(bridge.send_velocity_body_ned(4321U, 1.5f, -0.75f, 0.25f, 15.0f));
    ::usleep(1000);

    gokay_mavlink_parser_t parser{};
    gokay_mavlink_parser_init(&parser);
    uint8_t rx_buf[256]{};
    const ssize_t rn = ::recv(ap_fd, rx_buf, sizeof(rx_buf), 0);
    ASSERT_GT(rn, 0);

    bool got_target = false;
    for (ssize_t i = 0; i < rn; ++i) {
        gokay_mavlink_msg_t m{};
        if (gokay_mavlink_parse_byte(&parser, rx_buf[i], &m) != 0 &&
            m.msgid == GOKAY_MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
            uint8_t payload[53]{};
            std::memcpy(payload, m.payload, std::min<std::size_t>(m.payload_len, sizeof(payload)));
            const uint16_t wire_mask = static_cast<uint16_t>(payload[48]) |
                                       (static_cast<uint16_t>(payload[49]) << 8U);
            EXPECT_EQ(wire_mask, 0x05C7U);
            EXPECT_EQ(wire_mask & 0x0200U, 0U);
            EXPECT_EQ(payload[52], GOKAY_MAV_FRAME_BODY_NED);

            float vx = 0.0f;
            float vy = 0.0f;
            float vz = 0.0f;
            std::memcpy(&vx, payload + 16, sizeof(vx));
            std::memcpy(&vy, payload + 20, sizeof(vy));
            std::memcpy(&vz, payload + 24, sizeof(vz));
            EXPECT_FLOAT_EQ(vx, 1.5f);
            EXPECT_FLOAT_EQ(vy, -0.75f);
            EXPECT_FLOAT_EQ(vz, 0.25f);
            got_target = true;
        }
    }
    EXPECT_EQ(parser.crc_errors, 0U);
    EXPECT_TRUE(got_target);

    ::close(ap_fd);
    bridge.close(false);
}

TEST(PixhawkMavlinkTest, Issue32EmergencyLoiterDoSetModeRetryAckHeartbeatAndRejection) {
    auto drain_command_longs = [](int ap_fd,
                                  gokay_mavlink_parser_t& parser) -> std::vector<gokay_mav_command_long_t> {
        std::vector<gokay_mav_command_long_t> cmds;
        uint8_t rx[512];
        for (int pkt = 0; pkt < 64; ++pkt) {
            const ssize_t rn = ::recv(ap_fd, rx, sizeof(rx), 0);
            if (rn <= 0) {
                break;
            }
            for (ssize_t k = 0; k < rn; ++k) {
                gokay_mavlink_msg_t m{};
                if (gokay_mavlink_parse_byte(&parser, rx[k], &m) != 0 &&
                    m.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
                    gokay_mav_command_long_t cl{};
                    if (gokay_mavlink_decode_command_long(&m, &cl) != 0) {
                        cmds.push_back(cl);
                    }
                }
            }
        }
        return cmds;
    };

    auto filter_do_set_mode = [](const std::vector<gokay_mav_command_long_t>& cmds) {
        std::vector<gokay_mav_command_long_t> out;
        for (const auto& c : cmds) {
            EXPECT_NE(c.command, GOKAY_MAV_CMD_NAV_LOITER_UNLIM);
            if (c.command == GOKAY_MAV_CMD_DO_SET_MODE) {
                out.push_back(c);
            }
        }
        return out;
    };

    auto make_ap_socket = [](uint16_t& out_port) -> int {
        const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        EXPECT_GE(fd, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        EXPECT_EQ(::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
        socklen_t len = sizeof(addr);
        EXPECT_EQ(::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
        out_port = ntohs(addr.sin_port);
        return fd;
    };

    auto send_ap_frame = [](int ap_fd, uint16_t bridge_port, const uint8_t* data, std::size_t n) {
        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        dst.sin_port = htons(bridge_port);
        ASSERT_EQ(::sendto(ap_fd, data, n, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)),
                  static_cast<ssize_t>(n));
    };

    // Subcase 1 & 2: Emergency override sends DO_SET_MODE(p1=1,p2=5), retries every 200ms up to 5 attempts with confirmation 0..4, then stops.
    {
        const std::string tag = unique_shm("mav_i32_retry");
        const auto shm_cfg = make_bridge_shm_cfg(tag);
        cleanup_bridge_shm(shm_cfg);

        uint16_t ap_port = 0U;
        const int ap_fd = make_ap_socket(ap_port);
        ASSERT_GE(ap_fd, 0);

        ShmRingWriter<FlightCommand> cmd_w;
        ASSERT_TRUE(cmd_w.open(shm_cfg.shm_final_cmd, ChannelId::FinalFlightCmd, 16U));
        ShmRingWriter<EmergencyOverride> ov_w;
        ASSERT_TRUE(ov_w.open(shm_cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

        PixhawkMavlinkBridge bridge;
        ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));
        ASSERT_TRUE(bridge.open_shm(shm_cfg, false));

        uint64_t t_ns = 20'000'000'000ULL;
        EmergencyOverride ov{};
        ov.seq = 1U;
        ov.timestamp_ns = t_ns;
        ov.override_active = 1U;
        ov.target_mav_mode = GOKAY_COPTER_MODE_LOITER;
        ov.payload_lock_cmd = 1U;
        ASSERT_TRUE(ov_w.push(ov));

        bridge.step(t_ns);
        EXPECT_TRUE(bridge.emergency_override_active());
        EXPECT_TRUE(bridge.emergency_loiter_pending());
        EXPECT_FALSE(bridge.emergency_loiter_acked());
        EXPECT_FALSE(bridge.emergency_loiter_confirmed());
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 1U);

        // 100 ms and 199 ms later -> NO premature retry
        bridge.step(t_ns + 100'000'000ULL);
        bridge.step(t_ns + 199'000'000ULL);
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 1U);

        // Retries at +200ms, +400ms, +600ms, +800ms -> attempts 2..5, then stops
        for (int i = 1; i <= 8; ++i) {
            bridge.step(t_ns + static_cast<uint64_t>(i) * 200'000'000ULL);
        }
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 5U);
        EXPECT_FALSE(bridge.emergency_loiter_pending());
        EXPECT_FALSE(bridge.emergency_loiter_acked());
        EXPECT_FALSE(bridge.emergency_loiter_confirmed());

        gokay_mavlink_parser_t parser{};
        gokay_mavlink_parser_init(&parser);
        const auto mode_cmds = filter_do_set_mode(drain_command_longs(ap_fd, parser));
        EXPECT_EQ(parser.crc_errors, 0U);
        ASSERT_EQ(mode_cmds.size(), 5U);
        for (std::size_t i = 0; i < mode_cmds.size(); ++i) {
            EXPECT_FLOAT_EQ(mode_cmds[i].param1, static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM));
            EXPECT_FLOAT_EQ(mode_cmds[i].param2, static_cast<float>(GOKAY_COPTER_MODE_LOITER));
            EXPECT_EQ(mode_cmds[i].confirmation, static_cast<uint8_t>(i));
        }

        ::close(ap_fd);
        bridge.close(true);
        cmd_w.close(true);
        ov_w.close(true);
        cleanup_bridge_shm(shm_cfg);
    }

    // Subcase 3: COMMAND_ACK(DO_SET_MODE, ACCEPTED=0) after attempt 1 stops retries immediately
    {
        const std::string tag = unique_shm("mav_i32_ack");
        const auto shm_cfg = make_bridge_shm_cfg(tag);
        cleanup_bridge_shm(shm_cfg);

        uint16_t ap_port = 0U;
        const int ap_fd = make_ap_socket(ap_port);
        ASSERT_GE(ap_fd, 0);

        ShmRingWriter<FlightCommand> cmd_w;
        ASSERT_TRUE(cmd_w.open(shm_cfg.shm_final_cmd, ChannelId::FinalFlightCmd, 16U));
        ShmRingWriter<EmergencyOverride> ov_w;
        ASSERT_TRUE(ov_w.open(shm_cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

        PixhawkMavlinkBridge bridge;
        ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));
        ASSERT_TRUE(bridge.open_shm(shm_cfg, false));

        uint64_t t_ns = 30'000'000'000ULL;
        // Trigger self-failsafe via 200 ms command dropout
        FlightCommand c{};
        c.seq = 1U;
        c.timestamp_ns = t_ns;
        c.vx_mps = 1.0f;
        c.mission_phase = GOKAY_PHASE_CRUISE_TO_TARGET;
        ASSERT_TRUE(cmd_w.push(c));
        bridge.step(t_ns);
        ASSERT_FALSE(bridge.self_failsafe_active());

        t_ns += 250'000'000ULL;
        bridge.step(t_ns);
        EXPECT_TRUE(bridge.self_failsafe_active());
        EXPECT_TRUE(bridge.emergency_loiter_pending());
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 1U);

        // Autopilot sends COMMAND_ACK(DO_SET_MODE, ACCEPTED=0)
        uint8_t ack_frame[GOKAY_MAV_MAX_FRAME_LEN];
        gokay_mav_command_ack_t ack{};
        ack.command = GOKAY_MAV_CMD_DO_SET_MODE;
        ack.result = GOKAY_MAV_RESULT_ACCEPTED;
        const std::size_t flen = gokay_mavlink_encode_command_ack(
            ack_frame, sizeof(ack_frame), 1U, 1U, 1U, &ack);
        ASSERT_GT(flen, 0U);
        send_ap_frame(ap_fd, bridge.local_udp_port(), ack_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 20'000'000ULL), 1U);

        EXPECT_TRUE(bridge.last_command_ack().valid);
        EXPECT_EQ(bridge.last_command_ack().command, GOKAY_MAV_CMD_DO_SET_MODE);
        EXPECT_EQ(bridge.last_command_ack().result, GOKAY_MAV_RESULT_ACCEPTED);
        EXPECT_EQ(bridge.last_command_ack().ack_count, 1ULL);
        EXPECT_TRUE(bridge.emergency_loiter_acked());
        EXPECT_FALSE(bridge.emergency_loiter_pending());

        // Advance 1000 ms across 5 steps -> MUST NOT retry
        for (int i = 1; i <= 5; ++i) {
            bridge.step(t_ns + static_cast<uint64_t>(i) * 200'000'000ULL);
        }
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 1U);

        gokay_mavlink_parser_t parser{};
        gokay_mavlink_parser_init(&parser);
        const auto mode_cmds = filter_do_set_mode(drain_command_longs(ap_fd, parser));
        ASSERT_EQ(mode_cmds.size(), 1U);
        EXPECT_FLOAT_EQ(mode_cmds[0].param1, 1.0f);
        EXPECT_FLOAT_EQ(mode_cmds[0].param2, 5.0f);
        EXPECT_EQ(mode_cmds[0].confirmation, 0U);

        ::close(ap_fd);
        bridge.close(true);
        cmd_w.close(true);
        ov_w.close(true);
        cleanup_bridge_shm(shm_cfg);
    }

    // Subcase 4: Autopilot HEARTBEAT(custom_mode=LOITER) confirms & stops retries (GCS HB ignored)
    {
        const std::string tag = unique_shm("mav_i32_hb");
        const auto shm_cfg = make_bridge_shm_cfg(tag);
        cleanup_bridge_shm(shm_cfg);

        uint16_t ap_port = 0U;
        const int ap_fd = make_ap_socket(ap_port);
        ASSERT_GE(ap_fd, 0);

        ShmRingWriter<EmergencyOverride> ov_w;
        ASSERT_TRUE(ov_w.open(shm_cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

        PixhawkMavlinkBridge bridge;
        ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));
        ASSERT_TRUE(bridge.open_shm(shm_cfg, false));

        uint64_t t_ns = 40'000'000'000ULL;
        EmergencyOverride ov{};
        ov.seq = 1U;
        ov.timestamp_ns = t_ns;
        ov.override_active = 1U;
        ov.target_mav_mode = GOKAY_COPTER_MODE_LOITER;
        ov.payload_lock_cmd = 1U;
        ASSERT_TRUE(ov_w.push(ov));
        bridge.step(t_ns);
        ASSERT_EQ(bridge.emergency_loiter_attempts(), 1U);
        ASSERT_TRUE(bridge.emergency_loiter_pending());

        // GCS HB claiming LOITER MUST be ignored
        uint8_t hb_frame[GOKAY_MAV_MAX_FRAME_LEN];
        std::size_t flen = gokay_mavlink_encode_heartbeat(
            hb_frame, sizeof(hb_frame), 255U, 190U, 1U, GOKAY_MAV_TYPE_GCS,
            GOKAY_MAV_AUTOPILOT_INVALID, 0U, GOKAY_COPTER_MODE_LOITER, GOKAY_MAV_STATE_ACTIVE);
        send_ap_frame(ap_fd, bridge.local_udp_port(), hb_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 10'000'000ULL), 1U);
        EXPECT_FALSE(bridge.emergency_loiter_confirmed());
        EXPECT_TRUE(bridge.emergency_loiter_pending());

        // Autopilot HB confirming custom_mode == LOITER stops retries immediately
        flen = gokay_mavlink_encode_heartbeat(
            hb_frame, sizeof(hb_frame), 1U, 1U, 2U, GOKAY_MAV_TYPE_QUADROTOR,
            GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_MAV_MODE_FLAG_CUSTOM | GOKAY_MAV_MODE_FLAG_ARMED,
            GOKAY_COPTER_MODE_LOITER, GOKAY_MAV_STATE_ACTIVE);
        send_ap_frame(ap_fd, bridge.local_udp_port(), hb_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 20'000'000ULL), 1U);
        EXPECT_TRUE(bridge.emergency_loiter_confirmed());
        EXPECT_FALSE(bridge.emergency_loiter_pending());
        EXPECT_EQ(bridge.autopilot_custom_mode(), GOKAY_COPTER_MODE_LOITER);

        for (int i = 1; i <= 5; ++i) {
            bridge.step(t_ns + static_cast<uint64_t>(i) * 200'000'000ULL);
        }
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 1U);

        gokay_mavlink_parser_t parser{};
        gokay_mavlink_parser_init(&parser);
        const auto mode_cmds = filter_do_set_mode(drain_command_longs(ap_fd, parser));
        ASSERT_EQ(mode_cmds.size(), 1U);

        ::close(ap_fd);
        bridge.close(true);
        ov_w.close(true);
        cleanup_bridge_shm(shm_cfg);
    }

    // Subcase 5: Rejected COMMAND_ACK(result!=0) is tracked, does NOT falsely mark confirmed, and allows retry
    {
        const std::string tag = unique_shm("mav_i32_rej");
        const auto shm_cfg = make_bridge_shm_cfg(tag);
        cleanup_bridge_shm(shm_cfg);

        uint16_t ap_port = 0U;
        const int ap_fd = make_ap_socket(ap_port);
        ASSERT_GE(ap_fd, 0);

        ShmRingWriter<EmergencyOverride> ov_w;
        ASSERT_TRUE(ov_w.open(shm_cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

        PixhawkMavlinkBridge bridge;
        ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));
        ASSERT_TRUE(bridge.open_shm(shm_cfg, false));

        uint64_t t_ns = 50'000'000'000ULL;
        EmergencyOverride ov{};
        ov.seq = 1U;
        ov.timestamp_ns = t_ns;
        ov.override_active = 1U;
        ov.target_mav_mode = GOKAY_COPTER_MODE_LOITER;
        ov.payload_lock_cmd = 1U;
        ASSERT_TRUE(ov_w.push(ov));
        bridge.step(t_ns);
        ASSERT_EQ(bridge.emergency_loiter_attempts(), 1U);

        uint8_t ack_frame[GOKAY_MAV_MAX_FRAME_LEN];
        gokay_mav_command_ack_t rej{};
        rej.command = GOKAY_MAV_CMD_DO_SET_MODE;
        rej.result = GOKAY_MAV_RESULT_DENIED;
        std::size_t flen = gokay_mavlink_encode_command_ack(
            ack_frame, sizeof(ack_frame), 1U, 1U, 1U, &rej);
        send_ap_frame(ap_fd, bridge.local_udp_port(), ack_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 50'000'000ULL), 1U);

        EXPECT_TRUE(bridge.last_command_ack().valid);
        EXPECT_EQ(bridge.last_command_ack().command, GOKAY_MAV_CMD_DO_SET_MODE);
        EXPECT_EQ(bridge.last_command_ack().result, GOKAY_MAV_RESULT_DENIED);
        EXPECT_EQ(bridge.last_command_ack().ack_count, 1ULL);
        EXPECT_TRUE(bridge.emergency_loiter_rejected());
        EXPECT_EQ(bridge.emergency_loiter_last_ack_result(), GOKAY_MAV_RESULT_DENIED);
        EXPECT_FALSE(bridge.emergency_loiter_acked());
        EXPECT_FALSE(bridge.emergency_loiter_confirmed());
        EXPECT_TRUE(bridge.emergency_loiter_pending());

        // At +200 ms, bridge retries (attempt 2, confirmation 1)
        bridge.step(t_ns + 200'000'000ULL);
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 2U);

        // Subsequent ACCEPTED ACK clears rejected and stops further retries
        gokay_mav_command_ack_t ok{};
        ok.command = GOKAY_MAV_CMD_DO_SET_MODE;
        ok.result = GOKAY_MAV_RESULT_ACCEPTED;
        flen = gokay_mavlink_encode_command_ack(ack_frame, sizeof(ack_frame), 1U, 1U, 2U, &ok);
        send_ap_frame(ap_fd, bridge.local_udp_port(), ack_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 220'000'000ULL), 1U);
        EXPECT_EQ(bridge.last_command_ack().ack_count, 2ULL);
        EXPECT_TRUE(bridge.emergency_loiter_acked());
        EXPECT_FALSE(bridge.emergency_loiter_rejected());
        EXPECT_FALSE(bridge.emergency_loiter_pending());

        bridge.step(t_ns + 600'000'000ULL);
        EXPECT_EQ(bridge.emergency_loiter_attempts(), 2U);

        // Also verify general command retry + ACK for send_arm & send_land (without SHM interference)
        ::close(ap_fd);
        bridge.close(true);
        ov_w.close(true);
        cleanup_bridge_shm(shm_cfg);
    }

    // Subcase 6: General command ACK + bounded retry for send_arm and send_land
    {
        uint16_t ap_port = 0U;
        const int ap_fd = make_ap_socket(ap_port);
        ASSERT_GE(ap_fd, 0);

        PixhawkMavlinkBridge bridge;
        ASSERT_TRUE(bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", ap_port));

        uint64_t t_ns = 60'000'000'000ULL;
        ASSERT_TRUE(bridge.send_arm(true, false, t_ns));
        EXPECT_TRUE(bridge.pending_command_status().active);
        EXPECT_EQ(bridge.pending_command_status().command, GOKAY_MAV_CMD_ARM_DISARM);
        EXPECT_EQ(bridge.pending_command_status().attempts, 1U);

        bridge.step(t_ns + 200'000'000ULL);
        EXPECT_EQ(bridge.pending_command_status().attempts, 2U);

        uint8_t ack_frame[GOKAY_MAV_MAX_FRAME_LEN];
        gokay_mav_command_ack_t ack{};
        ack.command = GOKAY_MAV_CMD_ARM_DISARM;
        ack.result = GOKAY_MAV_RESULT_ACCEPTED;
        const std::size_t flen = gokay_mavlink_encode_command_ack(
            ack_frame, sizeof(ack_frame), 1U, 1U, 1U, &ack);
        send_ap_frame(ap_fd, bridge.local_udp_port(), ack_frame, flen);
        ASSERT_EQ(bridge.poll_telemetry(t_ns + 220'000'000ULL), 1U);
        EXPECT_TRUE(bridge.pending_command_status().acked);
        EXPECT_FALSE(bridge.pending_command_status().active);

        ASSERT_TRUE(bridge.send_land(t_ns + 300'000'000ULL));
        EXPECT_TRUE(bridge.pending_command_status().active);
        EXPECT_EQ(bridge.pending_command_status().command, GOKAY_MAV_CMD_NAV_LAND);
        for (int i = 1; i <= 6; ++i) {
            bridge.step(t_ns + 300'000'000ULL + static_cast<uint64_t>(i) * 200'000'000ULL);
        }
        EXPECT_EQ(bridge.pending_command_status().attempts, 5U);
        EXPECT_FALSE(bridge.pending_command_status().active);

        gokay_mavlink_parser_t parser{};
        gokay_mavlink_parser_init(&parser);
        const auto cmds = drain_command_longs(ap_fd, parser);
        EXPECT_EQ(parser.crc_errors, 0U);
        std::size_t arm_count = 0U;
        std::size_t land_count = 0U;
        for (const auto& cl : cmds) {
            if (cl.command == GOKAY_MAV_CMD_ARM_DISARM) {
                ++arm_count;
            } else if (cl.command == GOKAY_MAV_CMD_NAV_LAND) {
                ++land_count;
            }
        }
        EXPECT_EQ(arm_count, 2U);
        EXPECT_EQ(land_count, 5U);

        ::close(ap_fd);
        bridge.close(false);
    }
}

}  // namespace
