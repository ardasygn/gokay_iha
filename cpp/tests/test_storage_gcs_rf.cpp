#include "gokay/blackbox_sqlite.hpp"
#include "gokay/gcs_gateway.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/rf_bridge.hpp"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <cstdio>
#include <fcntl.h>
#include <fstream>
#include <netinet/in.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace gokay {
namespace {

double read_vmrss_mb() {
    std::ifstream ifs("/proc/self/status");
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            std::istringstream iss(line.substr(6));
            double kb = 0.0;
            iss >> kb;
            return kb / 1024.0;
        }
    }
    return 0.0;
}

int bind_nonblock_udp(uint16_t* out_port) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return -1;
    }
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return -1;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(0);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }
    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &len) == 0 && out_port != nullptr) {
        *out_port = ntohs(bound.sin_port);
    }
    return fd;
}

TEST(StorageGcsRfTest, BlackboxBoundedMemoryUnderSlowDiskAndValidWal) {
    if (!BlackboxSqliteLogger::is_sqlite3_enabled()) {
        GTEST_SKIP() << "SQLite3 not enabled in this build target";
    }

    const std::string db_path = "/tmp/gokay_test_blackbox.db";
    std::remove(db_path.c_str());
    std::remove((db_path + "-wal").c_str());
    std::remove((db_path + "-shm").c_str());

    BlackboxConfig cfg;
    cfg.db_path = db_path;
    cfg.max_non_critical_queue = 256U;
    cfg.max_critical_queue = 512U;
    cfg.batch_size = 64U;
    cfg.flush_interval_ms = 5U;
    cfg.slow_disk_inject_delay_ms = 2U;

    BlackboxSqliteLogger logger;
    ASSERT_TRUE(logger.start(cfg));

    const double rss_before_mb = read_vmrss_mb();

    // Flood 5,000 high-rate non-critical events under simulated slow disk
    for (int i = 0; i < 5000; ++i) {
        BlackboxRawEvent ev{};
        ev.timestamp_ms = 1000.0 + static_cast<double>(i);
        ev.wall_ms = 1700000000000.0 + static_cast<double>(i);
        ev.topic = "sensor.imu";
        ev.payload_json = "{\"roll\":0.01,\"pitch\":-0.02}";
        (void)logger.enqueue_raw_event(std::move(ev));

        if ((i % 250) == 0) {
            BlackboxSyncedBundle b{};
            b.bundle_id = static_cast<uint64_t>(i + 1);
            b.sync_timestamp_ms = ev.timestamp_ms;
            b.centroid_alt_agl_m = 12.5;
            b.battery_voltage_v = 24.4;
            b.battery_current_a = 15.2;
            b.max_time_skew_ms = 4.2;
            (void)logger.enqueue_synced_bundle(b);

            BlackboxBatteryTelemetry bat{};
            bat.timestamp_ms = ev.timestamp_ms;
            bat.voltage_v = 24.4;
            bat.total_current_a = 15.2;
            bat.remaining_pct = 92.0;
            (void)logger.enqueue_battery_telemetry(bat);

            BlackboxSystemHealth hp{};
            hp.timestamp_ms = ev.timestamp_ms;
            hp.achieved_sensor_hz = 50.0;
            hp.achieved_motor_hz = 50.0;
            hp.cpu_process_pct = 12.0;
            hp.ram_rss_mb = read_vmrss_mb();
            hp.e2e_cmd_avg_ms = 1.8;
            hp.e2e_cmd_p95_ms = 3.1;
            hp.e2e_cmd_max_ms = 4.5;
            (void)logger.enqueue_system_health(std::move(hp));
        }
    }

    // Critical safety events + decision audits must NOT be evicted by non-critical flood
    for (int i = 0; i < 15; ++i) {
        BlackboxSafetyEvent sev{};
        sev.timestamp_ms = 6500.0 + static_cast<double>(i);
        sev.severity = (i == 0) ? "WARNING" : "INFO";
        sev.event_code = (i == 0) ? "TEST_SLOW_DISK" : "PHASE_OK";
        sev.description = "Bounded queue priority preservation verified";
        EXPECT_TRUE(logger.enqueue_safety_event(std::move(sev)));

        BlackboxDecisionAudit aud{};
        aud.timestamp_ms = 6500.0 + static_cast<double>(i);
        aud.mission_phase = (i < 5) ? "TAKEOFF" : "CRUISE_TO_TARGET";
        aud.dominant_source = "AUTONOMOUS_NAV";
        aud.final_vx_mps = 2.0;
        aud.altitude_agl_m = 12.5;
        aud.battery_v = 24.4;
        EXPECT_TRUE(logger.enqueue_decision_audit(std::move(aud)));
    }

    const double rss_after_mb = read_vmrss_mb();
    const auto pre_flush_stats = logger.stats();
    EXPECT_GT(pre_flush_stats.dropped_non_critical, 0ULL);
    EXPECT_EQ(pre_flush_stats.dropped_critical, 0ULL);
    EXPECT_LE(rss_after_mb - rss_before_mb, 32.0);

    EXPECT_TRUE(logger.flush(4000U));
    logger.stop();

    const auto final_stats = logger.stats();
    EXPECT_GT(final_stats.written_rows, 30ULL);
    EXPECT_EQ(final_stats.dropped_critical, 0ULL);
    EXPECT_EQ(final_stats.sqlite_errors, 0ULL);
}

TEST(StorageGcsRfTest, GcsGatewayMavlinkTelemetryAndRealCommandAck) {
    GcsGatewayConfig cfg;
    cfg.bind_ip = "127.0.0.1";
    cfg.udp_port = 0U;
    GcsGateway gw(cfg);
    ASSERT_TRUE(gw.open());
    ASSERT_GT(gw.bound_port(), 0U);

    uint16_t client_port = 0U;
    const int client_fd = bind_nonblock_udp(&client_port);
    ASSERT_GE(client_fd, 0);

    // Client sends COMMAND_LONG(ARM_DISARM)
    uint8_t cmd_buf[GOKAY_MAV_MAX_FRAME_LEN]{};
    const std::size_t cmd_len = gokay_mavlink_encode_command_long(
        cmd_buf, sizeof(cmd_buf), 255U, 190U, 1U, 1U, 1U,
        GOKAY_MAV_CMD_ARM_DISARM, 0U, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    ASSERT_GT(cmd_len, 0U);

    sockaddr_in gw_addr{};
    gw_addr.sin_family = AF_INET;
    gw_addr.sin_port = htons(gw.bound_port());
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &gw_addr.sin_addr), 1);
    ASSERT_EQ(::sendto(client_fd, cmd_buf, cmd_len, 0,
                       reinterpret_cast<const sockaddr*>(&gw_addr), sizeof(gw_addr)),
              static_cast<ssize_t>(cmd_len));

    bool handler_called = false;
    std::size_t rx_cnt = 0U;
    for (int attempt = 0; attempt < 20 && rx_cnt == 0U; ++attempt) {
        rx_cnt += gw.poll_rx([&](const gokay_mav_command_long_t& c) -> uint8_t {
            if (c.command == GOKAY_MAV_CMD_ARM_DISARM && c.param1 > 0.5f) {
                handler_called = true;
                return 0U;  // MAV_RESULT_ACCEPTED
            }
            return 3U;
        });
        if (rx_cnt == 0U) {
            usleep(2000);
        }
    }
    EXPECT_TRUE(handler_called);
    EXPECT_EQ(gw.peer_count(), 1U);

    // Publish full telemetry snapshot
    GcsTelemetrySnapshot snap{};
    snap.time_usec = 123456ULL;
    snap.time_boot_ms = 123U;
    snap.gps_fix_type = 6U;
    snap.satellites_visible = 18U;
    snap.roll_rad = 0.05f;
    snap.pitch_rad = -0.04f;
    snap.yaw_rad = 1.25f;
    snap.altimeter_distance_cm = 1450U;
    snap.relative_alt_mm = 14500;
    snap.heading_cdeg = 9000U;
    snap.alt_m = 14.5f;
    snap.groundspeed_mps = 4.2f;
    snap.battery_mv = 24800U;
    snap.battery_remaining_pct = 91;
    snap.armed = true;
    snap.custom_mode = GOKAY_COPTER_MODE_GUIDED;
    snap.phase = MissionPhase::CruiseToTarget;
    snap.module_mode = ModuleMode::Mode2;
    snap.control_authority = ControlAuthority::ExternalGcsOverride;
    snap.override_resume_ms = 1500U;

    EXPECT_EQ(gw.send_telemetry(snap), 9U);

    gokay_mavlink_parser_t parser;
    gokay_mavlink_parser_init(&parser);
    bool got_ack = false;
    bool got_hb = false;
    bool got_gps = false;
    bool got_global_pos = false;
    bool got_att = false;
    bool got_dist = false;
    bool got_hud = false;
    bool got_sys = false;
    bool got_status_mode2 = false;
    bool got_ctrl_ext = false;

    uint8_t rx_buf[2048]{};
    for (int attempt = 0; attempt < 30; ++attempt) {
        const ssize_t n = ::recv(client_fd, rx_buf, sizeof(rx_buf), 0);
        if (n > 0) {
            gokay_mavlink_msg_t msg{};
            for (ssize_t i = 0; i < n; ++i) {
                if (gokay_mavlink_parse_byte(&parser, rx_buf[i], &msg) == 1) {
                    if (msg.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_ACK) {
                        gokay_mav_command_ack_t ack{};
                        ASSERT_EQ(gokay_mavlink_decode_command_ack(&msg, &ack), 1);
                        if (ack.command == GOKAY_MAV_CMD_ARM_DISARM && ack.result == 0U) {
                            got_ack = true;
                        }
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_HEARTBEAT) {
                        gokay_mav_heartbeat_t hb{};
                        ASSERT_EQ(gokay_mavlink_decode_heartbeat(&msg, &hb), 1);
                        if ((hb.base_mode & GOKAY_MAV_MODE_FLAG_ARMED) != 0U &&
                            hb.custom_mode == GOKAY_COPTER_MODE_GUIDED) {
                            got_hb = true;
                        }
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT) {
                        got_gps = true;
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
                        gokay_mav_global_pos_int_t gp{};
                        ASSERT_EQ(gokay_mavlink_decode_global_position_int(&msg, &gp), 1);
                        if (gp.lat_1e7 == snap.lat_1e7 &&
                            gp.relative_alt_mm == 14500 &&
                            gp.hdg_cdeg == 9000U) {
                            got_global_pos = true;
                        }
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_ATTITUDE) {
                        got_att = true;
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR) {
                        gokay_mav_distance_sensor_t ds{};
                        ASSERT_EQ(gokay_mavlink_decode_distance_sensor(&msg, &ds), 1);
                        if (ds.current_distance_cm == 1450U) {
                            got_dist = true;
                        }
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_VFR_HUD) {
                        got_hud = true;
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_SYS_STATUS) {
                        got_sys = true;
                    } else if (msg.msgid == GOKAY_MAVLINK_MSG_ID_STATUSTEXT) {
                        gokay_mav_statustext_t st{};
                        ASSERT_EQ(gokay_mavlink_decode_statustext(&msg, &st), 1);
                        const std::string st_txt(st.text);
                        if (st_txt.find("MODE=MODE2") != std::string::npos) {
                            got_status_mode2 = true;
                        }
                        if (st_txt.find("CTRL=EXT_YKI RESUME_MS=1500") != std::string::npos &&
                            st.severity == 4U) {
                            got_ctrl_ext = true;
                        }
                    }
                }
            }
        }
        if (got_ack && got_hb && got_gps && got_global_pos && got_att && got_dist &&
            got_hud && got_sys && got_status_mode2 && got_ctrl_ext) {
            break;
        }
        usleep(2000);
    }

    ::close(client_fd);
    gw.close();

    EXPECT_TRUE(got_ack);
    EXPECT_TRUE(got_hb);
    EXPECT_TRUE(got_gps);
    EXPECT_TRUE(got_global_pos);
    EXPECT_TRUE(got_att);
    EXPECT_TRUE(got_dist);
    EXPECT_TRUE(got_hud);
    EXPECT_TRUE(got_sys);
    EXPECT_TRUE(got_status_mode2);
    EXPECT_TRUE(got_ctrl_ext);
}

TEST(StorageGcsRfTest, RfBridgeConfigurableTargetAndSetGain) {
    uint16_t rx_port = 0U;
    const int gcs_fd = bind_nonblock_udp(&rx_port);
    ASSERT_GE(gcs_fd, 0);

    RfBridgeConfig cfg;
    cfg.gcs_ip = "127.0.0.1";
    cfg.gcs_udp_port = rx_port;
    cfg.rx_bind_port = 0U;
    cfg.simulation_mode = true;

    RfSpectrumBridge bridge(cfg);
    ASSERT_TRUE(bridge.open());
    ASSERT_GT(bridge.rx_bound_port(), 0U);

    const auto sweep = bridge.generate_sim_sweep(3U);
    for (const auto& pkt : sweep) {
        EXPECT_TRUE(bridge.send_packet(pkt));
    }
    EXPECT_EQ(bridge.tx_packet_count(), 4ULL);

    std::vector<std::string> packets;
    char buf[512]{};
    for (int attempt = 0; attempt < 20 && packets.size() < 4U; ++attempt) {
        const ssize_t n = ::recv(gcs_fd, buf, sizeof(buf) - 1U, 0);
        if (n > 0) {
            packets.emplace_back(buf, static_cast<std::size_t>(n));
        } else {
            usleep(1000);
        }
    }
    ASSERT_EQ(packets.size(), 4U);
    EXPECT_NE(packets[0].find("\"band\":\"2.4G\""), std::string::npos);
    EXPECT_NE(packets[1].find("\"band\":\"5.8G\""), std::string::npos);
    EXPECT_NE(packets[2].find("\"band\":\"915M\""), std::string::npos);
    EXPECT_NE(packets[3].find("\"band\":\"433M\""), std::string::npos);
    EXPECT_NE(packets[0].find("\"rssi\""), std::string::npos);
    EXPECT_NE(packets[0].find("\"snr\""), std::string::npos);

    // Send SET_GAIN command to RF bridge
    sockaddr_in br_addr{};
    br_addr.sin_family = AF_INET;
    br_addr.sin_port = htons(bridge.rx_bound_port());
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &br_addr.sin_addr), 1);
    const std::string cmd = "SET_GAIN 24";
    ASSERT_EQ(::sendto(gcs_fd, cmd.data(), cmd.size(), 0,
                       reinterpret_cast<const sockaddr*>(&br_addr), sizeof(br_addr)),
              static_cast<ssize_t>(cmd.size()));

    std::size_t cmd_rx = 0U;
    for (int attempt = 0; attempt < 20 && cmd_rx == 0U; ++attempt) {
        cmd_rx += bridge.poll_rx_commands();
        if (cmd_rx == 0U) {
            usleep(1000);
        }
    }
    EXPECT_EQ(cmd_rx, 1U);
    EXPECT_EQ(bridge.current_gain_db(), 24);

    ::close(gcs_fd);
    bridge.close();
}

}  // namespace
}  // namespace gokay
