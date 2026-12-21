#include "gokay/mavlink_v2_wire.h"
#include "gokay/safety_daemon.h"
#include "gokay/shm_bus.hpp"

#include <gtest/gtest.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <signal.h>
#include <stdlib.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

using namespace gokay;

std::string unique_name(const char* tag) {
    return "/" + std::string(tag) + "_" + std::to_string(static_cast<long>(::getpid()));
}

void fill_test_config(gokay_safetyd_config_t& cfg,
                      const std::string& tag,
                      const std::string& wdt_path = "",
                      const std::string& uart_path = "") {
    gokay_safetyd_default_config(&cfg);
    std::snprintf(cfg.shm_safety_state, sizeof(cfg.shm_safety_state), "%s_state", tag.c_str());
    std::snprintf(cfg.shm_safety_status, sizeof(cfg.shm_safety_status), "%s_status", tag.c_str());
    std::snprintf(cfg.shm_emg_override, sizeof(cfg.shm_emg_override), "%s_ovrd", tag.c_str());
    std::snprintf(cfg.shm_mavlink_hb, sizeof(cfg.shm_mavlink_hb), "%s_hb", tag.c_str());
    std::snprintf(cfg.watchdog_device, sizeof(cfg.watchdog_device), "%s", wdt_path.c_str());
    std::snprintf(cfg.uart_device, sizeof(cfg.uart_device), "%s", uart_path.c_str());
    cfg.enable_hw_watchdog = wdt_path.empty() ? 0U : 1U;
    cfg.enable_uart_takeover = uart_path.empty() ? 0U : 1U;
}

SafetyState make_state(uint64_t seq,
                       uint64_t ts_ns,
                       uint8_t mode,
                       uint8_t armed,
                       uint8_t req_act,
                       uint32_t ok_mask) {
    SafetyState s{};
    s.seq = seq;
    s.timestamp_ns = ts_ns;
    s.alt_mm = 3000;
    s.vertical_vel_mmps = 0;
    s.tilt_cdeg = 200;
    s.payload_safety_ok_mask = ok_mask;
    s.mission_phase = GOKAY_PHASE_RELEASE_PAYLOAD;
    s.active_module_mode = mode;
    s.is_armed = armed;
    s.request_payload_actuate = req_act;
    s.watchdog_feed_seq = static_cast<uint32_t>(seq);
    stamp_slot_crc32(s);
    return s;
}

MavlinkHeartbeat make_hb(uint64_t seq, uint64_t ts_ns, uint32_t pid) {
    MavlinkHeartbeat hb{};
    hb.seq = seq;
    hb.timestamp_ns = ts_ns;
    hb.last_pixhawk_hb_ns = ts_ns;
    hb.mavlink_pid = pid;
    hb.tx_seq = static_cast<uint32_t>(seq);
    hb.rx_packet_count = static_cast<uint32_t>(seq);
    hb.pixhawk_connected = 1U;
    hb.uart_lock_held = 1U;
    stamp_slot_crc32(hb);
    return hb;
}

volatile sig_atomic_t g_child_reap_pid = -1;
volatile sig_atomic_t g_child_reaped = 0;
volatile sig_atomic_t g_child_reap_status = 0;

void sigchld_reap_handler(int /*sig*/) {
    if (g_child_reap_pid <= 0) {
        return;
    }
    int status = 0;
    const pid_t r = ::waitpid(static_cast<pid_t>(g_child_reap_pid), &status, WNOHANG);
    if (r == static_cast<pid_t>(g_child_reap_pid)) {
        g_child_reap_status = status;
        g_child_reaped = 1;
    }
}

TEST(SafetyDaemonTest, NormalFlowInterlockRecoveryAndMagicClose) {
    const std::string tag = unique_name("sd_norm");
    const auto wdt_file =
        std::filesystem::temp_directory_path() / ("gokay_wdt_" + std::to_string(::getpid()) + ".bin");
    std::filesystem::remove(wdt_file);
    {
        std::ofstream touch(wdt_file, std::ios::binary);
    }

    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag, wdt_file.string(), "");
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));
    ShmTripleWriter<MavlinkHeartbeat> hb_writer;
    ASSERT_TRUE(hb_writer.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    ShmTripleReader<SafetyStatus> status_reader;
    ASSERT_TRUE(status_reader.open(cfg.shm_safety_status, ChannelId::SafetyStatus));
    ShmRingReader<EmergencyOverride> ovrd_reader;
    ASSERT_TRUE(ovrd_reader.open(cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));

    uint64_t now_ns = 1'000'000'000ULL;
    ctx.start_ns = now_ns;
    uint64_t seq = 1U;

    // 10 consecutive valid ticks required before relay can actuate
    for (int i = 0; i < 9; ++i) {
        now_ns += 5'000'000ULL;
        ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
        ASSERT_TRUE(state_writer.publish(make_state(
            seq, now_ns, GOKAY_MODULE_MODE2, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        ++seq;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.relay_gpio_state, 0U);
        EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_LOCKED);
    }

    // 10th valid tick unlocks ACTUATING (software command only; no physical GPIO attached)
    now_ns += 5'000'000ULL;
    ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
    ASSERT_TRUE(state_writer.publish(make_state(
        seq, now_ns, GOKAY_MODULE_MODE2, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    ++seq;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_ACTUATING);
    EXPECT_EQ(ctx.relay_gpio_state, 1U);
    EXPECT_EQ(ctx.relay_cmd_state, 1U);
    EXPECT_EQ(ctx.gpio_hw_attached, 0U);
    EXPECT_EQ(ctx.relay_hw_verified, 0U);
    EXPECT_EQ(ctx.watchdog_tripped, 0U);
    EXPECT_EQ(ctx.hw_watchdog_active, 1U);
    EXPECT_GE(ctx.watchdog_feed_count, 10ULL);

    SafetyStatus status{};
    EXPECT_EQ(status_reader.read(status, 0ULL, now_ns), ShmReadStatus::Ok);
    EXPECT_EQ(status.relay_gpio_state, 1U);

    // Attempt switching mode while ARMED -> immediate trip + LOCKED + 0x04 override
    now_ns += 5'000'000ULL;
    ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
    ASSERT_TRUE(state_writer.publish(make_state(
        seq, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    ++seq;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_NE(ctx.fault_flags & GOKAY_FAULT_MODE_SWITCH_ARMED, 0U);

    EmergencyOverride ovrd{};
    EXPECT_EQ(ovrd_reader.pop(ovrd, 0ULL, now_ns), ShmReadStatus::Ok);
    EXPECT_EQ(ovrd.override_active, 1U);
    EXPECT_EQ(ovrd.payload_lock_cmd, 1U);
    EXPECT_EQ(ovrd.target_mav_mode, GOKAY_COPTER_MODE_LOITER);

    gokay_safetyd_shutdown(&ctx, 1);

    // Verify watchdog mock received feed bytes + final 'V' magic close byte
    std::ifstream wdt_in(wdt_file, std::ios::binary);
    std::string wdt_bytes((std::istreambuf_iterator<char>(wdt_in)), std::istreambuf_iterator<char>());
    ASSERT_FALSE(wdt_bytes.empty());
    EXPECT_EQ(wdt_bytes.back(), 'V');

    std::filesystem::remove(wdt_file);
    state_writer.close(true);
    hb_writer.close(true);
}

TEST(SafetyDaemonTest, Crc32AndMagicCorruptionTripsImmediately) {
    const std::string tag = unique_name("sd_crc");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));
    ShmTripleWriter<MavlinkHeartbeat> hb_writer;
    ASSERT_TRUE(hb_writer.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    uint64_t now_ns = 2'000'000'000ULL;
    ctx.start_ns = now_ns;
    for (uint64_t seq = 1U; seq <= 11U; ++seq) {
        now_ns += 5'000'000ULL;
        ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
        ASSERT_TRUE(state_writer.publish(make_state(
            seq, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, now_ns);
    }
    ASSERT_EQ(ctx.relay_gpio_state, 1U);

    // Inject bad CRC32 slot
    now_ns += 5'000'000ULL;
    SafetyState bad = make_state(
        12U, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK);
    bad.crc32 ^= 0x12345678U;
    ASSERT_TRUE(state_writer.publish_raw(bad));
    ASSERT_TRUE(hb_writer.publish(make_hb(12U, now_ns, static_cast<uint32_t>(::getpid()))));
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_EQ(ctx.last_trip_reason, GOKAY_TRIP_CRC_OR_HEADER);

    // Corrupt SHM magic
    state_writer.mutable_header()->magic = 0xDEADBEEFU;
    now_ns += 5'000'000ULL;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_NE(ctx.fault_flags & GOKAY_FAULT_SAFETY_STATE_CORRUPT, 0U);

    gokay_safetyd_shutdown(&ctx, 1);
    state_writer.close(true);
    hb_writer.close(true);
}

TEST(SafetyDaemonTest, CaseAFlightCoreSigstopTripsWithin200msWithoutOpeningUart) {
    const std::string tag = unique_name("sd_casea");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<MavlinkHeartbeat> hb_writer;
    ASSERT_TRUE(hb_writer.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    const pid_t fc_pid = ::fork();
    ASSERT_GE(fc_pid, 0);
    if (fc_pid == 0) {
        ShmTripleWriter<SafetyState> child_state_writer;
        if (!child_state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState)) {
            _exit(2);
        }
        uint64_t seq = 1U;
        for (int iter = 0; iter < 500; ++iter) {
            const uint64_t t = monotonic_now_ns();
            (void)child_state_writer.publish(make_state(
                seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK));
            ::usleep(10000); /* 10 ms */
        }
        _exit(0);
    }

    // Wait briefly for child to create and populate 0x01 SHM
    bool opened = false;
    gokay_safetyd_ctx_t ctx{};
    for (int i = 0; i < 50; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        (void)hb_writer.publish(make_hb(static_cast<uint64_t>(i + 1), t, static_cast<uint32_t>(::getpid())));
        if (i == 0) {
            ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
        }
        gokay_safetyd_step(&ctx, t);
        if (ctx.seen_state_ever != 0U && ctx.interlock_state == GOKAY_INTERLOCK_ACTUATING) {
            opened = true;
            break;
        }
        ::usleep(5000);
    }
    ASSERT_TRUE(opened);
    ASSERT_EQ(ctx.relay_gpio_state, 1U);

    // Freeze flight_core via SIGSTOP while keeping 0x0C mavlink alive
    const uint64_t stop_ns = gokay_safetyd_monotonic_now_ns();
    ASSERT_EQ(::kill(fc_pid, SIGSTOP), 0);

    bool tripped = false;
    uint64_t trip_ns = 0ULL;
    uint64_t hb_seq = 100ULL;
    for (int i = 0; i < 60; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        (void)hb_writer.publish(make_hb(hb_seq++, t, static_cast<uint32_t>(::getpid())));
        gokay_safetyd_step(&ctx, t);
        if (ctx.watchdog_tripped != 0U) {
            tripped = true;
            trip_ns = t;
            break;
        }
        ::usleep(5000);
    }

    ::kill(fc_pid, SIGKILL);
    int st = 0;
    ::waitpid(fc_pid, &st, 0);

    ASSERT_TRUE(tripped);
    const double elapsed_ms = static_cast<double>(trip_ns - stop_ns) / 1e6;
    EXPECT_LE(elapsed_ms, 225.0);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);
    EXPECT_EQ(ctx.sigkill_count, 0U);

    ShmRingReader<EmergencyOverride> ovrd_reader;
    ASSERT_TRUE(ovrd_reader.open(cfg.shm_emg_override, ChannelId::EmergencyOverride, 8U));
    EmergencyOverride ovrd{};
    EXPECT_EQ(ovrd_reader.pop(ovrd, 0ULL, gokay_safetyd_monotonic_now_ns()), ShmReadStatus::Ok);
    EXPECT_EQ(ovrd.target_mav_mode, GOKAY_COPTER_MODE_LOITER);
    EXPECT_EQ(ovrd.payload_lock_cmd, 1U);

    gokay_safetyd_shutdown(&ctx, 1);
    hb_writer.close(true);
    unlink_shm_object(cfg.shm_safety_state);
}

TEST(SafetyDaemonTest, CaseBMavlinkSigstopSigkillEsrchAndPtyUartTakeover) {
    // Allocate a real Linux PTY pair to simulate /dev/ttyAMA0 + Pixhawk receiver
    const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    ASSERT_GE(pty_master, 0);
    ASSERT_EQ(::grantpt(pty_master), 0);
    ASSERT_EQ(::unlockpt(pty_master), 0);
    char slave_name[128]{};
    ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

    const std::string tag = unique_name("sd_caseb");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag, "", slave_name);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));

    // Install SIGCHLD handler so SIGKILLed child is reaped and ESRCH becomes visible immediately
    g_child_reap_pid = -1;
    g_child_reaped = 0;
    g_child_reap_status = 0;
    struct sigaction sa{};
    struct sigaction old_sa{};
    sa.sa_handler = sigchld_reap_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_RESTART;
    ASSERT_EQ(::sigaction(SIGCHLD, &sa, &old_sa), 0);

    const pid_t mav_pid = ::fork();
    ASSERT_GE(mav_pid, 0);
    if (mav_pid == 0) {
        const int uart_fd = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (uart_fd < 0 || ::flock(uart_fd, LOCK_EX | LOCK_NB) != 0) {
            _exit(2);
        }
        ShmTripleWriter<MavlinkHeartbeat> child_hb;
        if (!child_hb.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat)) {
            _exit(3);
        }
        uint8_t tx_seq = 0U;
        uint64_t seq = 1U;
        for (int iter = 0; iter < 500; ++iter) {
            const uint64_t t = monotonic_now_ns();
            (void)child_hb.publish(make_hb(seq++, t, static_cast<uint32_t>(::getpid())));
            uint8_t hb_frame[GOKAY_MAV_MAX_FRAME_LEN];
            const size_t n = gokay_mavlink_encode_heartbeat(
                hb_frame, sizeof(hb_frame), 1U, 190U, tx_seq++,
                GOKAY_MAV_TYPE_GCS, GOKAY_MAV_AUTOPILOT_INVALID, 0U, 0U, GOKAY_MAV_STATE_ACTIVE);
            if (n > 0U) {
                const ssize_t written = ::write(uart_fd, hb_frame, n);
                (void)written;
            }
            ::usleep(10000); /* 10 ms */
        }
        _exit(0);
    }

    g_child_reap_pid = mav_pid;

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    bool steady = false;
    uint64_t state_seq = 1U;
    for (int i = 0; i < 50; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE3, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, t);
        if (ctx.seen_hb_ever != 0U && ctx.interlock_state == GOKAY_INTERLOCK_ACTUATING) {
            steady = true;
            break;
        }
        ::usleep(5000);
    }
    ASSERT_TRUE(steady);
    ASSERT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

    // SIGSTOP frozen pixhawk_mavlink while holding PTY flock
    const uint64_t stop_ns = gokay_safetyd_monotonic_now_ns();
    ASSERT_EQ(::kill(mav_pid, SIGSTOP), 0);

    bool takeover = false;
    uint64_t takeover_ns = 0ULL;
    for (int i = 0; i < 65; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE3, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, t);
        if (ctx.uart_takeover_done != 0U) {
            takeover = true;
            takeover_ns = t;
            break;
        }
        ::usleep(5000);
    }

    if (g_child_reaped == 0) {
        ::kill(mav_pid, SIGKILL);
        int tmp = 0;
        ::waitpid(mav_pid, &tmp, 0);
    }
    ::sigaction(SIGCHLD, &old_sa, nullptr);

    ASSERT_TRUE(takeover);
    const double elapsed_ms = static_cast<double>(takeover_ns - stop_ns) / 1e6;
    EXPECT_LE(elapsed_ms, 235.0);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.sigkill_sent, 1U);
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_SAFETYD);
    EXPECT_GE(ctx.uart_frames_sent, 1U);

    // Parse ALL bytes on PTY master to confirm 0 corrupted/partial MAVLink v2 packets
    gokay_mavlink_parser_t parser{};
    gokay_mavlink_parser_init(&parser);
    bool found_loiter = false;
    uint8_t buf[512];
    for (int poll_i = 0; poll_i < 10; ++poll_i) {
        const ssize_t n = ::read(pty_master, buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
        for (ssize_t k = 0; k < n; ++k) {
            gokay_mavlink_msg_t msg{};
            if (gokay_mavlink_parse_byte(&parser, buf[k], &msg) != 0) {
                if (msg.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
                    gokay_mav_command_long_t cl{};
                    if (gokay_mavlink_decode_command_long(&msg, &cl) != 0) {
                        EXPECT_NE(cl.command, GOKAY_MAV_CMD_NAV_LOITER_UNLIM);
                        if (cl.command == GOKAY_MAV_CMD_DO_SET_MODE &&
                            cl.param1 == static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM) &&
                            cl.param2 == static_cast<float>(GOKAY_COPTER_MODE_LOITER)) {
                            found_loiter = true;
                        }
                    }
                }
            }
        }
    }

    EXPECT_EQ(parser.crc_errors, 0U);
    EXPECT_GE(parser.parsed_msgs, 1U);
    EXPECT_TRUE(found_loiter);

    gokay_safetyd_shutdown(&ctx, 1);
    ::close(pty_master);
    state_writer.close(true);
    unlink_shm_object(cfg.shm_mavlink_hb);
}

TEST(SafetyDaemonTest, PayloadSafetyMaskStrictValidationRejectsPartialAndUnknownBits) {
    // Direct helper checks
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x00U), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x01U), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x02U), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x07U), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x0EU), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x1FU), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0x10U), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(0xFFFFFFFFU), 0);
    EXPECT_EQ(gokay_safetyd_is_payload_mask_valid(GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK), 1);

    const std::string tag = unique_name("sd_mask");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));
    ShmTripleWriter<MavlinkHeartbeat> hb_writer;
    ASSERT_TRUE(hb_writer.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    uint64_t now_ns = 3'000'000'000ULL;
    ctx.start_ns = now_ns;
    uint64_t seq = 1U;

    // Warm up 10 valid ticks with exact 0x0F mask -> ACTUATING
    for (int i = 0; i < 10; ++i) {
        now_ns += 5'000'000ULL;
        ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
        ASSERT_TRUE(state_writer.publish(make_state(
            seq, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        ++seq;
        gokay_safetyd_step(&ctx, now_ns);
    }
    ASSERT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_ACTUATING);
    ASSERT_EQ(ctx.relay_gpio_state, 1U);

    // Every partial, missing-bit, or unknown-bit mask MUST lock interlock and force relay LOW
    const uint32_t invalid_masks[] = {
        0x00U,
        GOKAY_PAYLOAD_SAFETY_BIT_SENSOR_HEALTH,
        GOKAY_PAYLOAD_SAFETY_BIT_ACTIVE_MODULE,
        GOKAY_PAYLOAD_SAFETY_BIT_GEOFENCE_OK,
        GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK,
        0x03U,
        0x07U,
        0x0BU,
        0x0DU,
        0x0EU,
        0x1FU,
        0x8000000FU,
    };
    for (uint32_t bad_mask : invalid_masks) {
        now_ns += 5'000'000ULL;
        ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
        ASSERT_TRUE(state_writer.publish(make_state(seq, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, bad_mask)));
        ++seq;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_LOCKED) << "mask=0x" << std::hex << bad_mask;
        EXPECT_EQ(ctx.relay_gpio_state, 0U) << "mask=0x" << std::hex << bad_mask;
        EXPECT_EQ(ctx.relay_cmd_state, 0U) << "mask=0x" << std::hex << bad_mask;
    }

    // Restoring exact 0x0F re-enables ACTUATING
    now_ns += 5'000'000ULL;
    ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
    ASSERT_TRUE(state_writer.publish(make_state(
        seq, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    ++seq;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_ACTUATING);
    EXPECT_EQ(ctx.relay_gpio_state, 1U);

    gokay_safetyd_shutdown(&ctx, 1);
    state_writer.close(true);
    hb_writer.close(true);
}

struct MockGpioDriver {
    int init_calls{0};
    int set_calls{0};
    int close_calls{0};
    uint8_t physical_level{1U};  // intentionally HIGH before init to confirm init forces LOW
    uint8_t force_readback_mismatch{0U};
};

int mock_gpio_init(void* ud) {
    auto* d = static_cast<MockGpioDriver*>(ud);
    ++d->init_calls;
    return 0;
}

int mock_gpio_set_relay(void* ud, uint8_t energized) {
    auto* d = static_cast<MockGpioDriver*>(ud);
    ++d->set_calls;
    d->physical_level = energized ? 1U : 0U;
    return 0;
}

int mock_gpio_read_relay(void* ud, uint8_t* out_energized) {
    auto* d = static_cast<MockGpioDriver*>(ud);
    *out_energized = d->force_readback_mismatch ? (d->physical_level ? 0U : 1U) : d->physical_level;
    return 0;
}

void mock_gpio_close(void* ud) {
    auto* d = static_cast<MockGpioDriver*>(ud);
    ++d->close_calls;
}

TEST(SafetyDaemonTest, GpioPhysicalHardwareSeparationAndFaultDeenergize) {
    const std::string tag = unique_name("sd_gpio");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    MockGpioDriver mock_drv{};
    gokay_gpio_ops_t ops{};
    ops.user_data = &mock_drv;
    ops.init = mock_gpio_init;
    ops.set_relay = mock_gpio_set_relay;
    ops.read_relay = mock_gpio_read_relay;
    ops.close = mock_gpio_close;
    cfg.gpio_ops = &ops;

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));
    ShmTripleWriter<MavlinkHeartbeat> hb_writer;
    ASSERT_TRUE(hb_writer.open(cfg.shm_mavlink_hb, ChannelId::MavlinkHeartbeat));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
    EXPECT_EQ(mock_drv.init_calls, 1);
    EXPECT_EQ(ctx.gpio_hw_attached, 1U);
    EXPECT_EQ(ctx.relay_hw_verified, 1U);
    EXPECT_EQ(ctx.relay_hw_actual_state, 0U);
    EXPECT_EQ(mock_drv.physical_level, 0U);

    uint64_t now_ns = 4'000'000'000ULL;
    ctx.start_ns = now_ns;
    uint64_t seq = 1U;
    for (int i = 0; i < 10; ++i) {
        now_ns += 5'000'000ULL;
        ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
        ASSERT_TRUE(state_writer.publish(make_state(
            seq, now_ns, GOKAY_MODULE_MODE2, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        ++seq;
        gokay_safetyd_step(&ctx, now_ns);
    }
    EXPECT_EQ(ctx.interlock_state, GOKAY_INTERLOCK_ACTUATING);
    EXPECT_EQ(ctx.relay_gpio_state, 1U);
    EXPECT_EQ(ctx.relay_cmd_state, 1U);
    EXPECT_EQ(ctx.relay_hw_verified, 1U);
    EXPECT_EQ(ctx.relay_hw_actual_state, 1U);
    EXPECT_EQ(mock_drv.physical_level, 1U);

    // Readback mismatch -> relay_hw_verified drops to 0 and GOKAY_FAULT_GPIO_IO_ERR is set
    mock_drv.force_readback_mismatch = 1U;
    now_ns += 5'000'000ULL;
    ASSERT_TRUE(hb_writer.publish(make_hb(seq, now_ns, static_cast<uint32_t>(::getpid()))));
    ASSERT_TRUE(state_writer.publish(make_state(
        seq, now_ns, GOKAY_MODULE_MODE2, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    ++seq;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.relay_hw_verified, 0U);
    EXPECT_NE(ctx.fault_flags & GOKAY_FAULT_GPIO_IO_ERR, 0U);

    // Restore readback and trigger fault (Pixhawk HB timeout > 200 ms) -> HW relay immediately de-energized
    mock_drv.force_readback_mismatch = 0U;
    now_ns += 250'000'000ULL;
    ASSERT_TRUE(state_writer.publish(make_state(
        seq, now_ns, GOKAY_MODULE_MODE2, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    ++seq;
    gokay_safetyd_step(&ctx, now_ns);
    EXPECT_EQ(ctx.watchdog_tripped, 1U);
    EXPECT_EQ(ctx.relay_gpio_state, 0U);
    EXPECT_EQ(ctx.relay_cmd_state, 0U);
    EXPECT_EQ(ctx.relay_hw_actual_state, 0U);
    EXPECT_EQ(ctx.relay_hw_verified, 1U);
    EXPECT_EQ(mock_drv.physical_level, 0U);

    gokay_safetyd_shutdown(&ctx, 1);
    EXPECT_EQ(mock_drv.close_calls, 1);
    EXPECT_EQ(ctx.gpio_hw_attached, 0U);
    EXPECT_EQ(mock_drv.physical_level, 0U);

    state_writer.close(true);
    hb_writer.close(true);
}

TEST(SafetyDaemonTest, HwWatchdogOpenFailClosedVsSitlOptOutAndRtHardeningErrors) {
    const std::string tag = unique_name("sd_wdt");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag, "/dev/nonexistent_gokay_watchdog_999", "");
    cfg.enable_hw_watchdog = 1U;
    cfg.allow_sitl_no_hw_watchdog = 0U;  // Production fail-closed default
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    gokay_safetyd_ctx_t ctx_prod{};
    EXPECT_NE(gokay_safetyd_init(&ctx_prod, &cfg), 0);
    EXPECT_EQ(ctx_prod.hw_watchdog_active, 0U);
    EXPECT_NE(ctx_prod.fault_flags & GOKAY_FAULT_WATCHDOG_OPEN_ERR, 0U);

    // Explicit SITL/test opt-out: init succeeds but keeps GOKAY_FAULT_WATCHDOG_OPEN_ERR latched
    cfg.allow_sitl_no_hw_watchdog = 1U;
    gokay_safetyd_ctx_t ctx_sitl{};
    ASSERT_EQ(gokay_safetyd_init(&ctx_sitl, &cfg), 0);
    EXPECT_EQ(ctx_sitl.hw_watchdog_active, 0U);
    EXPECT_NE(ctx_sitl.fault_flags & GOKAY_FAULT_WATCHDOG_OPEN_ERR, 0U);

    // RT hardening with invalid core_id must return non-zero and report affinity_ok == 0
    gokay_rt_hardening_status_t rt_st{};
    const int rt_rc = gokay_safetyd_apply_rt_hardening_ex(99999, 80, &rt_st);
    EXPECT_NE(rt_rc, 0);
    EXPECT_EQ(rt_st.affinity_ok, 0U);
    EXPECT_EQ(rt_st.affinity_errno, EINVAL);
    EXPECT_EQ(rt_st.stack_prefault_ok, 1U);

    gokay_safetyd_record_rt_status(&ctx_sitl, &rt_st);
    gokay_safetyd_step(&ctx_sitl, ctx_sitl.start_ns + 5'000'000ULL);
    EXPECT_NE(ctx_sitl.fault_flags & GOKAY_FAULT_WATCHDOG_OPEN_ERR, 0U);
    EXPECT_NE(ctx_sitl.fault_flags & GOKAY_FAULT_RT_HARDENING_ERR, 0U);

    gokay_safetyd_shutdown(&ctx_sitl, 1);
}

static size_t count_loiter_frames_on_fd(int fd, gokay_mavlink_parser_t& parser) {
    size_t count = 0U;
    uint8_t buf[512];
    for (int poll_i = 0; poll_i < 16; ++poll_i) {
        const ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
        for (ssize_t k = 0; k < n; ++k) {
            gokay_mavlink_msg_t msg{};
            if (gokay_mavlink_parse_byte(&parser, buf[k], &msg) != 0) {
                if (msg.msgid == GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
                    gokay_mav_command_long_t cl{};
                    if (gokay_mavlink_decode_command_long(&msg, &cl) != 0) {
                        EXPECT_NE(cl.command, GOKAY_MAV_CMD_NAV_LOITER_UNLIM);
                        if (cl.command == GOKAY_MAV_CMD_DO_SET_MODE &&
                            cl.param1 == static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM) &&
                            cl.param2 == static_cast<float>(GOKAY_COPTER_MODE_LOITER)) {
                            ++count;
                        }
                    }
                }
            }
        }
    }
    return count;
}

static void send_autopilot_hb(int pty_master,
                              uint8_t sysid,
                              uint8_t compid,
                              uint8_t seq,
                              uint8_t type,
                              uint8_t autopilot,
                              uint32_t custom_mode) {
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const size_t n = gokay_mavlink_encode_heartbeat(
        frame,
        sizeof(frame),
        sysid,
        compid,
        seq,
        type,
        autopilot,
        GOKAY_MAV_MODE_FLAG_CUSTOM | GOKAY_MAV_MODE_FLAG_ARMED,
        custom_mode,
        GOKAY_MAV_STATE_ACTIVE);
    ASSERT_GT(n, 0U);
    ASSERT_EQ(::write(pty_master, frame, n), static_cast<ssize_t>(n));
}

static pid_t spawn_mock_bridge(const char* slave_name,
                               const char* shm_hb_name,
                               int hold_seq_one_iters) {
    const pid_t pid = ::fork();
    if (pid == 0) {
        const int uart_fd = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (uart_fd < 0 || ::flock(uart_fd, LOCK_EX | LOCK_NB) != 0) {
            _exit(2);
        }
        ShmTripleWriter<MavlinkHeartbeat> child_hb;
        if (!child_hb.open(shm_hb_name, ChannelId::MavlinkHeartbeat)) {
            _exit(3);
        }
        uint64_t seq = 1U;
        for (int iter = 0; iter < 500; ++iter) {
            const uint64_t t = monotonic_now_ns();
            const uint64_t pub_seq = (iter < hold_seq_one_iters) ? 1U : seq++;
            (void)child_hb.publish(make_hb(pub_seq, t, static_cast<uint32_t>(::getpid())));
            ::usleep(10000); /* 10 ms */
        }
        _exit(0);
    }
    return pid;
}

TEST(SafetyDaemonTest, Issue29ConsecutiveSigstopTakeoversAndTickBudget) {
    const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    ASSERT_GE(pty_master, 0);
    ASSERT_EQ(::grantpt(pty_master), 0);
    ASSERT_EQ(::unlockpt(pty_master), 0);
    char slave_name[128]{};
    ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

    const std::string tag = unique_name("sd_i29");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag, "", slave_name);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));

    g_child_reap_pid = -1;
    g_child_reaped = 0;
    g_child_reap_status = 0;
    struct sigaction sa{};
    struct sigaction old_sa{};
    sa.sa_handler = sigchld_reap_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_RESTART;
    ASSERT_EQ(::sigaction(SIGCHLD, &sa, &old_sa), 0);

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    // ---- Freeze #1 ----
    const pid_t pid1 = spawn_mock_bridge(slave_name, cfg.shm_mavlink_hb, 0);
    ASSERT_GE(pid1, 0);
    g_child_reap_pid = pid1;

    uint64_t state_seq = 1U;
    bool steady1 = false;
    for (int i = 0; i < 60; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, t);
        if (ctx.seen_hb_ever != 0U &&
            ctx.known_mavlink_pid == static_cast<uint32_t>(pid1) &&
            ctx.last_hb_seq >= 3U &&
            ctx.interlock_state == GOKAY_INTERLOCK_ACTUATING) {
            steady1 = true;
            break;
        }
        ::usleep(5000);
    }
    ASSERT_TRUE(steady1);
    const uint64_t hb_seq_before_restart = ctx.last_hb_seq;
    ASSERT_GT(hb_seq_before_restart, 1U);

    ASSERT_EQ(::kill(pid1, SIGSTOP), 0);
    bool takeover1 = false;
    double max_step_ms_1 = 0.0;
    for (int i = 0; i < 70; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        const uint64_t step_start = gokay_safetyd_monotonic_now_ns();
        gokay_safetyd_step(&ctx, t);
        const double step_ms =
            static_cast<double>(gokay_safetyd_monotonic_now_ns() - step_start) / 1e6;
        if (step_ms > max_step_ms_1) {
            max_step_ms_1 = step_ms;
        }
        if (ctx.uart_takeover_done != 0U) {
            takeover1 = true;
            break;
        }
        ::usleep(5000);
    }
    if (g_child_reaped == 0) {
        ::kill(pid1, SIGKILL);
        int tmp = 0;
        ::waitpid(pid1, &tmp, 0);
    }
    ASSERT_TRUE(takeover1);
    EXPECT_EQ(ctx.sigkill_count, 1U);
    EXPECT_EQ(ctx.sigkill_sent, 1U);
    EXPECT_EQ(ctx.sigkill_target_pid, static_cast<uint32_t>(pid1));
    EXPECT_LT(max_step_ms_1, 5.0);

    // Complete takeover #1 via LOITER HB so safetyd releases UART before bridge #2 starts
    send_autopilot_hb(pty_master, 1U, 1U, 1U, GOKAY_MAV_TYPE_QUADROTOR,
                      GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_LOITER);
    {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, t);
    }
    ASSERT_EQ(ctx.uart_fd, -1);
    ASSERT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

    // Unlink stale SHM object so bridge #2 creates a clean SHM starting at seq=1
    unlink_shm_object(cfg.shm_mavlink_hb);
    // Let safetyd notice pid1 ESRCH and close old HB mapping if not already closed
    {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        gokay_safetyd_step(&ctx, t);
    }

    // ---- Freeze #2 (same ctx, new bridge PID resetting seq to 1) ----
    g_child_reaped = 0;
    g_child_reap_pid = -1;
    const pid_t pid2 = spawn_mock_bridge(slave_name, cfg.shm_mavlink_hb, 20);
    ASSERT_GE(pid2, 0);
    ASSERT_NE(pid2, pid1);
    g_child_reap_pid = pid2;

    bool steady2 = false;
    bool saw_seq_reset = false;
    for (int i = 0; i < 80; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        gokay_safetyd_step(&ctx, t);
        if (ctx.known_mavlink_pid == static_cast<uint32_t>(pid2)) {
            if (ctx.last_hb_seq == 1U && ctx.last_hb_seq < hb_seq_before_restart) {
                saw_seq_reset = true;
            }
            if (ctx.interlock_state == GOKAY_INTERLOCK_ACTUATING) {
                steady2 = true;
                break;
            }
        }
        ::usleep(5000);
    }
    ASSERT_TRUE(steady2);
    ASSERT_TRUE(saw_seq_reset);
    EXPECT_EQ(ctx.sigkill_sent, 0U);
    EXPECT_EQ(ctx.sigkill_target_pid, 0U);
    EXPECT_EQ(ctx.uart_takeover_done, 0U);
    EXPECT_EQ(ctx.takeover_complete, 0U);
    EXPECT_EQ(ctx.takeover_tx_attempts, 0U);
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

    // Drain any old frames from takeover #1 before freeze #2
    uint8_t drain[512];
    while (::read(pty_master, drain, sizeof(drain)) > 0) {}

    const uint32_t frames_before_2 = ctx.uart_frames_sent;
    ASSERT_EQ(::kill(pid2, SIGSTOP), 0);
    bool takeover2 = false;
    double max_step_ms_2 = 0.0;
    for (int i = 0; i < 70; ++i) {
        const uint64_t t = gokay_safetyd_monotonic_now_ns();
        ASSERT_TRUE(state_writer.publish(make_state(
            state_seq++, t, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
        const uint64_t step_start = gokay_safetyd_monotonic_now_ns();
        gokay_safetyd_step(&ctx, t);
        const double step_ms =
            static_cast<double>(gokay_safetyd_monotonic_now_ns() - step_start) / 1e6;
        if (step_ms > max_step_ms_2) {
            max_step_ms_2 = step_ms;
        }
        if (ctx.uart_takeover_done != 0U) {
            takeover2 = true;
            break;
        }
        ::usleep(5000);
    }
    if (g_child_reaped == 0) {
        ::kill(pid2, SIGKILL);
        int tmp = 0;
        ::waitpid(pid2, &tmp, 0);
    }
    ::sigaction(SIGCHLD, &old_sa, nullptr);

    ASSERT_TRUE(takeover2);
    EXPECT_EQ(ctx.sigkill_count, 2U);
    EXPECT_EQ(ctx.sigkill_sent, 1U);
    EXPECT_EQ(ctx.sigkill_target_pid, static_cast<uint32_t>(pid2));
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_SAFETYD);
    EXPECT_GT(ctx.uart_frames_sent, frames_before_2);
    EXPECT_LT(max_step_ms_2, 5.0);

    gokay_safetyd_shutdown(&ctx, 1);
    ::close(pty_master);
    state_writer.close(true);
    unlink_shm_object(cfg.shm_mavlink_hb);
}

TEST(SafetyDaemonTest, Issue30UartLockHeldDuringTakeoverAndReleasedOnCompletion) {
    const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    ASSERT_GE(pty_master, 0);
    ASSERT_EQ(::grantpt(pty_master), 0);
    ASSERT_EQ(::unlockpt(pty_master), 0);
    char slave_name[128]{};
    ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

    const std::string tag = unique_name("sd_i30");
    gokay_safetyd_config_t cfg{};
    fill_test_config(cfg, tag, "", slave_name);
    unlink_shm_object(cfg.shm_safety_state);
    unlink_shm_object(cfg.shm_mavlink_hb);
    unlink_shm_object(cfg.shm_safety_status);
    unlink_shm_object(cfg.shm_emg_override);

    ShmTripleWriter<SafetyState> state_writer;
    ASSERT_TRUE(state_writer.open(cfg.shm_safety_state, ChannelId::SafetyState));

    gokay_safetyd_ctx_t ctx{};
    ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);

    ShmTripleReader<SafetyStatus> status_reader;
    ASSERT_TRUE(status_reader.open(cfg.shm_safety_status, ChannelId::SafetyStatus));

    uint64_t now_ns = 5'000'000'000ULL;
    ctx.start_ns = now_ns;
    // Past startup grace with no HB -> Case B takeover without needing a child PID
    now_ns += cfg.startup_grace_ns + 5'000'000ULL;
    ASSERT_TRUE(state_writer.publish(make_state(
        1U, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    gokay_safetyd_step(&ctx, now_ns);

    ASSERT_EQ(ctx.uart_takeover_done, 1U);
    ASSERT_GE(ctx.uart_fd, 0);
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_SAFETYD);
    EXPECT_EQ(ctx.takeover_complete, 0U);

    SafetyStatus st{};
    ASSERT_EQ(status_reader.read(st, 0ULL, now_ns), ShmReadStatus::Ok);
    EXPECT_EQ(st.uart_owner_state, GOKAY_UART_OWNER_SAFETYD);

    // While safetyd holds UART, a second opener MUST be blocked:
    // open() fails with EBUSY (TIOCEXCL for non-root) or flock() fails with EWOULDBLOCK (root).
    {
        errno = 0;
        const int fd2 = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd2 < 0) {
            EXPECT_EQ(errno, EBUSY);
        } else {
            errno = 0;
            const int lock_rc = ::flock(fd2, LOCK_EX | LOCK_NB);
            EXPECT_EQ(lock_rc, -1);
            EXPECT_EQ(errno, EWOULDBLOCK);
            ::close(fd2);
        }
    }

    // Complete takeover via autopilot LOITER heartbeat -> safetyd releases UART & publishes MAVLINK
    send_autopilot_hb(pty_master, 1U, 1U, 1U, GOKAY_MAV_TYPE_QUADROTOR,
                      GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_LOITER);
    now_ns += 5'000'000ULL;
    ASSERT_TRUE(state_writer.publish(make_state(
        2U, now_ns, GOKAY_MODULE_MODE1, 1U, 1U, GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK)));
    gokay_safetyd_step(&ctx, now_ns);

    EXPECT_EQ(ctx.takeover_loiter_confirmed, 1U);
    EXPECT_EQ(ctx.takeover_complete, 1U);
    EXPECT_EQ(ctx.uart_fd, -1);
    EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

    ASSERT_EQ(status_reader.read(st, 0ULL, now_ns), ShmReadStatus::Ok);
    EXPECT_EQ(st.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

    // Subsequent ticks MUST NOT re-open UART
    for (int i = 0; i < 10; ++i) {
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.uart_fd, -1);
        EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);
    }

    // Restarted bridge can now open and acquire exclusive flock cleanly
    {
        const int fd3 = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
        ASSERT_GE(fd3, 0);
        EXPECT_EQ(::flock(fd3, LOCK_EX | LOCK_NB), 0);
        ::flock(fd3, LOCK_UN);
        ::close(fd3);
    }

    gokay_safetyd_shutdown(&ctx, 1);
    ::close(pty_master);
    state_writer.close(true);
}

TEST(SafetyDaemonTest, Issue31BoundedLoiterTxConfirmationAndPilotOverride) {
    // Subcase (a): With no autopilot HB, LOITER TX stops after takeover_max_tx_attempts (5)
    {
        const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        ASSERT_GE(pty_master, 0);
        ASSERT_EQ(::grantpt(pty_master), 0);
        ASSERT_EQ(::unlockpt(pty_master), 0);
        char slave_name[128]{};
        ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

        const std::string tag = unique_name("sd_i31a");
        gokay_safetyd_config_t cfg{};
        fill_test_config(cfg, tag, "", slave_name);
        EXPECT_EQ(cfg.takeover_max_tx_attempts, GOKAY_SAFETYD_DEFAULT_MAX_TAKEOVER_TX);
        EXPECT_EQ(cfg.uart_release_after_takeover, 1U);
        unlink_shm_object(cfg.shm_safety_state);
        unlink_shm_object(cfg.shm_mavlink_hb);
        unlink_shm_object(cfg.shm_safety_status);
        unlink_shm_object(cfg.shm_emg_override);

        gokay_safetyd_ctx_t ctx{};
        ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
        uint64_t now_ns = 6'000'000'000ULL;
        ctx.start_ns = now_ns;
        now_ns += cfg.startup_grace_ns + 5'000'000ULL;

        for (int i = 0; i < 400; ++i) {
            gokay_safetyd_step(&ctx, now_ns);
            now_ns += 5'000'000ULL;
        }
        EXPECT_EQ(ctx.takeover_tx_attempts, 5U);
        EXPECT_EQ(ctx.uart_frames_sent, 5U);
        EXPECT_EQ(ctx.takeover_complete, 1U);
        EXPECT_EQ(ctx.takeover_loiter_confirmed, 0U);
        EXPECT_EQ(ctx.takeover_pilot_override, 0U);
        EXPECT_EQ(ctx.uart_fd, -1);
        EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

        {
            const int fd_after_burst = ::open(slave_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
            ASSERT_GE(fd_after_burst, 0);
            EXPECT_EQ(::flock(fd_after_burst, LOCK_EX | LOCK_NB), 0);
            ::flock(fd_after_burst, LOCK_UN);
            ::close(fd_after_burst);
        }

        gokay_mavlink_parser_t parser{};
        gokay_mavlink_parser_init(&parser);
        EXPECT_EQ(count_loiter_frames_on_fd(pty_master, parser), 5U);
        EXPECT_EQ(parser.crc_errors, 0U);

        gokay_safetyd_shutdown(&ctx, 1);
        ::close(pty_master);
    }

    // Subcase (b): LOITER HB stops TX immediately; GCS HB is ignored
    {
        const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        ASSERT_GE(pty_master, 0);
        ASSERT_EQ(::grantpt(pty_master), 0);
        ASSERT_EQ(::unlockpt(pty_master), 0);
        char slave_name[128]{};
        ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

        const std::string tag = unique_name("sd_i31b");
        gokay_safetyd_config_t cfg{};
        fill_test_config(cfg, tag, "", slave_name);
        unlink_shm_object(cfg.shm_safety_state);
        unlink_shm_object(cfg.shm_mavlink_hb);
        unlink_shm_object(cfg.shm_safety_status);
        unlink_shm_object(cfg.shm_emg_override);

        gokay_safetyd_ctx_t ctx{};
        ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
        uint64_t now_ns = 7'000'000'000ULL;
        ctx.start_ns = now_ns;
        now_ns += cfg.startup_grace_ns + 5'000'000ULL;

        gokay_safetyd_step(&ctx, now_ns);
        ASSERT_EQ(ctx.uart_frames_sent, 1U);
        ASSERT_EQ(ctx.takeover_complete, 0U);

        // GCS HB must be ignored
        send_autopilot_hb(pty_master, 1U, 1U, 1U, GOKAY_MAV_TYPE_GCS,
                          GOKAY_MAV_AUTOPILOT_INVALID, GOKAY_COPTER_MODE_LOITER);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_loiter_confirmed, 0U);
        EXPECT_EQ(ctx.takeover_complete, 0U);

        // Valid autopilot LOITER HB stops TX immediately and releases UART
        send_autopilot_hb(pty_master, 1U, 1U, 2U, GOKAY_MAV_TYPE_QUADROTOR,
                          GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_LOITER);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_loiter_confirmed, 1U);
        EXPECT_EQ(ctx.takeover_complete, 1U);
        EXPECT_EQ(ctx.uart_fd, -1);
        EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

        for (int i = 0; i < 120; ++i) {
            now_ns += 5'000'000ULL;
            gokay_safetyd_step(&ctx, now_ns);
        }
        EXPECT_EQ(ctx.uart_frames_sent, 1U);

        gokay_safetyd_shutdown(&ctx, 1);
        ::close(pty_master);
    }

    // Subcase (c): Pilot RC mode switch away from LOITER (LOITER -> RTL) latches override
    {
        const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        ASSERT_GE(pty_master, 0);
        ASSERT_EQ(::grantpt(pty_master), 0);
        ASSERT_EQ(::unlockpt(pty_master), 0);
        char slave_name[128]{};
        ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

        const std::string tag = unique_name("sd_i31c");
        gokay_safetyd_config_t cfg{};
        fill_test_config(cfg, tag, "", slave_name);
        cfg.uart_release_after_takeover = 0U;
        unlink_shm_object(cfg.shm_safety_state);
        unlink_shm_object(cfg.shm_mavlink_hb);
        unlink_shm_object(cfg.shm_safety_status);
        unlink_shm_object(cfg.shm_emg_override);

        gokay_safetyd_ctx_t ctx{};
        ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
        uint64_t now_ns = 8'000'000'000ULL;
        ctx.start_ns = now_ns;
        now_ns += cfg.startup_grace_ns + 5'000'000ULL;

        gokay_safetyd_step(&ctx, now_ns);
        ASSERT_EQ(ctx.uart_frames_sent, 1U);

        send_autopilot_hb(pty_master, 1U, 1U, 1U, GOKAY_MAV_TYPE_QUADROTOR,
                          GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_LOITER);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_loiter_confirmed, 1U);
        EXPECT_EQ(ctx.takeover_complete, 1U);
        EXPECT_EQ(ctx.takeover_pilot_override, 0U);

        // Pilot switches RC to RTL
        send_autopilot_hb(pty_master, 1U, 1U, 2U, GOKAY_MAV_TYPE_QUADROTOR,
                          GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_RTL);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_pilot_override, 1U);
        EXPECT_EQ(ctx.takeover_complete, 1U);

        for (int i = 0; i < 120; ++i) {
            now_ns += 5'000'000ULL;
            gokay_safetyd_step(&ctx, now_ns);
        }
        EXPECT_EQ(ctx.uart_frames_sent, 1U);

        gokay_safetyd_shutdown(&ctx, 1);
        ::close(pty_master);
    }

    // Subcase (c2): Pilot RC mode switch GUIDED -> LAND latches override and releases UART
    {
        const int pty_master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        ASSERT_GE(pty_master, 0);
        ASSERT_EQ(::grantpt(pty_master), 0);
        ASSERT_EQ(::unlockpt(pty_master), 0);
        char slave_name[128]{};
        ASSERT_EQ(::ptsname_r(pty_master, slave_name, sizeof(slave_name)), 0);

        const std::string tag = unique_name("sd_i31c2");
        gokay_safetyd_config_t cfg{};
        fill_test_config(cfg, tag, "", slave_name);
        unlink_shm_object(cfg.shm_safety_state);
        unlink_shm_object(cfg.shm_mavlink_hb);
        unlink_shm_object(cfg.shm_safety_status);
        unlink_shm_object(cfg.shm_emg_override);

        gokay_safetyd_ctx_t ctx{};
        ASSERT_EQ(gokay_safetyd_init(&ctx, &cfg), 0);
        uint64_t now_ns = 9'000'000'000ULL;
        ctx.start_ns = now_ns;
        now_ns += cfg.startup_grace_ns + 5'000'000ULL;

        gokay_safetyd_step(&ctx, now_ns);
        ASSERT_EQ(ctx.uart_frames_sent, 1U);

        send_autopilot_hb(pty_master, 1U, 1U, 1U, GOKAY_MAV_TYPE_QUADROTOR,
                          GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_GUIDED);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_seen_autopilot_hb, 1U);
        EXPECT_EQ(ctx.takeover_pilot_override, 0U);
        EXPECT_EQ(ctx.takeover_complete, 0U);

        send_autopilot_hb(pty_master, 1U, 1U, 2U, GOKAY_MAV_TYPE_QUADROTOR,
                          GOKAY_MAV_AUTOPILOT_ARDUPILOT, GOKAY_COPTER_MODE_LAND);
        now_ns += 5'000'000ULL;
        gokay_safetyd_step(&ctx, now_ns);
        EXPECT_EQ(ctx.takeover_pilot_override, 1U);
        EXPECT_EQ(ctx.takeover_complete, 1U);
        EXPECT_EQ(ctx.uart_fd, -1);
        EXPECT_EQ(ctx.uart_owner_state, GOKAY_UART_OWNER_MAVLINK);

        for (int i = 0; i < 120; ++i) {
            now_ns += 5'000'000ULL;
            gokay_safetyd_step(&ctx, now_ns);
        }
        EXPECT_EQ(ctx.uart_frames_sent, 1U);

        gokay_safetyd_shutdown(&ctx, 1);
        ::close(pty_master);
    }
}

}  // namespace
