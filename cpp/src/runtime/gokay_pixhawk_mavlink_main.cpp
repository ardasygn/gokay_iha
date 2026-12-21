#include "gokay/clock.hpp"
#include "gokay/launcher.hpp"
#include "gokay/mavlink_bridge.hpp"

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <string_view>

#ifdef __unix__
#include <unistd.h>
#endif

namespace {

std::atomic<bool> g_stop_requested{false};

void handle_signal(int /*sig*/) {
    g_stop_requested.store(true, std::memory_order_release);
}

void install_signal_handlers() noexcept {
#ifdef __unix__
    struct sigaction sa {};
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    (void)::sigaction(SIGINT, &sa, nullptr);
    (void)::sigaction(SIGTERM, &sa, nullptr);
#else
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
#endif
}

struct MavlinkCliArgs {
    std::string device{"/dev/ttyAMA0"};
    int baudrate{921600};
    bool use_udp{false};
    std::string udp_bind_ip{"0.0.0.0"};
    uint16_t udp_port{14540U};
    std::string udp_peer_ip{};
    uint16_t udp_peer_port{0U};
    bool create_sensor_writers{true};
    bool create_battery_writer{true};
    bool apply_rt{true};
    bool self_check{false};
    std::string shm_prefix{};
};

gokay::BridgeShmConfig make_shm_config(const std::string& prefix) {
    gokay::BridgeShmConfig cfg{};
    if (!prefix.empty()) {
        std::string p = (prefix.front() == '/') ? prefix : ("/" + prefix);
        cfg.shm_final_cmd = p + "final_cmd";
        cfg.shm_emg_override = p + "emg_override";
        cfg.shm_mavlink_hb = p + "mavlink_hb";
        cfg.shm_sensor_gps = p + "sns_gps";
        cfg.shm_sensor_radar = p + "sns_radar";
        cfg.shm_sensor_motors = p + "sns_motors";
        cfg.shm_sensor_lidar = p + "sns_lidar";
        cfg.shm_battery_status = p + "sns_battery";
        cfg.shm_safety_status = p + "safety_status";
    }
    return cfg;
}

void print_usage() {
    std::cout << "Usage: gokay_pixhawk_mavlink [OPTIONS]\n"
              << "  --device PATH             Serial UART device (default: /dev/ttyAMA0)\n"
              << "  --baud RATE               UART baudrate (default: 921600)\n"
              << "  --udp-port PORT           Use UDP transport bound to PORT instead of serial\n"
              << "  --udp-bind IP             UDP bind IP (default: 0.0.0.0)\n"
              << "  --udp-peer-ip IP          Optional initial UDP peer IP\n"
              << "  --udp-peer-port PORT      Optional initial UDP peer port\n"
              << "  --create-sensor-writers   Create & own SHM sensor writers 0x05..0x08 + 0x0D (default)\n"
              << "  --no-sensor-writers       Attach SHM without creating 0x05..0x08 writers (0x0D remains ON)\n"
              << "  --no-battery-writer       Do not create 0x0D SHM_BATTERY_STATUS writer\n"
              << "  --shm-prefix PREFIX       Override POSIX SHM channel prefix\n"
              << "  --no-rt                   Skip Core 3 SCHED_FIFO 65 / mlockall hardening\n"
              << "  --self-check              Run non-destructive bridge & wire codec self-check\n"
              << "  -h, --help                Show this help\n";
}

int run_self_check() {
    gokay::MavlinkBridgeConfig cfg{};
    gokay::PixhawkMavlinkBridge bridge(cfg);

    if (!bridge.open_udp("127.0.0.1", 0U, "127.0.0.1", 14540U)) {
        std::cerr << "gokay_pixhawk_mavlink --self-check FAILED: ephemeral UDP open errno="
                  << bridge.last_errno() << "\n";
        return 1;
    }

    const uint16_t bound_port = bridge.local_udp_port();
    const gokay::ObstacleSectorInput sectors[1]{{0.0f, 350U}};
    const auto obs_msg = gokay::PixhawkMavlinkBridge::build_obstacle_distance_msg(
        sectors, gokay::monotonic_now_us());
    const bool obs_ok = (obs_msg.distances[0] == 350U);

    const std::string sc_prefix =
        "/gokay_mav_sc_" + std::to_string(static_cast<long>(::getpid())) + "_";
    const auto shm_cfg = make_shm_config(sc_prefix);
    const bool shm_ok = bridge.open_shm(shm_cfg, true, true);
    const bool bat_ok = bridge.owns_battery_writer();
    if (shm_ok) {
        const uint64_t now_ns = gokay::monotonic_now_ns();
        (void)bridge.poll_telemetry(now_ns, 8U);
        bridge.step(now_ns);
    }
    bridge.close(true);

    if (!obs_ok || !shm_ok || !bat_ok || bound_port == 0U) {
        std::cerr << "gokay_pixhawk_mavlink --self-check FAILED (obs_ok=" << (obs_ok ? 1 : 0)
                  << " shm_ok=" << (shm_ok ? 1 : 0) << " bat_ok=" << (bat_ok ? 1 : 0)
                  << " port=" << bound_port << ")\n";
        return 1;
    }

    std::cout << "gokay_pixhawk_mavlink --self-check OK (udp_loopback_port=" << bound_port
              << ", shm_channels=0x03/0x04/0x05..0x08/0x0C/0x0D, codec=MAVLink_v2)\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    MavlinkCliArgs args{};

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--device" && (i + 1) < argc) {
            args.device = argv[++i];
            args.use_udp = false;
        } else if (arg == "--baud" && (i + 1) < argc) {
            args.baudrate = std::atoi(argv[++i]);
        } else if (arg == "--udp-port" && (i + 1) < argc) {
            args.udp_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
            args.use_udp = true;
        } else if (arg == "--udp-bind" && (i + 1) < argc) {
            args.udp_bind_ip = argv[++i];
        } else if (arg == "--udp-peer-ip" && (i + 1) < argc) {
            args.udp_peer_ip = argv[++i];
        } else if (arg == "--udp-peer-port" && (i + 1) < argc) {
            args.udp_peer_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--create-sensor-writers") {
            args.create_sensor_writers = true;
        } else if (arg == "--no-sensor-writers") {
            args.create_sensor_writers = false;
        } else if (arg == "--no-battery-writer") {
            args.create_battery_writer = false;
        } else if (arg == "--shm-prefix" && (i + 1) < argc) {
            args.shm_prefix = argv[++i];
        } else if (arg == "--no-rt") {
            args.apply_rt = false;
        } else if (arg == "--self-check") {
            args.self_check = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::cerr << "gokay_pixhawk_mavlink: unknown argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    if (args.self_check) {
        return run_self_check();
    }

    install_signal_handlers();

    bool rt_ok = false;
    if (args.apply_rt) {
        rt_ok = gokay::apply_mavlink_rt_hardening(3, 65);
        std::cout << "gokay_pixhawk_mavlink: RT hardening (Core 3, SCHED_FIFO 65, mlockall)="
                  << (rt_ok ? "APPLIED" : "DEGRADED_UNPRIVILEGED") << "\n";
    }

    gokay::MavlinkBridgeConfig cfg{};
    gokay::PixhawkMavlinkBridge bridge(cfg);

    const auto shm_cfg = make_shm_config(args.shm_prefix);

    bool transport_ok = false;
    if (args.use_udp) {
        transport_ok = bridge.open_udp(
            args.udp_bind_ip, args.udp_port, args.udp_peer_ip, args.udp_peer_port);
        if (!transport_ok) {
            std::cerr << "gokay_pixhawk_mavlink: failed to open UDP " << args.udp_bind_ip << ":"
                      << args.udp_port << " errno=" << bridge.last_errno() << " ("
                      << std::strerror(bridge.last_errno()) << ")\n";
            return 1;
        }
        std::cout << "gokay_pixhawk_mavlink: opened UDP transport on " << args.udp_bind_ip << ":"
                  << bridge.local_udp_port() << "\n";
    } else {
        constexpr int kMaxGuardWaitSteps = 50;  // 50 x 50 ms = 2.5 s
        constexpr uint64_t kGuardPollSleepUs = 50'000ULL;
        bool waited_for_safetyd = false;
        bool held_by_safetyd = false;
        for (int attempt = 0; attempt <= kMaxGuardWaitSteps; ++attempt) {
            if (g_stop_requested.load(std::memory_order_acquire)) {
                std::cerr << "gokay_pixhawk_mavlink: stop requested while waiting for safetyd UART release\n";
                return 1;
            }
            if (!gokay::PixhawkMavlinkBridge::is_safetyd_holding_uart(
                    shm_cfg.shm_safety_status, gokay::monotonic_now_ns())) {
                held_by_safetyd = false;
                break;
            }
            held_by_safetyd = true;
            if (!waited_for_safetyd) {
                std::cout << "gokay_pixhawk_mavlink: waiting for gokay_safetyd to release UART (SHM "
                          << shm_cfg.shm_safety_status << ")\n"
                          << std::flush;
                waited_for_safetyd = true;
            }
            if (attempt < kMaxGuardWaitSteps) {
#ifdef __unix__
                ::usleep(static_cast<useconds_t>(kGuardPollSleepUs));
#endif
            }
        }
        if (held_by_safetyd) {
            std::cerr << "gokay_pixhawk_mavlink: UART '" << args.device
                      << "' is still held by gokay_safetyd after 2.5 s; refusing to open (EBUSY)\n";
            return 1;
        }
        transport_ok = bridge.open_serial_guarded(
            args.device, args.baudrate, shm_cfg.shm_safety_status, gokay::monotonic_now_ns());
        if (!transport_ok) {
            std::cerr << "gokay_pixhawk_mavlink: failed to open serial device '" << args.device
                      << "' @ " << args.baudrate << " baud, errno=" << bridge.last_errno() << " ("
                      << std::strerror(bridge.last_errno()) << ")\n";
            return 1;
        }
        std::cout << "gokay_pixhawk_mavlink: opened exclusive UART '" << args.device << "' @ "
                  << args.baudrate << " baud (lock_held=" << (bridge.uart_lock_held() ? 1 : 0)
                  << ")\n";
    }

    if (!bridge.open_shm(shm_cfg, args.create_sensor_writers, args.create_battery_writer)) {
        std::cerr << "gokay_pixhawk_mavlink: failed to attach POSIX SHM channels\n";
        bridge.close(false);
        return 1;
    }

    std::cout << "gokay_pixhawk_mavlink: running 100 Hz MAVLink v2 bridge (sensor_writers="
              << (args.create_sensor_writers ? "ON" : "OFF")
              << ", battery_0x0D=" << (bridge.owns_battery_writer() ? "ON" : "OFF") << ")\n"
              << std::flush;

    gokay::FixedRateTimer loop_timer(100.0);
    uint64_t last_hb_tx_ns = 0ULL;
    uint64_t last_ts_tx_ns = 0ULL;
    uint64_t last_log_ns = gokay::monotonic_now_ns();

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        (void)loop_timer.wait_next();
        const uint64_t now_ns = gokay::monotonic_now_ns();

        (void)bridge.poll_telemetry(now_ns, 64U);
        bridge.step(now_ns);

        if (now_ns - last_hb_tx_ns >= 1'000'000'000ULL) {
            (void)bridge.send_heartbeat(now_ns);
            last_hb_tx_ns = now_ns;
        }
        if (bridge.pixhawk_connected() && (now_ns - last_ts_tx_ns >= 2'000'000'000ULL)) {
            (void)bridge.send_timesync_ping(static_cast<int64_t>(now_ns));
            last_ts_tx_ns = now_ns;
        }
        if (now_ns - last_log_ns >= 5'000'000'000ULL) {
            last_log_ns = now_ns;
            std::cout << "gokay_pixhawk_mavlink: connected="
                      << (bridge.pixhawk_connected() ? 1 : 0)
                      << " armed=" << (bridge.autopilot_armed() ? 1 : 0)
                      << " rx=" << bridge.rx_packet_count() << " tx=" << bridge.tx_packet_count()
                      << " crc_err=" << bridge.crc_error_count()
                      << " failsafe=" << (bridge.self_failsafe_active() ? 1 : 0)
                      << " emg_override=" << (bridge.emergency_override_active() ? 1 : 0) << "\n"
                      << std::flush;
        }
    }

    std::cout << "gokay_pixhawk_mavlink: shutting down cleanly (rx=" << bridge.rx_packet_count()
              << ", tx=" << bridge.tx_packet_count()
              << ", missed_deadlines=" << loop_timer.missed_deadlines() << ")\n";
    bridge.close(false);
    return 0;
}
