#include "gokay/blackbox_sqlite.hpp"
#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/gcs_gateway.hpp"
#include "gokay/launcher.hpp"
#include "gokay/rf_bridge.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>

#ifdef __unix__
#include <unistd.h>
#endif

namespace {

constexpr float kPiF = 3.14159265358979323846f;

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

struct Core0CliArgs {
    std::string db_path{"/var/lib/gokay/blackbox.db"};
    std::string gcs_bind_ip{"0.0.0.0"};
    uint16_t gcs_port{gokay::config::kMavlinkUdpPort};
    std::string gcs_peer_ip{};
    uint16_t gcs_peer_port{gokay::config::kMavlinkUdpPort};
    std::string rf_ip{};
    uint16_t rf_port{0U};
    uint16_t rf_rx_port{0U};
    std::string shm_prefix{};
    bool self_check{false};
};

void print_usage() {
    std::cout << "Usage: gokay_core0_services [OPTIONS]\n"
              << "  --db PATH            SQLite3 WAL blackbox path (default: /var/lib/gokay/blackbox.db)\n"
              << "  --gcs-bind IP        GCS UDP bind IP (default: 0.0.0.0)\n"
              << "  --gcs-port PORT      GCS UDP port (default: 14550)\n"
              << "  --gcs-peer-ip IP     Optional static GCS peer IP\n"
              << "  --gcs-peer-port PORT Optional static GCS peer port (default: 14550)\n"
              << "  --rf-ip IP           RF spectrum target GCS IP (default: env / 127.0.0.1)\n"
              << "  --rf-port PORT       RF spectrum target UDP port (default: env / 14555)\n"
              << "  --rf-rx-port PORT    RF gain control RX bind UDP port (default: 0 = ephemeral)\n"
              << "  --shm-prefix PREFIX  Override POSIX SHM prefix for telemetry readers\n"
              << "  --self-check         Verify Blackbox, GcsGateway, and RfSpectrumBridge cleanly\n"
              << "  -h, --help           Show this help\n";
}

int run_self_check() {
    // 1. GcsGateway ephemeral UDP check
    gokay::GcsGatewayConfig gcfg{};
    gcfg.bind_ip = "127.0.0.1";
    gcfg.udp_port = 0U;
    gokay::GcsGateway gcs(gcfg);
    if (!gcs.open() || gcs.bound_port() == 0U) {
        std::cerr << "gokay_core0_services --self-check FAILED: GcsGateway open() failed\n";
        return 1;
    }
    const uint16_t gcs_port = gcs.bound_port();
    gcs.close();

    // 2. RfSpectrumBridge ephemeral UDP check (simulation_mode=false)
    gokay::RfBridgeConfig rcfg{};
    rcfg.gcs_ip = "127.0.0.1";
    rcfg.gcs_udp_port = 14555U;
    rcfg.rx_bind_port = 0U;
    rcfg.simulation_mode = false;
    gokay::RfSpectrumBridge rf(rcfg);
    if (!rf.open()) {
        std::cerr << "gokay_core0_services --self-check FAILED: RfSpectrumBridge open() failed\n";
        return 1;
    }
    rf.close();

    // 3. BlackboxSqliteLogger check
    bool bb_ok = true;
    uint64_t bb_rows = 0ULL;
    if (gokay::BlackboxSqliteLogger::is_sqlite3_enabled()) {
        const std::string tmp_db =
            "/tmp/gokay_core0_selfcheck_" + std::to_string(static_cast<long>(::getpid())) + ".db";
        std::error_code ec;
        std::filesystem::remove(tmp_db, ec);
        std::filesystem::remove(tmp_db + "-wal", ec);
        std::filesystem::remove(tmp_db + "-shm", ec);

        gokay::BlackboxSqliteLogger bb;
        gokay::BlackboxConfig bcfg{};
        bcfg.db_path = tmp_db;
        bcfg.flush_interval_ms = 20U;
        if (!bb.start(bcfg)) {
            bb_ok = false;
        } else {
            gokay::BlackboxSafetyEvent ev{};
            ev.timestamp_ms = gokay::monotonic_now_ms();
            ev.severity = "INFO";
            ev.event_code = "SELF_CHECK";
            ev.description = "gokay_core0_services self-check write";
            (void)bb.enqueue_safety_event(std::move(ev));
            (void)bb.flush(1500U);
            bb_rows = bb.stats().written_rows;
            bb.stop();
            bb_ok = (bb_rows >= 1ULL);
        }
        std::filesystem::remove(tmp_db, ec);
        std::filesystem::remove(tmp_db + "-wal", ec);
        std::filesystem::remove(tmp_db + "-shm", ec);
    }

    if (!bb_ok) {
        std::cerr << "gokay_core0_services --self-check FAILED: BlackboxSqliteLogger check failed\n";
        return 1;
    }

    std::cout << "gokay_core0_services --self-check OK (gcs_udp_port=" << gcs_port
              << ", rf_bridge=OK, sqlite3="
              << (gokay::BlackboxSqliteLogger::is_sqlite3_enabled() ? 1 : 0)
              << ", bb_rows=" << bb_rows << ")\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    Core0CliArgs args{};

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--db" && (i + 1) < argc) {
            args.db_path = argv[++i];
        } else if (arg == "--gcs-bind" && (i + 1) < argc) {
            args.gcs_bind_ip = argv[++i];
        } else if (arg == "--gcs-port" && (i + 1) < argc) {
            args.gcs_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--gcs-peer-ip" && (i + 1) < argc) {
            args.gcs_peer_ip = argv[++i];
        } else if (arg == "--gcs-peer-port" && (i + 1) < argc) {
            args.gcs_peer_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--rf-ip" && (i + 1) < argc) {
            args.rf_ip = argv[++i];
        } else if (arg == "--rf-port" && (i + 1) < argc) {
            args.rf_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--rf-rx-port" && (i + 1) < argc) {
            args.rf_rx_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--shm-prefix" && (i + 1) < argc) {
            args.shm_prefix = argv[++i];
        } else if (arg == "--self-check") {
            args.self_check = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::cerr << "gokay_core0_services: unknown argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    if (args.self_check) {
        return run_self_check();
    }

    install_signal_handlers();

    // Pin support services to Core 0 (SCHED_OTHER) as defined in default_rpi4_process_plan()
    (void)gokay::apply_process_affinity_and_scheduler(0, {0}, false, 0);

    // 1. WAL-mode SQLite3 Blackbox logger
    gokay::BlackboxSqliteLogger blackbox;
    if (gokay::BlackboxSqliteLogger::is_sqlite3_enabled() && !args.db_path.empty()) {
        std::error_code ec;
        const std::filesystem::path dbp(args.db_path);
        if (dbp.has_parent_path()) {
            std::filesystem::create_directories(dbp.parent_path(), ec);
        }
        gokay::BlackboxConfig bcfg{};
        bcfg.db_path = args.db_path;
        bcfg.flush_interval_ms = 50U;
        if (!blackbox.start(bcfg)) {
            std::cerr << "gokay_core0_services: WARNING failed to open blackbox DB '"
                      << args.db_path << "' (continuing without SQLite logging)\n";
        }
    } else {
        std::cerr << "gokay_core0_services: WARNING SQLite3 disabled at compile time or empty db_path\n";
    }

    // 2. GCS MAVLink v2 UDP Gateway
    gokay::GcsGatewayConfig gcfg{};
    gcfg.bind_ip = args.gcs_bind_ip;
    gcfg.udp_port = args.gcs_port;
    gokay::GcsGateway gcs(gcfg);
    if (!gcs.open()) {
        std::cerr << "gokay_core0_services: failed to open GcsGateway on " << args.gcs_bind_ip
                  << ":" << args.gcs_port << "\n";
        blackbox.stop();
        return 1;
    }
    if (!args.gcs_peer_ip.empty()) {
        (void)gcs.add_peer_hostname(args.gcs_peer_ip, args.gcs_peer_port);
    }

    // 3. RF Spectrum Bridge (real hardware mode by default — no synthetic sweep unless enabled via env)
    gokay::RfBridgeConfig rcfg = gokay::RfBridgeConfig::from_env();
    if (!args.rf_ip.empty()) {
        rcfg.gcs_ip = args.rf_ip;
    }
    if (args.rf_port > 0U) {
        rcfg.gcs_udp_port = args.rf_port;
    }
    if (args.rf_rx_port > 0U) {
        rcfg.rx_bind_port = args.rf_rx_port;
    }
    gokay::RfSpectrumBridge rf(rcfg);
    if (!rf.open()) {
        std::cerr << "gokay_core0_services: WARNING failed to open RfSpectrumBridge socket\n";
    }

    // Read-only SHM telemetry observers (lazy attach)
    auto shm_name = [&](std::string_view canonical, const char* suffix) -> std::string {
        if (args.shm_prefix.empty()) {
            return std::string(canonical);
        }
        std::string p = (args.shm_prefix.front() == '/') ? args.shm_prefix : ("/" + args.shm_prefix);
        return p + suffix;
    };

    const std::string gps_shm = shm_name(gokay::config::kShmSensorGps, "sns_gps");
    const std::string rad_shm = shm_name(gokay::config::kShmSensorRadar, "sns_radar");
    const std::string mot_shm = shm_name(gokay::config::kShmSensorMotors, "sns_motors");
    const std::string hb_shm = shm_name(gokay::config::kShmMavlinkHeartbeat, "mavlink_hb");
    const std::string ss_shm = shm_name(gokay::config::kShmSafetyState, "safety_state");
    const std::string bat_shm = shm_name(gokay::config::kShmBatteryStatus, "sns_battery");

    gokay::ShmTripleReader<gokay::GpsRtk> gps_r;
    gokay::ShmTripleReader<gokay::RadarAlt> rad_r;
    gokay::ShmTripleReader<gokay::MotorImu> mot_r;
    gokay::ShmTripleReader<gokay::MavlinkHeartbeat> hb_r;
    gokay::ShmTripleReader<gokay::SafetyState> ss_r;
    gokay::ShmTripleReader<gokay::BatteryStatus> bat_r;

    std::cout << "gokay_core0_services: active (gcs=" << args.gcs_bind_ip << ":" << gcs.bound_port()
              << ", rf_open=" << (rf.is_open() ? 1 : 0)
              << ", blackbox=" << (blackbox.is_running() ? args.db_path : "DISABLED") << ")\n"
              << std::flush;

    const uint64_t start_ns = gokay::monotonic_now_ns();
    gokay::FixedRateTimer loop_timer(20.0);
    uint64_t tick = 0ULL;
    gokay::GpsRtk last_gps{};
    gokay::RadarAlt last_rad{};
    gokay::MotorImu last_mot{};
    gokay::MavlinkHeartbeat last_hb{};
    gokay::SafetyState last_ss{};
    gokay::BatteryStatus last_bat{};

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        (void)loop_timer.wait_next();
        const uint64_t now_ns = gokay::monotonic_now_ns();
        ++tick;

        // Lazy SHM attach
        if (!gps_r.is_open()) {
            (void)gps_r.open(gps_shm, gokay::ChannelId::SensorGps);
        }
        if (!rad_r.is_open()) {
            (void)rad_r.open(rad_shm, gokay::ChannelId::SensorRadar);
        }
        if (!mot_r.is_open()) {
            (void)mot_r.open(mot_shm, gokay::ChannelId::SensorMotorsImu);
        }
        if (!hb_r.is_open()) {
            (void)hb_r.open(hb_shm, gokay::ChannelId::MavlinkHeartbeat);
        }
        if (!ss_r.is_open()) {
            (void)ss_r.open(ss_shm, gokay::ChannelId::SafetyState);
        }
        if (!bat_r.is_open()) {
            (void)bat_r.open(bat_shm, gokay::ChannelId::BatteryStatus);
        }

        if (gps_r.is_open()) {
            gokay::GpsRtk tmp{};
            if (gps_r.read(tmp, 1'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_gps = tmp;
            }
        }
        if (rad_r.is_open()) {
            gokay::RadarAlt tmp{};
            if (rad_r.read(tmp, 1'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_rad = tmp;
            }
        }
        if (mot_r.is_open()) {
            gokay::MotorImu tmp{};
            if (mot_r.read(tmp, 1'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_mot = tmp;
            }
        }
        if (hb_r.is_open()) {
            gokay::MavlinkHeartbeat tmp{};
            if (hb_r.read(tmp, 2'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_hb = tmp;
            }
        }
        if (ss_r.is_open()) {
            gokay::SafetyState tmp{};
            if (ss_r.read(tmp, 1'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_ss = tmp;
            }
        }
        if (bat_r.is_open()) {
            gokay::BatteryStatus tmp{};
            if (bat_r.read(tmp, 2'000'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok) {
                last_bat = tmp;
            }
        }

        // Poll incoming GCS commands & RF gain commands
        (void)gcs.poll_rx([&](const gokay_mav_command_long_t& cmd) -> uint8_t {
            if (blackbox.is_running()) {
                gokay::BlackboxSafetyEvent ev{};
                ev.timestamp_ms = static_cast<double>(now_ns) * 1e-6;
                ev.severity = "INFO";
                ev.event_code = "GCS_CMD_" + std::to_string(cmd.command);
                ev.description = "Received GCS COMMAND_LONG on Core 0 gateway";
                (void)blackbox.enqueue_safety_event(std::move(ev));
            }
            return 0U;
        });

        if (rf.is_open()) {
            (void)rf.poll_rx_commands();
        }

        // Stream telemetry snapshot at 10 Hz when peers are registered
        if ((tick % 2ULL) == 0ULL && gcs.peer_count() > 0U) {
            gokay::GcsTelemetrySnapshot snap{};
            snap.time_usec = now_ns / 1000ULL;
            snap.time_boot_ms = static_cast<uint32_t>((now_ns - start_ns) / 1'000'000ULL);
            snap.lat_1e7 = last_gps.lat_1e7;
            snap.lon_1e7 = last_gps.lon_1e7;
            snap.alt_mm = last_gps.alt_msl_mm;
            snap.relative_alt_mm =
                (last_rad.valid != 0U) ? last_rad.surface_dist_mm : (-last_gps.down_mm);
            snap.gps_fix_type = last_gps.fix_type;
            snap.satellites_visible = last_gps.satellites_visible;
            snap.roll_rad = static_cast<float>(last_mot.roll_cdeg) * (kPiF / 18000.0f);
            snap.pitch_rad = static_cast<float>(last_mot.pitch_cdeg) * (kPiF / 18000.0f);
            snap.yaw_rad = static_cast<float>(last_mot.yaw_cdeg) * (kPiF / 18000.0f);
            snap.altimeter_distance_cm = static_cast<uint16_t>(
                std::clamp(snap.relative_alt_mm / 10, 0, 65534));
            snap.vx_mps = static_cast<float>(last_ss.cmd_vx_mmps) / 1000.0f;
            snap.vy_mps = static_cast<float>(last_ss.cmd_vy_mmps) / 1000.0f;
            snap.vz_mps = static_cast<float>(last_ss.cmd_vz_mmps) / 1000.0f;
            snap.groundspeed_mps = std::hypot(snap.vx_mps, snap.vy_mps);
            snap.alt_m = static_cast<float>(snap.relative_alt_mm) / 1000.0f;
            snap.heading_deg = static_cast<int16_t>(last_mot.yaw_cdeg / 100U);
            snap.heading_cdeg = last_mot.yaw_cdeg;
            snap.throttle_pct = last_mot.throttle_cpct / 100U;
            snap.battery_mv = (last_bat.valid != 0U)
                                  ? static_cast<uint16_t>(std::min<uint32_t>(last_bat.voltage_mv, 65534U))
                                  : 0U;
            snap.battery_remaining_pct =
                (last_bat.valid != 0U && last_bat.remaining_pct <= 100U)
                    ? static_cast<int8_t>(last_bat.remaining_pct)
                    : -1;
            snap.armed = (last_hb.autopilot_armed != 0U) || (last_ss.is_armed != 0U);
            snap.custom_mode = last_hb.autopilot_custom_mode;
            snap.phase = static_cast<gokay::MissionPhase>(last_ss.mission_phase);
            snap.module_mode = static_cast<gokay::ModuleMode>(last_ss.active_module_mode);
            (void)gcs.send_telemetry(snap);
        }

        // Record periodic blackbox health snapshot at 1 Hz
        if ((tick % 20ULL) == 0ULL && blackbox.is_running()) {
            gokay::BlackboxSystemHealth health{};
            health.timestamp_ms = static_cast<double>(now_ns) * 1e-6;
            health.platform_tag = (GOKAY_BUILD_RPI_HW != 0) ? "RPi4" : "Linux-x64";
            health.is_raspberry_pi = (GOKAY_BUILD_RPI_HW != 0);
            health.rate_mode = "CORE0_20HZ";
            (void)blackbox.enqueue_system_health(std::move(health));
        }
    }

    if (blackbox.is_running()) {
        (void)blackbox.flush(2000U);
        const auto st = blackbox.stats();
        blackbox.stop();
        std::cout << "gokay_core0_services: blackbox flushed (written_rows=" << st.written_rows
                  << ", dropped_non_critical=" << st.dropped_non_critical
                  << ", dropped_critical=" << st.dropped_critical << ")\n";
    }
    rf.close();
    gcs.close();
    gps_r.close();
    rad_r.close();
    mot_r.close();
    hb_r.close();
    ss_r.close();
    bat_r.close();
    std::cout << "gokay_core0_services: shutting down cleanly (gcs_tx=" << gcs.tx_packet_count()
              << ", gcs_rx=" << gcs.rx_command_count() << ", rf_tx=" << rf.tx_packet_count()
              << ")\n";
    return 0;
}
