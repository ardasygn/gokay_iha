/*
 * GOKAY UAV - Full Interactive Native C++20 + Pure C11 Gazebo Harmonic + ArduPilot SITL Brain
 *
 * Wires ALL Native Subsystems (Zero Python):
 * - Core 3 C11  : gokay_safetyd (200 Hz software watchdog & 0x04 emergency override)
 * - Core 3 C++20: FlightCore (50 Hz), PixhawkMavlinkBridge (UDP 14540 <-> ArduCopter),
 *                 AutonomousNavigator (Waypoint / Lawnmower / Spiral),
 *                 CollisionAvoidanceController (3D Gazebo Tree LiDAR 0x08),
 *                 PrecisionLandingController, PilotOverrideController (AIKamera MANUAL_CONTROL),
 *                 ModuleProfileManager (Mode1 / Mode2 / Mode3)
 * - Core 1-2    : VisionPipelineRunner (NCNN detector hook + Kalman/IoU + TargetVerifier -> 0x09)
 * - Core 0      : GcsGateway (Bidirectional UDP 14550 <-> AIKamera/GokayNavControl),
 *                 RfSpectrumBridge (UDP 14555 <-> AIKamera RF Panel),
 *                 BlackboxSqliteLogger (Async WAL SQLite3)
 */

#include "gokay/autonomous_nav.hpp"
#include "gokay/blackbox_sqlite.hpp"
#include "gokay/clock.hpp"
#include "gokay/collision_avoidance.hpp"
#include "gokay/entrapment_detector.hpp"
#include "gokay/flight_core.hpp"
#include "gokay/gcs_gateway.hpp"
#include "gokay/mavlink_bridge.hpp"
#include "gokay/pilot_override.hpp"
#include "gokay/precision_landing.hpp"
#include "gokay/preinit.hpp"
#include "gokay/rf_bridge.hpp"
#include "gokay/safety_daemon.h"
#include "gokay/shm_bus.hpp"
#include "gokay/target_verifier.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <termios.h>
#include <unistd.h>
#include <vector>

namespace gokay {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kSitlRealismTag =
    "[SIMULATED: static-trees, synthetic-vision, no-hw-wdt, no-uart-takeover, synthetic-payload-ack]";

std::atomic<bool> g_stop_requested{false};

void handle_sig(int /*sig*/) {
    g_stop_requested.store(true, std::memory_order_release);
}

class RawTerminalGuard {
public:
    explicit RawTerminalGuard(bool enable) {
        if (enable && ::isatty(STDIN_FILENO) == 1) {
            if (::tcgetattr(STDIN_FILENO, &orig_) == 0) {
                struct termios raw = orig_;
                raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
                raw.c_cc[VMIN] = 0;
                raw.c_cc[VTIME] = 0;
                if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                    active_ = true;
                }
            }
        }
    }

    ~RawTerminalGuard() {
        restore();
    }

    void restore() noexcept {
        if (active_) {
            (void)::tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
            active_ = false;
        }
    }

    [[nodiscard]] bool is_active() const noexcept { return active_; }

    static int poll_key() noexcept {
        unsigned char ch = 0U;
        const ssize_t n = ::read(STDIN_FILENO, &ch, 1);
        if (n == 1) {
            return static_cast<int>(ch);
        }
        return -1;
    }

private:
    struct termios orig_{};
    bool active_{false};
};

enum class NavAlgoChoice : uint8_t {
    WaypointTarget = 0,
    Lawnmower = 1,
    Spiral = 2,
};

constexpr const char* algo_label(NavAlgoChoice a) noexcept {
    switch (a) {
        case NavAlgoChoice::WaypointTarget: return "WAYPOINT+HEDEF";
        case NavAlgoChoice::Lawnmower: return "LAWNMOWER";
        case NavAlgoChoice::Spiral: return "SPIRAL";
    }
    return "WAYPOINT+HEDEF";
}

enum class SitlControlMode : uint8_t {
    StandbyMenu = 0,
    ManualControl = 1,
    AutonomousTakeoff = 2,
    AutonomousMission = 3,
    Landing = 4,
    ManualTakeoff = 5,
    AutopilotRtl = 6,
};

struct VisualTreeObstacle {
    const char* name;
    double north_m;
    double east_m;
    double canopy_radius_m;
    double height_m;
};

constexpr std::array<VisualTreeObstacle, 3> kGazeboTrees{{
    {"AGAC-1", 6.0, 0.8, 1.60, 7.5},
    {"AGAC-2", 12.0, 6.0, 1.60, 7.5},
    {"AGAC-3", 6.0, 6.0, 1.60, 7.5},
}};

struct SitlRunnerArgs {
    uint16_t mavlink_port{14540U};
    std::string gcs_ip{""};
    uint16_t gcs_port{14550U};
    std::string vds_host{"dronekontrol.ardas.online"};
    uint16_t vds_port{14540U};
    std::string rf_ip{"127.0.0.1"};
    uint16_t rf_port{14555U};
    ModuleMode mode{ModuleMode::Mode1};
    NavAlgoChoice algo{NavAlgoChoice::WaypointTarget};
    double target_alt_m{10.0};
    double wp1_n_m{12.0};
    double wp1_e_m{0.0};
    double target_n_m{12.0};
    double target_e_m{12.0};
    double timeout_sec{0.0};  // 0 = sinirsiz (interaktif mod)
    bool auto_start{false};
    bool sim_disable_ground_inhibit{false};
    std::string db_path{"storage/logs/gokay_gazebo_native.db"};
};

ModuleMode parse_mode(std::string_view s) {
    if (s == "mode2" || s == "MODE2" || s == "2") {
        return ModuleMode::Mode2;
    }
    if (s == "mode3" || s == "MODE3" || s == "3") {
        return ModuleMode::Mode3;
    }
    return ModuleMode::Mode1;
}

NavAlgoChoice parse_algo(std::string_view s) {
    if (s == "lawnmower" || s == "LAWNMOWER" || s == "b" || s == "B") {
        return NavAlgoChoice::Lawnmower;
    }
    if (s == "spiral" || s == "SPIRAL" || s == "c" || s == "C") {
        return NavAlgoChoice::Spiral;
    }
    return NavAlgoChoice::WaypointTarget;
}

ModuleMode next_module_mode(ModuleMode cur) noexcept {
    switch (cur) {
        case ModuleMode::None: return ModuleMode::Mode1;
        case ModuleMode::Mode1: return ModuleMode::Mode2;
        case ModuleMode::Mode2: return ModuleMode::Mode3;
        case ModuleMode::Mode3: return ModuleMode::Mode1;
    }
    return ModuleMode::Mode1;
}

bool parse_args(int argc, char** argv, SitlRunnerArgs& out) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next_val = [&](std::string_view& val) -> bool {
            if (i + 1 >= argc) {
                return false;
            }
            val = argv[++i];
            return true;
        };
        std::string_view val;
        if (arg == "--mavlink-port" && next_val(val)) {
            out.mavlink_port = static_cast<uint16_t>(std::stoul(std::string(val)));
        } else if (arg == "--gcs-ip" && next_val(val)) {
            out.gcs_ip = std::string(val);
        } else if (arg == "--gcs-port" && next_val(val)) {
            out.gcs_port = static_cast<uint16_t>(std::stoul(std::string(val)));
        } else if (arg == "--vds-host" && next_val(val)) {
            out.vds_host = std::string(val);
        } else if (arg == "--vds-port" && next_val(val)) {
            out.vds_port = static_cast<uint16_t>(std::stoul(std::string(val)));
        } else if (arg == "--rf-ip" && next_val(val)) {
            out.rf_ip = std::string(val);
        } else if (arg == "--rf-port" && next_val(val)) {
            out.rf_port = static_cast<uint16_t>(std::stoul(std::string(val)));
        } else if (arg == "--mode" && next_val(val)) {
            out.mode = parse_mode(val);
        } else if (arg == "--algo" && next_val(val)) {
            out.algo = parse_algo(val);
        } else if (arg == "--alt" && next_val(val)) {
            out.target_alt_m = std::stod(std::string(val));
        } else if (arg == "--target-n" && next_val(val)) {
            out.target_n_m = std::stod(std::string(val));
        } else if (arg == "--target-e" && next_val(val)) {
            out.target_e_m = std::stod(std::string(val));
        } else if (arg == "--timeout-sec" && next_val(val)) {
            out.timeout_sec = std::stod(std::string(val));
        } else if (arg == "--db" && next_val(val)) {
            out.db_path = std::string(val);
        } else if (arg == "--auto") {
            out.auto_start = true;
        } else if (arg == "--sim-disable-ground-inhibit") {
            out.sim_disable_ground_inhibit = true;
        } else if (arg == "--help" || arg == "-h") {
            std::printf(
                "Usage: gokay_gazebo_sitl [--mavlink-port 14540] [--gcs-ip \"\"] "
                "[--gcs-port 14550] [--vds-host dronekontrol.ardas.online] [--vds-port 14540] "
                "[--rf-ip 127.0.0.1] [--rf-port 14555] [--mode mode1|mode2|mode3] "
                "[--algo waypoint|lawnmower|spiral] [--alt 10.0] [--target-n 12.0] "
                "[--target-e 12.0] [--timeout-sec 0] [--auto] "
                "[--db storage/logs/gokay_gazebo_native.db]\n");
            return false;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            return false;
        }
    }
    return true;
}

void cleanup_gz_shm() noexcept {
    (void)cleanup_ipc_artifacts("gokay_gz_", "/tmp/gokay_gz_run");
}

void configure_nav_route(AutonomousNavigator& nav,
                         const SitlRunnerArgs& args,
                         NavAlgoChoice algo) {
    nav.set_home(0.0f, 0.0f);
    const float alt = static_cast<float>(args.target_alt_m);
    const std::vector<Waypoint2D> area_poly{
        {-2.0f, -2.0f, alt},
        {14.0f, -2.0f, alt},
        {14.0f, 14.0f, alt},
        {-2.0f, 14.0f, alt},
    };
    switch (algo) {
        case NavAlgoChoice::Lawnmower: {
            auto r = AutonomousNavigator::generate_lawnmower_route(area_poly, 6.0f, alt);
            if (r.empty()) {
                r = {{12.0f, 0.0f, alt}, {static_cast<float>(args.target_n_m), static_cast<float>(args.target_e_m), alt}};
            }
            nav.set_route(std::move(r));
            break;
        }
        case NavAlgoChoice::Spiral: {
            auto r = AutonomousNavigator::generate_spiral_route(area_poly, 5.0f, alt);
            if (r.empty()) {
                r = {{12.0f, 0.0f, alt}, {static_cast<float>(args.target_n_m), static_cast<float>(args.target_e_m), alt}};
            }
            nav.set_route(std::move(r));
            break;
        }
        case NavAlgoChoice::WaypointTarget:
        default:
            nav.set_route({
                Waypoint2D{static_cast<float>(args.wp1_n_m), static_cast<float>(args.wp1_e_m), alt},
                Waypoint2D{static_cast<float>(args.target_n_m), static_cast<float>(args.target_e_m), alt},
            });
            break;
    }
}

void print_standby_menu(NavAlgoChoice algo, ModuleMode mod, double alt_m) {
    const auto mod_sv = to_string(mod);
    std::printf(
        "\n=========================================================================================================\n"
        "           GOKAY IHA — YENI NATIVE C11 / C++20 KONTROL MERKEZI (GAZEBO + ARDUPILOT + AIKAMERA)           \n"
        "  %s\n"
        "  NOTICE: SITL simulation is NOT hardware validation (no physical WDT, no UART takeover).\n"
        "=========================================================================================================\n"
        "  Secili Algoritma : %-16s | Aktif Modul : %-6.*s | Hedef Irtifa : %.1f m\n"
        "---------------------------------------------------------------------------------------------------------\n"
        "  [1] MANUEL KONTROL MODU     -> Tum kontrol AIKamera (DroneControlWindow WASD/Gaz) uzerinde\n"
        "  [2] OTONOM GOREV BASLAT     -> Kalkis + %-14s + 3B Agac Kacinma + Hedef/Yuk + RTL + Inis\n"
        "  [A] Algoritma: Waypoint+Hedef   | [B] Algoritma: Lawnmower Tarama | [C] Algoritma: Spiral Tarama\n"
        "  [M] Modul Degistir (MODE1/2/3)  | [R] Acil RTL   | [L] Acil LAND  | [0] Guvenli Cikis\n"
        "=========================================================================================================\n"
        "Seciminiz (tek tus yeterlidir): ",
        kSitlRealismTag,
        algo_label(algo),
        static_cast<int>(mod_sv.size()),
        mod_sv.data(),
        alt_m,
        algo_label(algo));
    std::fflush(stdout);
}

void print_telemetry_header() {
    std::printf(
        "\n=========================================================================================================\n"
        "  CANLI TELEMETRI & HAKEM PANELI   [1]=Manuel | [2]=Otonom | [A/B/C]=Algo | [M]=Modul | [R]=RTL | [L]=LAND | [0]=Cikis\n"
        "  %s\n"
        "=========================================================================================================\n"
        "%-6s | %-6s | %-15s | %-15s | %-12s | %-17s | %-16s | %-5s | %-12s\n"
        "---------------------------------------------------------------------------------------------------------\n",
        kSitlRealismTag,
        "ZAMAN", "IRTIFA", "KONUM (N, E)", "ALGO / HEDEF", "EN YAKIN AGAC", "HAKEM LIDERI", "FAZ", "MODUL", "BATARYA");
    std::fflush(stdout);
}

std::unique_ptr<FlightCore> make_flight_core(const SitlRunnerArgs& args,
                                             const FlightCoreShmConfig& fc_shm,
                                             ModuleMode mode) {
    FlightCoreConfig fc_cfg{};
    fc_cfg.standby_5hz = false;
    fc_cfg.require_safetyd_link = true;
    fc_cfg.require_mavlink_link = true;
    fc_cfg.mavlink_hb_timeout_ns = 3'000'000'000ULL;
    fc_cfg.fault.max_gps_hdop = 5.0f;
    fc_cfg.health.max_gps_hdop = 5.0f;
    fc_cfg.supervisor.degraded_horiz_speed_mps = 4.5f;
    fc_cfg.fsm.cruise_detect_max_alt_m = std::max(15.0, args.target_alt_m + 5.0);
    fc_cfg.fsm.execute_entry_alt_m = std::max(12.0, args.target_alt_m + 2.0);
    fc_cfg.fsm.execute_entry_radius_m = 0.90;

    auto fc = std::make_unique<FlightCore>(fc_cfg);
    if (fc->profile_manager().select_mode(mode, false) != ModeChangeResult::Accepted ||
        !fc->open_shm(fc_shm)) {
        return nullptr;
    }
    return fc;
}

}  // namespace
}  // namespace gokay

int main(int argc, char** argv) {
    using namespace gokay;

    SitlRunnerArgs args{};
    if (!parse_args(argc, argv, args)) {
        return (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h"))
                   ? 0
                   : 2;
    }

    std::signal(SIGINT, handle_sig);
    std::signal(SIGTERM, handle_sig);
    cleanup_gz_shm();

    const std::string prefix = "/gokay_gz_";
    FlightCoreShmConfig fc_shm{};
    fc_shm.shm_safety_state = prefix + "safety_state";
    fc_shm.shm_safety_status = prefix + "safety_status";
    fc_shm.shm_final_cmd = prefix + "final_cmd";
    fc_shm.shm_sensor_gps = prefix + "gps";
    fc_shm.shm_sensor_radar = prefix + "radar";
    fc_shm.shm_sensor_motors = prefix + "motors";
    fc_shm.shm_sensor_lidar = prefix + "lidar";
    fc_shm.shm_vision_target = prefix + "vision";
    fc_shm.shm_module_id = prefix + "module_id";
    fc_shm.shm_mavlink_hb = prefix + "hb_fc";
    fc_shm.shm_battery_status = prefix + "battery";
    const std::string ov_shm = prefix + "emg_override";
    const std::string sd_hb_shm = prefix + "hb_sd";

    // Strict SPSC sensor + heartbeat writers owned by the 50 Hz loop
    ShmTripleWriter<GpsRtk> gps_w;
    ShmTripleWriter<RadarAlt> rad_w;
    ShmTripleWriter<MotorImu> mot_w;
    ShmTripleWriter<LidarScan> lid_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_fc_w;
    ShmTripleWriter<MavlinkHeartbeat> hb_sd_w;
    if (!gps_w.open(fc_shm.shm_sensor_gps, ChannelId::SensorGps) ||
        !rad_w.open(fc_shm.shm_sensor_radar, ChannelId::SensorRadar) ||
        !mot_w.open(fc_shm.shm_sensor_motors, ChannelId::SensorMotorsImu) ||
        !lid_w.open(fc_shm.shm_sensor_lidar, ChannelId::SensorLidar) ||
        !hb_fc_w.open(fc_shm.shm_mavlink_hb, ChannelId::MavlinkHeartbeat) ||
        !hb_sd_w.open(sd_hb_shm, ChannelId::MavlinkHeartbeat)) {
        std::fprintf(stderr, "[GOKAY-C++20] SPSC SHM kanallari acilamadi.\n");
        cleanup_gz_shm();
        return 1;
    }

    ModuleMode current_mode = args.mode;
    NavAlgoChoice current_algo = args.algo;

    auto core = make_flight_core(args, fc_shm, current_mode);
    if (!core) {
        std::fprintf(stderr, "[GOKAY-C++20] FlightCore / SHM baslatilamadi.\n");
        cleanup_gz_shm();
        return 1;
    }

    // Core 1-2 VisionPipelineRunner (0x09)
    NcnnYoloConfig yolo_cfg{};
    yolo_cfg.keyframe_interval = 1U;
    VisionPipelineRunner vision_runner(yolo_cfg);
    if (!vision_runner.open_shm_writer(fc_shm.shm_vision_target)) {
        std::fprintf(stderr, "[GOKAY-C++20] Vision SHM yazicisi acilamadi.\n");
        cleanup_gz_shm();
        return 1;
    }

    // Core 3 Pure C11 gokay_safetyd (200 Hz software watchdog)
    gokay_safetyd_config_t sd_cfg{};
    gokay_safetyd_default_config(&sd_cfg);
    std::snprintf(sd_cfg.shm_safety_state, sizeof(sd_cfg.shm_safety_state), "%s", fc_shm.shm_safety_state.c_str());
    std::snprintf(sd_cfg.shm_safety_status, sizeof(sd_cfg.shm_safety_status), "%s", fc_shm.shm_safety_status.c_str());
    std::snprintf(sd_cfg.shm_emg_override, sizeof(sd_cfg.shm_emg_override), "%s", ov_shm.c_str());
    std::snprintf(sd_cfg.shm_mavlink_hb, sizeof(sd_cfg.shm_mavlink_hb), "%s", sd_hb_shm.c_str());
    sd_cfg.enable_hw_watchdog = 0U;
    sd_cfg.enable_uart_takeover = 0U;
    sd_cfg.allow_sitl_no_hw_watchdog = 1U;
    gokay_safetyd_ctx_t sd_ctx{};
    if (gokay_safetyd_init(&sd_ctx, &sd_cfg) != 0) {
        std::fprintf(stderr, "[GOKAY-C++20] C11 gokay_safetyd baslatilamadi.\n");
        cleanup_gz_shm();
        return 1;
    }

    // Core 3 PixhawkMavlinkBridge (UDP 14540 <-> ArduPilot SITL)
    MavlinkBridgeConfig br_cfg{};
    br_cfg.cmd_timeout_ns = 300'000'000ULL;
    br_cfg.heartbeat_timeout_ns = 3'000'000'000ULL;
    PixhawkMavlinkBridge bridge(br_cfg);
    if (!bridge.open_udp("0.0.0.0", args.mavlink_port, "", 0U)) {
        std::fprintf(stderr, "[GOKAY-C++20] MAVLink UDP %u acilamadi.\n", args.mavlink_port);
        gokay_safetyd_shutdown(&sd_ctx, 1);
        cleanup_gz_shm();
        return 1;
    }
    BridgeShmConfig br_shm{};
    br_shm.shm_final_cmd = fc_shm.shm_final_cmd;
    br_shm.shm_emg_override = ov_shm;
    br_shm.shm_mavlink_hb = prefix + "hb_bridge";
    br_shm.shm_battery_status = prefix + "battery";
    if (!bridge.open_shm(br_shm, false)) {
        std::fprintf(stderr, "[GOKAY-C++20] Bridge SHM baglantisi acilamadi.\n");
        gokay_safetyd_shutdown(&sd_ctx, 1);
        cleanup_gz_shm();
        return 1;
    }

    // Core 0 Bidirectional GcsGateway (UDP 14550 <-> AIKamera / GokayNavControl / VDS Relay)
    GcsGatewayConfig gcs_cfg{};
    gcs_cfg.bind_ip = "0.0.0.0";
    gcs_cfg.udp_port = args.gcs_port;
    auto gcs = std::make_unique<GcsGateway>(gcs_cfg);
    if (!gcs->open()) {
        GcsGatewayConfig fallback_cfg = gcs_cfg;
        fallback_cfg.udp_port = 0U;
        gcs = std::make_unique<GcsGateway>(fallback_cfg);
        (void)gcs->open();
    }
    bool vds_registered = false;
    std::string vds_resolved_ip{};
    uint64_t last_vds_retry_ns = 0ULL;
    if (gcs->is_open()) {
        if (!args.gcs_ip.empty()) {
            (void)gcs->add_peer_hostname(args.gcs_ip, args.gcs_port);
        }
        if (!args.vds_host.empty()) {
            if (gcs->add_peer_hostname(args.vds_host, args.vds_port, &vds_resolved_ip)) {
                vds_registered = true;
                std::printf("[+] MAVLink VDS Bulut Koprusu Acildi: %s (%s:%u)\n",
                            args.vds_host.c_str(), vds_resolved_ip.c_str(), args.vds_port);
            } else {
                std::printf("[!] VDS Bulut (%s:%u) ilk denemede cozulemedi, 5sn aralikla tekrar denenecek.\n",
                            args.vds_host.c_str(), args.vds_port);
            }
        }
    }
    std::size_t prev_peer_count = gcs->peer_count();

    // Core 0 RfSpectrumBridge (UDP 14555 <-> AIKamera RF Controller)
    RfBridgeConfig rf_cfg{};
    rf_cfg.gcs_ip = args.rf_ip;
    rf_cfg.gcs_udp_port = args.rf_port;
    rf_cfg.rx_bind_port = 0U;
    rf_cfg.simulation_mode = true;
    RfSpectrumBridge rf_bridge(rf_cfg);
    (void)rf_bridge.open();

    // Core 0 WAL Blackbox SQLite Logger
    BlackboxSqliteLogger blackbox;
    if (BlackboxSqliteLogger::is_sqlite3_enabled() && !args.db_path.empty()) {
        std::remove(args.db_path.c_str());
        BlackboxConfig bcfg{};
        bcfg.db_path = args.db_path;
        bcfg.flush_interval_ms = 50U;
        (void)blackbox.start(bcfg);
    }

    // Control Subsystems: Navigator + CollisionAvoidance + PrecisionLanding + PilotOverride
    AutonomousNavConfig nav_cfg{};
    nav_cfg.cruise_speed_mps = 3.0f;
    nav_cfg.cruise_alt_m = static_cast<float>(args.target_alt_m);
    nav_cfg.acceptance_radius_m = 1.2f;
    AutonomousNavigator nav(nav_cfg);
    configure_nav_route(nav, args, current_algo);

    CollisionAvoidanceConfig ca_cfg{};
    ca_cfg.stop_distance_m = 1.20f;
    ca_cfg.caution_distance_m = 3.20f;
    ca_cfg.clear_hysteresis_m = 0.30f;
    ca_cfg.ground_inhibit_alt_m = 0.45f;
    ca_cfg.min_throttle_pct = 5.0f;
    ca_cfg.max_escape_speed_mps = 3.5f;
    ca_cfg.base_score_min = 85.0f;
    ca_cfg.base_score_max = 150.0f;
    CollisionAvoidanceController collision_avoid(ca_cfg);
    EntrapmentConfig trap_cfg{};
    trap_cfg.stop_distance_m = ca_cfg.stop_distance_m;
    trap_cfg.a_fren_mps2 = ca_cfg.a_fren_mps2;
    EntrapmentDetector entrapment_det(trap_cfg);
    LandedDetector landed_det;
    PilotOverrideController pilot_override;

    PrecisionLandingConfig land_cfg{};
    land_cfg.kp_xy = 0.65f;
    land_cfg.kd_xy = 0.0f;
    land_cfg.ki_wind = 0.0f;
    land_cfg.max_horiz_speed_mps = 1.2f;
    land_cfg.descent_rate_mps = 1.2f;
    land_cfg.slow_descent_rate_mps = 0.55f;
    land_cfg.hold_descent_radius_m = 1.20f;
    land_cfg.required_confirm_frames = 3U;
    land_cfg.align_radius_m = 0.85f;
    land_cfg.payload_actuate_alt_m = std::max(5.5f, static_cast<float>(args.target_alt_m) - 1.5f);
    PrecisionLandingController landing(land_cfg);

    double uav_n_obs = 0.0;
    double uav_e_obs = 0.0;
    double uav_alt_obs = 0.0;
    double uav_yaw_obs = 0.0;

    vision_runner.detector().set_detector_hook([&](const CameraFrame&) -> std::vector<YoloDetection> {
        const double dn = args.target_n_m - uav_n_obs;
        const double de = args.target_e_m - uav_e_obs;
        const double dist = std::hypot(dn, de);
        const double fov_reach = std::max(6.5, uav_alt_obs * 0.75);
        if (dist > fov_reach || uav_alt_obs < 1.0) {
            return {};
        }
        const double c = std::cos(uav_yaw_obs);
        const double s = std::sin(uav_yaw_obs);
        const double err_fwd = dn * c + de * s;
        const double err_right = -dn * s + de * c;
        const float u_px =
            320.0f + static_cast<float>(err_right / std::max(0.5, uav_alt_obs) * 600.0);
        const float v_px =
            240.0f - static_cast<float>(err_fwd / std::max(0.5, uav_alt_obs) * 600.0);
        if (u_px < 15.0f || u_px > 625.0f || v_px < 15.0f || v_px > 465.0f) {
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

    std::printf(
        "\n%s\n"
        "[GOKAY-C++20] NOTICE: SITL simulation is NOT hardware validation (static trees, synthetic vision, "
        "no physical WDT, no UART takeover, synthetic payload ack).\n"
        "[GOKAY-C++20] ArduPilot SITL HEARTBEAT bekleniyor (MAVLink UDP %u | YKI Bind 0.0.0.0:%u | VDS -> %s:%u | RF -> %s:%u)...\n",
        kSitlRealismTag,
        args.mavlink_port,
        gcs->bound_port(),
        args.vds_host.empty() ? "KAPALI" : args.vds_host.c_str(),
        args.vds_port,
        args.rf_ip.c_str(),
        args.rf_port);
    std::fflush(stdout);

    const uint64_t start_wall_ns = monotonic_now_ns();
    sd_ctx.start_ns = start_wall_ns;
    const uint64_t timeout_ns =
        (args.timeout_sec > 0.0) ? static_cast<uint64_t>(args.timeout_sec * 1e9) : 0ULL;

    bool intervals_sent = false;
    bool arducopter_ready = false;
    bool takeoff_sent = false;
    bool land_sent = false;
    bool payload_confirmed = false;
    bool menu_shown = false;
    bool mission_completed_once = false;
    bool manual_disarmed = false;
    bool manual_airborne = false;
    bool manual_takeoff_sent = false;
    float manual_takeoff_target_alt = 4.5f;
    SitlControlMode ctrl_mode = SitlControlMode::StandbyMenu;

    const bool interactive_tty = (!args.auto_start) && (::isatty(STDIN_FILENO) == 1);
    RawTerminalGuard raw_tty(interactive_tty);

    double prev_alt_obs = 0.0;
    double prev_n_obs = 0.0;
    double prev_e_obs = 0.0;
    double est_vx_body = 0.0;
    double est_vy_body = 0.0;
    uint64_t prev_alt_ns = start_wall_ns;
    auto ca_approach_vel = [&](float cmd_vx, float cmd_vy) noexcept -> std::pair<float, float> {
        const float obs_spd = static_cast<float>(std::hypot(est_vx_body, est_vy_body));
        const float cmd_spd = std::hypot(cmd_vx, cmd_vy);
        if (obs_spd >= cmd_spd) {
            return {static_cast<float>(est_vx_body), static_cast<float>(est_vy_body)};
        }
        return {cmd_vx, cmd_vy};
    };
    uint64_t last_cmd_action_ns = 0ULL;
    uint64_t last_liftoff_ns = 0ULL;
    uint64_t manual_takeoff_start_ns = 0ULL;
    uint64_t last_hb_tx_ns = 0ULL;
    uint64_t last_print_ns = 0ULL;
    uint64_t seq_ctr = 0ULL;
    uint32_t rf_tick = 0U;
    bool logged_sim_battery_fallback = false;
    bool logged_live_battery = false;
    bool nav_overridden_by_gcs = false;
    uint64_t override_resume_ms_obs = 0ULL;
    bool pilot_climb_requested = false;
    EntrapmentStatus entrapment_st{};
    EntrapmentState prev_entrapment_state = EntrapmentState::Clear;
    float prev_pilot_stick_vx = 0.0f;
    float prev_pilot_stick_vy = 0.0f;

    auto start_autonomous_mission = [&](uint64_t now_ns) {
        if (mission_completed_once || payload_confirmed) {
            bridge.close(false);
            core->close(false);
            core = make_flight_core(args, fc_shm, current_mode);
            (void)bridge.open_shm(br_shm, false);
        } else {
            (void)core->profile_manager().select_mode(current_mode, bridge.autopilot_armed());
        }
        configure_nav_route(nav, args, current_algo);
        collision_avoid.reset();
        entrapment_det.reset();
        landed_det.reset();
        landing.reset();
        vision_runner.verifier().reset();
        pilot_override.clear();
        nav_overridden_by_gcs = false;
        override_resume_ms_obs = 0ULL;
        manual_disarmed = false;
        manual_airborne = false;
        payload_confirmed = false;
        mission_completed_once = false;
        takeoff_sent = false;
        land_sent = false;
        last_cmd_action_ns = 0ULL;
        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
        if (!bridge.autopilot_armed()) {
            (void)bridge.send_arm(true, true);
        }
        ctrl_mode = (uav_alt_obs >= std::max(2.2, 0.75 * args.target_alt_m))
                        ? SitlControlMode::AutonomousMission
                        : SitlControlMode::AutonomousTakeoff;
        std::printf("\n[+] OTONOM GOREV BASLATILDI (%s, %.1f m)\n",
                    algo_label(current_algo), args.target_alt_m);
        print_telemetry_header();
        last_print_ns = now_ns - 500'000'000ULL;
    };

    auto start_manual_mode = [&](uint64_t now_ns) {
        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
        manual_disarmed = !bridge.autopilot_armed();
        manual_airborne = (uav_alt_obs >= 0.45);
        pilot_override.clear();
        nav_overridden_by_gcs = false;
        override_resume_ms_obs = 0ULL;
        ctrl_mode = SitlControlMode::ManualControl;
        std::printf("\n[+] MANUEL KONTROL MODU AKTIF (GokayNavControl Mobil / AIKamera | Motor ARM/DISARM & Gaz Hazir)\n");
        print_telemetry_header();
        last_print_ns = now_ns - 500'000'000ULL;
    };

    FixedRateTimer loop_timer(50.0);
    while (!g_stop_requested.load(std::memory_order_acquire)) {
        (void)loop_timer.wait_next();
        const uint64_t now_ns = monotonic_now_ns();
        if (timeout_ns > 0ULL && (now_ns - start_wall_ns) > timeout_ns) {
            std::printf("\n[GOKAY-C++20] Zaman asimi (%.1f s), LAND/LOITER uygulanip cikiliyor.\n",
                        args.timeout_sec);
            (void)bridge.send_loiter_unlim();
            break;
        }

        // 1. Poll MAVLink RX from ArduPilot SITL + keep 1 Hz GCS heartbeat
        (void)bridge.poll_telemetry(now_ns, 128U);
        if (now_ns - last_hb_tx_ns >= 1'000'000'000ULL) {
            (void)bridge.send_heartbeat(now_ns);
            last_hb_tx_ns = now_ns;
        }

        const bool mav_ok = bridge.pixhawk_connected();
        const GpsRtk raw_gps = bridge.last_gps_slot();
        const MotorImu raw_mot = bridge.last_motor_slot();
        const RadarAlt raw_rad = bridge.last_radar_slot();
        const BridgeBatteryTelemetry raw_bat = bridge.last_battery();

        float eff_bat_v = 49.2f;
        float eff_bat_a = 1.2f;
        float eff_bat_rem_pct = 95.0f;
        float eff_bat_pdb_temp_c = 25.0f;
        const bool bat_is_live = raw_bat.valid;
        if (bat_is_live) {
            eff_bat_v = raw_bat.voltage_v;
            eff_bat_a = raw_bat.current_a;
            eff_bat_rem_pct = raw_bat.remaining_pct;
            eff_bat_pdb_temp_c = raw_bat.pdb_temp_c;
            if (!logged_live_battery) {
                logged_live_battery = true;
                std::printf(
                    "[GOKAY-C++20] Live MAVLink SYS_STATUS battery telemetry received (%.2f V, %.1f%%, %.1f A).\n",
                    eff_bat_v,
                    eff_bat_rem_pct,
                    eff_bat_a);
                std::fflush(stdout);
            }
        } else if (!logged_sim_battery_fallback) {
            logged_sim_battery_fallback = true;
            std::printf(
                "[GOKAY-C++20] [SIMULATED] No live MAVLink SYS_STATUS battery yet; using simulated fallback (%.1f V, %.0f%%) until SYS_STATUS arrives.\n",
                eff_bat_v,
                eff_bat_rem_pct);
            std::fflush(stdout);
        }
        core->update_battery_status(eff_bat_v, eff_bat_a, eff_bat_rem_pct, eff_bat_pdb_temp_c);

        uav_n_obs = static_cast<double>(raw_gps.north_mm) / 1000.0;
        uav_e_obs = static_cast<double>(raw_gps.east_mm) / 1000.0;
        uav_alt_obs = (raw_rad.valid != 0U) ? (static_cast<double>(raw_rad.surface_dist_mm) / 1000.0)
                                            : std::max(0.0, static_cast<double>(-raw_gps.down_mm) / 1000.0);
        uav_yaw_obs = (static_cast<double>(raw_mot.yaw_cdeg) / 100.0) * (kPi / 180.0);

        const double dt_alt = std::max(0.02, static_cast<double>(now_ns - prev_alt_ns) / 1e9);
        const double est_vz_ned = -(uav_alt_obs - prev_alt_obs) / dt_alt;
        const double raw_vn = (uav_n_obs - prev_n_obs) / dt_alt;
        const double raw_ve = (uav_e_obs - prev_e_obs) / dt_alt;
        if (std::hypot(raw_vn, raw_ve) <= 15.0) {
            const double c_y = std::cos(uav_yaw_obs);
            const double s_y = std::sin(uav_yaw_obs);
            const double raw_vx_body = raw_vn * c_y + raw_ve * s_y;
            const double raw_vy_body = -raw_vn * s_y + raw_ve * c_y;
            est_vx_body = 0.65 * est_vx_body + 0.35 * raw_vx_body;
            est_vy_body = 0.65 * est_vy_body + 0.35 * raw_vy_body;
        }
        prev_alt_obs = uav_alt_obs;
        prev_n_obs = uav_n_obs;
        prev_e_obs = uav_e_obs;
        prev_alt_ns = now_ns;
        ++seq_ctr;

        const float raw_thr_pct = static_cast<float>(raw_mot.throttle_cpct) / 100.0f;
        const bool climb_cmd_active =
            pilot_climb_requested ||
            (pilot_override.is_override_active(now_ns) &&
             pilot_override.evaluate(now_ns).vz_mps < -0.15f);
        const LandedStatus landed_st = landed_det.update(
            static_cast<float>(uav_alt_obs),
            static_cast<float>(est_vz_ned),
            raw_thr_pct,
            bridge.autopilot_armed(),
            climb_cmd_active,
            false,
            now_ns);
        manual_airborne = landed_st.is_airborne;
        if (ctrl_mode == SitlControlMode::ManualControl && landed_st.should_auto_disarm &&
            bridge.autopilot_armed()) {
            (void)bridge.send_arm(false, false);
            manual_disarmed = true;
            pilot_override.clear();
            std::printf("\n[+] Inis algilandi (alt=%.2f m) -> Otomatik DISARM uygulandi.\n",
                        uav_alt_obs);
            std::fflush(stdout);
        }

        // Request MAVLink streams once ArduPilot connects
        if (mav_ok && !intervals_sent) {
            (void)bridge.send_message_interval(GOKAY_MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20'000.0f);
            (void)bridge.send_message_interval(GOKAY_MAVLINK_MSG_ID_ATTITUDE, 20'000.0f);
            (void)bridge.send_message_interval(GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT, 100'000.0f);
            (void)bridge.send_message_interval(GOKAY_MAVLINK_MSG_ID_VFR_HUD, 100'000.0f);
            (void)bridge.send_message_interval(GOKAY_MAVLINK_MSG_ID_SYS_STATUS, 500'000.0f);
            intervals_sent = true;
        }

        // Compute simulated 3D Gazebo tree distances -> 0x08 LidarScan + 72-sector multi-obstacle array
        LidarScan lid{};
        lid.seq = seq_ctr;
        lid.timestamp_ns = now_ns;
        ObstacleSectorArray tree_sectors{};
        tree_sectors.count = ObstacleSectorArray::kMaxSectors;
        tree_sectors.max_range_m = 30.0f;
        tree_sectors.timestamp_ns = now_ns;
        tree_sectors.distances_m.fill(31.0f);
        tree_sectors.obstacle_ids.fill(-1);
        for (std::size_t bi = 0U; bi < ObstacleSectorArray::kMaxSectors; ++bi) {
            const float az_deg = -180.0f + static_cast<float>(bi) * 5.0f;
            tree_sectors.azimuth_rad[bi] = static_cast<float>(az_deg * (kPi / 180.0));
        }
        bool any_tree_sector_valid = false;
        int32_t nearest_tree_id = -1;
        double nearest_tree_dist_m = 999.0;
        const char* nearest_tree_name = "TEMIZ";
        double nearest_dn = 999.0;
        double nearest_de = 0.0;
        const double cos_yaw = std::cos(uav_yaw_obs);
        const double sin_yaw = std::sin(uav_yaw_obs);
        for (std::size_t ti = 0U; ti < kGazeboTrees.size(); ++ti) {
            const auto& t = kGazeboTrees[ti];
            if (uav_alt_obs > t.height_m + 1.5) {
                continue;
            }
            const double dn = t.north_m - uav_n_obs;
            const double de = t.east_m - uav_e_obs;
            const double center_dist = std::hypot(dn, de);
            const double edge_dist = std::max(0.15, center_dist - t.canopy_radius_m);
            if (edge_dist < nearest_tree_dist_m) {
                nearest_tree_dist_m = edge_dist;
                nearest_tree_name = t.name;
                nearest_tree_id = static_cast<int32_t>(ti) + 1;
                nearest_dn = dn;
                nearest_de = de;
            }
            if (edge_dist < 30.0) {
                any_tree_sector_valid = true;
                const double fx_t = dn * cos_yaw + de * sin_yaw;
                const double ry_t = -dn * sin_yaw + de * cos_yaw;
                const double tree_az = std::atan2(ry_t, fx_t);
                const double half_ang =
                    (center_dist <= t.canopy_radius_m + 0.05)
                        ? kPi
                        : std::asin(std::clamp(t.canopy_radius_m / center_dist, 0.0, 1.0));
                for (std::size_t bi = 0U; bi < ObstacleSectorArray::kMaxSectors; ++bi) {
                    double diff = static_cast<double>(tree_sectors.azimuth_rad[bi]) - tree_az;
                    while (diff > kPi) diff -= 2.0 * kPi;
                    while (diff < -kPi) diff += 2.0 * kPi;
                    if (std::abs(diff) <= half_ang + (4.0 * kPi / 180.0)) {
                        const float d_f = static_cast<float>(edge_dist);
                        if (d_f < tree_sectors.distances_m[bi]) {
                            tree_sectors.distances_m[bi] = d_f;
                            tree_sectors.obstacle_ids[bi] = static_cast<int32_t>(ti) + 1;
                        }
                    }
                }
            }
        }
        tree_sectors.valid = any_tree_sector_valid;
        if (nearest_tree_dist_m < 30.0) {
            const double scale = nearest_tree_dist_m / std::max(0.1, std::hypot(nearest_dn, nearest_de));
            const double fx = (nearest_dn * cos_yaw + nearest_de * sin_yaw) * scale;
            const double ry = (-nearest_dn * sin_yaw + nearest_de * cos_yaw) * scale;
            lid.min_dist_mm = static_cast<int32_t>(std::llround(nearest_tree_dist_m * 1000.0));
            lid.obs_x_mm = static_cast<int32_t>(std::llround(fx * 1000.0));
            lid.obs_y_mm = static_cast<int32_t>(std::llround(ry * 1000.0));
            lid.points_count = 72U;
            lid.valid = 1U;
        } else {
            lid.min_dist_mm = 99999;
            lid.points_count = 72U;
            lid.valid = 1U;
        }
        stamp_slot_crc32(lid);
        (void)lid_w.publish(lid);

        // Publish fresh SPSC sensor + heartbeat slots
        GpsRtk gps = raw_gps;
        gps.seq = seq_ctr;
        gps.timestamp_ns = now_ns;
        if (gps.fix_type == 0U && raw_gps.valid != 0U) {
            gps.fix_type = 3U;
            gps.hdop_cm = 80U;
        }
        if (gps.fix_type >= 3U &&
            (gps.hdop_cm == 0U || gps.hdop_cm == 65535U || gps.hdop_cm > 400U)) {
            gps.hdop_cm = 80U;
        }
        stamp_slot_crc32(gps);
        (void)gps_w.publish(gps);

        RadarAlt rad = raw_rad;
        if (rad.valid == 0U) {
            rad.seq = seq_ctr;
            rad.timestamp_ns = now_ns;
            rad.surface_dist_mm = static_cast<int32_t>(std::llround(uav_alt_obs * 1000.0));
            rad.vertical_vel_mmps = static_cast<int32_t>(std::llround(est_vz_ned * 1000.0));
            rad.signal_quality_pct = 95U;
            rad.sensor_kind = GOKAY_SENSOR_KIND_MAV_DIST;
            rad.valid = mav_ok ? 1U : 0U;
            stamp_slot_crc32(rad);
        }
        (void)rad_w.publish(rad);

        MotorImu mot = raw_mot;
        mot.seq = seq_ctr;
        mot.timestamp_ns = now_ns;
        mot.motor_count = 4U;
        mot.armed = bridge.autopilot_armed() ? 1U : 0U;
        if (mot.throttle_cpct == 0U && bridge.autopilot_armed() && uav_alt_obs > 0.4) {
            mot.throttle_cpct = 5500U;
        }
        if (bridge.autopilot_armed() && mot.rpm[0] == 0U) {
            mot.rpm[0] = 4100U;
            mot.rpm[1] = 4105U;
            mot.rpm[2] = 4100U;
            mot.rpm[3] = 4105U;
        }
        mot.valid = mav_ok ? 1U : 0U;
        stamp_slot_crc32(mot);
        (void)mot_w.publish(mot);

        MavlinkHeartbeat hb_msg{};
        hb_msg.seq = seq_ctr;
        hb_msg.timestamp_ns = now_ns;
        hb_msg.last_pixhawk_hb_ns = mav_ok ? now_ns : 0ULL;
        hb_msg.mavlink_pid = static_cast<uint32_t>(::getpid());
        hb_msg.pixhawk_connected = mav_ok ? 1U : 0U;
        hb_msg.autopilot_armed = bridge.autopilot_armed() ? 1U : 0U;
        hb_msg.uart_lock_held = 1U;
        stamp_slot_crc32(hb_msg);
        (void)hb_fc_w.publish(hb_msg);
        (void)hb_sd_w.publish(hb_msg);

        // Always tick C11 gokay_safetyd at 200 Hz
        for (int s = 0; s < 4; ++s) {
            gokay_safetyd_step(&sd_ctx, now_ns - 15'000'000ULL + static_cast<uint64_t>(s) * 5'000'000ULL);
        }

        // Retry VDS DNS resolution every 5 seconds if initial resolution failed
        if (gcs->is_open() && !args.vds_host.empty() && !vds_registered &&
            (now_ns - last_vds_retry_ns) >= 5'000'000'000ULL) {
            last_vds_retry_ns = now_ns;
            if (gcs->add_peer_hostname(args.vds_host, args.vds_port, &vds_resolved_ip)) {
                vds_registered = true;
                prev_peer_count = gcs->peer_count();
                std::printf("[+] MAVLink VDS Bulut Koprusu Acildi: %s (%s:%u)\n",
                            args.vds_host.c_str(), vds_resolved_ip.c_str(), args.vds_port);
                std::fflush(stdout);
            }
        }

        // Helper: stream 10 Hz telemetry snapshot to YKI & VDS
        auto send_yki_snap = [&](MissionPhase ph,
                                 float vx_obs,
                                 float vy_obs,
                                 float vz_obs,
                                 ControlAuthority ctrl_auth = ControlAuthority::AutonomousNav,
                                 uint16_t resume_ms = 0U) {
            if ((seq_ctr % 5ULL) == 0ULL && gcs->is_open()) {
                GcsTelemetrySnapshot snap{};
                snap.time_usec = now_ns / 1000ULL;
                snap.time_boot_ms = static_cast<uint32_t>((now_ns - start_wall_ns) / 1'000'000ULL);
                snap.lat_1e7 = raw_gps.lat_1e7;
                snap.lon_1e7 = raw_gps.lon_1e7;
                snap.alt_mm = (raw_gps.alt_msl_mm != 0)
                                  ? raw_gps.alt_msl_mm
                                  : static_cast<int32_t>(std::llround(uav_alt_obs * 1000.0));
                snap.relative_alt_mm = static_cast<int32_t>(std::llround(uav_alt_obs * 1000.0));
                snap.gps_fix_type = gps.fix_type;
                snap.satellites_visible = gps.satellites_visible > 0U ? gps.satellites_visible : 12U;
                snap.roll_rad = static_cast<float>(mot.roll_cdeg) * static_cast<float>(kPi / 18000.0);
                snap.pitch_rad = static_cast<float>(mot.pitch_cdeg) * static_cast<float>(kPi / 18000.0);
                snap.yaw_rad = static_cast<float>(uav_yaw_obs);
                snap.altimeter_distance_cm = static_cast<uint16_t>(std::clamp(uav_alt_obs * 100.0, 0.0, 65534.0));
                snap.vx_mps = vx_obs;
                snap.vy_mps = vy_obs;
                snap.vz_mps = vz_obs;
                snap.groundspeed_mps = static_cast<float>(std::hypot(vx_obs, vy_obs));
                snap.alt_m = static_cast<float>(uav_alt_obs);
                snap.climb_mps = static_cast<float>(-est_vz_ned);
                snap.heading_deg = static_cast<int16_t>(mot.yaw_cdeg / 100U);
                snap.heading_cdeg = mot.yaw_cdeg;
                snap.throttle_pct = mot.throttle_cpct / 100U;
                snap.battery_mv = static_cast<uint16_t>(
                    std::clamp(eff_bat_v * 1000.0f, 0.0f, 65535.0f));
                snap.current_ca = static_cast<int16_t>(
                    std::clamp(eff_bat_a * 100.0f, -32768.0f, 32767.0f));
                snap.battery_remaining_pct = static_cast<int8_t>(
                    std::clamp(eff_bat_rem_pct, -1.0f, 100.0f));
                snap.armed = bridge.autopilot_armed();
                snap.custom_mode = bridge.autopilot_custom_mode();
                snap.phase = ph;
                snap.module_mode = core->profile_manager().active_mode();
                snap.control_authority = ctrl_auth;
                snap.override_resume_ms = resume_ms;
                (void)gcs->send_telemetry(snap);
            }
        };

        // Poll bidirectional YKI (AIKamera / GokayNavControl Mobil COMMAND_LONG + MANUAL_CONTROL) and RF Bridge
        if (gcs->is_open()) {
            (void)gcs->poll_rx(
                [&](const gokay_mav_command_long_t& c) -> uint8_t {
                    switch (c.command) {
                        case GOKAY_MAV_CMD_ARM_DISARM: {
                            const bool want_arm = (c.param1 > 0.5f);
                            if (want_arm) {
                                manual_disarmed = false;
                                (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                                const bool ok = bridge.send_arm(true, true);
                                if (ctrl_mode == SitlControlMode::StandbyMenu) {
                                    ctrl_mode = SitlControlMode::ManualControl;
                                    print_telemetry_header();
                                    last_print_ns = now_ns - 500'000'000ULL;
                                }
                                std::printf("\n[+] YKI KOMUTU: Motorlar ARM Edildi (GUIDED)!\n");
                                std::fflush(stdout);
                                return ok ? 0U : 4U;
                            }
                            manual_disarmed = true;
                            manual_airborne = false;
                            pilot_override.clear();
                            if (ctrl_mode == SitlControlMode::ManualTakeoff) {
                                ctrl_mode = SitlControlMode::ManualControl;
                            }
                            const bool ok = bridge.send_arm(false, true);
                            std::printf("\n[!] YKI KOMUTU: Motorlar DISARM Edildi!\n");
                            std::fflush(stdout);
                            return ok ? 0U : 4U;
                        }
                        case GOKAY_MAV_CMD_NAV_TAKEOFF: {
                            if (uav_alt_obs >= 0.45) {
                                ctrl_mode = SitlControlMode::ManualControl;
                                manual_disarmed = false;
                                manual_airborne = true;
                                (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                                std::printf("\n[*] IHA zaten havada (alt=%.2f m) -> Manuel kumanda aktif.\n",
                                            uav_alt_obs);
                                std::fflush(stdout);
                                return 0U;
                            }
                            manual_airborne = false;
                            const float req_alt =
                                (c.param7 > 0.5f) ? std::clamp(c.param7, 1.5f, 30.0f) : 5.0f;
                            const bool from_menu = (ctrl_mode == SitlControlMode::StandbyMenu);
                            manual_disarmed = false;
                            manual_takeoff_target_alt = req_alt;
                            manual_takeoff_sent = false;
                            manual_takeoff_start_ns = now_ns;
                            last_cmd_action_ns = 0ULL;
                            ctrl_mode = SitlControlMode::ManualTakeoff;
                            (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                            if (!bridge.autopilot_armed()) {
                                (void)bridge.send_arm(true, true);
                            } else {
                                (void)bridge.send_takeoff(req_alt);
                                manual_takeoff_sent = true;
                                last_cmd_action_ns = now_ns;
                            }
                            std::printf("\n[+] YKI KOMUTU: Kalkis (TAKEOFF %.1f m) baslatildi!\n",
                                        req_alt);
                            if (from_menu) {
                                print_telemetry_header();
                            }
                            last_print_ns = now_ns - 500'000'000ULL;
                            return 0U;
                        }
                        case GOKAY_MAV_CMD_NAV_LAND: {
                            ctrl_mode = SitlControlMode::Landing;
                            land_sent = true;
                            (void)bridge.send_set_mode(GOKAY_COPTER_MODE_LAND);
                            const bool ok = bridge.send_land();
                            std::printf("\n[!] YKI KOMUTU: Inis (LAND) tetiklendi!\n");
                            std::fflush(stdout);
                            return ok ? 0U : 4U;
                        }
                        case 20U: {  // MAV_CMD_NAV_RETURN_TO_LAUNCH
                            ctrl_mode = SitlControlMode::AutopilotRtl;
                            pilot_override.clear();
                            const bool ok = bridge.send_set_mode(GOKAY_COPTER_MODE_RTL);
                            std::printf("\n[!] YKI KOMUTU: Eve Donus (RTL) tetiklendi!\n");
                            std::fflush(stdout);
                            return ok ? 0U : 4U;
                        }
                        case GOKAY_MAV_CMD_DO_SET_MODE: {
                            const uint32_t m = static_cast<uint32_t>(std::llround(c.param2));
                            const bool ok = bridge.send_set_mode(m);
                            if (m == GOKAY_COPTER_MODE_RTL) {
                                ctrl_mode = SitlControlMode::AutopilotRtl;
                                pilot_override.clear();
                            } else if (m == GOKAY_COPTER_MODE_LAND) {
                                ctrl_mode = SitlControlMode::Landing;
                                land_sent = false;
                            } else if ((m == GOKAY_COPTER_MODE_GUIDED || m == GOKAY_COPTER_MODE_LOITER) &&
                                       (ctrl_mode == SitlControlMode::AutopilotRtl ||
                                        ctrl_mode == SitlControlMode::ManualTakeoff)) {
                                ctrl_mode = SitlControlMode::ManualControl;
                            } else if (m == GOKAY_COPTER_MODE_LOITER) {
                                ctrl_mode = SitlControlMode::ManualControl;
                            }
                            std::printf("\n[*] YKI KOMUTU: Mod degistirildi (custom_mode=%u)\n", m);
                            std::fflush(stdout);
                            return ok ? 0U : 4U;
                        }
                        default:
                            return 3U;
                    }
                },
                [&](const gokay_mav_manual_control_t& mc) {
                    auto apply_dz = [](float v) noexcept -> float {
                        return (std::abs(v) < 0.03f) ? 0.0f : v;
                    };
                    const float pitch_norm =
                        apply_dz(std::clamp(static_cast<float>(mc.x) / 600.0f, -1.0f, 1.0f));
                    const float roll_norm =
                        apply_dz(std::clamp(static_cast<float>(mc.y) / 600.0f, -1.0f, 1.0f));
                    const float yaw_norm =
                        apply_dz(std::clamp(static_cast<float>(mc.r) / 600.0f, -1.0f, 1.0f));

                    const bool btn_climb = (mc.buttons & 2U) != 0U;
                    const bool btn_descend = (mc.buttons & 4U) != 0U;
                    const bool btn_hover = (mc.buttons & 8U) != 0U;
                    const bool btn_slider = (mc.buttons & 16U) != 0U;

                    float thr_norm = 0.0f;
                    if (btn_hover) {
                        thr_norm = 0.0f;
                    } else if (btn_climb && !btn_descend) {
                        thr_norm = 0.85f;
                    } else if (btn_descend && !btn_climb) {
                        thr_norm = -0.85f;
                    } else if (btn_slider || mc.buttons == 0U) {
                        thr_norm = apply_dz(
                            std::clamp((static_cast<float>(mc.z) - 500.0f) / 500.0f, -1.0f, 1.0f));
                    }

                    if (ctrl_mode == SitlControlMode::ManualTakeoff) {
                        return;
                    }

                    if (ctrl_mode != SitlControlMode::AutopilotRtl &&
                        ctrl_mode != SitlControlMode::Landing &&
                        !manual_airborne && uav_alt_obs < 0.35 &&
                        (btn_climb || thr_norm > 0.15f) &&
                        (now_ns - last_liftoff_ns) >= 3'000'000'000ULL) {
                        last_liftoff_ns = now_ns;
                        const bool from_menu = (ctrl_mode == SitlControlMode::StandbyMenu);
                        manual_disarmed = false;
                        manual_takeoff_target_alt = 4.5f;
                        manual_takeoff_sent = false;
                        manual_takeoff_start_ns = now_ns;
                        last_cmd_action_ns = 0ULL;
                        ctrl_mode = SitlControlMode::ManualTakeoff;
                        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                        if (!bridge.autopilot_armed()) {
                            (void)bridge.send_arm(true, true);
                        } else {
                            (void)bridge.send_takeoff(manual_takeoff_target_alt);
                            manual_takeoff_sent = true;
                            last_cmd_action_ns = now_ns;
                        }
                        std::printf("\n[+] YKI MANUEL GAZ: Yerden GUIDED Kalkis (%.1f m) tetiklendi!\n",
                                    manual_takeoff_target_alt);
                        if (from_menu) {
                            print_telemetry_header();
                        }
                        last_print_ns = now_ns - 500'000'000ULL;
                        return;
                    }

                    const bool any_input =
                        (std::abs(pitch_norm) > 0.03f || std::abs(roll_norm) > 0.03f ||
                         std::abs(thr_norm) > 0.03f || std::abs(yaw_norm) > 0.03f ||
                         btn_climb || btn_descend || btn_hover);
                    if (ctrl_mode == SitlControlMode::StandbyMenu && any_input) {
                        start_manual_mode(now_ns);
                    }
                    if (ctrl_mode == SitlControlMode::AutopilotRtl &&
                        (std::abs(pitch_norm) > 0.25f || std::abs(roll_norm) > 0.25f ||
                         std::abs(thr_norm) > 0.25f)) {
                        ctrl_mode = SitlControlMode::ManualControl;
                        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                        std::printf("\n[*] RTL -> YKI Manuel Kontrol devralindi (GUIDED)\n");
                        std::fflush(stdout);
                    }
                    if ((manual_airborne || uav_alt_obs >= 0.45) &&
                        ctrl_mode == SitlControlMode::ManualControl &&
                        any_input && bridge.autopilot_custom_mode() != GOKAY_COPTER_MODE_GUIDED) {
                        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                    }
                    if (ctrl_mode == SitlControlMode::AutonomousMission &&
                        any_input &&
                        bridge.autopilot_custom_mode() != GOKAY_COPTER_MODE_GUIDED) {
                        (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                    }
                    const bool hold_switch =
                        (ctrl_mode == SitlControlMode::ManualControl) && !manual_disarmed;
                    pilot_climb_requested = (btn_climb || thr_norm > 0.15f);
                    pilot_override.set_stick_normalized(
                        pitch_norm, roll_norm, thr_norm, yaw_norm, hold_switch, now_ns);
                });

            if (gcs->peer_count() > prev_peer_count) {
                prev_peer_count = gcs->peer_count();
                std::printf("\n[+] YKI / Mobil Uygulama baglandi! (aktif peer=%zu)\n",
                            prev_peer_count);
                std::fflush(stdout);
            }
        }
        if (rf_bridge.is_open()) {
            (void)rf_bridge.poll_rx_commands();
            if ((seq_ctr % 25ULL) == 0ULL) {
                for (const auto& pkt : rf_bridge.generate_sim_sweep(++rf_tick)) {
                    (void)rf_bridge.send_packet(pkt);
                }
            }
        }

        // Wait for ArduPilot GPS fix >= 3 before presenting menu or starting --auto mission
        if (!arducopter_ready) {
            core->publish_watchdog_keepalive(now_ns);
            if (mav_ok) {
                send_yki_snap(MissionPhase::Idle, 0.0f, 0.0f, 0.0f);
            }
            if (mav_ok && gps.fix_type >= 3U) {
                arducopter_ready = true;
                std::printf("[+] ArduPilot SITL ve Gazebo 3B baglantisi hazir (GPS fix=%u).\n", gps.fix_type);
                if (!interactive_tty) {
                    start_autonomous_mission(now_ns);
                } else if (ctrl_mode == SitlControlMode::StandbyMenu) {
                    print_standby_menu(current_algo, current_mode, args.target_alt_m);
                    menu_shown = true;
                }
            }
            continue;
        }

        // Handle interactive terminal hotkeys
        if (interactive_tty) {
            const int key = RawTerminalGuard::poll_key();
            if (key == '0' || key == 3) {
                std::printf("\n[!] Cikis istendi. Inis/Disarm uygulanip sistem kapatiliyor...\n");
                if (uav_alt_obs > 0.45) {
                    (void)bridge.send_set_mode(GOKAY_COPTER_MODE_LAND);
                    (void)bridge.send_land();
                } else if (bridge.autopilot_armed()) {
                    (void)bridge.send_arm(false, false);
                }
                break;
            } else if (key == '1') {
                start_manual_mode(now_ns);
            } else if (key == '2') {
                start_autonomous_mission(now_ns);
            } else if (key == 'a' || key == 'A') {
                current_algo = NavAlgoChoice::WaypointTarget;
                configure_nav_route(nav, args, current_algo);
                std::printf("\n[*] Algoritma secildi: WAYPOINT + HEDEF\n");
                if (ctrl_mode == SitlControlMode::StandbyMenu) {
                    print_standby_menu(current_algo, current_mode, args.target_alt_m);
                }
            } else if (key == 'b' || key == 'B') {
                current_algo = NavAlgoChoice::Lawnmower;
                configure_nav_route(nav, args, current_algo);
                std::printf("\n[*] Algoritma secildi: LAWNMOWER ALAN TARAMA\n");
                if (ctrl_mode == SitlControlMode::StandbyMenu) {
                    print_standby_menu(current_algo, current_mode, args.target_alt_m);
                }
            } else if (key == 'c' || key == 'C') {
                current_algo = NavAlgoChoice::Spiral;
                configure_nav_route(nav, args, current_algo);
                std::printf("\n[*] Algoritma secildi: SPIRAL ALAN TARAMA\n");
                if (ctrl_mode == SitlControlMode::StandbyMenu) {
                    print_standby_menu(current_algo, current_mode, args.target_alt_m);
                }
            } else if (key == 'm' || key == 'M') {
                const ModuleMode candidate = next_module_mode(current_mode);
                const auto res = core->profile_manager().select_mode(candidate, bridge.autopilot_armed());
                if (res == ModeChangeResult::Accepted) {
                    current_mode = candidate;
                    const auto msv = to_string(current_mode);
                    std::printf("\n[*] Faydali yuk modulu guncellendi: %.*s\n",
                                static_cast<int>(msv.size()), msv.data());
                } else {
                    std::printf("\n[!] UYARI: ARMED ucus sirasinda modul degistirilemez (RejectedArmed)!\n");
                }
                if (ctrl_mode == SitlControlMode::StandbyMenu) {
                    print_standby_menu(current_algo, current_mode, args.target_alt_m);
                }
            } else if (key == 'r' || key == 'R') {
                nav.trigger_rtl();
                (void)core->mission_fsm().transition_to(MissionPhase::ReturnToHome, now_ns);
                ctrl_mode = SitlControlMode::AutonomousMission;
                std::printf("\n[!] KOMUT [R]: Acil Eve Donus (RTL) tetiklendi!\n");
            } else if (key == 'l' || key == 'L') {
                ctrl_mode = SitlControlMode::Landing;
                land_sent = false;
                std::printf("\n[!] KOMUT [L]: Inis (LAND) tetiklendi!\n");
            }
        }

        if (ctrl_mode == SitlControlMode::StandbyMenu) {
            core->publish_watchdog_keepalive(now_ns);
            send_yki_snap(MissionPhase::Idle, 0.0f, 0.0f, 0.0f);
            if (!menu_shown && interactive_tty) {
                print_standby_menu(current_algo, current_mode, args.target_alt_m);
                menu_shown = true;
            }
            continue;
        }

        if (ctrl_mode == SitlControlMode::ManualTakeoff) {
            core->publish_watchdog_keepalive(now_ns);
            if (!bridge.autopilot_armed()) {
                if (now_ns - last_cmd_action_ns >= 1'000'000'000ULL) {
                    (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                    (void)bridge.send_arm(true, true);
                    last_cmd_action_ns = now_ns;
                }
            } else if (!manual_takeoff_sent ||
                       (uav_alt_obs < 0.8 && (now_ns - last_cmd_action_ns) >= 2'500'000'000ULL)) {
                (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                (void)bridge.send_takeoff(manual_takeoff_target_alt);
                manual_takeoff_sent = true;
                last_cmd_action_ns = now_ns;
            }
            send_yki_snap(MissionPhase::Takeoff, 0.0f, 0.0f, static_cast<float>(est_vz_ned));
            const double climb_done_alt =
                std::min(1.5, 0.70 * static_cast<double>(manual_takeoff_target_alt));
            const bool takeoff_timed_out_airborne =
                (manual_takeoff_start_ns != 0ULL) &&
                ((now_ns - manual_takeoff_start_ns) >= 10'000'000'000ULL) &&
                (uav_alt_obs >= 0.45);
            if (uav_alt_obs >= climb_done_alt || takeoff_timed_out_airborne) {
                ctrl_mode = SitlControlMode::ManualControl;
                manual_disarmed = false;
                manual_airborne = true;
                pilot_override.set_stick_normalized(0.0f, 0.0f, 0.0f, 0.0f, true, now_ns);
                std::printf("[+] Manuel kalkis tamamlandi (alt=%.2f m) -> YKI kumanda hazir!\n",
                            uav_alt_obs);
                std::fflush(stdout);
            } else if (now_ns - last_print_ns >= 500'000'000ULL) {
                last_print_ns = now_ns;
                std::printf("[GOKAY-C++20] Manuel kalkis tirmanisi... alt=%.2f m | armed=%d\n",
                            uav_alt_obs, bridge.autopilot_armed() ? 1 : 0);
                std::fflush(stdout);
            }
            continue;
        }

        if (ctrl_mode == SitlControlMode::AutopilotRtl) {
            core->publish_watchdog_keepalive(now_ns);
            send_yki_snap(MissionPhase::Rtl, 0.0f, 0.0f, static_cast<float>(est_vz_ned));
            if (!bridge.autopilot_armed() && uav_alt_obs <= 0.35) {
                ctrl_mode = SitlControlMode::ManualControl;
                manual_disarmed = true;
                manual_airborne = false;
                std::printf("\n[+] RTL inis & disarm tamamlandi.\n");
                std::fflush(stdout);
            } else if (now_ns - last_print_ns >= 500'000'000ULL) {
                last_print_ns = now_ns;
                std::printf(
                    "%5.1fs | %5.2fm | [%+6.2f,%+6.2f] | %-15s | %-12s | %-17s | %-16s | %.*s\n",
                    static_cast<double>(now_ns - start_wall_ns) / 1e9,
                    uav_alt_obs,
                    uav_n_obs,
                    uav_e_obs,
                    "MANUEL [RTL]",
                    (nearest_tree_dist_m < 30.0) ? nearest_tree_name : "TEMIZ",
                    "ARDUPILOT_RTL",
                    "RTL",
                    static_cast<int>(to_string(core->profile_manager().active_mode()).size()),
                    to_string(core->profile_manager().active_mode()).data());
                std::fflush(stdout);
            }
            continue;
        }

        if (ctrl_mode == SitlControlMode::AutonomousTakeoff) {
            core->publish_watchdog_keepalive(now_ns);
            if (!bridge.autopilot_armed()) {
                if (now_ns - last_cmd_action_ns >= 1'000'000'000ULL) {
                    (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                    (void)bridge.send_arm(true, true);
                    last_cmd_action_ns = now_ns;
                }
            } else if (!takeoff_sent || (uav_alt_obs < 1.0 && (now_ns - last_cmd_action_ns) >= 3'000'000'000ULL)) {
                (void)bridge.send_set_mode(GOKAY_COPTER_MODE_GUIDED);
                (void)bridge.send_takeoff(static_cast<float>(args.target_alt_m));
                takeoff_sent = true;
                last_cmd_action_ns = now_ns;
            }
            send_yki_snap(MissionPhase::Takeoff, 0.0f, 0.0f, static_cast<float>(est_vz_ned));
            if (uav_alt_obs >= std::max(2.2, 0.75 * args.target_alt_m)) {
                ctrl_mode = SitlControlMode::AutonomousMission;
                std::printf("[GOKAY-C++20] Hedef tirmanma (%.2f m) asildi -> C++20 kapali dongu aktif!\n",
                            uav_alt_obs);
                std::fflush(stdout);
            } else if (now_ns - last_print_ns >= 500'000'000ULL) {
                last_print_ns = now_ns;
                std::printf("[GOKAY-C++20] Kalkis tirmanisi... alt=%.2f m | armed=%d\n",
                            uav_alt_obs, bridge.autopilot_armed() ? 1 : 0);
                std::fflush(stdout);
            }
            continue;
        }

        // Active FlightCore Control Loop (ManualControl OR AutonomousMission OR Landing)
        const MissionPhase phase_now = core->mission_fsm().current_phase();
        const float yaw_rad = static_cast<float>(uav_yaw_obs);

        if (ctrl_mode == SitlControlMode::ManualControl) {
            if (bridge.autopilot_armed() && !manual_disarmed && (manual_airborne || uav_alt_obs >= 0.45)) {
                if (!pilot_override.is_override_active(now_ns)) {
                    pilot_override.set_stick_normalized(0.0f, 0.0f, 0.0f, 0.0f, true, now_ns);
                }

                // Pass real altitude & throttle unless --sim-disable-ground-inhibit is explicitly requested
                const float eff_alt =
                    args.sim_disable_ground_inhibit ? static_cast<float>(std::max(uav_alt_obs, 0.65))
                                                    : static_cast<float>(uav_alt_obs);
                const float eff_thr =
                    args.sim_disable_ground_inhibit
                        ? std::max(50.0f, static_cast<float>(mot.throttle_cpct) / 100.0f)
                        : (static_cast<float>(mot.throttle_cpct) / 100.0f);
                const float cur_vx = core->last_step_result().final_cmd.vx_mps;
                const float cur_vy = core->last_step_result().final_cmd.vy_mps;
                const auto [ca_vx, ca_vy] = ca_approach_vel(cur_vx, cur_vy);

                AlgorithmCommand col_cmd = collision_avoid.evaluate(
                    lid,
                    tree_sectors.valid ? &tree_sectors : nullptr,
                    eff_alt,
                    eff_thr,
                    ca_vx,
                    ca_vy,
                    now_ns);

                AlgorithmCommand pilot_cmd = pilot_override.evaluate(now_ns);
                pilot_cmd.base_score = 65.0f;

                // Physical kinematic closing-speed limiter on pilot command
                collision_avoid.limit_velocity_toward_obstacles(
                    pilot_cmd.vx_mps, pilot_cmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);

                // Compute closing speed toward nearest obstacle for Unavoidable detection
                float v_closing_obs = 0.0f;
                if (lid.valid != 0U && lid.min_dist_mm > 0 && lid.min_dist_mm < 90000) {
                    const float nrm = std::hypot(static_cast<float>(lid.obs_x_mm),
                                                 static_cast<float>(lid.obs_y_mm));
                    if (nrm > 1.0f) {
                        v_closing_obs = (cur_vx * static_cast<float>(lid.obs_x_mm) +
                                         cur_vy * static_cast<float>(lid.obs_y_mm)) / nrm;
                    }
                }
                const float stick_delta = std::hypot(
                    pilot_cmd.vx_mps - prev_pilot_stick_vx, pilot_cmd.vy_mps - prev_pilot_stick_vy);
                const bool pilot_responded = (stick_delta > 0.25f) && (std::hypot(pilot_cmd.vx_mps, pilot_cmd.vy_mps) > 0.15f);
                prev_pilot_stick_vx = pilot_cmd.vx_mps;
                prev_pilot_stick_vy = pilot_cmd.vy_mps;

                EntrapmentSample esamp{};
                esamp.timestamp_ns = now_ns;
                esamp.north_m = static_cast<float>(uav_n_obs);
                esamp.east_m = static_cast<float>(uav_e_obs);
                esamp.ca_vx_mps = col_cmd.vx_mps;
                esamp.ca_vy_mps = col_cmd.vy_mps;
                esamp.ca_active = (col_cmd.base_score > 0.0f);
                esamp.has_obstacle = (nearest_tree_dist_m < 30.0);
                esamp.nearest_obstacle_id = nearest_tree_id;
                esamp.nearest_dist_m = static_cast<float>(nearest_tree_dist_m);
                esamp.v_closing_mps = v_closing_obs;
                esamp.pilot_responded = pilot_responded;
                entrapment_st = entrapment_det.update(esamp);

                if (entrapment_st.state == EntrapmentState::Trapped &&
                    prev_entrapment_state != EntrapmentState::Trapped) {
                    std::printf("\n[!] UYARI: ENGEL ARASINDA SIKISTI! (diag=%.2fm, avgCA=%.2fm/s, sw=%u)\n",
                                entrapment_st.window_box_diag_m,
                                entrapment_st.avg_ca_speed_mps,
                                entrapment_st.id_switches);
                    std::fflush(stdout);
                    if (gcs->is_open()) {
                        (void)gcs->send_status_text(4U, "GOKAY UYARI: ENGEL ARASINDA SIKISTI");
                    }
                    if (blackbox.is_running()) {
                        BlackboxSafetyEvent sev{};
                        sev.timestamp_ms = static_cast<double>(now_ns) * 1e-6;
                        sev.severity = "WARNING";
                        sev.event_code = "CA_ENTRAPMENT";
                        sev.description = "ENGEL ARASINDA SIKISTI (CA lokal minimum / ID salinimi)";
                        (void)blackbox.enqueue_safety_event(std::move(sev));
                    }
                }
                prev_entrapment_state = entrapment_st.state;

                // Escalation ladder when Trapped
                if (entrapment_st.state == EntrapmentState::Trapped) {
                    if (entrapment_st.action == EntrapmentAction::ControlledLand) {
                        std::printf("\n[!] SIKISMA T_trap SURESI ASILDI -> KONTROLLU LAND BASLATILIYOR!\n");
                        std::fflush(stdout);
                        ctrl_mode = SitlControlMode::Landing;
                        land_sent = false;
                    } else if (entrapment_st.action == EntrapmentAction::AdvisoryPilotLimited) {
                        // Advisory mode: let pilot steer out at capped <= 1 m/s without opposing push
                        const float pspd = std::hypot(pilot_cmd.vx_mps, pilot_cmd.vy_mps);
                        const float pmax = entrapment_det.config().advisory_pilot_max_speed_mps;
                        if (pspd > pmax && pspd > 1e-4f) {
                            pilot_cmd.vx_mps *= (pmax / pspd);
                            pilot_cmd.vy_mps *= (pmax / pspd);
                        }
                        collision_avoid.limit_velocity_toward_obstacles(
                            pilot_cmd.vx_mps, pilot_cmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                        col_cmd.base_score = 0.0f;
                    }
                }

                // Low-altitude floor cushion (prevents ground slam without locking flight)
                if (manual_airborne && uav_alt_obs <= 0.60 && pilot_cmd.vz_mps > 0.0f) {
                    pilot_cmd.vz_mps = std::min(pilot_cmd.vz_mps, 0.35f);
                }

                if (col_cmd.base_score > 0.0f) {
                    const bool critical_zone =
                        nearest_tree_dist_m <=
                        (static_cast<double>(collision_avoid.last_effective_stop_m()) + 0.25);
                    col_cmd.vz_mps = pilot_cmd.vz_mps;
                    if (critical_zone || entrapment_st.action == EntrapmentAction::AutoEscapeGap) {
                        col_cmd.braking_damping_factor = 0.0f;
                        pilot_cmd.base_score = 0.0f;
                    }
                    core->submit_raw_command(col_cmd, now_ns);
                } else {
                    col_cmd.base_score = 0.0f;
                    core->submit_raw_command(col_cmd, now_ns);
                }
                core->submit_raw_command(pilot_cmd, now_ns);
            } else {
                // Ground/idle: inhibit CA and reset entrapment history cleanly
                collision_avoid.reset();
                entrapment_det.reset();
                entrapment_st = EntrapmentStatus{};
                prev_entrapment_state = EntrapmentState::Clear;
            }
            MissionInputs minp_man{};
            minp_man.is_armed = bridge.autopilot_armed();
            minp_man.watchdog_ok = true;
            minp_man.sensors_healthy = true;
            minp_man.geofence_ok = true;
            minp_man.target_verified = false;
            minp_man.waypoints_completed = false;
            core->set_mission_inputs(minp_man);

            if (core->mission_fsm().current_phase() == MissionPhase::EmergencyHold &&
                bridge.pixhawk_connected() && sd_ctx.watchdog_tripped == 0U) {
                (void)core->mission_fsm().transition_to(
                    bridge.autopilot_armed() ? MissionPhase::CruiseToTarget : MissionPhase::Idle,
                    now_ns);
            }
        } else {
            CameraFrame frame{};
            frame.frame_id = seq_ctr;
            frame.capture_ts_ns = now_ns;
            frame.width = 640;
            frame.height = 480;
            frame.channels = 3;
            const auto vres = vision_runner.process_frame(
                frame, static_cast<float>(std::max(0.2, uav_alt_obs)), 0.02f, now_ns);

            const bool gcs_override_now =
                (ctrl_mode == SitlControlMode::AutonomousMission) &&
                pilot_override.is_override_active(now_ns);
            if (!nav_overridden_by_gcs && gcs_override_now) {
                nav_overridden_by_gcs = true;
                std::printf(
                    "\n[!] HARICI YKI KONTROLU DEVRALDI (OTONOM NAV DURAKLATILDI -> 2000 ms komut kesilirse kaldigi yerden devam)\n");
                std::fflush(stdout);
            } else if (nav_overridden_by_gcs && !gcs_override_now) {
                nav_overridden_by_gcs = false;
                nav.replan_from_position(static_cast<float>(uav_n_obs), static_cast<float>(uav_e_obs));
                if (nav.has_current_waypoint()) {
                    const auto wp = nav.current_waypoint();
                    std::printf(
                        "\n[+] YKI 2000 ms KESINTI -> OTONOM NAV KALDIGI YERDEN DEVAM: pos=(%.1f, %.1f) -> WP#%zu (%.1f, %.1f)\n",
                        uav_n_obs, uav_e_obs, nav.current_index(), wp.north_m, wp.east_m);
                } else {
                    std::printf(
                        "\n[+] YKI 2000 ms KESINTI -> KONUMDA ROTA TAMAMLANDI: pos=(%.1f, %.1f)\n",
                        uav_n_obs, uav_e_obs);
                }
                std::fflush(stdout);
            }

            // Evaluate 3D Tree Collision Avoidance FIRST using observed body velocity so
            // last_effective_stop_m() updates before speed-limiting pcmd/ncmd/lcmd.
            const auto [auto_ca_vx, auto_ca_vy] = ca_approach_vel(
                core->last_step_result().final_cmd.vx_mps,
                core->last_step_result().final_cmd.vy_mps);
            const auto col_cmd = collision_avoid.evaluate(
                lid,
                tree_sectors.valid ? &tree_sectors : nullptr,
                static_cast<float>(uav_alt_obs),
                static_cast<float>(mot.throttle_cpct) / 100.0f,
                auto_ca_vx,
                auto_ca_vy,
                now_ns);
            if (col_cmd.base_score > 0.0f) {
                core->submit_raw_command(col_cmd, now_ns);
            }

            if (gcs_override_now) {
                override_resume_ms_obs = pilot_override.remaining_timeout_ms(now_ns);
                auto pcmd = pilot_override.evaluate(now_ns);
                collision_avoid.limit_velocity_toward_obstacles(
                    pcmd.vx_mps, pcmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                core->submit_raw_command(pcmd, now_ns);
            } else {
                override_resume_ms_obs = 0ULL;
            }

            bool req_act = false;
            if (gcs_override_now) {
                // While external YKI commands are active (or within 2000 ms grace hold),
                // keep NAV/Landing paused so autonomous guidance does not fight the pilot.
            } else if (phase_now == MissionPhase::ReturnToHome || phase_now == MissionPhase::Rtl) {
                nav.trigger_rtl();
                auto ncmd = nav.evaluate(static_cast<float>(uav_n_obs),
                                         static_cast<float>(uav_e_obs),
                                         static_cast<float>(uav_alt_obs),
                                         yaw_rad,
                                         now_ns);
                collision_avoid.limit_velocity_toward_obstacles(
                    ncmd.vx_mps, ncmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                core->submit_raw_command(ncmd, now_ns);
            } else if (phase_now == MissionPhase::PrecisionLanding || ctrl_mode == SitlControlMode::Landing) {
                AlgorithmCommand hold{};
                hold.timestamp_ns = now_ns;
                hold.source = AlgorithmSourceId::AutonomousNav;
                hold.base_score = 50.0f;
                hold.vz_mps = 0.5f;
                collision_avoid.limit_velocity_toward_obstacles(
                    hold.vx_mps, hold.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                core->submit_raw_command(hold, now_ns);
            } else if (vres.verification.is_locked &&
                       (phase_now == MissionPhase::DescendAndAlign || phase_now == kPayloadExecutePhase)) {
                auto lcmd = landing.evaluate(
                    vres.shm_slot, static_cast<float>(uav_alt_obs), 0.02f,
                    current_mode, &core->profile_manager(), now_ns);
                if (lcmd.request_payload_actuate && phase_now == kPayloadExecutePhase) {
                    req_act = true;
                    payload_confirmed = true;
                }
                collision_avoid.limit_velocity_toward_obstacles(
                    lcmd.vx_mps, lcmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                core->submit_raw_command(lcmd, now_ns);
            } else {
                auto ncmd = nav.evaluate(static_cast<float>(uav_n_obs),
                                         static_cast<float>(uav_e_obs),
                                         static_cast<float>(uav_alt_obs),
                                         yaw_rad,
                                         now_ns);
                collision_avoid.limit_velocity_toward_obstacles(
                    ncmd.vx_mps, ncmd.vy_mps, lid, tree_sectors.valid ? &tree_sectors : nullptr);
                core->submit_raw_command(ncmd, now_ns);
            }

            MissionInputs minp{};
            minp.is_armed = bridge.autopilot_armed();
            minp.watchdog_ok = true;
            minp.sensors_healthy = true;
            minp.geofence_ok = true;
            minp.target_verified = vres.verification.is_locked;
            minp.waypoints_completed = nav.is_route_complete();
            minp.actuation_commanded = req_act;
            minp.payload_execution_confirmed = payload_confirmed;
            minp.requested_actuator_mask = core->profile_manager().active_profile().allowed_actuator_mask();
            core->set_mission_inputs(minp);
        }

        const FlightCoreStepResult fstep = core->step(now_ns);
        const double dist_home = std::hypot(uav_n_obs, uav_e_obs);

        if (ctrl_mode == SitlControlMode::AutonomousMission &&
            (fstep.phase == MissionPhase::PrecisionLanding ||
             ((fstep.phase == MissionPhase::ReturnToHome || fstep.phase == MissionPhase::Rtl) &&
              dist_home <= 1.5))) {
            ctrl_mode = SitlControlMode::Landing;
            land_sent = false;
        }

        if (ctrl_mode == SitlControlMode::Landing) {
            if (!land_sent) {
                (void)bridge.send_set_mode(GOKAY_COPTER_MODE_LAND);
                (void)bridge.send_land();
                land_sent = true;
                std::printf("\n[+] Eve ulasildi (mesafe=%.2f m) -> ArduPilot LAND komutu gonderildi!\n", dist_home);
                std::fflush(stdout);
            }
            if (uav_alt_obs <= 0.35 && !bridge.autopilot_armed()) {
                mission_completed_once = true;
                std::printf("\n[+] GOREV TAMAMLANDI: Inis & Disarm basarili (payload_confirmed=%d).\n",
                            payload_confirmed ? 1 : 0);
                if (!interactive_tty) {
                    break;
                }
                ctrl_mode = SitlControlMode::StandbyMenu;
                print_standby_menu(current_algo, current_mode, args.target_alt_m);
                menu_shown = true;
                continue;
            }
        } else if (ctrl_mode == SitlControlMode::ManualControl &&
                   (!bridge.autopilot_armed() || manual_disarmed || (!manual_airborne && uav_alt_obs < 0.35))) {
            // Parked/idle in Manual mode: skip velocity TX so ArduCopter stays disarmed or idles cleanly
        } else {
            bridge.step(now_ns);
        }

        const MissionPhase telemetry_phase =
            (ctrl_mode == SitlControlMode::ManualControl)
                ? ((!bridge.autopilot_armed() || !manual_airborne)
                       ? MissionPhase::Idle
                       : MissionPhase::CruiseToTarget)
                : fstep.phase;
        ControlAuthority active_authority = ControlAuthority::AutonomousNav;
        if (fstep.final_cmd.watchdog_tripped != 0U || fstep.phase == MissionPhase::EmergencyHold) {
            active_authority = ControlAuthority::SafetyFailsafe;
        } else if (entrapment_st.state == EntrapmentState::Trapped ||
                   entrapment_st.state == EntrapmentState::Unavoidable) {
            active_authority = ControlAuthority::CollisionAvoidance;
        } else if (static_cast<AlgorithmSourceId>(fstep.final_cmd.dominant_source_id) ==
                   AlgorithmSourceId::CollisionAvoidance) {
            active_authority = ControlAuthority::CollisionAvoidance;
        } else if (nav_overridden_by_gcs) {
            active_authority = ControlAuthority::ExternalGcsOverride;
        } else if (ctrl_mode == SitlControlMode::ManualControl) {
            active_authority = ControlAuthority::ManualMode;
        }
        send_yki_snap(
            telemetry_phase,
            fstep.final_cmd.vx_mps,
            fstep.final_cmd.vy_mps,
            fstep.final_cmd.vz_mps,
            active_authority,
            static_cast<uint16_t>(std::min<uint64_t>(override_resume_ms_obs, 65535ULL)));

        if ((seq_ctr % 10ULL) == 0ULL && blackbox.is_running()) {
            const auto dom_sv = to_string(static_cast<AlgorithmSourceId>(fstep.final_cmd.dominant_source_id));
            BlackboxDecisionAudit aud{};
            aud.timestamp_ms = static_cast<double>(now_ns) * 1e-6;
            aud.mission_phase = std::string(fsm_phase_name(telemetry_phase));
            aud.dominant_source = std::string(dom_sv);
            aud.final_vx_mps = fstep.final_cmd.vx_mps;
            aud.final_vy_mps = fstep.final_cmd.vy_mps;
            aud.final_vz_mps = fstep.final_cmd.vz_mps;
            aud.payload_actuate_approved = (fstep.final_cmd.payload_act_approved != 0U);
            aud.safety_action = (fstep.final_cmd.watchdog_tripped != 0U) ? "EMERGENCY_HOLD" : "ALLOW";
            aud.altitude_agl_m = uav_alt_obs;
            aud.north_m = uav_n_obs;
            aud.east_m = uav_e_obs;
            aud.obstacle_dist_m = nearest_tree_dist_m;
            aud.battery_v = static_cast<double>(eff_bat_v);
            (void)blackbox.enqueue_decision_audit(std::move(aud));
        }

        if (now_ns - last_print_ns >= 350'000'000ULL) {
            last_print_ns = now_ns;
            std::string_view phase_sv = fsm_phase_name(fstep.phase);
            if (entrapment_st.state == EntrapmentState::Trapped) {
                phase_sv = "CA_TRAPPED";
            } else if (entrapment_st.state == EntrapmentState::Unavoidable) {
                phase_sv = "CA_UNAVOIDABLE";
            } else if (ctrl_mode == SitlControlMode::ManualControl) {
                phase_sv = !bridge.autopilot_armed()
                               ? "MANUAL_IDLE"
                               : (manual_airborne ? "MANUAL_FLIGHT" : "MANUAL_GROUND");
            }
            const auto dom_sv = to_string(static_cast<AlgorithmSourceId>(fstep.final_cmd.dominant_source_id));
            const auto mod_sv = to_string(core->profile_manager().active_mode());
            char mode_tag_buf[24]{};
            const char* mode_tag = nullptr;
            if (ctrl_mode == SitlControlMode::ManualControl) {
                mode_tag = bridge.autopilot_armed() ? "MANUEL [ARMED]" : "MANUEL [DISARM]";
            } else if (nav_overridden_by_gcs) {
                std::snprintf(mode_tag_buf, sizeof(mode_tag_buf), "EXT-YKI %.1fs",
                              static_cast<double>(override_resume_ms_obs) / 1000.0);
                mode_tag = mode_tag_buf;
            } else {
                mode_tag = algo_label(current_algo);
            }
            char tree_buf[24]{};
            if (nearest_tree_dist_m < 30.0) {
                std::snprintf(tree_buf, sizeof(tree_buf), "%s %.1fm", nearest_tree_name, nearest_tree_dist_m);
            } else {
                std::snprintf(tree_buf, sizeof(tree_buf), "TEMIZ");
            }
            char bat_buf[24]{};
            std::snprintf(bat_buf,
                          sizeof(bat_buf),
                          "%s%.1fV",
                          bat_is_live ? "LIVE:" : "SIM:",
                          eff_bat_v);
            std::printf(
                "%5.1fs | %5.2fm | [%+6.2f,%+6.2f] | %-15s | %-12s | %-17.*s | %-16.*s | %-5.*s | %-12s\n",
                static_cast<double>(now_ns - start_wall_ns) / 1e9,
                uav_alt_obs,
                uav_n_obs,
                uav_e_obs,
                mode_tag,
                tree_buf,
                static_cast<int>(dom_sv.size()), dom_sv.data(),
                static_cast<int>(phase_sv.size()), phase_sv.data(),
                static_cast<int>(mod_sv.size()), mod_sv.data(),
                bat_buf);
            std::fflush(stdout);
        }
    }

    raw_tty.restore();
    if (blackbox.is_running()) {
        (void)blackbox.flush(2000U);
        const auto st = blackbox.stats();
        blackbox.stop();
        std::printf("\n[+] SQLite Kara Kutu kaydedildi: %s (satir=%llu)\n",
                    args.db_path.c_str(), static_cast<unsigned long long>(st.written_rows));
    }
    rf_bridge.close();
    gcs->close();
    bridge.close(false);
    vision_runner.close_shm(false);
    gokay_safetyd_shutdown(&sd_ctx, 1);
    if (core) {
        core->close(false);
    }
    gps_w.close(true);
    rad_w.close(true);
    mot_w.close(true);
    lid_w.close(true);
    hb_fc_w.close(true);
    hb_sd_w.close(true);
    cleanup_gz_shm();

    std::printf("[GOKAY-C++20] Kapatildi (payload_confirmed=%d, mission_done=%d, alt=%.2f m).\n",
                payload_confirmed ? 1 : 0,
                mission_completed_once ? 1 : 0,
                uav_alt_obs);
    return 0;
}
