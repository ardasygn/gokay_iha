#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/flight_core.hpp"
#include "gokay/launcher.hpp"

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdlib>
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

struct FlightCoreCliArgs {
    double rate_hz{gokay::config::kFlightTargetHz};
    gokay::ModuleMode mode{gokay::ModuleMode::Mode1};
    bool standby_5hz{false};
    bool require_safetyd{true};
    bool require_mavlink{true};
    bool apply_rt{true};
    bool self_check{false};
    std::string shm_prefix{};
};

gokay::ModuleMode parse_mode(std::string_view sv) {
    if (sv == "mode2" || sv == "MODE2" || sv == "2") {
        return gokay::ModuleMode::Mode2;
    }
    if (sv == "mode3" || sv == "MODE3" || sv == "3") {
        return gokay::ModuleMode::Mode3;
    }
    if (sv == "none" || sv == "NONE" || sv == "0") {
        return gokay::ModuleMode::None;
    }
    return gokay::ModuleMode::Mode1;
}

gokay::FlightCoreShmConfig make_shm_config(const std::string& prefix) {
    gokay::FlightCoreShmConfig cfg{};
    if (!prefix.empty()) {
        std::string p = (prefix.front() == '/') ? prefix : ("/" + prefix);
        cfg.shm_safety_state = p + "safety_state";
        cfg.shm_safety_status = p + "safety_status";
        cfg.shm_final_cmd = p + "final_cmd";
        cfg.shm_sensor_gps = p + "sns_gps";
        cfg.shm_sensor_radar = p + "sns_radar";
        cfg.shm_sensor_motors = p + "sns_motors";
        cfg.shm_sensor_lidar = p + "sns_lidar";
        cfg.shm_vision_target = p + "vision_target";
        cfg.shm_module_id = p + "module_id";
        cfg.shm_mavlink_hb = p + "mavlink_hb";
        cfg.shm_battery_status = p + "sns_battery";
    }
    return cfg;
}

void print_usage() {
    std::cout << "Usage: gokay_flight_core [OPTIONS]\n"
              << "  --rate-hz HZ            Control loop rate in [50..100] Hz (default: 50)\n"
              << "  --mode MODE             Initial payload profile: none|mode1|mode2|mode3\n"
              << "  --standby-5hz           Start in 5 Hz standby mode with interim keepalives\n"
              << "  --no-require-safetyd    Bench flag: allow step without active safetyd link\n"
              << "  --no-require-mavlink    Bench flag: allow step without active mavlink link\n"
              << "  --shm-prefix PREFIX     Override POSIX SHM channel prefix\n"
              << "  --no-rt                 Skip Core 3 SCHED_FIFO 60 / mlockall hardening\n"
              << "  --self-check            Run non-destructive FlightCore & SHM self-check\n"
              << "  -h, --help              Show this help\n";
}

void report_rt_status(bool apply_rt) {
    bool rt_applied = false;
    if (apply_rt) {
        rt_applied = gokay::apply_flight_core_rt_hardening(3, 60);
    }
    const auto aff = gokay::query_process_affinity(0);
    std::cout << "gokay_flight_core: RT hardening (Core 3, SCHED_FIFO 60, mlockall+64KB_stack)="
              << (!apply_rt ? "SKIPPED" : (rt_applied ? "APPLIED" : "DEGRADED_UNPRIVILEGED"))
              << " active_affinity=[";
    for (std::size_t i = 0U; i < aff.size(); ++i) {
        if (i > 0U) {
            std::cout << ",";
        }
        std::cout << aff[i];
    }
    std::cout << "]\n";
}

int run_self_check(const FlightCoreCliArgs& args) {
    gokay::FlightCoreConfig cfg{};
    cfg.standby_5hz = args.standby_5hz;
    cfg.require_safetyd_link = true;
    cfg.require_mavlink_link = true;

    gokay::FlightCore core(cfg);
    if (core.profile_manager().select_mode(args.mode, false) != gokay::ModeChangeResult::Accepted) {
        std::cerr << "gokay_flight_core --self-check FAILED: module profile selection rejected\n";
        return 1;
    }

    const std::string sc_prefix =
        "/gokay_fc_sc_" + std::to_string(static_cast<long>(::getpid())) + "_";
    const auto shm_cfg = make_shm_config(sc_prefix);
    if (!core.open_shm(shm_cfg)) {
        std::cerr << "gokay_flight_core --self-check FAILED: open_shm() failed\n";
        return 1;
    }

    const uint64_t now_ns = gokay::monotonic_now_ns();
    core.publish_watchdog_keepalive(now_ns);
    const auto step_res = core.step(now_ns + 20'000'000ULL);
    core.close(true);

    const auto aff = gokay::query_process_affinity(0);
    std::cout << "gokay_flight_core --self-check OK (rate_hz=" << args.rate_hz
              << ", phase=" << gokay::fsm_phase_name(step_res.phase)
              << ", safetyd_link=" << (step_res.safetyd_link_ok ? 1 : 0)
              << ", mavlink_link=" << (step_res.mavlink_link_ok ? 1 : 0)
              << ", affinity_cores=" << aff.size() << ")\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    FlightCoreCliArgs args{};

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--rate-hz" && (i + 1) < argc) {
            args.rate_hz = std::strtod(argv[++i], nullptr);
        } else if (arg == "--mode" && (i + 1) < argc) {
            args.mode = parse_mode(argv[++i]);
        } else if (arg == "--standby-5hz") {
            args.standby_5hz = true;
        } else if (arg == "--no-require-safetyd") {
            args.require_safetyd = false;
        } else if (arg == "--no-require-mavlink") {
            args.require_mavlink = false;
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
            std::cerr << "gokay_flight_core: unknown argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    args.rate_hz = std::clamp(
        args.rate_hz, gokay::config::kFlightMinTargetHz, gokay::config::kFlightMaxTargetHz);

    if (args.self_check) {
        return run_self_check(args);
    }

    install_signal_handlers();
    report_rt_status(args.apply_rt);

    gokay::FlightCoreConfig cfg{};
    cfg.standby_5hz = args.standby_5hz;
    cfg.require_safetyd_link = args.require_safetyd;
    cfg.require_mavlink_link = args.require_mavlink;

    gokay::FlightCore core(cfg);
    if (core.profile_manager().select_mode(args.mode, false) != gokay::ModeChangeResult::Accepted) {
        std::cerr << "gokay_flight_core: failed to select initial module mode\n";
        return 1;
    }

    const auto shm_cfg = make_shm_config(args.shm_prefix);
    if (!core.open_shm(shm_cfg)) {
        std::cerr << "gokay_flight_core: failed to open POSIX SHM channels\n";
        return 1;
    }

    std::cout << "gokay_flight_core: running " << args.rate_hz
              << " Hz control loop (standby_5hz=" << (args.standby_5hz ? 1 : 0)
              << ", require_safetyd=" << (args.require_safetyd ? 1 : 0)
              << ", require_mavlink=" << (args.require_mavlink ? 1 : 0) << ")\n"
              << std::flush;

    gokay::FixedRateTimer loop_timer(args.rate_hz);
    uint64_t step_count = 0ULL;
    uint64_t max_step_us = 0ULL;
    uint64_t last_step_ns = 0ULL;
    uint64_t last_log_ns = gokay::monotonic_now_ns();

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        (void)loop_timer.wait_next();
        const uint64_t t0 = gokay::monotonic_now_ns();

        if (core.is_standby_5hz() && (t0 - last_step_ns) < 200'000'000ULL) {
            core.publish_watchdog_keepalive(t0);
        } else {
            const auto res = core.step(t0);
            last_step_ns = t0;
            ++step_count;
            const uint64_t dt_us = (gokay::monotonic_now_ns() - t0) / 1000ULL;
            if (dt_us > max_step_us) {
                max_step_us = dt_us;
            }
            if (t0 - last_log_ns >= 5'000'000'000ULL) {
                last_log_ns = t0;
                std::cout << "gokay_flight_core: phase=" << gokay::fsm_phase_name(res.phase)
                          << " safetyd=" << (res.safetyd_link_ok ? 1 : 0)
                          << " mavlink=" << (res.mavlink_link_ok ? 1 : 0)
                          << " bundle=" << (res.synced_bundle_ok ? 1 : 0)
                          << " vision=" << (res.vision_available ? 1 : 0)
                          << " steps=" << step_count << " max_step_us=" << max_step_us
                          << " missed=" << loop_timer.missed_deadlines() << "\n"
                          << std::flush;
            }
        }
    }

    std::cout << "gokay_flight_core: shutting down cleanly (steps=" << step_count
              << ", max_step_us=" << max_step_us
              << ", missed_deadlines=" << loop_timer.missed_deadlines() << ")\n";
    core.close(false);
    return 0;
}
