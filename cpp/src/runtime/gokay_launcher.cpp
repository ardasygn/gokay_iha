#include "gokay/launcher.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

namespace {
std::atomic<bool> g_stop_requested{false};

void handle_signal(int) {
    g_stop_requested.store(true, std::memory_order_release);
}
}  // namespace

int main(int argc, char** argv) {
    std::string bin_dir = "/opt/gokay/bin";
    std::string run_dir = "/run/gokay";
    std::string shm_prefix = "gokay_";
    bool verify_plan_only = false;
    bool dry_run = false;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--bin-dir" && (i + 1) < argc) {
            bin_dir = argv[++i];
        } else if (arg == "--run-dir" && (i + 1) < argc) {
            run_dir = argv[++i];
        } else if (arg == "--shm-prefix" && (i + 1) < argc) {
            shm_prefix = argv[++i];
        } else if (arg == "--verify-plan") {
            verify_plan_only = true;
        } else if (arg == "--dry-run") {
            dry_run = true;
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: gokay_launcher [--bin-dir DIR] [--run-dir DIR] "
                      << "[--shm-prefix PREFIX] [--verify-plan] [--dry-run]\n";
            return 0;
        }
    }

    const auto plan = gokay::default_rpi4_process_plan(bin_dir);
    std::string err;
    if (!gokay::validate_process_plan_hierarchy(plan, &err)) {
        std::cerr << "gokay_launcher: invalid process plan: " << err << "\n";
        return 2;
    }

    if (verify_plan_only || dry_run) {
        std::cout << "gokay_launcher: verified Core 0/1-2/3 native plan (" << plan.size()
                  << " processes, 0 Python)\n";
        for (const auto& sp : plan) {
            std::cout << "  - " << sp.name << " cores=[";
            for (std::size_t k = 0U; k < sp.cpu_cores.size(); ++k) {
                if (k > 0U) {
                    std::cout << ",";
                }
                std::cout << sp.cpu_cores[k];
            }
            std::cout << "] policy=" << (sp.use_sched_fifo ? "SCHED_FIFO" : "SCHED_OTHER")
                      << " prio=" << sp.fifo_priority << " bin=" << sp.binary_path << "\n";
        }
        return 0;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    gokay::ProcessLauncher launcher;
    if (!launcher.run_preinit(shm_prefix, run_dir)) {
        std::cerr << "gokay_launcher: preinit failed for run_dir '" << run_dir << "'\n";
        return 1;
    }

    if (!launcher.launch_all(plan)) {
        std::cerr << "gokay_launcher: failed to launch native process plan: "
                  << launcher.last_error() << "\n";
        launcher.stop_all(1000U);
        return 1;
    }

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        if (launcher.running_count() == 0U) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    launcher.stop_all(1000U);
    return 0;
}
