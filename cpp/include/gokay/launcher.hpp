#pragma once

#include "gokay/preinit.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace gokay {

struct ProcessSpec {
    std::string name{};
    std::string binary_path{};
    std::vector<std::string> args{};
    std::vector<int> cpu_cores{};
    bool use_sched_fifo{false};
    int fifo_priority{0};
    bool critical{true};
    uint32_t startup_delay_ms{40U};
};

struct SchedulingApplyResult {
    bool affinity_ok{false};
    bool scheduler_ok{false};
    bool permission_denied{false};
    int last_errno{0};
};

struct ManagedProcess {
    ProcessSpec spec{};
    int pid{-1};
    bool running{false};
    int exit_code{-1};
    int term_signal{0};
    int exec_errno{0};
    uint32_t restart_count{0U};
    bool exited_cleanly{false};
    SchedulingApplyResult sched_result{};
};

/**
 * Returns the canonical Raspberry Pi 4 native process plan (Issue #15):
 *   Core 3 (RT): gokay_safetyd (FIFO 80) > gokay_pixhawk_mavlink (FIFO 65) > gokay_flight_core (FIFO 60)
 *   Core 1-2:    gokay_vision_proc (SCHED_OTHER)
 *   Core 0:      gokay_camd, gokay_core0_services (SCHED_OTHER)
 *   Zero Python flight processes.
 */
[[nodiscard]] std::vector<ProcessSpec> default_rpi4_process_plan(
    const std::string& bin_dir = "/opt/gokay/bin");

/**
 * Validates Core 0/1-2/3 affinity isolation, strict RT priority hierarchy
 * (80 > 65 > 60 > 0), and zero Python invocation on target runtime.
 */
[[nodiscard]] bool validate_process_plan_hierarchy(const std::vector<ProcessSpec>& specs,
                                                   std::string* err_out = nullptr);

/** Applies Linux sched_setaffinity and optional SCHED_FIFO priority (graceful EPERM handling). */
SchedulingApplyResult apply_process_affinity_and_scheduler(int pid,
                                                           const std::vector<int>& cores,
                                                           bool use_fifo,
                                                           int fifo_prio) noexcept;

/** Returns the set of CPU cores currently bound to `pid` via sched_getaffinity. */
[[nodiscard]] std::vector<int> query_process_affinity(int pid) noexcept;

/**
 * Native C++20 Multi-Process Supervisor & Launcher (Issue #15).
 * Runs gokay_preinit cleanup, forks pinned native binaries without any Python
 * flight runtime, and performs reverse-order graceful SIGTERM -> SIGKILL shutdown.
 */
class ProcessLauncher {
public:
    ProcessLauncher() = default;
    ~ProcessLauncher();

    ProcessLauncher(const ProcessLauncher&) = delete;
    ProcessLauncher& operator=(const ProcessLauncher&) = delete;

    bool run_preinit(std::string_view shm_prefix = "gokay_",
                     std::string_view run_dir = "/run/gokay");

    bool launch_all(const std::vector<ProcessSpec>& specs);
    void poll_children() noexcept;
    void stop_all(uint32_t grace_ms = 1000U) noexcept;

    [[nodiscard]] std::size_t running_count() noexcept;
    [[nodiscard]] const std::vector<ManagedProcess>& processes() const noexcept { return procs_; }
    [[nodiscard]] const PreinitReport& last_preinit_report() const noexcept {
        return last_preinit_;
    }
    [[nodiscard]] const std::string& last_error() const noexcept { return last_error_; }

private:
    PreinitReport last_preinit_{};
    std::vector<ManagedProcess> procs_{};
    std::string last_error_{};
};

}  // namespace gokay
