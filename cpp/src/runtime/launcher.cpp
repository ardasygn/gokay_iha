#include "gokay/launcher.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <sstream>
#include <thread>

#ifdef __unix__
#include <sched.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace gokay {
namespace {

bool contains_python_ref(const std::string& s) {
    std::string lower = s;
    for (char& ch : lower) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (lower.find("python") != std::string::npos) {
        return true;
    }
    if (lower.size() >= 3U && lower.compare(lower.size() - 3U, 3U, ".py") == 0) {
        return true;
    }
    return false;
}

}  // namespace

std::vector<ProcessSpec> default_rpi4_process_plan(const std::string& bin_dir) {
    const auto join_bin = [&](const std::string& name) {
        if (bin_dir.empty()) {
            return name;
        }
        if (bin_dir.back() == '/') {
            return bin_dir + name;
        }
        return bin_dir + "/" + name;
    };

    return {
        ProcessSpec{
            "gokay_safetyd",
            join_bin("gokay_safetyd"),
            {},
            {3},
            true,
            80,
            true,
            60U,
        },
        ProcessSpec{
            "gokay_pixhawk_mavlink",
            join_bin("gokay_pixhawk_mavlink"),
            {},
            {3},
            true,
            65,
            true,
            40U,
        },
        ProcessSpec{
            "gokay_flight_core",
            join_bin("gokay_flight_core"),
            {},
            {3},
            true,
            60,
            true,
            40U,
        },
        ProcessSpec{
            "gokay_vision_proc",
            join_bin("gokay_vision_proc"),
            {},
            {1, 2},
            false,
            0,
            false,
            20U,
        },
        ProcessSpec{
            "gokay_camd",
            join_bin("gokay_camd"),
            {},
            {0},
            false,
            0,
            false,
            20U,
        },
        ProcessSpec{
            "gokay_core0_services",
            join_bin("gokay_core0_services"),
            {},
            {0},
            false,
            0,
            false,
            20U,
        },
    };
}

bool validate_process_plan_hierarchy(const std::vector<ProcessSpec>& specs,
                                     std::string* err_out) {
    auto fail = [&](const std::string& msg) {
        if (err_out != nullptr) {
            *err_out = msg;
        }
        return false;
    };

    if (specs.empty()) {
        return fail("Process plan is empty");
    }

    int safetyd_prio = -1;
    int mavlink_prio = -1;
    int flight_prio = -1;
    bool has_vision_core12 = false;
    bool has_core0 = false;

    for (const auto& sp : specs) {
        if (sp.name.empty() || sp.binary_path.empty()) {
            return fail("ProcessSpec missing name or binary_path");
        }
        if (contains_python_ref(sp.name) || contains_python_ref(sp.binary_path)) {
            return fail("Python binary prohibited in native RPi 4 process plan: " + sp.name);
        }
        for (const auto& a : sp.args) {
            if (contains_python_ref(a)) {
                return fail("Python script argument prohibited in native RPi 4 process plan");
            }
        }
        if (sp.cpu_cores.empty()) {
            return fail("ProcessSpec missing CPU affinity cores: " + sp.name);
        }
        for (int c : sp.cpu_cores) {
            if (c < 0 || c > 3) {
                return fail("CPU core index out of RPi 4 [0..3] range for: " + sp.name);
            }
        }

        const bool core3_only = (sp.cpu_cores.size() == 1U && sp.cpu_cores[0] == 3);
        const bool uses_core3 =
            std::find(sp.cpu_cores.begin(), sp.cpu_cores.end(), 3) != sp.cpu_cores.end();

        if (sp.name == "gokay_safetyd") {
            if (!core3_only || !sp.use_sched_fifo) {
                return fail("gokay_safetyd must use SCHED_FIFO on Core 3");
            }
            safetyd_prio = sp.fifo_priority;
        } else if (sp.name == "gokay_pixhawk_mavlink") {
            if (!core3_only || !sp.use_sched_fifo) {
                return fail("gokay_pixhawk_mavlink must use SCHED_FIFO on Core 3");
            }
            mavlink_prio = sp.fifo_priority;
        } else if (sp.name == "gokay_flight_core") {
            if (!core3_only || !sp.use_sched_fifo) {
                return fail("gokay_flight_core must use SCHED_FIFO on Core 3");
            }
            flight_prio = sp.fifo_priority;
        } else {
            if (uses_core3 || sp.use_sched_fifo) {
                return fail("Non-RT service cannot run on isolated Core 3 or hold SCHED_FIFO: " +
                            sp.name);
            }
            if (sp.cpu_cores == std::vector<int>{1, 2}) {
                has_vision_core12 = true;
            }
            if (sp.cpu_cores == std::vector<int>{0}) {
                has_core0 = true;
            }
        }
    }

    if (safetyd_prio < 0 || mavlink_prio < 0 || flight_prio < 0) {
        return fail("Missing required Core 3 RT processes (safetyd/mavlink/flight_core)");
    }
    if (!(safetyd_prio > mavlink_prio && mavlink_prio > flight_prio && flight_prio > 0)) {
        std::ostringstream oss;
        oss << "Invalid SCHED_FIFO priority hierarchy (require safetyd > mavlink > flight_core > 0, got "
            << safetyd_prio << ", " << mavlink_prio << ", " << flight_prio << ")";
        return fail(oss.str());
    }
    if (!has_vision_core12 || !has_core0) {
        return fail("Plan must map vision to Core 1-2 and support services to Core 0");
    }

    if (err_out != nullptr) {
        err_out->clear();
    }
    return true;
}

SchedulingApplyResult apply_process_affinity_and_scheduler(int pid,
                                                           const std::vector<int>& cores,
                                                           bool use_fifo,
                                                           int fifo_prio) noexcept {
    SchedulingApplyResult res{};
#ifdef __linux__
    const pid_t target_pid = (pid <= 0) ? 0 : static_cast<pid_t>(pid);
    long nprocs = ::sysconf(_SC_NPROCESSORS_ONLN);
    if (nprocs < 1L) {
        nprocs = 1L;
    }

    if (!cores.empty()) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        for (int core : cores) {
            if (core >= 0) {
                const int clamped = static_cast<int>(core % nprocs);
                CPU_SET(clamped, &cpuset);
            }
        }
        if (::sched_setaffinity(target_pid, sizeof(cpuset), &cpuset) == 0) {
            res.affinity_ok = true;
        } else {
            res.last_errno = errno;
            if (errno == EPERM || errno == EACCES) {
                res.permission_denied = true;
            }
        }
    }

    if (use_fifo) {
        struct sched_param sp{};
        sp.sched_priority = fifo_prio;
        if (::sched_setscheduler(target_pid, SCHED_FIFO, &sp) == 0) {
            res.scheduler_ok = true;
        } else {
            res.last_errno = errno;
            if (errno == EPERM || errno == EACCES) {
                res.permission_denied = true;
            }
        }
    } else {
        res.scheduler_ok = true;
    }
#else
    (void)pid;
    (void)cores;
    (void)use_fifo;
    (void)fifo_prio;
#endif
    return res;
}

std::vector<int> query_process_affinity(int pid) noexcept {
    std::vector<int> out;
#ifdef __linux__
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    const pid_t target_pid = (pid <= 0) ? 0 : static_cast<pid_t>(pid);
    if (::sched_getaffinity(target_pid, sizeof(cpuset), &cpuset) == 0) {
        for (int i = 0; i < CPU_SETSIZE; ++i) {
            if (CPU_ISSET(i, &cpuset)) {
                out.push_back(i);
            }
        }
    }
#else
    (void)pid;
#endif
    return out;
}

ProcessLauncher::~ProcessLauncher() {
    stop_all(1000U);
}

bool ProcessLauncher::run_preinit(std::string_view shm_prefix, std::string_view run_dir) {
    last_preinit_ = cleanup_ipc_artifacts(shm_prefix, run_dir);
    return last_preinit_.run_dir_ready;
}

bool ProcessLauncher::launch_all(const std::vector<ProcessSpec>& specs) {
#ifdef __unix__
    stop_all(500U);
    procs_.clear();
    procs_.reserve(specs.size());

    for (const auto& sp : specs) {
        if (contains_python_ref(sp.binary_path)) {
            stop_all(500U);
            return false;
        }
        const pid_t pid = ::fork();
        if (pid < 0) {
            stop_all(500U);
            return false;
        }
        if (pid == 0) {
            (void)apply_process_affinity_and_scheduler(
                0, sp.cpu_cores, sp.use_sched_fifo, sp.fifo_priority);

            std::vector<char*> argv_exec;
            argv_exec.reserve(sp.args.size() + 2U);
            argv_exec.push_back(const_cast<char*>(sp.binary_path.c_str()));
            for (const auto& arg : sp.args) {
                argv_exec.push_back(const_cast<char*>(arg.c_str()));
            }
            argv_exec.push_back(nullptr);
            ::execv(sp.binary_path.c_str(), argv_exec.data());
            ::_exit(127);
        }

        ManagedProcess mp{};
        mp.spec = sp;
        mp.pid = static_cast<int>(pid);
        mp.running = true;
        mp.sched_result = apply_process_affinity_and_scheduler(
            mp.pid, sp.cpu_cores, sp.use_sched_fifo, sp.fifo_priority);
        procs_.push_back(std::move(mp));

        if (sp.startup_delay_ms > 0U) {
            std::this_thread::sleep_for(std::chrono::milliseconds(sp.startup_delay_ms));
        }
    }

    poll_children();
    return true;
#else
    (void)specs;
    return false;
#endif
}

void ProcessLauncher::poll_children() noexcept {
#ifdef __unix__
    for (auto& mp : procs_) {
        if (!mp.running || mp.pid <= 0) {
            continue;
        }
        int status = 0;
        const pid_t wr = ::waitpid(static_cast<pid_t>(mp.pid), &status, WNOHANG);
        if (wr == static_cast<pid_t>(mp.pid) || (wr < 0 && errno == ECHILD)) {
            mp.running = false;
        }
    }
#endif
}

std::size_t ProcessLauncher::running_count() noexcept {
    poll_children();
    std::size_t cnt = 0U;
    for (const auto& mp : procs_) {
        if (mp.running) {
            ++cnt;
        }
    }
    return cnt;
}

void ProcessLauncher::stop_all(uint32_t grace_ms) noexcept {
#ifdef __unix__
    // Stop in reverse launch order (services -> flight_core -> mavlink -> safetyd last)
    for (auto it = procs_.rbegin(); it != procs_.rend(); ++it) {
        if (it->running && it->pid > 0) {
            ::kill(static_cast<pid_t>(it->pid), SIGTERM);
        }
    }

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(grace_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (running_count() == 0U) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    for (auto& mp : procs_) {
        if (mp.running && mp.pid > 0) {
            ::kill(static_cast<pid_t>(mp.pid), SIGKILL);
            int st = 0;
            (void)::waitpid(static_cast<pid_t>(mp.pid), &st, 0);
            mp.running = false;
        }
    }
#else
    (void)grace_ms;
#endif
}

}  // namespace gokay
