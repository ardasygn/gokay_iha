#include "gokay/launcher.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <sstream>
#include <thread>

#ifdef __unix__
#include <fcntl.h>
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

#ifdef __unix__
void record_wait_status(ManagedProcess& mp, int status) noexcept {
    mp.running = false;
    if (WIFEXITED(status)) {
        mp.exit_code = WEXITSTATUS(status);
        mp.term_signal = 0;
        mp.exited_cleanly = (mp.exit_code == 0);
    } else if (WIFSIGNALED(status)) {
        mp.exit_code = -1;
        mp.term_signal = WTERMSIG(status);
        mp.exited_cleanly = false;
    } else {
        mp.exit_code = -1;
        mp.term_signal = 0;
        mp.exited_cleanly = false;
    }
}

bool create_cloexec_pipe(int fds[2]) noexcept {
#ifdef __linux__
    return ::pipe2(fds, O_CLOEXEC) == 0;
#else
    if (::pipe(fds) != 0) {
        return false;
    }
    if (::fcntl(fds[0], F_SETFD, FD_CLOEXEC) != 0 ||
        ::fcntl(fds[1], F_SETFD, FD_CLOEXEC) != 0) {
        const int saved = errno;
        ::close(fds[0]);
        ::close(fds[1]);
        errno = saved;
        return false;
    }
    return true;
#endif
}
#endif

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
    last_error_.clear();
    stop_all(500U);
    procs_.clear();
    procs_.reserve(specs.size());

    if (specs.empty()) {
        last_error_ = "Process plan is empty";
        return false;
    }

    for (const auto& sp : specs) {
        if (sp.name.empty() || sp.binary_path.empty()) {
            last_error_ = "ProcessSpec missing name or binary_path";
            stop_all(500U);
            return false;
        }
        if (contains_python_ref(sp.name) || contains_python_ref(sp.binary_path)) {
            last_error_ = "Python binary prohibited in native process plan: " + sp.binary_path;
            stop_all(500U);
            return false;
        }
        for (const auto& a : sp.args) {
            if (contains_python_ref(a)) {
                last_error_ = "Python argument prohibited in native process plan: " + a;
                stop_all(500U);
                return false;
            }
        }

        // Pre-build argv in parent before fork() to avoid post-fork heap allocation
        std::vector<char*> argv_exec;
        argv_exec.reserve(sp.args.size() + 2U);
        argv_exec.push_back(const_cast<char*>(sp.binary_path.c_str()));
        for (const auto& arg : sp.args) {
            argv_exec.push_back(const_cast<char*>(arg.c_str()));
        }
        argv_exec.push_back(nullptr);

        int exec_pipe[2] = {-1, -1};
        if (!create_cloexec_pipe(exec_pipe)) {
            const int err = errno;
            last_error_ = "pipe2(O_CLOEXEC) failed for '" + sp.name + "': errno=" +
                          std::to_string(err) + " (" + std::strerror(err) + ")";
            stop_all(500U);
            return false;
        }

        const pid_t pid = ::fork();
        if (pid < 0) {
            const int err = errno;
            ::close(exec_pipe[0]);
            ::close(exec_pipe[1]);
            last_error_ = "fork() failed for '" + sp.name + "': errno=" +
                          std::to_string(err) + " (" + std::strerror(err) + ")";
            stop_all(500U);
            return false;
        }
        if (pid == 0) {
            ::close(exec_pipe[0]);
            (void)apply_process_affinity_and_scheduler(
                0, sp.cpu_cores, sp.use_sched_fifo, sp.fifo_priority);

            ::execv(sp.binary_path.c_str(), argv_exec.data());
            const int exec_err = errno;
            const char* p = reinterpret_cast<const char*>(&exec_err);
            std::size_t rem = sizeof(exec_err);
            while (rem > 0U) {
                const ssize_t nw = ::write(exec_pipe[1], p, rem);
                if (nw < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    break;
                }
                p += nw;
                rem -= static_cast<std::size_t>(nw);
            }
            ::close(exec_pipe[1]);
            ::_exit(127);
        }

        // Parent: wait on CLOEXEC pipe for execv() result (0 bytes = success, sizeof(int) = errno)
        ::close(exec_pipe[1]);
        int child_exec_errno = 0;
        std::size_t total_read = 0U;
        char* out_buf = reinterpret_cast<char*>(&child_exec_errno);
        while (total_read < sizeof(child_exec_errno)) {
            const ssize_t nr =
                ::read(exec_pipe[0], out_buf + total_read, sizeof(child_exec_errno) - total_read);
            if (nr < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (nr == 0) {
                break;  // EOF: O_CLOEXEC closed write end on successful execv()
            }
            total_read += static_cast<std::size_t>(nr);
        }
        ::close(exec_pipe[0]);

        if (total_read > 0U) {
            int st = 0;
            while (::waitpid(pid, &st, 0) < 0 && errno == EINTR) {
            }
            const int reported_errno =
                (total_read == sizeof(child_exec_errno)) ? child_exec_errno : EIO;
            ManagedProcess failed_mp{};
            failed_mp.spec = sp;
            failed_mp.pid = static_cast<int>(pid);
            failed_mp.running = false;
            failed_mp.exec_errno = reported_errno;
            record_wait_status(failed_mp, st);
            procs_.push_back(std::move(failed_mp));

            last_error_ = "execv() failed for '" + sp.name + "' (" + sp.binary_path +
                          "): errno=" + std::to_string(reported_errno) + " (" +
                          std::strerror(reported_errno) + ")";
            stop_all(500U);
            return false;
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

        // Verify newly launched daemon did not exit or crash during startup window
        int status = 0;
        ManagedProcess& launched = procs_.back();
        const pid_t wr = ::waitpid(static_cast<pid_t>(launched.pid), &status, WNOHANG);
        if (wr == static_cast<pid_t>(launched.pid)) {
            record_wait_status(launched, status);
            std::ostringstream oss;
            oss << "Process '" << sp.name << "' (" << sp.binary_path
                << ") exited prematurely during startup (exit_code=" << launched.exit_code
                << ", term_signal=" << launched.term_signal << ")";
            last_error_ = oss.str();
            stop_all(500U);
            return false;
        }
        if (wr < 0 && errno == ECHILD) {
            launched.running = false;
            last_error_ = "Process '" + sp.name + "' vanished during startup (ECHILD)";
            stop_all(500U);
            return false;
        }

        // Check if any previously launched critical process crashed while starting this one
        poll_children();
        for (const auto& prev : procs_) {
            if (prev.spec.critical && !prev.running) {
                std::ostringstream oss;
                oss << "Critical process '" << prev.spec.name
                    << "' crashed during stack startup (exit_code=" << prev.exit_code
                    << ", term_signal=" << prev.term_signal << ")";
                last_error_ = oss.str();
                stop_all(500U);
                return false;
            }
        }
    }

    poll_children();
    for (const auto& mp : procs_) {
        if (!mp.running) {
            std::ostringstream oss;
            oss << "Process '" << mp.spec.name
                << "' is not running after launch (exit_code=" << mp.exit_code
                << ", term_signal=" << mp.term_signal << ")";
            last_error_ = oss.str();
            stop_all(500U);
            return false;
        }
    }
    return true;
#else
    (void)specs;
    last_error_ = "ProcessLauncher requires POSIX/Linux";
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
        if (wr == static_cast<pid_t>(mp.pid)) {
            record_wait_status(mp, status);
        } else if (wr < 0 && errno == ECHILD) {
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
            while (::waitpid(static_cast<pid_t>(mp.pid), &st, 0) < 0 && errno == EINTR) {
            }
            record_wait_status(mp, st);
        }
    }
#else
    (void)grace_ms;
#endif
}

}  // namespace gokay
