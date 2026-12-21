#include "gokay/launcher.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace gokay {
namespace {

TEST(LauncherTest, DefaultRpi4PlanHierarchyAndZeroPython) {
    const auto plan = default_rpi4_process_plan("/opt/gokay/bin");
    std::string err;
    EXPECT_TRUE(validate_process_plan_hierarchy(plan, &err)) << err;

    int prio_safetyd = -1;
    int prio_mavlink = -1;
    int prio_flight = -1;
    for (const auto& sp : plan) {
        EXPECT_EQ(sp.binary_path.find("python"), std::string::npos);
        EXPECT_EQ(sp.name.find("python"), std::string::npos);
        if (sp.name == "gokay_safetyd") {
            prio_safetyd = sp.fifo_priority;
            EXPECT_EQ(sp.cpu_cores, std::vector<int>({3}));
            EXPECT_TRUE(sp.use_sched_fifo);
        } else if (sp.name == "gokay_pixhawk_mavlink") {
            prio_mavlink = sp.fifo_priority;
            EXPECT_EQ(sp.cpu_cores, std::vector<int>({3}));
            EXPECT_TRUE(sp.use_sched_fifo);
        } else if (sp.name == "gokay_flight_core") {
            prio_flight = sp.fifo_priority;
            EXPECT_EQ(sp.cpu_cores, std::vector<int>({3}));
            EXPECT_TRUE(sp.use_sched_fifo);
        } else if (sp.name == "gokay_vision_proc") {
            EXPECT_EQ(sp.cpu_cores, std::vector<int>({1, 2}));
            EXPECT_FALSE(sp.use_sched_fifo);
        } else {
            EXPECT_EQ(sp.cpu_cores, std::vector<int>({0}));
            EXPECT_FALSE(sp.use_sched_fifo);
        }
    }

    EXPECT_EQ(prio_safetyd, 80);
    EXPECT_EQ(prio_mavlink, 65);
    EXPECT_EQ(prio_flight, 60);
    EXPECT_GT(prio_safetyd, prio_mavlink);
    EXPECT_GT(prio_mavlink, prio_flight);

    // Reject Python in native plan
    auto python_plan = plan;
    python_plan[3].binary_path = "/usr/bin/python3";
    EXPECT_FALSE(validate_process_plan_hierarchy(python_plan, &err));

    // Reject inverted RT priority hierarchy
    auto inverted_plan = plan;
    inverted_plan[0].fifo_priority = 50;
    EXPECT_FALSE(validate_process_plan_hierarchy(inverted_plan, &err));
}

TEST(LauncherTest, PreinitAndRealProcessSpawnAffinityShutdown) {
    const std::string tmp_run =
        "/tmp/gokay_launcher_run_" + std::to_string(static_cast<long>(::getpid()));
    std::filesystem::remove_all(tmp_run);
    std::filesystem::create_directories(tmp_run);

    // Create a dummy stale .sock file to verify preinit cleanup
    {
        std::ofstream stale(tmp_run + "/stale_cam.sock");
        stale << "stale";
    }
    EXPECT_TRUE(std::filesystem::exists(tmp_run + "/stale_cam.sock"));

    ProcessLauncher launcher;
    EXPECT_TRUE(launcher.run_preinit("", tmp_run));
    EXPECT_FALSE(std::filesystem::exists(tmp_run + "/stale_cam.sock"));
    EXPECT_GE(launcher.last_preinit_report().sock_removed, 1U);

    // Spawn two lightweight native Linux child processes (/bin/sleep) with CPU affinity
    const std::string sleep_bin =
        std::filesystem::exists("/bin/sleep") ? "/bin/sleep" : "/usr/bin/sleep";
    ASSERT_TRUE(std::filesystem::exists(sleep_bin));

    std::vector<ProcessSpec> test_specs{
        ProcessSpec{"sleep_core0", sleep_bin, {"10"}, {0}, false, 0, false, 10U},
        ProcessSpec{"sleep_core1", sleep_bin, {"10"}, {1}, false, 0, false, 10U},
    };
    ASSERT_TRUE(launcher.launch_all(test_specs));
    EXPECT_EQ(launcher.running_count(), 2U);

    const auto& procs = launcher.processes();
    ASSERT_EQ(procs.size(), 2U);
    EXPECT_TRUE(procs[0].sched_result.affinity_ok);
    EXPECT_TRUE(procs[1].sched_result.affinity_ok);

    const auto aff0 = query_process_affinity(procs[0].pid);
    ASSERT_FALSE(aff0.empty());
    EXPECT_NE(std::find(aff0.begin(), aff0.end(), 0), aff0.end());

    // Stop cleanly in reverse order and confirm zero children or zombies remain
    const int pid0 = procs[0].pid;
    const int pid1 = procs[1].pid;
    launcher.stop_all(1000U);
    EXPECT_EQ(launcher.running_count(), 0U);
    int st = 0;
    EXPECT_EQ(::waitpid(static_cast<pid_t>(pid0), &st, WNOHANG), -1);
    EXPECT_EQ(errno, ECHILD);
    EXPECT_EQ(::waitpid(static_cast<pid_t>(pid1), &st, WNOHANG), -1);
    EXPECT_EQ(errno, ECHILD);
    std::filesystem::remove_all(tmp_run);
}

TEST(LauncherTest, ExecvFailureMissingBinaryReturnsFalseWithEnoent) {
    ProcessLauncher launcher;
    std::vector<ProcessSpec> specs{
        ProcessSpec{
            "missing_daemon",
            "/nonexistent/gokay_missing_binary_xyz",
            {},
            {0},
            false,
            0,
            true,
            20U,
        },
    };
    EXPECT_FALSE(launcher.launch_all(specs));
    EXPECT_EQ(launcher.running_count(), 0U);
    EXPECT_FALSE(launcher.last_error().empty());
    ASSERT_EQ(launcher.processes().size(), 1U);
    EXPECT_FALSE(launcher.processes()[0].running);
    EXPECT_EQ(launcher.processes()[0].exec_errno, ENOENT);
    EXPECT_NE(launcher.last_error().find(std::to_string(ENOENT)), std::string::npos);
}

TEST(LauncherTest, EarlyCrashDetectsFailureAndRollsBackEarlierChildren) {
    const std::string sleep_bin =
        std::filesystem::exists("/bin/sleep") ? "/bin/sleep" : "/usr/bin/sleep";
    const std::string false_bin =
        std::filesystem::exists("/bin/false") ? "/bin/false" : "/usr/bin/false";
    ASSERT_TRUE(std::filesystem::exists(sleep_bin));
    ASSERT_TRUE(std::filesystem::exists(false_bin));

    ProcessLauncher launcher;
    std::vector<ProcessSpec> specs{
        ProcessSpec{"healthy_first", sleep_bin, {"30"}, {0}, false, 0, true, 20U},
        ProcessSpec{"crashing_second", false_bin, {}, {0}, false, 0, true, 80U},
    };

    EXPECT_FALSE(launcher.launch_all(specs));
    EXPECT_EQ(launcher.running_count(), 0U);
    EXPECT_FALSE(launcher.last_error().empty());
    ASSERT_EQ(launcher.processes().size(), 2U);

    // Verify crashing child exit code recorded accurately
    EXPECT_FALSE(launcher.processes()[1].running);
    EXPECT_EQ(launcher.processes()[1].exit_code, 1);
    EXPECT_FALSE(launcher.processes()[1].exited_cleanly);

    // Verify earlier healthy child was rolled back and reaped cleanly (zero zombies)
    const int first_pid = launcher.processes()[0].pid;
    EXPECT_GT(first_pid, 0);
    EXPECT_FALSE(launcher.processes()[0].running);
    int st = 0;
    EXPECT_EQ(::waitpid(static_cast<pid_t>(first_pid), &st, WNOHANG), -1);
    EXPECT_EQ(errno, ECHILD);
    EXPECT_EQ(::kill(static_cast<pid_t>(first_pid), 0), -1);
    EXPECT_EQ(errno, ESRCH);
}

}  // namespace
}  // namespace gokay
