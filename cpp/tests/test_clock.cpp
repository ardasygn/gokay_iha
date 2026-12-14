#include <gtest/gtest.h>

#include "gokay/clock.hpp"

#include <chrono>
#include <cstdint>
#include <thread>

namespace {

TEST(ClockTest, MonotonicNowIsNonZeroAndNonDecreasing) {
    const uint64_t t1_ns = gokay::monotonic_now_ns();
    const uint64_t t1_us = gokay::monotonic_now_us();
    const double t1_ms = gokay::monotonic_now_ms();

    EXPECT_GT(t1_ns, 0ULL);
    EXPECT_GT(t1_us, 0ULL);
    EXPECT_GT(t1_ms, 0.0);

    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    const uint64_t t2_ns = gokay::monotonic_now_ns();
    EXPECT_GT(t2_ns, t1_ns);
    EXPECT_GE(t2_ns - t1_ns, 3'000'000ULL);
}

TEST(ClockTest, NoProcessStartOffsetInRawClock) {
    // Verify monotonic_now_ns() reflects system monotonic clock rather than
    // a zeroed per-process offset (Python's _BOOT_PERF_COUNTER bug).
    // Even in a fresh container/VM booted seconds ago, monotonic clock > 1s.
    const uint64_t now_ns = gokay::monotonic_now_ns();
    EXPECT_GT(now_ns, 1'000'000'000ULL);
}

TEST(ClockTest, FixedRateTimer100HzDriftFree) {
    constexpr double kTargetHz = 100.0;
    constexpr uint64_t kTicks = 20ULL;  // 200 ms nominal
    gokay::FixedRateTimer timer(kTargetHz);
    EXPECT_EQ(timer.period_ns(), 10'000'000ULL);

    const uint64_t start_ns = gokay::monotonic_now_ns();
    for (uint64_t i = 0ULL; i < kTicks; ++i) {
        (void)timer.wait_next();
    }
    const uint64_t elapsed_ns = gokay::monotonic_now_ns() - start_ns;

    EXPECT_EQ(timer.tick_count(), kTicks);
    // Allow generous upper bound for CI VM scheduling jitter while guaranteeing
    // we did not wake substantially early.
    EXPECT_GE(elapsed_ns, 185'000'000ULL);
    EXPECT_LT(elapsed_ns, 400'000'000ULL);
}

TEST(ClockTest, FixedRateTimer200HzAndMissedDeadlineTracking) {
    constexpr double kTargetHz = 200.0;
    constexpr uint64_t kTicks = 30ULL;  // 150 ms nominal
    gokay::FixedRateTimer timer(kTargetHz);
    EXPECT_EQ(timer.period_ns(), 5'000'000ULL);

    const uint64_t start_ns = gokay::monotonic_now_ns();
    for (uint64_t i = 0ULL; i < kTicks; ++i) {
        (void)timer.wait_next();
    }
    const uint64_t elapsed_ns = gokay::monotonic_now_ns() - start_ns;

    EXPECT_EQ(timer.tick_count(), kTicks);
    EXPECT_GE(elapsed_ns, 135'000'000ULL);
    EXPECT_LT(elapsed_ns, 350'000'000ULL);

    // Intentionally overrun multiple 5 ms periods and verify missed-deadline counter
    timer.reset();
    EXPECT_EQ(timer.missed_deadlines(), 0ULL);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const bool on_time = timer.wait_next();
    EXPECT_FALSE(on_time);
    EXPECT_GE(timer.missed_deadlines(), 3ULL);
    EXPECT_GT(timer.next_deadline_ns(), gokay::monotonic_now_ns());
}

}  // namespace
