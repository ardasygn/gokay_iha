#pragma once

#include <cstdint>

namespace gokay {

/**
 * Returns raw monotonic timestamp in nanoseconds.
 * - On Linux (__linux__): clock_gettime(CLOCK_MONOTONIC_RAW, &ts) directly.
 * - On Windows/other: std::chrono::steady_clock::now() directly.
 * No process-start offset is subtracted.
 */
uint64_t monotonic_now_ns() noexcept;

/** Returns monotonic timestamp in microseconds. */
uint64_t monotonic_now_us() noexcept;

/** Returns monotonic timestamp in milliseconds (double precision). */
double monotonic_now_ms() noexcept;

/** Sleep until at least `target_ns` on the monotonic clock. */
void sleep_until_ns(uint64_t target_ns) noexcept;

/**
 * Drift-free fixed-rate periodic loop timer with missed-deadline tracking.
 * Advances deadlines on a fixed integer nanosecond grid without cumulative drift.
 */
class FixedRateTimer {
public:
    explicit FixedRateTimer(double target_hz) noexcept;
    static FixedRateTimer from_period_ns(uint64_t period_ns) noexcept;

    /** Resets the periodic grid so the next deadline is `now + period_ns`. */
    void reset() noexcept;

    /**
     * Sleeps until the next scheduled deadline.
     * Returns true if woken on schedule (now <= deadline),
     * or false if one or more deadlines were already missed.
     */
    bool wait_next() noexcept;

    [[nodiscard]] uint64_t period_ns() const noexcept { return period_ns_; }
    [[nodiscard]] double target_hz() const noexcept { return target_hz_; }
    [[nodiscard]] uint64_t missed_deadlines() const noexcept { return missed_deadlines_; }
    [[nodiscard]] uint64_t tick_count() const noexcept { return tick_count_; }
    [[nodiscard]] uint64_t next_deadline_ns() const noexcept { return next_deadline_ns_; }

private:
    FixedRateTimer(uint64_t period_ns, double target_hz) noexcept;

    uint64_t period_ns_;
    double target_hz_;
    uint64_t next_deadline_ns_;
    uint64_t missed_deadlines_;
    uint64_t tick_count_;
};

}  // namespace gokay
