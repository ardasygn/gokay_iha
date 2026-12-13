#include "gokay/clock.hpp"

#include <chrono>
#include <thread>

#ifdef __linux__
#include <cerrno>
#include <time.h>
#endif

namespace gokay {

namespace {

constexpr uint64_t kNsPerSec = 1'000'000'000ULL;
constexpr uint64_t kNsPerUs = 1'000ULL;
constexpr double kNsPerMs = 1'000'000.0;

uint64_t sanitize_period_ns(uint64_t period_ns) noexcept {
    return period_ns > 0ULL ? period_ns : 1ULL;
}

uint64_t hz_to_period_ns(double target_hz) noexcept {
    if (target_hz <= 0.0) {
        return kNsPerSec;
    }
    const double raw = static_cast<double>(kNsPerSec) / target_hz;
    if (raw < 1.0) {
        return 1ULL;
    }
    return static_cast<uint64_t>(raw + 0.5);
}

}  // namespace

uint64_t monotonic_now_ns() noexcept {
#ifdef __linux__
    struct timespec ts {};
    if (clock_gettime(CLOCK_MONOTONIC_RAW, &ts) == 0) {
        return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec +
               static_cast<uint64_t>(ts.tv_nsec);
    }
    // Fallback if CLOCK_MONOTONIC_RAW were unavailable on an exotic kernel
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec +
               static_cast<uint64_t>(ts.tv_nsec);
    }
    return 0ULL;
#else
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    return ns > 0 ? static_cast<uint64_t>(ns) : 0ULL;
#endif
}

uint64_t monotonic_now_us() noexcept {
    return monotonic_now_ns() / kNsPerUs;
}

double monotonic_now_ms() noexcept {
    return static_cast<double>(monotonic_now_ns()) / kNsPerMs;
}

void sleep_until_ns(uint64_t target_ns) noexcept {
#ifdef __linux__
    for (;;) {
        const uint64_t now = monotonic_now_ns();
        if (now >= target_ns) {
            return;
        }
        const uint64_t remaining = target_ns - now;
        struct timespec req {};
        req.tv_sec = static_cast<time_t>(remaining / kNsPerSec);
        req.tv_nsec = static_cast<long>(remaining % kNsPerSec);
        // Use relative CLOCK_MONOTONIC sleep because CLOCK_MONOTONIC_RAW does not
        // support clock_nanosleep(), and re-check against monotonic_now_ns() on EINTR.
        const int rc = clock_nanosleep(CLOCK_MONOTONIC, 0, &req, nullptr);
        if (rc == 0) {
            // Confirm CLOCK_MONOTONIC_RAW actually reached target_ns (handles slew).
            if (monotonic_now_ns() >= target_ns) {
                return;
            }
        } else if (rc != EINTR) {
            return;
        }
    }
#else
    for (;;) {
        const uint64_t now = monotonic_now_ns();
        if (now >= target_ns) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::nanoseconds(target_ns - now));
    }
#endif
}

FixedRateTimer::FixedRateTimer(uint64_t period_ns, double target_hz) noexcept
    : period_ns_(sanitize_period_ns(period_ns)),
      target_hz_(target_hz > 0.0 ? target_hz
                                 : static_cast<double>(kNsPerSec) / static_cast<double>(period_ns_)),
      next_deadline_ns_(monotonic_now_ns() + period_ns_),
      missed_deadlines_(0ULL),
      tick_count_(0ULL) {}

FixedRateTimer::FixedRateTimer(double target_hz) noexcept
    : FixedRateTimer(hz_to_period_ns(target_hz), target_hz) {}

FixedRateTimer FixedRateTimer::from_period_ns(uint64_t period_ns) noexcept {
    const uint64_t safe_period = sanitize_period_ns(period_ns);
    const double hz = static_cast<double>(kNsPerSec) / static_cast<double>(safe_period);
    return FixedRateTimer(safe_period, hz);
}

void FixedRateTimer::reset() noexcept {
    next_deadline_ns_ = monotonic_now_ns() + period_ns_;
    missed_deadlines_ = 0ULL;
    tick_count_ = 0ULL;
}

bool FixedRateTimer::wait_next() noexcept {
    ++tick_count_;
    const uint64_t now = monotonic_now_ns();
    if (now < next_deadline_ns_) {
        sleep_until_ns(next_deadline_ns_);
        next_deadline_ns_ += period_ns_;
        return true;
    }
    if (now == next_deadline_ns_) {
        next_deadline_ns_ += period_ns_;
        return true;
    }

    const uint64_t behind = now - next_deadline_ns_;
    const uint64_t skipped = (behind / period_ns_) + 1ULL;
    missed_deadlines_ += skipped;
    next_deadline_ns_ += skipped * period_ns_;
    return false;
}

}  // namespace gokay
