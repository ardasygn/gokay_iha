#pragma once

#include "gokay/module_interface.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace gokay {

enum class AlgorithmSourceId : uint8_t {
    None = 0,
    AutonomousNav = 1,
    PrecisionLanding = 2,
    CollisionAvoidance = 3,
    PilotOverride = 4,
    FaultGuardBattery = 5,
    FaultGuardLidar = 6,
    FaultGuardGps = 7,
    SupervisorMavlinkGuard = 8,
    SafetyDaemonWatchdog = 9,
    Count = 10,
};

constexpr std::string_view to_string(AlgorithmSourceId id) noexcept {
    switch (id) {
        case AlgorithmSourceId::None: return "NONE";
        case AlgorithmSourceId::AutonomousNav: return "AUTONOMOUS_NAV";
        case AlgorithmSourceId::PrecisionLanding: return "PRECISION_LANDING";
        case AlgorithmSourceId::CollisionAvoidance: return "COLLISION_AVOIDANCE";
        case AlgorithmSourceId::PilotOverride: return "PILOT_OVERRIDE";
        case AlgorithmSourceId::FaultGuardBattery: return "FAULT_GUARD_BATTERY";
        case AlgorithmSourceId::FaultGuardLidar: return "FAULT_GUARD_LIDAR";
        case AlgorithmSourceId::FaultGuardGps: return "FAULT_GUARD_GPS";
        case AlgorithmSourceId::SupervisorMavlinkGuard: return "SUPERVISOR_MAVLINK_GUARD";
        case AlgorithmSourceId::SafetyDaemonWatchdog: return "SAFETY_DAEMON_WATCHDOG";
        case AlgorithmSourceId::Count: break;
    }
    return "UNKNOWN";
}

struct AlgorithmCommand {
    uint64_t timestamp_ns{0ULL};
    uint64_t source_capture_ns{0ULL};
    AlgorithmSourceId source{AlgorithmSourceId::None};
    float base_score{0.0f};
    float dynamic_multiplier{1.0f};
    float braking_damping_factor{1.0f};
    float vx_mps{0.0f};
    float vy_mps{0.0f};
    float vz_mps{0.0f};
    float yaw_rate_dps{0.0f};
    bool request_payload_actuate{false};
    PayloadActuatorMask requested_actuator_mask{kActuatorNone};

    [[nodiscard]] float effective_score() const noexcept {
        return base_score * dynamic_multiplier;
    }
};

struct DensityFilterConfig {
    uint64_t window_ns{100'000'000ULL}; // 100 ms sliding consensus window
    float velocity_bin_width_mps{0.10f};
    float yaw_bin_width_dps{2.0f};
    float unit_bin_width{0.05f};
};

/**
 * Fixed-capacity 100 ms sliding window histogram consensus filter (Issue #9).
 * Suppresses transient single-frame velocity/yaw spikes using dominant bin means
 * and majority vote for payload actuation, with zero hot-path heap allocations.
 */
class DensityConsensusFilter {
public:
    static constexpr std::size_t kSourceCount = static_cast<std::size_t>(AlgorithmSourceId::Count);
    static constexpr std::size_t kRingCapacity = 64U;

    explicit DensityConsensusFilter(DensityFilterConfig cfg = {}) noexcept;

    /** Ingests a raw command sample and returns the dominant-bin consensus command. */
    [[nodiscard]] AlgorithmCommand filter(const AlgorithmCommand& raw,
                                          uint64_t now_ns = 0ULL) noexcept;

    /** Returns the number of currently active (non-expired) samples for `source`. */
    [[nodiscard]] std::size_t window_count(AlgorithmSourceId source,
                                           uint64_t now_ns) noexcept;

    [[nodiscard]] uint64_t filtered_count() const noexcept { return filtered_count_; }
    void reset() noexcept;

private:
    struct SourceRing {
        std::array<AlgorithmCommand, kRingCapacity> entries{};
        std::size_t head{0U};
        std::size_t tail{0U};
        std::size_t count{0U};
    };

    void purge_expired(SourceRing& ring, uint64_t ref_ts_ns) const noexcept;
    void push_sample(SourceRing& ring, const AlgorithmCommand& cmd) noexcept;

    template <typename Extractor>
    [[nodiscard]] static float dominant_bin_mean(const SourceRing& ring,
                                                 Extractor&& extract,
                                                 float bin_width) noexcept;

    DensityFilterConfig cfg_{};
    std::array<SourceRing, kSourceCount> rings_{};
    uint64_t filtered_count_{0ULL};
};

}  // namespace gokay
