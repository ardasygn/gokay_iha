#pragma once

#include "gokay/config.hpp"
#include "gokay/time_sync.hpp"

#include <cstdint>
#include <string_view>

namespace gokay {

enum class DegradationMode : uint8_t {
    Nominal = 0,
    DegradedVisionOnly = 1,
    DegradedCautious = 2,
    RtlRequired = 3,
    EmergencyHold = 4,
};

constexpr std::string_view to_string(DegradationMode m) noexcept {
    switch (m) {
        case DegradationMode::Nominal: return "NOMINAL";
        case DegradationMode::DegradedVisionOnly: return "DEGRADED_VISION_ONLY";
        case DegradationMode::DegradedCautious: return "DEGRADED_CAUTIOUS";
        case DegradationMode::RtlRequired: return "RTL_REQUIRED";
        case DegradationMode::EmergencyHold: return "EMERGENCY_HOLD";
    }
    return "UNKNOWN";
}

namespace health_reason {
inline constexpr uint32_t kNone = 0U;
inline constexpr uint32_t kGpsSpoof = 1U << 0U;
inline constexpr uint32_t kGpsFixLost = 1U << 1U;
inline constexpr uint32_t kGpsDegraded = 1U << 2U;
inline constexpr uint32_t kLidarStreamLost = 1U << 3U;
inline constexpr uint32_t kLidarBlinded = 1U << 4U;
inline constexpr uint32_t kLidarSparse = 1U << 5U;
inline constexpr uint32_t kRadarUnreliable = 1U << 6U;
inline constexpr uint32_t kRadarDegraded = 1U << 7U;
inline constexpr uint32_t kCameraFalsePositive = 1U << 8U;
inline constexpr uint32_t kPropulsionLoss = 1U << 9U;
}  // namespace health_reason

struct SensorHealthConfig {
    uint8_t min_gps_fix_type{3U};
    float max_gps_hdop{2.5f};
    uint16_t min_lidar_points{10U};
    float min_camera_confidence{0.65f};
    double precision_landing_max_alt_m{8.0};
    bool lidar_installed{false}; // BOM: no mandatory 360 LiDAR; optional!
};

struct SensorHealthSnapshot {
    uint64_t timestamp_ns{0ULL};
    float gps_score{1.0f};
    float lidar_score{1.0f};
    float radar_score{1.0f};
    float camera_score{1.0f};
    float overall_score{1.0f};
    DegradationMode mode{DegradationMode::Nominal};
    uint32_t reason_flags{health_reason::kNone};
};

/**
 * Evaluates normalized [0.0, 1.0] sensor confidence scores and selects controlled
 * flight degradation mode (Issue #9). Absent optional LiDAR or non-blocking Vision
 * never triggers spurious faults.
 */
class SensorHealthEvaluator {
public:
    explicit SensorHealthEvaluator(SensorHealthConfig cfg = {}) noexcept : cfg_(cfg) {}

    [[nodiscard]] SensorHealthSnapshot evaluate(const SyncedSensorBundle& bundle,
                                                bool gps_spoof_active = false,
                                                bool camera_target_verified = false) noexcept;

    [[nodiscard]] const SensorHealthSnapshot& last_snapshot() const noexcept { return last_; }
    [[nodiscard]] bool mode_changed_last_eval() const noexcept { return mode_changed_; }

private:
    SensorHealthConfig cfg_{};
    bool lidar_ever_healthy_{false};
    DegradationMode prev_mode_{DegradationMode::Nominal};
    bool mode_changed_{false};
    SensorHealthSnapshot last_{};
};

}  // namespace gokay
