#pragma once

#include "gokay/centroid_tf.hpp"
#include "gokay/config.hpp"
#include "gokay/types.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>

namespace gokay {

enum class SyncSensor : uint8_t {
    Vision = 0,
    Gps = 1,
    Radar = 2,
    Motors = 3,
    Lidar = 4,
};

struct TimeSyncConfig {
    double tolerance_ms = 40.0;
    bool lidar_required = false;
    bool standby_5hz = false;
    uint64_t active_max_age_vision_ms = config::kSensorMaxAgeVisionMs;
    uint64_t active_max_age_gps_ms = config::kSensorMaxAgeGpsMs;
    uint64_t active_max_age_radar_ms = config::kSensorMaxAgeRadarMs;
    uint64_t active_max_age_motors_ms = config::kSensorMaxAgeMotorsMs;
    uint64_t active_max_age_lidar_ms = config::kSensorMaxAgeLidarMs;
};

struct SyncedSensorBundle {
    uint64_t bundle_id = 0ULL;
    uint64_t sync_timestamp_ns = 0ULL;
    double max_time_skew_ms = 0.0;

    VisionTarget vision{};
    GpsRtk gps{};
    RadarAlt radar{};
    MotorImu motors{};
    std::optional<LidarScan> lidar{};

    bool vision_available = false;
    bool lidar_available = false;

    Vec3d centroid_ned_m{};
    double centroid_altitude_agl_m = 0.0;
    std::optional<Vec3d> target_offset_from_centroid_m{};
    std::optional<Vec3d> obstacle_from_centroid_m{};
    double obstacle_distance_from_centroid_m = 99.0;
};

struct TimeSyncStats {
    uint64_t synced_bundles = 0ULL;
    uint64_t dropped_skew = 0ULL;
    uint64_t dropped_stale_or_missing = 0ULL;
    uint64_t partial_no_lidar = 0ULL;
    double skew_avg_ms = 0.0;
    double skew_p95_ms = 0.0;
    double skew_max_ms = 0.0;
};

class TimeSynchronizer {
public:
    explicit TimeSynchronizer(TimeSyncConfig cfg = {},
                              CentroidTransformEngine tf_engine = CentroidTransformEngine());

    void set_sensor_clock_offset_ms(SyncSensor sensor, double offset_ms) noexcept;
    [[nodiscard]] double sensor_clock_offset_ms(SyncSensor sensor) const noexcept;

    void set_standby_5hz(bool standby) noexcept;
    [[nodiscard]] bool is_standby_5hz() const noexcept;

    [[nodiscard]] uint64_t effective_max_age_ns(SyncSensor sensor) const noexcept;

    /**
     * Non-blocking synchronization from latest sensor snapshots.
     * - If GPS, Radar, or Motors is missing/invalid/stale -> returns std::nullopt.
     * - If Vision is missing/invalid/stale -> NEVER blocks; proceeds safely with
     *   `vision_available = false` and `target_detected = 0`.
     * - In STANDBY_5HZ mode, stale thresholds scale to max(active_max_age_ms, 350 ms).
     */
    std::optional<SyncedSensorBundle> synchronize_from_latest(
        uint64_t sync_ts_ns,
        const std::optional<VisionTarget>& vision,
        const std::optional<GpsRtk>& gps,
        const std::optional<RadarAlt>& radar,
        const std::optional<MotorImu>& motors,
        const std::optional<LidarScan>& lidar = std::nullopt,
        bool enforce_tolerance = true);

    [[nodiscard]] TimeSyncStats stats() const;
    [[nodiscard]] const CentroidTransformEngine& tf_engine() const noexcept { return tf_engine_; }

private:
    static constexpr std::size_t kSkewRingCapacity = 256U;

    [[nodiscard]] int64_t offset_ns_for(SyncSensor sensor) const noexcept;
    [[nodiscard]] static uint64_t effective_max_age_ns_for(const TimeSyncConfig& cfg,
                                                           bool standby_5hz,
                                                           SyncSensor sensor) noexcept;
    [[nodiscard]] static bool is_fresh(uint64_t sync_ts_ns,
                                       uint64_t sample_ts_ns,
                                       uint64_t max_age_ns) noexcept;
    [[nodiscard]] static uint64_t apply_offset_ns(uint64_t ts_ns, int64_t offset_ns) noexcept;

    TimeSyncConfig cfg_;
    CentroidTransformEngine tf_engine_;
    std::atomic<bool> standby_5hz_{false};
    std::array<std::atomic<int64_t>, 5U> clock_offsets_ns_{};
    std::atomic<uint64_t> bundle_counter_{0ULL};
    std::atomic<uint64_t> dropped_skew_{0ULL};
    std::atomic<uint64_t> dropped_stale_or_missing_{0ULL};
    std::atomic<uint64_t> partial_no_lidar_{0ULL};

    mutable std::mutex mutex_;
    std::array<double, kSkewRingCapacity> skew_ring_ms_{};
    std::size_t skew_ring_head_{0U};
    std::size_t skew_ring_count_{0U};
};

}  // namespace gokay
