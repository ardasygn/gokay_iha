#include "gokay/time_sync.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace gokay {

namespace {

constexpr uint64_t kNsPerMs = 1'000'000ULL;

constexpr std::size_t sensor_index(SyncSensor s) noexcept {
    return static_cast<std::size_t>(s);
}

}  // namespace

TimeSynchronizer::TimeSynchronizer(TimeSyncConfig cfg, CentroidTransformEngine tf_engine)
    : cfg_(cfg),
      tf_engine_(std::move(tf_engine)),
      standby_5hz_(cfg.standby_5hz) {
    for (auto& off : clock_offsets_ns_) {
        off.store(0, std::memory_order_relaxed);
    }
}

void TimeSynchronizer::set_sensor_clock_offset_ms(SyncSensor sensor, double offset_ms) noexcept {
    if (!std::isfinite(offset_ms)) {
        return;
    }
    clock_offsets_ns_[sensor_index(sensor)].store(
        static_cast<int64_t>(std::llround(offset_ms * static_cast<double>(kNsPerMs))),
        std::memory_order_relaxed);
}

double TimeSynchronizer::sensor_clock_offset_ms(SyncSensor sensor) const noexcept {
    return static_cast<double>(clock_offsets_ns_[sensor_index(sensor)].load(std::memory_order_relaxed)) /
           static_cast<double>(kNsPerMs);
}

void TimeSynchronizer::set_standby_5hz(bool standby) noexcept {
    standby_5hz_.store(standby, std::memory_order_relaxed);
}

bool TimeSynchronizer::is_standby_5hz() const noexcept {
    return standby_5hz_.load(std::memory_order_relaxed);
}

uint64_t TimeSynchronizer::effective_max_age_ns_for(const TimeSyncConfig& cfg,
                                                    bool standby_5hz,
                                                    SyncSensor sensor) noexcept {
    uint64_t active_ms = 150ULL;
    switch (sensor) {
        case SyncSensor::Vision: active_ms = cfg.active_max_age_vision_ms; break;
        case SyncSensor::Gps: active_ms = cfg.active_max_age_gps_ms; break;
        case SyncSensor::Radar: active_ms = cfg.active_max_age_radar_ms; break;
        case SyncSensor::Motors: active_ms = cfg.active_max_age_motors_ms; break;
        case SyncSensor::Lidar: active_ms = cfg.active_max_age_lidar_ms; break;
    }
    return config::effective_sensor_max_age_ms(active_ms, standby_5hz) * kNsPerMs;
}

uint64_t TimeSynchronizer::effective_max_age_ns(SyncSensor sensor) const noexcept {
    return effective_max_age_ns_for(cfg_, standby_5hz_.load(std::memory_order_relaxed), sensor);
}

int64_t TimeSynchronizer::offset_ns_for(SyncSensor sensor) const noexcept {
    return clock_offsets_ns_[sensor_index(sensor)].load(std::memory_order_relaxed);
}

uint64_t TimeSynchronizer::apply_offset_ns(uint64_t ts_ns, int64_t offset_ns) noexcept {
    if (offset_ns >= 0) {
        return ts_ns + static_cast<uint64_t>(offset_ns);
    }
    const uint64_t mag = static_cast<uint64_t>(-offset_ns);
    return (ts_ns > mag) ? (ts_ns - mag) : 0ULL;
}

bool TimeSynchronizer::is_fresh(uint64_t sync_ts_ns,
                                uint64_t sample_ts_ns,
                                uint64_t max_age_ns) noexcept {
    if (sync_ts_ns <= sample_ts_ns) {
        return true;
    }
    return (sync_ts_ns - sample_ts_ns) <= max_age_ns;
}

std::optional<SyncedSensorBundle> TimeSynchronizer::synchronize_from_latest(
    uint64_t sync_ts_ns,
    const std::optional<VisionTarget>& vision,
    const std::optional<GpsRtk>& gps,
    const std::optional<RadarAlt>& radar,
    const std::optional<MotorImu>& motors,
    const std::optional<LidarScan>& lidar,
    bool enforce_tolerance) {
    // Lock-free snapshot of atomic offsets & standby flag (ZERO heap alloc, ZERO locks on hot checks)
    const bool standby = standby_5hz_.load(std::memory_order_relaxed);
    const bool lidar_req = cfg_.lidar_required;
    const double tol_ms = cfg_.tolerance_ms;

    // Mandatory sensors: GPS, Radar, Motors
    if (!gps.has_value() || gps->valid == 0U ||
        !radar.has_value() || radar->valid == 0U ||
        !motors.has_value() || motors->valid == 0U) {
        dropped_stale_or_missing_.fetch_add(1ULL, std::memory_order_relaxed);
        return std::nullopt;
    }

    GpsRtk adj_gps = *gps;
    adj_gps.timestamp_ns = apply_offset_ns(gps->timestamp_ns, offset_ns_for(SyncSensor::Gps));
    RadarAlt adj_radar = *radar;
    adj_radar.timestamp_ns = apply_offset_ns(radar->timestamp_ns, offset_ns_for(SyncSensor::Radar));
    MotorImu adj_motors = *motors;
    adj_motors.timestamp_ns =
        apply_offset_ns(motors->timestamp_ns, offset_ns_for(SyncSensor::Motors));

    if (!is_fresh(sync_ts_ns, adj_gps.timestamp_ns,
                  effective_max_age_ns_for(cfg_, standby, SyncSensor::Gps)) ||
        !is_fresh(sync_ts_ns, adj_radar.timestamp_ns,
                  effective_max_age_ns_for(cfg_, standby, SyncSensor::Radar)) ||
        !is_fresh(sync_ts_ns, adj_motors.timestamp_ns,
                  effective_max_age_ns_for(cfg_, standby, SyncSensor::Motors))) {
        dropped_stale_or_missing_.fetch_add(1ULL, std::memory_order_relaxed);
        return std::nullopt;
    }

    std::array<uint64_t, 5U> timestamps{};
    std::size_t ts_count = 0U;
    timestamps[ts_count++] = adj_gps.timestamp_ns;
    timestamps[ts_count++] = adj_radar.timestamp_ns;
    timestamps[ts_count++] = adj_motors.timestamp_ns;

    // Vision is strictly non-blocking: missing or stale vision produces safe empty target
    VisionTarget adj_vision{};
    bool vision_available = false;
    if (vision.has_value() && vision->valid != 0U) {
        VisionTarget cand = *vision;
        cand.publish_ts_ns =
            apply_offset_ns(vision->publish_ts_ns, offset_ns_for(SyncSensor::Vision));
        if (is_fresh(sync_ts_ns, cand.publish_ts_ns,
                     effective_max_age_ns_for(cfg_, standby, SyncSensor::Vision))) {
            adj_vision = cand;
            vision_available = true;
            timestamps[ts_count++] = cand.publish_ts_ns;
        }
    }
    if (!vision_available) {
        adj_vision.publish_ts_ns = sync_ts_ns;
        adj_vision.capture_ts_ns = sync_ts_ns;
        adj_vision.target_detected = 0U;
        adj_vision.target_locked_3f = 0U;
        adj_vision.valid = 0U;
    }

    // Optional LiDAR
    std::optional<LidarScan> adj_lidar;
    bool lidar_available = false;
    if (lidar.has_value() && lidar->valid != 0U) {
        LidarScan cand = *lidar;
        cand.timestamp_ns =
            apply_offset_ns(lidar->timestamp_ns, offset_ns_for(SyncSensor::Lidar));
        if (is_fresh(sync_ts_ns, cand.timestamp_ns,
                     effective_max_age_ns_for(cfg_, standby, SyncSensor::Lidar))) {
            adj_lidar = cand;
            lidar_available = true;
            timestamps[ts_count++] = cand.timestamp_ns;
        }
    }
    if (lidar_req && !lidar_available) {
        dropped_stale_or_missing_.fetch_add(1ULL, std::memory_order_relaxed);
        return std::nullopt;
    }

    uint64_t min_ts = timestamps[0];
    uint64_t max_ts = timestamps[0];
    for (std::size_t i = 1U; i < ts_count; ++i) {
        min_ts = std::min(min_ts, timestamps[i]);
        max_ts = std::max(max_ts, timestamps[i]);
    }
    const double max_skew_ms =
        static_cast<double>(max_ts - min_ts) / static_cast<double>(kNsPerMs);

    if (enforce_tolerance && max_skew_ms > tol_ms) {
        dropped_skew_.fetch_add(1ULL, std::memory_order_relaxed);
        return std::nullopt;
    }

    // Geometric transforms (reject NaN/Inf cleanly; zero heap allocation)
    const auto centroid_alt = tf_engine_.compute_centroid_altitude_agl(adj_radar, adj_motors);
    const auto centroid_ned = tf_engine_.compute_centroid_ned_from_gps(adj_gps, adj_motors);
    if (!centroid_alt.has_value() || !centroid_ned.has_value()) {
        dropped_stale_or_missing_.fetch_add(1ULL, std::memory_order_relaxed);
        return std::nullopt;
    }

    std::optional<Vec3d> target_offset;
    if (vision_available) {
        target_offset = tf_engine_.compute_target_offset_from_centroid(
            adj_vision, *centroid_alt, adj_motors);
    }

    std::optional<Vec3d> obs_vec;
    double obs_dist = 99.0;
    if (adj_lidar.has_value()) {
        const auto est = tf_engine_.compute_obstacle_from_centroid(*adj_lidar);
        if (est.has_value()) {
            obs_vec = est->vector_frd_m;
            obs_dist = est->distance_m;
        }
    }

    const uint64_t bundle_id = bundle_counter_.fetch_add(1ULL, std::memory_order_relaxed) + 1ULL;
    if (!lidar_available) {
        partial_no_lidar_.fetch_add(1ULL, std::memory_order_relaxed);
    }

    // Single short lock to record skew into fixed 256-entry ring buffer (ZERO heap alloc)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        skew_ring_ms_[skew_ring_head_] = max_skew_ms;
        skew_ring_head_ = (skew_ring_head_ + 1U) % kSkewRingCapacity;
        if (skew_ring_count_ < kSkewRingCapacity) {
            ++skew_ring_count_;
        }
    }

    SyncedSensorBundle bundle{};
    bundle.bundle_id = bundle_id;
    bundle.sync_timestamp_ns = sync_ts_ns;
    bundle.max_time_skew_ms = max_skew_ms;
    bundle.vision = adj_vision;
    bundle.gps = adj_gps;
    bundle.radar = adj_radar;
    bundle.motors = adj_motors;
    bundle.lidar = adj_lidar;
    bundle.vision_available = vision_available;
    bundle.lidar_available = lidar_available;
    bundle.centroid_ned_m = *centroid_ned;
    bundle.centroid_altitude_agl_m = *centroid_alt;
    bundle.target_offset_from_centroid_m = target_offset;
    bundle.obstacle_from_centroid_m = obs_vec;
    bundle.obstacle_distance_from_centroid_m = obs_dist;
    return bundle;
}

TimeSyncStats TimeSynchronizer::stats() const {
    TimeSyncStats out{};
    out.synced_bundles = bundle_counter_.load(std::memory_order_relaxed);
    out.dropped_skew = dropped_skew_.load(std::memory_order_relaxed);
    out.dropped_stale_or_missing = dropped_stale_or_missing_.load(std::memory_order_relaxed);
    out.partial_no_lidar = partial_no_lidar_.load(std::memory_order_relaxed);

    std::array<double, kSkewRingCapacity> sorted{};
    std::size_t n = 0U;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        n = skew_ring_count_;
        for (std::size_t i = 0U; i < n; ++i) {
            sorted[i] = skew_ring_ms_[i];
        }
    }

    if (n > 0U) {
        std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(n));
        double sum = 0.0;
        for (std::size_t i = 0U; i < n; ++i) {
            sum += sorted[i];
        }
        const std::size_t p95_idx = std::min(
            n - 1U, static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(n))) - 1U);
        out.skew_avg_ms = sum / static_cast<double>(n);
        out.skew_p95_ms = sorted[p95_idx];
        out.skew_max_ms = sorted[n - 1U];
    }
    return out;
}

}  // namespace gokay
