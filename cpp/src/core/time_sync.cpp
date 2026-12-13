#include "gokay/time_sync.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace gokay {

namespace {

constexpr std::size_t kMaxSkewHistory = 10000U;
constexpr uint64_t kNsPerMs = 1'000'000ULL;

std::size_t sensor_index(SyncSensor s) noexcept {
    return static_cast<std::size_t>(s);
}

}  // namespace

TimeSynchronizer::TimeSynchronizer(TimeSyncConfig cfg, CentroidTransformEngine tf_engine)
    : cfg_(cfg), tf_engine_(std::move(tf_engine)) {}

void TimeSynchronizer::set_sensor_clock_offset_ms(SyncSensor sensor, double offset_ms) noexcept {
    if (!std::isfinite(offset_ms)) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    clock_offsets_ns_[sensor_index(sensor)] =
        static_cast<int64_t>(std::llround(offset_ms * static_cast<double>(kNsPerMs)));
}

double TimeSynchronizer::sensor_clock_offset_ms(SyncSensor sensor) const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<double>(clock_offsets_ns_[sensor_index(sensor)]) /
           static_cast<double>(kNsPerMs);
}

void TimeSynchronizer::set_standby_5hz(bool standby) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    cfg_.standby_5hz = standby;
}

bool TimeSynchronizer::is_standby_5hz() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return cfg_.standby_5hz;
}

uint64_t TimeSynchronizer::effective_max_age_ns(SyncSensor sensor) const noexcept {
    uint64_t active_ms = 150ULL;
    switch (sensor) {
        case SyncSensor::Vision: active_ms = cfg_.active_max_age_vision_ms; break;
        case SyncSensor::Gps: active_ms = cfg_.active_max_age_gps_ms; break;
        case SyncSensor::Radar: active_ms = cfg_.active_max_age_radar_ms; break;
        case SyncSensor::Motors: active_ms = cfg_.active_max_age_motors_ms; break;
        case SyncSensor::Lidar: active_ms = cfg_.active_max_age_lidar_ms; break;
    }
    return config::effective_sensor_max_age_ms(active_ms, cfg_.standby_5hz) * kNsPerMs;
}

int64_t TimeSynchronizer::offset_ns_for(SyncSensor sensor) const noexcept {
    return clock_offsets_ns_[sensor_index(sensor)];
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
                                SyncSensor sensor) const noexcept {
    if (sync_ts_ns <= sample_ts_ns) {
        return true;
    }
    return (sync_ts_ns - sample_ts_ns) <= effective_max_age_ns(sensor);
}

std::optional<SyncedSensorBundle> TimeSynchronizer::synchronize_from_latest(
    uint64_t sync_ts_ns,
    const std::optional<VisionTarget>& vision,
    const std::optional<GpsRtk>& gps,
    const std::optional<RadarAlt>& radar,
    const std::optional<MotorImu>& motors,
    const std::optional<LidarScan>& lidar,
    bool enforce_tolerance) {
    int64_t offsets[5]{};
    bool standby = false;
    bool lidar_req = false;
    double tol_ms = 40.0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (std::size_t i = 0U; i < 5U; ++i) {
            offsets[i] = clock_offsets_ns_[i];
        }
        standby = cfg_.standby_5hz;
        lidar_req = cfg_.lidar_required;
        tol_ms = cfg_.tolerance_ms;
    }
    (void)standby;  // effective_max_age_ns reads cfg_ cleanly under lock below

    // Mandatory sensors: GPS, Radar, Motors
    if (!gps.has_value() || gps->valid == 0U ||
        !radar.has_value() || radar->valid == 0U ||
        !motors.has_value() || motors->valid == 0U) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++dropped_stale_or_missing_;
        return std::nullopt;
    }

    GpsRtk adj_gps = *gps;
    adj_gps.timestamp_ns = apply_offset_ns(gps->timestamp_ns, offsets[sensor_index(SyncSensor::Gps)]);
    RadarAlt adj_radar = *radar;
    adj_radar.timestamp_ns =
        apply_offset_ns(radar->timestamp_ns, offsets[sensor_index(SyncSensor::Radar)]);
    MotorImu adj_motors = *motors;
    adj_motors.timestamp_ns =
        apply_offset_ns(motors->timestamp_ns, offsets[sensor_index(SyncSensor::Motors)]);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!is_fresh(sync_ts_ns, adj_gps.timestamp_ns, SyncSensor::Gps) ||
            !is_fresh(sync_ts_ns, adj_radar.timestamp_ns, SyncSensor::Radar) ||
            !is_fresh(sync_ts_ns, adj_motors.timestamp_ns, SyncSensor::Motors)) {
            ++dropped_stale_or_missing_;
            return std::nullopt;
        }
    }

    std::vector<uint64_t> timestamps{
        adj_gps.timestamp_ns,
        adj_radar.timestamp_ns,
        adj_motors.timestamp_ns,
    };

    // Vision is strictly non-blocking: missing or stale vision produces safe empty target
    VisionTarget adj_vision{};
    bool vision_available = false;
    if (vision.has_value() && vision->valid != 0U) {
        VisionTarget cand = *vision;
        cand.publish_ts_ns =
            apply_offset_ns(vision->publish_ts_ns, offsets[sensor_index(SyncSensor::Vision)]);
        std::lock_guard<std::mutex> lock(mutex_);
        if (is_fresh(sync_ts_ns, cand.publish_ts_ns, SyncSensor::Vision)) {
            adj_vision = cand;
            vision_available = true;
            timestamps.push_back(cand.publish_ts_ns);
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
            apply_offset_ns(lidar->timestamp_ns, offsets[sensor_index(SyncSensor::Lidar)]);
        std::lock_guard<std::mutex> lock(mutex_);
        if (is_fresh(sync_ts_ns, cand.timestamp_ns, SyncSensor::Lidar)) {
            adj_lidar = cand;
            lidar_available = true;
            timestamps.push_back(cand.timestamp_ns);
        }
    }
    if (lidar_req && !lidar_available) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++dropped_stale_or_missing_;
        return std::nullopt;
    }

    const auto [min_it, max_it] = std::minmax_element(timestamps.begin(), timestamps.end());
    const double max_skew_ms =
        static_cast<double>(*max_it - *min_it) / static_cast<double>(kNsPerMs);

    if (enforce_tolerance && max_skew_ms > tol_ms) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++dropped_skew_;
        return std::nullopt;
    }

    // Geometric transforms (reject NaN/Inf cleanly)
    const auto centroid_alt = tf_engine_.compute_centroid_altitude_agl(adj_radar, adj_motors);
    const auto centroid_ned = tf_engine_.compute_centroid_ned_from_gps(adj_gps, adj_motors);
    if (!centroid_alt.has_value() || !centroid_ned.has_value()) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++dropped_stale_or_missing_;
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

    uint64_t bundle_id = 0ULL;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++bundle_counter_;
        bundle_id = bundle_counter_;
        if (skew_samples_ms_.size() >= kMaxSkewHistory) {
            skew_samples_ms_.pop_front();
        }
        skew_samples_ms_.push_back(max_skew_ms);
        if (!lidar_available) {
            ++partial_no_lidar_;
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
    std::lock_guard<std::mutex> lock(mutex_);
    TimeSyncStats out{};
    out.synced_bundles = bundle_counter_;
    out.dropped_skew = dropped_skew_;
    out.dropped_stale_or_missing = dropped_stale_or_missing_;
    out.partial_no_lidar = partial_no_lidar_;

    if (!skew_samples_ms_.empty()) {
        std::vector<double> sorted(skew_samples_ms_.begin(), skew_samples_ms_.end());
        std::sort(sorted.begin(), sorted.end());
        double sum = 0.0;
        for (double v : sorted) {
            sum += v;
        }
        const std::size_t n = sorted.size();
        const std::size_t p95_idx = std::min(
            n - 1U, static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(n))) - 1U);
        out.skew_avg_ms = sum / static_cast<double>(n);
        out.skew_p95_ms = sorted[p95_idx];
        out.skew_max_ms = sorted.back();
    }
    return out;
}

}  // namespace gokay
