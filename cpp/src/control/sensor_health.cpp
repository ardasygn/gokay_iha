#include "gokay/sensor_health.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

SensorHealthSnapshot SensorHealthEvaluator::evaluate(const SyncedSensorBundle& bundle,
                                                     bool gps_spoof_active,
                                                     bool camera_target_verified) noexcept {
    uint32_t reasons = health_reason::kNone;
    const double alt_m = bundle.centroid_altitude_agl_m;

    // 1. GPS Confidence [0.0, 1.0]
    float gps_score = 0.0f;
    const float hdop = static_cast<float>(bundle.gps.hdop_cm) / 100.0f;
    if (gps_spoof_active) {
        gps_score = 0.0f;
        reasons |= health_reason::kGpsSpoof;
    } else if (bundle.gps.valid == 0U ||
               bundle.gps.fix_type < cfg_.min_gps_fix_type ||
               hdop > cfg_.max_gps_hdop) {
        gps_score = 0.0f;
        reasons |= health_reason::kGpsFixLost;
    } else if (bundle.gps.fix_type >= 6U && hdop <= 1.0f) {
        gps_score = 1.0f;
    } else {
        const float fix_factor =
            std::clamp(static_cast<float>(bundle.gps.fix_type) / 6.0f, 0.45f, 1.0f);
        const float hdop_factor =
            std::max(0.5f, 1.0f - std::max(0.0f, hdop - 0.8f) * 0.25f);
        gps_score = std::clamp(fix_factor * hdop_factor, 0.35f, 0.85f);
        reasons |= health_reason::kGpsDegraded;
    }

    // 2. Optional LiDAR Confidence (BOM-aware: missing unconfigured LiDAR -> 1.0 nominal)
    float lidar_score = 1.0f;
    if (!bundle.lidar_available || !bundle.lidar.has_value()) {
        if ((cfg_.lidar_installed || lidar_ever_healthy_) && alt_m >= 0.50) {
            lidar_score = 0.0f;
            reasons |= health_reason::kLidarStreamLost;
        } else {
            lidar_score = cfg_.lidar_installed ? 0.85f : 1.0f;
        }
    } else {
        const auto& lid = *bundle.lidar;
        if (lid.valid == 0U || lid.min_dist_mm < 0 || lid.points_count < cfg_.min_lidar_points) {
            if (cfg_.lidar_installed || lidar_ever_healthy_) {
                lidar_score = 0.0f;
                reasons |= health_reason::kLidarBlinded;
            } else {
                lidar_score = 1.0f;
            }
        } else {
            lidar_ever_healthy_ = true;
            if (lid.points_count >= 50U) {
                lidar_score = 1.0f;
            } else {
                lidar_score = 0.35f + 0.30f * (static_cast<float>(lid.points_count) / 50.0f);
                reasons |= health_reason::kLidarSparse;
            }
        }
    }

    // 3. Primary Surface Rangefinder / Radar (TFmini-S / TF02-Pro / MAVDist)
    float radar_score = 0.0f;
    const float raw_qual = static_cast<float>(bundle.radar.signal_quality_pct) / 100.0f;
    if (bundle.radar.valid == 0U || bundle.radar.surface_dist_mm < 0 || raw_qual < 0.25f) {
        radar_score = 0.0f;
        reasons |= health_reason::kRadarUnreliable;
    } else {
        radar_score = std::clamp(raw_qual, 0.0f, 1.0f);
        if (radar_score < 0.70f) {
            reasons |= health_reason::kRadarDegraded;
        }
    }

    // 4. Downward Camera Confidence (empty/absent Vision never forces fault!)
    float camera_score = 1.0f;
    if (bundle.vision_available && bundle.vision.target_detected != 0U) {
        const float u_px = static_cast<float>(bundle.vision.u_px_q16) / 65536.0f;
        const float v_px = static_cast<float>(bundle.vision.v_px_q16) / 65536.0f;
        const float conf = static_cast<float>(bundle.vision.conf_q16) / 65536.0f;
        if (bundle.vision.valid != 0U &&
            u_px >= 0.0f && u_px <= static_cast<float>(bundle.vision.width_px) &&
            v_px >= 0.0f && v_px <= static_cast<float>(bundle.vision.height_px) &&
            conf >= cfg_.min_camera_confidence) {
            camera_score = std::clamp(conf, 0.70f, 1.0f);
        } else {
            camera_score = 0.35f;
            reasons |= health_reason::kCameraFalsePositive;
        }
    }

    // 5. Quadcopter ESC Asymmetric Zero-RPM Propulsion Loss Detection (FI-14)
    bool propulsion_loss = false;
    if (bundle.motors.valid != 0U &&
        bundle.motors.armed != 0U &&
        bundle.motors.throttle_cpct >= 2500U) {
        const std::size_t mcount =
            std::min<std::size_t>(bundle.motors.motor_count, GOKAY_MAX_ESC_CHANNELS);
        if (mcount >= 2U) {
            bool any_spinning = false;
            bool any_stopped = false;
            for (std::size_t i = 0U; i < mcount; ++i) {
                if (bundle.motors.rpm[i] >= 1000U) {
                    any_spinning = true;
                } else if (bundle.motors.rpm[i] == 0U) {
                    any_stopped = true;
                }
            }
            if (any_spinning && any_stopped) {
                propulsion_loss = true;
                reasons |= health_reason::kPropulsionLoss;
            }
        }
    }

    // 6. Controlled Degradation Mode
    const bool vision_fallback_eligible =
        (gps_score == 0.0f) &&
        camera_target_verified &&
        (alt_m <= cfg_.precision_landing_max_alt_m) &&
        (radar_score >= 0.70f);

    DegradationMode mode = DegradationMode::Nominal;
    if (propulsion_loss ||
        (gps_score == 0.0f && !vision_fallback_eligible) ||
        ((cfg_.lidar_installed || lidar_ever_healthy_) && lidar_score == 0.0f && alt_m >= 0.50) ||
        (radar_score == 0.0f && alt_m >= 0.50)) {
        mode = DegradationMode::EmergencyHold;
    } else if (radar_score < 0.40f && alt_m >= 0.50) {
        mode = DegradationMode::RtlRequired;
    } else if (vision_fallback_eligible) {
        mode = DegradationMode::DegradedVisionOnly;
    } else if (std::min({gps_score, lidar_score, radar_score}) < 0.70f) {
        mode = DegradationMode::DegradedCautious;
    }

    SensorHealthSnapshot snap{};
    snap.timestamp_ns = bundle.sync_timestamp_ns;
    snap.gps_score = gps_score;
    snap.lidar_score = lidar_score;
    snap.radar_score = radar_score;
    snap.camera_score = camera_score;
    snap.overall_score =
        0.30f * gps_score + 0.25f * lidar_score + 0.25f * radar_score + 0.20f * camera_score;
    snap.mode = mode;
    snap.reason_flags = reasons;

    mode_changed_ = (mode != prev_mode_);
    prev_mode_ = mode;
    last_ = snap;
    return snap;
}

}  // namespace gokay
