#pragma once

#include "gokay/ncnn_yolo.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace gokay {

struct TrackerConfig {
    float iou_match_threshold{0.25f};
    uint32_t max_missed_frames{15U};
    uint32_t min_confirm_hits{2U};
    float process_noise_pos{1.0f};
    float process_noise_vel{4.0f};
    float meas_noise_pos{4.0f};
};

struct TrackedObject {
    uint32_t track_id{0U};
    float x{0.0f};
    float y{0.0f};
    float w{0.0f};
    float h{0.0f};
    float cx{0.0f};
    float cy{0.0f};
    float vx_px_s{0.0f};
    float vy_px_s{0.0f};
    float confidence{0.0f};
    int class_id{0};
    uint8_t target_class{GOKAY_TARGET_CLASS_VEHICLE};
    uint32_t age_frames{0U};
    uint32_t hits{0U};
    uint32_t missed_frames{0U};
    bool predicted_only{false};
};

/**
 * Core 1-2 C++20 Constant-Velocity Kalman + IoU Multi-Object Tracker (Issue #12).
 * Maintains stable track_id across NCNN keyframe detections (4-5 frame cadence)
 * and intermediate predict-only frames at 25-30 FPS.
 */
class KalmanIouTracker {
public:
    explicit KalmanIouTracker(TrackerConfig cfg = {}) noexcept;

    [[nodiscard]] static float compute_iou(float ax,
                                           float ay,
                                           float aw,
                                           float ah,
                                           float bx,
                                           float by,
                                           float bw,
                                           float bh) noexcept;

    void reset() noexcept;

    /** Advances all tracks using Kalman constant-velocity motion model (between keyframes). */
    std::vector<TrackedObject> predict_only(float dt_sec);

    /** Matches keyframe YOLO detections by maximum IoU and updates Kalman states. */
    std::vector<TrackedObject> update(const std::vector<YoloDetection>& detections, float dt_sec);

    [[nodiscard]] std::optional<TrackedObject> select_primary_target(
        uint8_t preferred_class = GOKAY_TARGET_CLASS_VEHICLE) const noexcept;

    [[nodiscard]] std::size_t active_track_count() const noexcept { return tracks_.size(); }

private:
    struct InternalTrack {
        uint32_t track_id{0U};
        float cx{0.0f};
        float cy{0.0f};
        float w{0.0f};
        float h{0.0f};
        float vx{0.0f};
        float vy{0.0f};
        float vw{0.0f};
        float vh{0.0f};
        float p_pos{10.0f};
        float p_vel{25.0f};
        float confidence{0.0f};
        int class_id{0};
        uint8_t target_class{GOKAY_TARGET_CLASS_VEHICLE};
        uint32_t age_frames{1U};
        uint32_t hits{1U};
        uint32_t missed_frames{0U};
        bool predicted_only{false};
    };

    void predict_track(InternalTrack& tr, float dt_sec) const noexcept;
    void prune_stale_tracks();
    [[nodiscard]] static TrackedObject to_public(const InternalTrack& tr) noexcept;

    TrackerConfig cfg_{};
    uint32_t next_track_id_{1U};
    std::vector<InternalTrack> tracks_{};
};

}  // namespace gokay
