#pragma once

#include "gokay/config.hpp"
#include "gokay/kalman_iou_tracker.hpp"
#include "gokay/ncnn_yolo.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace gokay {

enum class TargetRejectReason : uint8_t {
    None = 0,
    InvalidPixel = 1,
    LowConfidence = 2,
    HighAltitude = 3,
    SpatialJump = 4,
    TargetLostTimeout = 5,
};

struct TargetVerifierConfig {
    float min_confidence{0.45f};
    float max_engagement_alt_m{20.0f};
    uint32_t min_consecutive_frames{3U};
    float max_jump_m{1.2f};
    uint64_t target_lost_timeout_ns{1'500'000'000ULL};
    uint32_t max_coast_frames{2U};
    float fx_px{600.0f};
    float fy_px{600.0f};
};

struct TargetCandidate {
    bool detected{false};
    uint32_t frame_id{0U};
    uint32_t track_id{0U};
    float u_px{0.0f};
    float v_px{0.0f};
    float confidence{0.0f};
    uint16_t width_px{640U};
    uint16_t height_px{480U};
    uint8_t target_class{GOKAY_TARGET_CLASS_VEHICLE};
    uint32_t proc_time_us{0U};
    uint64_t capture_ts_ns{0ULL};
};

struct TargetVerificationOutput {
    bool has_raw_target{false};
    bool is_locked{false};
    bool coasting{false};
    bool rejected{false};
    TargetRejectReason reject_reason{TargetRejectReason::None};
    uint32_t consecutive_hits{0U};
    float est_x_m{0.0f};
    float est_y_m{0.0f};
};

/**
 * Core 1-2 C++20 Multi-Frame Vision TargetVerifier (Issue #12).
 * Enforces pixel bounds, confidence threshold, engagement altitude gate,
 * 3-consecutive-frame lock, 1.2 m spatial jump rejection, and bounded coasting.
 */
class TargetVerifier {
public:
    explicit TargetVerifier(TargetVerifierConfig cfg = {}) noexcept;

    void reset() noexcept;

    [[nodiscard]] TargetVerificationOutput evaluate(const TargetCandidate& cand,
                                                    float altitude_agl_m,
                                                    uint64_t now_ns) noexcept;

    [[nodiscard]] static VisionTarget to_shm_vision_target(
        const TargetCandidate& cand,
        const TargetVerificationOutput& ver,
        uint64_t seq,
        uint64_t publish_ts_ns) noexcept;

    [[nodiscard]] uint64_t rejected_false_positive_count() const noexcept {
        return rejected_count_;
    }
    [[nodiscard]] bool is_locked() const noexcept { return locked_; }

private:
    TargetVerifierConfig cfg_{};
    uint32_t consecutive_hits_{0U};
    uint32_t coast_count_{0U};
    bool locked_{false};
    bool has_last_candidate_{false};
    float last_cand_x_m_{0.0f};
    float last_cand_y_m_{0.0f};
    bool has_last_verified_{false};
    float last_verified_x_m_{0.0f};
    float last_verified_y_m_{0.0f};
    uint64_t last_verified_ns_{0ULL};
    uint64_t rejected_count_{0ULL};
};

struct VisionStepResult {
    bool is_keyframe{false};
    std::vector<TrackedObject> tracks{};
    std::optional<TrackedObject> primary_target{};
    TargetVerificationOutput verification{};
    VisionTarget shm_slot{};
    bool published_shm{false};
};

/**
 * Orchestrates Core 1-2 async NCNN keyframes (every keyframe_interval frames) +
 * Kalman/IoU intermediate frame tracking + TargetVerifier + SHM_VISION_TARGET (0x09) writer.
 */
class VisionPipelineRunner {
public:
    VisionPipelineRunner(NcnnYoloConfig yolo_cfg = {},
                         TrackerConfig tracker_cfg = {},
                         TargetVerifierConfig verifier_cfg = {});

    bool open_shm_writer(const std::string& shm_name = std::string(config::kShmVisionTarget));
    void close_shm(bool unlink_shm = false) noexcept;

    NcnnYoloEngine& detector() noexcept { return detector_; }
    KalmanIouTracker& tracker() noexcept { return tracker_; }
    TargetVerifier& verifier() noexcept { return verifier_; }

    VisionStepResult process_frame(const CameraFrame& frame,
                                   float altitude_agl_m,
                                   float dt_sec,
                                   uint64_t now_ns);

private:
    NcnnYoloEngine detector_;
    KalmanIouTracker tracker_;
    TargetVerifier verifier_;
    ShmTripleWriter<VisionTarget> shm_writer_{};
    bool shm_opened_{false};
    uint64_t frame_counter_{0ULL};
    uint64_t shm_seq_{0ULL};
};

}  // namespace gokay
