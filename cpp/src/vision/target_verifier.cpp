#include "gokay/target_verifier.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

TargetVerifier::TargetVerifier(TargetVerifierConfig cfg) noexcept
    : cfg_(cfg) {}

void TargetVerifier::reset() noexcept {
    consecutive_hits_ = 0U;
    coast_count_ = 0U;
    locked_ = false;
    has_last_candidate_ = false;
    last_cand_x_m_ = 0.0f;
    last_cand_y_m_ = 0.0f;
    has_last_verified_ = false;
    last_verified_x_m_ = 0.0f;
    last_verified_y_m_ = 0.0f;
    last_verified_ns_ = 0ULL;
    rejected_count_ = 0ULL;
}

TargetVerificationOutput TargetVerifier::evaluate(const TargetCandidate& cand,
                                                  float altitude_agl_m,
                                                  uint64_t now_ns) noexcept {
    TargetVerificationOutput out{};

    if (!cand.detected) {
        if (locked_) {
            const bool within_timeout =
                (now_ns >= last_verified_ns_) &&
                ((now_ns - last_verified_ns_) <= cfg_.target_lost_timeout_ns);
            if (within_timeout && coast_count_ < cfg_.max_coast_frames) {
                ++coast_count_;
                out.is_locked = true;
                out.coasting = true;
                out.consecutive_hits = consecutive_hits_;
                out.est_x_m = last_verified_x_m_;
                out.est_y_m = last_verified_y_m_;
                return out;
            }
            locked_ = false;
            consecutive_hits_ = 0U;
            coast_count_ = 0U;
            has_last_candidate_ = false;
            out.reject_reason = TargetRejectReason::TargetLostTimeout;
            return out;
        }
        consecutive_hits_ = 0U;
        has_last_candidate_ = false;
        return out;
    }

    out.has_raw_target = true;

    // Gate 1: Finite & in-bounds pixels
    const float w = static_cast<float>(cand.width_px);
    const float h = static_cast<float>(cand.height_px);
    if (!std::isfinite(cand.u_px) || !std::isfinite(cand.v_px) ||
        cand.u_px < 0.0f || cand.v_px < 0.0f ||
        (w > 0.0f && cand.u_px > w) || (h > 0.0f && cand.v_px > h)) {
        ++rejected_count_;
        out.rejected = true;
        out.reject_reason = TargetRejectReason::InvalidPixel;
        out.is_locked = locked_ && (coast_count_ < cfg_.max_coast_frames);
        out.coasting = out.is_locked;
        out.consecutive_hits = consecutive_hits_;
        return out;
    }

    // Gate 2: Confidence threshold
    if (!std::isfinite(cand.confidence) || cand.confidence < cfg_.min_confidence) {
        ++rejected_count_;
        out.rejected = true;
        out.reject_reason = TargetRejectReason::LowConfidence;
        if (!locked_) {
            consecutive_hits_ = 0U;
        } else {
            ++coast_count_;
            if (coast_count_ > cfg_.max_coast_frames) {
                locked_ = false;
                consecutive_hits_ = 0U;
            }
        }
        out.is_locked = locked_;
        out.coasting = locked_;
        out.consecutive_hits = consecutive_hits_;
        return out;
    }

    // Gate 3: Engagement altitude cap
    if (altitude_agl_m > cfg_.max_engagement_alt_m) {
        ++rejected_count_;
        consecutive_hits_ = 0U;
        locked_ = false;
        has_last_candidate_ = false;
        out.rejected = true;
        out.reject_reason = TargetRejectReason::HighAltitude;
        return out;
    }

    const float eff_alt = std::max(0.5f, altitude_agl_m);
    const float cx = (w > 0.0f) ? (0.5f * w) : 320.0f;
    const float cy = (h > 0.0f) ? (0.5f * h) : 240.0f;
    const float est_x_m = ((cand.u_px - cx) / std::max(1.0f, cfg_.fx_px)) * eff_alt;
    const float est_y_m = ((cand.v_px - cy) / std::max(1.0f, cfg_.fy_px)) * eff_alt;
    out.est_x_m = est_x_m;
    out.est_y_m = est_y_m;

    // Gate 4: Spatial jump guard (> 1.2 m between consecutive candidates)
    if (has_last_candidate_) {
        const float jump_m = std::hypot(est_x_m - last_cand_x_m_, est_y_m - last_cand_y_m_);
        if (jump_m > cfg_.max_jump_m) {
            ++rejected_count_;
            out.rejected = true;
            out.reject_reason = TargetRejectReason::SpatialJump;
            if (locked_) {
                ++coast_count_;
                if (coast_count_ > cfg_.max_coast_frames) {
                    locked_ = false;
                    consecutive_hits_ = 0U;
                    has_last_candidate_ = false;
                }
            } else {
                consecutive_hits_ = 1U;
                last_cand_x_m_ = est_x_m;
                last_cand_y_m_ = est_y_m;
            }
            out.is_locked = locked_;
            out.coasting = locked_;
            out.consecutive_hits = consecutive_hits_;
            return out;
        }
    }

    // Gate 5: Valid consistent hit
    has_last_candidate_ = true;
    last_cand_x_m_ = est_x_m;
    last_cand_y_m_ = est_y_m;
    coast_count_ = 0U;
    ++consecutive_hits_;

    if (consecutive_hits_ >= cfg_.min_consecutive_frames) {
        locked_ = true;
        has_last_verified_ = true;
        last_verified_x_m_ = est_x_m;
        last_verified_y_m_ = est_y_m;
        last_verified_ns_ = now_ns;
    }

    out.is_locked = locked_;
    out.consecutive_hits = consecutive_hits_;
    return out;
}

VisionTarget TargetVerifier::to_shm_vision_target(const TargetCandidate& cand,
                                                  const TargetVerificationOutput& ver,
                                                  uint64_t seq,
                                                  uint64_t publish_ts_ns) noexcept {
    VisionTarget vt{};
    vt.seq = seq;
    vt.capture_ts_ns = cand.capture_ts_ns;
    vt.publish_ts_ns = publish_ts_ns;
    vt.frame_id = cand.frame_id;
    vt.track_id = cand.track_id;
    vt.u_px_q16 = static_cast<int32_t>(cand.u_px * 65536.0f);
    vt.v_px_q16 = static_cast<int32_t>(cand.v_px * 65536.0f);
    vt.conf_q16 = static_cast<uint32_t>(
        std::max(0.0f, std::min(1.0f, cand.confidence)) * 65536.0f);
    vt.proc_time_us = cand.proc_time_us;
    vt.width_px = cand.width_px;
    vt.height_px = cand.height_px;
    vt.target_detected = ver.has_raw_target ? 1U : 0U;
    vt.target_locked_3f = ver.is_locked ? 1U : 0U;
    vt.target_class = cand.target_class;
    vt.valid = (ver.has_raw_target || ver.is_locked) ? 1U : 0U;
    stamp_slot_crc32(vt);
    return vt;
}

VisionPipelineRunner::VisionPipelineRunner(NcnnYoloConfig yolo_cfg,
                                           TrackerConfig tracker_cfg,
                                           TargetVerifierConfig verifier_cfg)
    : detector_(std::move(yolo_cfg)),
      tracker_(tracker_cfg),
      verifier_(verifier_cfg) {}

bool VisionPipelineRunner::open_shm_writer(const std::string& shm_name) {
    shm_opened_ = shm_writer_.open(shm_name, ChannelId::VisionTarget);
    return shm_opened_;
}

void VisionPipelineRunner::close_shm(bool unlink_shm) noexcept {
    if (shm_opened_) {
        shm_writer_.close(unlink_shm);
        shm_opened_ = false;
    }
}

VisionStepResult VisionPipelineRunner::process_frame(const CameraFrame& frame,
                                                     float altitude_agl_m,
                                                     float dt_sec,
                                                     uint64_t now_ns) {
    VisionStepResult res{};
    const uint32_t interval = std::max(1U, detector_.config().keyframe_interval);
    const bool is_keyframe = (frame_counter_ % interval) == 0ULL;
    ++frame_counter_;

    res.is_keyframe = is_keyframe;
    if (is_keyframe) {
        const auto detections = detector_.detect(frame);
        res.tracks = tracker_.update(detections, dt_sec);
    } else {
        res.tracks = tracker_.predict_only(dt_sec);
    }

    res.primary_target = tracker_.select_primary_target();

    TargetCandidate cand{};
    cand.frame_id = static_cast<uint32_t>(frame.frame_id & 0xFFFFFFFFULL);
    cand.width_px = static_cast<uint16_t>(std::max(0, frame.width));
    cand.height_px = static_cast<uint16_t>(std::max(0, frame.height));
    cand.capture_ts_ns = frame.capture_ts_ns;
    cand.proc_time_us = is_keyframe ? static_cast<uint32_t>(detector_.last_inference_us()) : 0U;

    if (res.primary_target.has_value()) {
        cand.detected = true;
        cand.track_id = res.primary_target->track_id;
        cand.u_px = res.primary_target->cx;
        cand.v_px = res.primary_target->cy;
        cand.confidence = res.primary_target->confidence;
        cand.target_class = res.primary_target->target_class;
    }

    res.verification = verifier_.evaluate(cand, altitude_agl_m, now_ns);
    res.shm_slot = TargetVerifier::to_shm_vision_target(
        cand, res.verification, ++shm_seq_, now_ns);

    if (shm_opened_) {
        res.published_shm = shm_writer_.publish(res.shm_slot);
    }
    return res;
}

}  // namespace gokay
