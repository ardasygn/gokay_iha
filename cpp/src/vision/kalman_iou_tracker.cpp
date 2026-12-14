#include "gokay/kalman_iou_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace gokay {

KalmanIouTracker::KalmanIouTracker(TrackerConfig cfg) noexcept
    : cfg_(cfg) {}

float KalmanIouTracker::compute_iou(float ax,
                                    float ay,
                                    float aw,
                                    float ah,
                                    float bx,
                                    float by,
                                    float bw,
                                    float bh) noexcept {
    if (aw <= 0.0f || ah <= 0.0f || bw <= 0.0f || bh <= 0.0f) {
        return 0.0f;
    }
    const float ix1 = std::max(ax, bx);
    const float iy1 = std::max(ay, by);
    const float ix2 = std::min(ax + aw, bx + bw);
    const float iy2 = std::min(ay + ah, by + bh);
    const float iw = std::max(0.0f, ix2 - ix1);
    const float ih = std::max(0.0f, iy2 - iy1);
    const float inter = iw * ih;
    const float uni = aw * ah + bw * bh - inter;
    return (uni > 1e-6f) ? (inter / uni) : 0.0f;
}

void KalmanIouTracker::reset() noexcept {
    tracks_.clear();
    next_track_id_ = 1U;
}

void KalmanIouTracker::predict_track(InternalTrack& tr, float dt_sec) const noexcept {
    const float dt = std::max(0.001f, std::min(0.25f, dt_sec));
    tr.cx += tr.vx * dt;
    tr.cy += tr.vy * dt;
    tr.w = std::max(4.0f, tr.w + tr.vw * dt);
    tr.h = std::max(4.0f, tr.h + tr.vh * dt);

    tr.p_pos += tr.p_vel * dt * dt + cfg_.process_noise_pos;
    tr.p_vel += cfg_.process_noise_vel * dt;
}

void KalmanIouTracker::prune_stale_tracks() {
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(), [&](const InternalTrack& tr) {
            return tr.missed_frames > cfg_.max_missed_frames;
        }),
        tracks_.end());
}

TrackedObject KalmanIouTracker::to_public(const InternalTrack& tr) noexcept {
    TrackedObject obj{};
    obj.track_id = tr.track_id;
    obj.cx = tr.cx;
    obj.cy = tr.cy;
    obj.w = tr.w;
    obj.h = tr.h;
    obj.x = tr.cx - 0.5f * tr.w;
    obj.y = tr.cy - 0.5f * tr.h;
    obj.vx_px_s = tr.vx;
    obj.vy_px_s = tr.vy;
    obj.confidence = tr.confidence;
    obj.class_id = tr.class_id;
    obj.target_class = tr.target_class;
    obj.age_frames = tr.age_frames;
    obj.hits = tr.hits;
    obj.missed_frames = tr.missed_frames;
    obj.predicted_only = tr.predicted_only;
    return obj;
}

std::vector<TrackedObject> KalmanIouTracker::predict_only(float dt_sec) {
    std::vector<TrackedObject> out;
    out.reserve(tracks_.size());
    for (auto& tr : tracks_) {
        predict_track(tr, dt_sec);
        ++tr.age_frames;
        tr.predicted_only = true;
        out.push_back(to_public(tr));
    }
    return out;
}

std::vector<TrackedObject> KalmanIouTracker::update(const std::vector<YoloDetection>& detections,
                                                    float dt_sec) {
    const float dt = std::max(0.001f, std::min(0.25f, dt_sec));
    for (auto& tr : tracks_) {
        predict_track(tr, dt);
        ++tr.age_frames;
        tr.predicted_only = true;
    }

    std::vector<bool> track_matched(tracks_.size(), false);
    std::vector<bool> det_matched(detections.size(), false);

    struct MatchPair {
        float iou{0.0f};
        std::size_t tr_idx{0U};
        std::size_t det_idx{0U};
    };
    std::vector<MatchPair> pairs;
    pairs.reserve(tracks_.size() * detections.size());

    for (std::size_t ti = 0U; ti < tracks_.size(); ++ti) {
        const float tx = tracks_[ti].cx - 0.5f * tracks_[ti].w;
        const float ty = tracks_[ti].cy - 0.5f * tracks_[ti].h;
        for (std::size_t di = 0U; di < detections.size(); ++di) {
            const float iou = compute_iou(
                tx, ty, tracks_[ti].w, tracks_[ti].h,
                detections[di].x, detections[di].y, detections[di].w, detections[di].h);
            if (iou >= cfg_.iou_match_threshold) {
                pairs.push_back(MatchPair{iou, ti, di});
            }
        }
    }

    std::sort(pairs.begin(), pairs.end(), [](const MatchPair& a, const MatchPair& b) {
        return a.iou > b.iou;
    });

    for (const auto& mp : pairs) {
        if (track_matched[mp.tr_idx] || det_matched[mp.det_idx]) {
            continue;
        }
        track_matched[mp.tr_idx] = true;
        det_matched[mp.det_idx] = true;

        auto& tr = tracks_[mp.tr_idx];
        const auto& det = detections[mp.det_idx];

        const float meas_cx = det.x + 0.5f * det.w;
        const float meas_cy = det.y + 0.5f * det.h;
        const float meas_w = std::max(4.0f, det.w);
        const float meas_h = std::max(4.0f, det.h);

        const float innov_cx = meas_cx - tr.cx;
        const float innov_cy = meas_cy - tr.cy;
        const float innov_w = meas_w - tr.w;
        const float innov_h = meas_h - tr.h;

        // Scalar steady Kalman gain update for position and velocity
        const float s = tr.p_pos + cfg_.meas_noise_pos;
        const float k_pos = (s > 1e-6f) ? (tr.p_pos / s) : 0.5f;
        const float k_vel = 0.65f / dt;

        tr.cx += k_pos * innov_cx;
        tr.cy += k_pos * innov_cy;
        tr.w = std::max(4.0f, tr.w + k_pos * innov_w);
        tr.h = std::max(4.0f, tr.h + k_pos * innov_h);

        tr.vx = 0.4f * tr.vx + 0.6f * (k_vel * k_pos * innov_cx + innov_cx / dt);
        tr.vy = 0.4f * tr.vy + 0.6f * (k_vel * k_pos * innov_cy + innov_cy / dt);
        tr.vw = 0.7f * tr.vw + 0.3f * (innov_w / dt);
        tr.vh = 0.7f * tr.vh + 0.3f * (innov_h / dt);

        tr.p_pos = (1.0f - k_pos) * tr.p_pos;
        tr.confidence = det.confidence;
        tr.class_id = det.class_id;
        tr.target_class = det.target_class;
        ++tr.hits;
        tr.missed_frames = 0U;
        tr.predicted_only = false;
    }

    for (std::size_t ti = 0U; ti < tracks_.size(); ++ti) {
        if (!track_matched[ti]) {
            ++tracks_[ti].missed_frames;
        }
    }

    for (std::size_t di = 0U; di < detections.size(); ++di) {
        if (det_matched[di]) {
            continue;
        }
        const auto& det = detections[di];
        InternalTrack nt{};
        nt.track_id = next_track_id_++;
        nt.cx = det.x + 0.5f * det.w;
        nt.cy = det.y + 0.5f * det.h;
        nt.w = std::max(4.0f, det.w);
        nt.h = std::max(4.0f, det.h);
        nt.confidence = det.confidence;
        nt.class_id = det.class_id;
        nt.target_class = det.target_class;
        tracks_.push_back(nt);
    }

    prune_stale_tracks();

    std::vector<TrackedObject> out;
    out.reserve(tracks_.size());
    for (const auto& tr : tracks_) {
        if (tr.hits >= cfg_.min_confirm_hits || tr.missed_frames == 0U) {
            out.push_back(to_public(tr));
        }
    }
    return out;
}

std::optional<TrackedObject> KalmanIouTracker::select_primary_target(
    uint8_t preferred_class) const noexcept {
    if (tracks_.empty()) {
        return std::nullopt;
    }

    const InternalTrack* best = nullptr;
    for (const auto& tr : tracks_) {
        if (best == nullptr) {
            best = &tr;
            continue;
        }
        const bool tr_pref = (tr.target_class == preferred_class);
        const bool best_pref = (best->target_class == preferred_class);
        if (tr_pref != best_pref) {
            if (tr_pref) {
                best = &tr;
            }
            continue;
        }
        if (tr.hits != best->hits) {
            if (tr.hits > best->hits) {
                best = &tr;
            }
        } else if (tr.confidence > best->confidence) {
            best = &tr;
        }
    }

    if (best == nullptr) {
        return std::nullopt;
    }
    return to_public(*best);
}

}  // namespace gokay
