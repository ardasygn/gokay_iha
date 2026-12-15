#include "gokay/entrapment_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gokay {

EntrapmentDetector::EntrapmentDetector(EntrapmentConfig cfg) noexcept
    : cfg_(cfg) {}

void EntrapmentDetector::reset() noexcept {
    head_ = 0U;
    count_ = 0U;
    trapped_latched_ = false;
    trapped_start_ns_ = 0ULL;
    last_status_ = EntrapmentStatus{};
}

EntrapmentStatus EntrapmentDetector::update(const EntrapmentSample& sample) noexcept {
    ring_[head_] = sample;
    head_ = (head_ + 1U) % kRingCap;
    if (count_ < kRingCap) {
        ++count_;
    }

    const uint64_t now_ns = sample.timestamp_ns;
    const uint64_t cutoff_ns = (now_ns > cfg_.window_ns) ? (now_ns - cfg_.window_ns) : 0ULL;

    float min_n = std::numeric_limits<float>::max();
    float max_n = std::numeric_limits<float>::lowest();
    float min_e = std::numeric_limits<float>::max();
    float max_e = std::numeric_limits<float>::lowest();
    double ca_mag_sum = 0.0;
    std::size_t ca_samples = 0U;
    std::size_t in_window = 0U;
    uint64_t oldest_in_win = now_ns;
    uint32_t switches = 0U;
    int32_t prev_id = -1;
    bool has_prev_id = false;

    const std::size_t start = (count_ == kRingCap) ? head_ : 0U;
    for (std::size_t k = 0U; k < count_; ++k) {
        const auto& s = ring_[(start + k) % kRingCap];
        if (s.timestamp_ns < cutoff_ns) {
            continue;
        }
        ++in_window;
        if (in_window == 1U || s.timestamp_ns < oldest_in_win) {
            oldest_in_win = s.timestamp_ns;
        }
        min_n = std::min(min_n, s.north_m);
        max_n = std::max(max_n, s.north_m);
        min_e = std::min(min_e, s.east_m);
        max_e = std::max(max_e, s.east_m);

        if (s.ca_active) {
            ca_mag_sum += static_cast<double>(std::hypot(s.ca_vx_mps, s.ca_vy_mps));
            ++ca_samples;
        }
        if (s.nearest_obstacle_id >= 0) {
            if (has_prev_id && s.nearest_obstacle_id != prev_id) {
                ++switches;
            }
            prev_id = s.nearest_obstacle_id;
            has_prev_id = true;
        }
    }

    EntrapmentStatus st{};
    const float diag_m = (in_window >= 2U) ? std::hypot(max_n - min_n, max_e - min_e) : 0.0f;
    const float avg_ca = (ca_samples > 0U)
                             ? static_cast<float>(ca_mag_sum / static_cast<double>(ca_samples))
                             : 0.0f;
    const uint64_t span_ns = (now_ns > oldest_in_win) ? (now_ns - oldest_in_win) : 0ULL;

    st.window_box_diag_m = diag_m;
    st.avg_ca_speed_mps = avg_ca;
    st.id_switches = switches;

    const float a_fren = std::max(0.25f, cfg_.a_fren_mps2);
    const float margin_m = sample.nearest_dist_m - cfg_.stop_distance_m;
    const float req_brake_m =
        (sample.v_closing_mps > 0.1f)
            ? ((sample.v_closing_mps * sample.v_closing_mps) / (2.0f * a_fren))
            : 0.0f;
    st.unavoidable_braking =
        sample.has_obstacle && (sample.v_closing_mps > 0.1f) && (req_brake_m > margin_m);

    const bool box_trapped = sample.ca_active &&
                             (span_ns >= cfg_.min_box_window_ns) &&
                             (diag_m < cfg_.trapped_box_diag_m) &&
                             (avg_ca > cfg_.trapped_min_avg_ca_speed_mps);
    const bool id_trapped = sample.ca_active && (switches >= cfg_.trapped_min_id_switches);
    const bool trapped_now = box_trapped || id_trapped;

    if (trapped_now) {
        if (!trapped_latched_) {
            trapped_latched_ = true;
            trapped_start_ns_ = now_ns;
        }
    } else if (!sample.ca_active || diag_m >= (cfg_.trapped_box_diag_m + 1.0f)) {
        trapped_latched_ = false;
        trapped_start_ns_ = 0ULL;
    }

    if (st.unavoidable_braking) {
        st.state = EntrapmentState::Unavoidable;
        st.action = EntrapmentAction::AdvisoryPilotLimited;
    } else if (trapped_latched_) {
        st.state = EntrapmentState::Trapped;
        st.trapped_elapsed_ns = (now_ns >= trapped_start_ns_) ? (now_ns - trapped_start_ns_) : 0ULL;
        if (st.trapped_elapsed_ns >= cfg_.trap_land_timeout_ns) {
            st.action = EntrapmentAction::ControlledLand;
        } else if (sample.pilot_responded || st.trapped_elapsed_ns < cfg_.pilot_advisory_timeout_ns) {
            st.action = EntrapmentAction::AdvisoryPilotLimited;
        } else if (cfg_.enable_auto_escape) {
            st.action = EntrapmentAction::AutoEscapeGap;
        } else {
            st.action = EntrapmentAction::AdvisoryPilotLimited;
        }
    } else if (sample.ca_active) {
        st.state = EntrapmentState::Avoiding;
        st.action = EntrapmentAction::None;
    } else {
        st.state = EntrapmentState::Clear;
        st.action = EntrapmentAction::None;
    }

    last_status_ = st;
    return st;
}

LandedDetector::LandedDetector(LandedDetectorConfig cfg) noexcept
    : cfg_(cfg) {}

void LandedDetector::reset() noexcept {
    is_airborne_ = false;
    has_ever_flown_ = false;
    ground_since_ns_ = 0ULL;
    landed_since_ns_ = 0ULL;
    auto_disarm_fired_ = false;
}

LandedStatus LandedDetector::update(float alt_m,
                                    float vz_mps,
                                    float throttle_pct,
                                    bool armed,
                                    bool pilot_climb_requested,
                                    bool mav_landed_on_ground,
                                    uint64_t now_ns) noexcept {
    LandedStatus st{};

    if (!armed) {
        is_airborne_ = false;
        ground_since_ns_ = now_ns;
        landed_since_ns_ = 0ULL;
        auto_disarm_fired_ = false;
        st.is_airborne = false;
        st.on_ground = true;
        st.landed_confirmed = true;
        st.should_auto_disarm = false;
        return st;
    }

    if (alt_m >= cfg_.takeoff_arm_alt_m) {
        is_airborne_ = true;
        has_ever_flown_ = true;
        ground_since_ns_ = 0ULL;
        landed_since_ns_ = 0ULL;
        auto_disarm_fired_ = false;
    }

    const bool heuristic_ground =
        (alt_m < cfg_.max_landed_alt_m) &&
        (std::abs(vz_mps) <= cfg_.max_landed_vz_mps) &&
        (throttle_pct <= cfg_.max_landed_throttle_pct) &&
        !pilot_climb_requested;
    const bool ground_cond = mav_landed_on_ground || heuristic_ground;

    if (ground_cond) {
        if (ground_since_ns_ == 0ULL) {
            ground_since_ns_ = now_ns;
        }
        const bool confirmed =
            mav_landed_on_ground ||
            ((now_ns >= ground_since_ns_) && ((now_ns - ground_since_ns_) >= cfg_.confirm_duration_ns));
        if (confirmed && is_airborne_) {
            is_airborne_ = false;
            landed_since_ns_ = now_ns;
        } else if (confirmed && !is_airborne_ && has_ever_flown_ && landed_since_ns_ == 0ULL) {
            landed_since_ns_ = now_ns;
        }
        st.on_ground = confirmed;
        st.landed_confirmed = confirmed;
        if (confirmed && has_ever_flown_ && !auto_disarm_fired_ &&
            landed_since_ns_ != 0ULL && now_ns >= landed_since_ns_ &&
            ((now_ns - landed_since_ns_) >= cfg_.auto_disarm_delay_ns)) {
            st.should_auto_disarm = true;
            auto_disarm_fired_ = true;
        }
    } else {
        ground_since_ns_ = 0ULL;
        landed_since_ns_ = 0ULL;
        st.on_ground = false;
        st.landed_confirmed = false;
    }

    st.is_airborne = is_airborne_;
    return st;
}

}  // namespace gokay
