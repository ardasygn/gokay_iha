#include "gokay/arbiter.hpp"
#include "gokay/clock.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

namespace {

std::size_t source_idx(AlgorithmSourceId s) noexcept {
    const auto idx = static_cast<std::size_t>(s);
    return (idx < DensityConsensusFilter::kSourceCount) ? idx : 0U;
}

}  // namespace

CommandArbiter::CommandArbiter(uint64_t active_timeout_ns,
                               MissionPhase initial_phase) noexcept
    : active_timeout_ns_(std::max<uint64_t>(50'000'000ULL, active_timeout_ns)),
      mission_phase_(initial_phase) {}

void CommandArbiter::clear_inputs() noexcept {
    for (auto& s : inputs_) {
        s.active = false;
    }
}

void CommandArbiter::submit_filtered(const AlgorithmCommand& cmd) noexcept {
    if (cmd.source == AlgorithmSourceId::None || cmd.source == AlgorithmSourceId::Count) {
        return;
    }
    auto& slot = inputs_[source_idx(cmd.source)];
    slot.active = true;
    slot.cmd = cmd;
}

void CommandArbiter::purge_stale(uint64_t now_ns) noexcept {
    const uint64_t cutoff = (now_ns > active_timeout_ns_) ? (now_ns - active_timeout_ns_) : 0ULL;
    for (auto& slot : inputs_) {
        if (slot.active && slot.cmd.timestamp_ns < cutoff) {
            slot.active = false;
        }
    }
}

ArbiterResult CommandArbiter::evaluate(uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    purge_stale(now_ns);

    ArbiterResult res{};
    res.cmd.seq = ++seq_;
    res.cmd.timestamp_ns = now_ns;
    res.cmd.mission_phase = static_cast<uint8_t>(mission_phase_);
    res.cmd.active_module_mode = static_cast<uint8_t>(active_module_mode_);

    double total_score = 0.0;
    float min_brake = 1.0f;
    float min_non_ca_brake = 1.0f;
    float best_score = -1.0f;
    AlgorithmSourceId best_src = AlgorithmSourceId::None;
    uint64_t latest_capture_ns = 0ULL;
    bool payload_req = false;
    PayloadActuatorMask req_mask = kActuatorNone;

    // Pass 1: Aggregate active weights and separate global min_brake from non-CA braking
    // so CollisionAvoidance's own braking_damping_factor cancels competing forward-motion
    // commands (Nav/Pilot/Landing) WITHOUT zeroing out CA's own bounded retreat vector.
    for (const auto& slot : inputs_) {
        if (!slot.active) {
            continue;
        }
        const float eff = slot.cmd.effective_score();
        if (!std::isfinite(eff) || eff <= 0.0f) {
            continue;
        }

        total_score += static_cast<double>(eff);

        const float clamped_brake = std::clamp(slot.cmd.braking_damping_factor, 0.0f, 1.0f);
        min_brake = std::min(min_brake, clamped_brake);
        if (slot.cmd.source != AlgorithmSourceId::CollisionAvoidance) {
            min_non_ca_brake = std::min(min_non_ca_brake, clamped_brake);
        }

        if (eff >= best_score) {
            best_score = eff;
            best_src = slot.cmd.source;
        }
        latest_capture_ns = std::max(latest_capture_ns, slot.cmd.source_capture_ns);
        if (slot.cmd.request_payload_actuate) {
            payload_req = true;
            req_mask |= slot.cmd.requested_actuator_mask;
        }
    }

    if (total_score <= 0.0) {
        // Safe idle output: zero velocity, payload actuator never approved here
        res.cmd.braking_factor = 1.0f;
        res.cmd.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::None);
        res.cmd.payload_act_approved = 0U;
        stamp_slot_crc32(res.cmd);
        last_result_ = res;
        return res;
    }

    // Pass 2: Weighted velocity fusion with asymmetric braking:
    // - Non-CA inputs are damped by min_brake (0.0 inside CA stop_distance_m -> forward cmd = 0).
    // - CA input is damped only by min_non_ca_brake so its bounded escape/retreat acts cleanly.
    double weighted_vx = 0.0;
    double weighted_vy = 0.0;
    double weighted_vz = 0.0;
    double weighted_yaw = 0.0;
    for (const auto& slot : inputs_) {
        if (!slot.active) {
            continue;
        }
        const float eff = slot.cmd.effective_score();
        if (!std::isfinite(eff) || eff <= 0.0f) {
            continue;
        }
        const double slot_brake =
            (slot.cmd.source == AlgorithmSourceId::CollisionAvoidance)
                ? static_cast<double>(min_non_ca_brake)
                : static_cast<double>(min_brake);
        const double w = static_cast<double>(eff) * slot_brake;
        weighted_vx += w * (std::isfinite(slot.cmd.vx_mps) ? static_cast<double>(slot.cmd.vx_mps) : 0.0);
        weighted_vy += w * (std::isfinite(slot.cmd.vy_mps) ? static_cast<double>(slot.cmd.vy_mps) : 0.0);
        weighted_vz += w * (std::isfinite(slot.cmd.vz_mps) ? static_cast<double>(slot.cmd.vz_mps) : 0.0);
        weighted_yaw +=
            w * (std::isfinite(slot.cmd.yaw_rate_dps) ? static_cast<double>(slot.cmd.yaw_rate_dps) : 0.0);
    }

    const double inv = 1.0 / total_score;
    res.cmd.source_capture_ns = latest_capture_ns;
    res.cmd.vx_mps = static_cast<float>(weighted_vx * inv);
    res.cmd.vy_mps = static_cast<float>(weighted_vy * inv);
    res.cmd.vz_mps = static_cast<float>(weighted_vz * inv);
    res.cmd.yaw_rate_dps = static_cast<float>(weighted_yaw * inv);
    res.cmd.braking_factor = min_brake;
    res.cmd.dominant_source_id = static_cast<uint8_t>(best_src);
    // Arbiter itself never approves physical actuation; SafetySupervisor enforces approval
    res.cmd.payload_act_approved = 0U;
    res.cmd.watchdog_tripped = 0U;
    stamp_slot_crc32(res.cmd);

    res.dominant_source = best_src;
    res.combined_effective_score = static_cast<float>(total_score);
    res.payload_act_requested = payload_req;
    res.requested_actuator_mask = req_mask;

    last_result_ = res;
    return res;
}

}  // namespace gokay
