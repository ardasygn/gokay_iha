#include "gokay/mission_fsm.hpp"

#include <cmath>

namespace gokay {

namespace {
constexpr uint64_t kMs = 1'000'000ULL;
}  // namespace

PhaseTransitionRule MissionStateMachine::rule_for(MissionPhase phase) noexcept {
    switch (phase) {
        case MissionPhase::Idle:
            return {MissionPhase::Idle, 0ULL, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
        case MissionPhase::Takeoff:
            return {MissionPhase::Takeoff, 25000ULL * kMs, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
        case MissionPhase::CruiseToTarget:
            return {MissionPhase::CruiseToTarget, 120000ULL * kMs, MissionPhase::Rtl, MissionPhase::Rtl};
        case MissionPhase::TargetVerify:
            return {MissionPhase::TargetVerify, 2500ULL * kMs, MissionPhase::CruiseToTarget, MissionPhase::CruiseToTarget};
        case MissionPhase::DescendAndAlign:
            return {MissionPhase::DescendAndAlign, 20000ULL * kMs, MissionPhase::Rtl, MissionPhase::CruiseToTarget};
        case MissionPhase::ReleasePayload:
            return {MissionPhase::ReleasePayload, 4000ULL * kMs, MissionPhase::Rtl, MissionPhase::Rtl};
        case MissionPhase::ReturnToHome:
            return {MissionPhase::ReturnToHome, 90000ULL * kMs, MissionPhase::Rtl, MissionPhase::EmergencyHold};
        case MissionPhase::Rtl:
            return {MissionPhase::Rtl, 90000ULL * kMs, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
        case MissionPhase::PrecisionLanding:
            return {MissionPhase::PrecisionLanding, 30000ULL * kMs, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
        case MissionPhase::EmergencyHold:
            // Never exits on a blind timeout; exits strictly via debounced health recovery
            // in evaluate_bundle() when !emergency_latched_.
            return {MissionPhase::EmergencyHold, 0ULL, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
        case MissionPhase::Completed:
            return {MissionPhase::Completed, 0ULL, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
    }
    return {MissionPhase::EmergencyHold, 0ULL, MissionPhase::EmergencyHold, MissionPhase::EmergencyHold};
}

MissionStateMachine::MissionStateMachine(ModuleProfileManager& profile_manager,
                                         MissionFsmConfig cfg,
                                         MissionPhase initial_phase,
                                         uint64_t init_ts_ns) noexcept
    : profile_manager_(profile_manager),
      cfg_(cfg),
      current_phase_(initial_phase),
      pre_emergency_phase_(initial_phase == MissionPhase::EmergencyHold ? MissionPhase::Idle : initial_phase),
      phase_entered_ns_(init_ts_ns),
      emergency_cause_(initial_phase == MissionPhase::EmergencyHold ? EmergencyHoldCause::TransientFault
                                                                    : EmergencyHoldCause::None) {}

void MissionStateMachine::reset_emergency_recovery_window() noexcept {
    has_emergency_recovery_start_ = false;
    emergency_recovery_start_ns_ = 0ULL;
    emergency_recovery_samples_ = 0U;
}

bool MissionStateMachine::enter_emergency_hold(EmergencyHoldCause cause,
                                               uint64_t now_ns) noexcept {
    const EmergencyHoldCause effective_cause =
        (cause == EmergencyHoldCause::None) ? EmergencyHoldCause::TransientFault : cause;
    const bool is_perm = is_permanent_emergency_cause(effective_cause);

    // Any fault entry or active re-trigger invalidates an in-progress recovery debounce window.
    reset_emergency_recovery_window();

    if (current_phase_ == MissionPhase::EmergencyHold) {
        if (is_perm) {
            emergency_latched_ = true;
            emergency_cause_ = effective_cause;
        } else if (emergency_cause_ == EmergencyHoldCause::None) {
            emergency_cause_ = effective_cause;
        }
        return false;
    }

    pre_emergency_phase_ = current_phase_;
    emergency_cause_ = effective_cause;
    if (is_perm) {
        emergency_latched_ = true;
    }
    current_phase_ = MissionPhase::EmergencyHold;
    phase_entered_ns_ = now_ns;
    has_act_cmd_ts_ = false;
    act_cmd_started_ns_ = 0ULL;
    ++transition_count_;
    return true;
}

bool MissionStateMachine::reset_emergency_latch(bool is_armed) noexcept {
    if (is_armed) {
        return false;
    }
    emergency_latched_ = false;
    emergency_cause_ = EmergencyHoldCause::None;
    reset_emergency_recovery_window();
    return true;
}

bool MissionStateMachine::transition_to(MissionPhase new_phase, uint64_t now_ns) noexcept {
    if (new_phase == MissionPhase::EmergencyHold) {
        return enter_emergency_hold(EmergencyHoldCause::TransientFault, now_ns);
    }
    // Permanent EmergencyHold latch cannot be exited until explicitly disarmed & reset.
    if (current_phase_ == MissionPhase::EmergencyHold && emergency_latched_) {
        return false;
    }
    MissionPhase target = new_phase;
    if ((execution_lockout_ || execution_confirmed_) && target == kPayloadExecutePhase) {
        target = MissionPhase::Rtl;
    }
    if (target == current_phase_) {
        return false;
    }
    if (current_phase_ == MissionPhase::EmergencyHold) {
        emergency_cause_ = EmergencyHoldCause::None;
        reset_emergency_recovery_window();
    }
    current_phase_ = target;
    phase_entered_ns_ = now_ns;
    has_act_cmd_ts_ = false;
    act_cmd_started_ns_ = 0ULL;
    if (target == kPayloadExecutePhase) {
        ++execution_attempts_;
    }
    ++transition_count_;
    return true;
}

void MissionStateMachine::notify_actuation_commanded(uint64_t now_ns) noexcept {
    if (current_phase_ == kPayloadExecutePhase && !has_act_cmd_ts_) {
        has_act_cmd_ts_ = true;
        act_cmd_started_ns_ = now_ns;
    }
}

PayloadExecutionReport MissionStateMachine::evaluate_payload_execution(
    const SyncedSensorBundle& bundle,
    const MissionInputs& inputs) const noexcept {
    const double roll_deg = static_cast<double>(bundle.motors.roll_cdeg) / 100.0;
    const double pitch_deg = static_cast<double>(bundle.motors.pitch_cdeg) / 100.0;
    const double tilt_deg = std::hypot(roll_deg, pitch_deg);
    const double vz_abs = std::abs(static_cast<double>(bundle.radar.vertical_vel_mmps)) / 1000.0;

    PayloadSafetyContext ctx{};
    ctx.altitude_agl_m = bundle.centroid_altitude_agl_m;
    ctx.tilt_deg = tilt_deg;
    ctx.abs_vz_mps = vz_abs;
    ctx.is_armed = inputs.is_armed;
    ctx.watchdog_ok = inputs.watchdog_ok;
    ctx.sensors_healthy = inputs.sensors_healthy;
    ctx.geofence_ok = inputs.geofence_ok;

    const PayloadActuatorMask req_mask =
        (inputs.requested_actuator_mask != kActuatorNone)
            ? inputs.requested_actuator_mask
            : profile_manager_.active_profile().allowed_actuator_mask();

    const ActuationDecision dec = profile_manager_.can_actuate(ctx, req_mask);

    PayloadExecutionReport rep{};
    rep.altitude_agl_m = bundle.centroid_altitude_agl_m;
    rep.tilt_deg = tilt_deg;
    rep.vertical_speed_mps = vz_abs;
    rep.active_mode = profile_manager_.active_mode();
    rep.profile_allowed = dec.allowed;
    rep.actuation_commanded = inputs.actuation_commanded || has_act_cmd_ts_;
    rep.execution_confirmed = inputs.payload_execution_confirmed;
    rep.all_passed = rep.profile_allowed && rep.actuation_commanded && rep.execution_confirmed;
    rep.details = rep.all_passed ? "PAYLOAD_EXECUTE_CONFIRMED" : dec.reject_reason;
    if (rep.details.empty()) {
        rep.details = rep.execution_confirmed ? "WAITING_ACTUATION" : "WAITING_CONFIRMATION";
    }
    return rep;
}

MissionPhase MissionStateMachine::evaluate_bundle(const SyncedSensorBundle& bundle,
                                                  const MissionInputs& inputs) noexcept {
    const uint64_t ts_ns = bundle.sync_timestamp_ns;
    const double alt = bundle.centroid_altitude_agl_m;
    const PhaseTransitionRule rule = rule_for(current_phase_);
    const uint64_t elapsed_ns =
        (ts_ns > phase_entered_ns_) ? (ts_ns - phase_entered_ns_) : 0ULL;

    switch (current_phase_) {
        case MissionPhase::Idle: {
            const double throttle_pct = static_cast<double>(bundle.motors.throttle_cpct) / 100.0;
            if ((inputs.is_armed && throttle_pct > 25.0) || alt >= 0.40) {
                (void)transition_to(MissionPhase::Takeoff, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::Takeoff:
            if (alt >= cfg_.takeoff_min_alt_m) {
                (void)transition_to(MissionPhase::CruiseToTarget, ts_ns);
            } else if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;

        case MissionPhase::CruiseToTarget: {
            const float cam_conf = static_cast<float>(bundle.vision.conf_q16) / 65536.0f;
            if (!execution_lockout_ &&
                !execution_confirmed_ &&
                bundle.vision_available &&
                bundle.vision.target_detected != 0U &&
                cam_conf >= cfg_.min_camera_confidence &&
                alt <= cfg_.cruise_detect_max_alt_m) {
                if (inputs.target_verified || bundle.vision.target_locked_3f != 0U) {
                    (void)transition_to(MissionPhase::DescendAndAlign, ts_ns);
                } else {
                    (void)transition_to(MissionPhase::TargetVerify, ts_ns);
                }
            } else if (inputs.waypoints_completed) {
                (void)transition_to(MissionPhase::ReturnToHome, ts_ns);
            } else if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::TargetVerify:
            if (inputs.target_verified ||
                (bundle.vision_available && bundle.vision.target_locked_3f != 0U)) {
                (void)transition_to(MissionPhase::DescendAndAlign, ts_ns);
            } else if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;

        case MissionPhase::DescendAndAlign: {
            if (execution_lockout_ || execution_confirmed_) {
                (void)transition_to(MissionPhase::Rtl, ts_ns);
                return current_phase_;
            }
            if (!inputs.target_verified && inputs.target_lost_timed_out) {
                (void)transition_to(MissionPhase::CruiseToTarget, ts_ns);
                return current_phase_;
            }
            if ((inputs.target_verified ||
                 (bundle.vision_available && bundle.vision.target_locked_3f != 0U)) &&
                bundle.target_offset_from_centroid_m.has_value()) {
                const double err = std::hypot(bundle.target_offset_from_centroid_m->x,
                                              bundle.target_offset_from_centroid_m->y);
                const auto& prof = profile_manager_.active_profile();
                const double entry_max_alt =
                    (profile_manager_.active_mode() != ModuleMode::None)
                        ? std::min(cfg_.execute_entry_alt_m, prof.max_alt_m())
                        : cfg_.execute_entry_alt_m;
                if (alt <= entry_max_alt && err <= cfg_.execute_entry_radius_m) {
                    (void)transition_to(kPayloadExecutePhase, ts_ns);
                    return current_phase_;
                }
            }
            if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::ReleasePayload: {
            if (execution_lockout_) {
                (void)transition_to(MissionPhase::Rtl, ts_ns);
                return current_phase_;
            }
            if (inputs.actuation_commanded) {
                notify_actuation_commanded(ts_ns);
            }
            last_report_ = evaluate_payload_execution(bundle, inputs);
            if (last_report_.all_passed) {
                execution_confirmed_ = true;
                (void)transition_to(MissionPhase::ReturnToHome, ts_ns);
                return current_phase_;
            }
            if (has_act_cmd_ts_ &&
                ts_ns > act_cmd_started_ns_ &&
                (ts_ns - act_cmd_started_ns_) >= cfg_.execution_confirm_timeout_ns) {
                execution_lockout_ = true;
                (void)transition_to(MissionPhase::Rtl, ts_ns);
                return current_phase_;
            }
            if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                execution_lockout_ = true;
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::ReturnToHome:
        case MissionPhase::Rtl: {
            const double dist_home = std::hypot(
                bundle.centroid_ned_m.x - inputs.home_n_m,
                bundle.centroid_ned_m.y - inputs.home_e_m);
            const double vz_abs =
                std::abs(static_cast<double>(bundle.radar.vertical_vel_mmps)) / 1000.0;
            if (alt <= cfg_.touchdown_alt_m &&
                vz_abs <= 0.25 &&
                dist_home <= cfg_.home_arrival_radius_m) {
                (void)transition_to(MissionPhase::Completed, ts_ns);
            } else if (dist_home <= cfg_.home_arrival_radius_m &&
                       alt <= cfg_.home_final_descent_alt_m) {
                (void)transition_to(MissionPhase::PrecisionLanding, ts_ns);
            } else if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::PrecisionLanding: {
            const double vz_abs =
                std::abs(static_cast<double>(bundle.radar.vertical_vel_mmps)) / 1000.0;
            if (alt <= cfg_.touchdown_alt_m && vz_abs <= 0.20) {
                (void)transition_to(MissionPhase::Completed, ts_ns);
            } else if (rule.timeout_ns > 0ULL && elapsed_ns >= rule.timeout_ns) {
                (void)transition_to(rule.on_timeout, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::EmergencyHold: {
            // Permanent critical faults observed while in EmergencyHold upgrade to a hard latch.
            if (inputs.safetyd_watchdog_tripped) {
                (void)enter_emergency_hold(EmergencyHoldCause::PermanentSafetyDaemon, ts_ns);
                return current_phase_;
            }
            if (inputs.propulsion_fault_active) {
                (void)enter_emergency_hold(EmergencyHoldCause::PermanentPropulsion, ts_ns);
                return current_phase_;
            }
            if (emergency_latched_) {
                reset_emergency_recovery_window();
                return current_phase_;
            }

            const bool healthy_for_recovery =
                inputs.watchdog_ok &&
                inputs.sensors_healthy &&
                inputs.geofence_ok &&
                inputs.mavlink_ok &&
                !inputs.battery_critical;

            if (!healthy_for_recovery) {
                reset_emergency_recovery_window();
                return current_phase_;
            }

            if (!has_emergency_recovery_start_ || ts_ns < emergency_recovery_start_ns_) {
                has_emergency_recovery_start_ = true;
                emergency_recovery_start_ns_ = ts_ns;
                emergency_recovery_samples_ = 1U;
            } else {
                ++emergency_recovery_samples_;
            }

            const uint64_t healthy_elapsed_ns =
                (ts_ns >= emergency_recovery_start_ns_)
                    ? (ts_ns - emergency_recovery_start_ns_)
                    : 0ULL;
            const uint32_t min_samples = std::max<uint32_t>(1U, cfg_.emergency_recovery_min_samples);

            if (emergency_recovery_samples_ >= min_samples &&
                healthy_elapsed_ns >= cfg_.emergency_recovery_duration_ns) {
                const MissionPhase resume_target = safe_resume_phase_for(pre_emergency_phase_);
                ++emergency_recovery_count_;
                (void)transition_to(resume_target, ts_ns);
            }
            return current_phase_;
        }

        case MissionPhase::Completed:
            return current_phase_;
    }

    return current_phase_;
}

}  // namespace gokay
