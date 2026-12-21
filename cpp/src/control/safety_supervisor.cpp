#include "gokay/safety_supervisor.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

SafetySupervisor::SafetySupervisor(ModuleProfileManager& profile_manager,
                                   SystemFaultMonitor& fault_monitor,
                                   MissionStateMachine* mission_fsm,
                                   SafetyEnvelopeConfig cfg) noexcept
    : profile_manager_(profile_manager),
      fault_monitor_(fault_monitor),
      mission_fsm_(mission_fsm),
      cfg_(cfg) {}

FlightCommand SafetySupervisor::enforce(const FlightCommand& raw_cmd,
                                        const SupervisorInputContext& ctx) noexcept {
    uint32_t reasons = supervisor_reason::kNone;
    const uint64_t ts_ns = (ctx.now_ns != 0ULL) ? ctx.now_ns : raw_cmd.timestamp_ns;

    FlightCommand safe = raw_cmd;
    safe.active_module_mode = static_cast<uint8_t>(profile_manager_.active_mode());

    // 1. Modular payload actuation gate (#3 IModuleProfile + FSM lockout + radar + link + safetyd)
    bool allow_payload = ctx.payload_act_requested;
    if (allow_payload && mission_fsm_ != nullptr &&
        (mission_fsm_->execution_lockout() ||
         mission_fsm_->execution_confirmed() ||
         mission_fsm_->current_phase() == MissionPhase::EmergencyHold)) {
        allow_payload = false;
        reasons |= supervisor_reason::kPayloadLockoutDenied;
    }
    if (allow_payload && ctx.health != nullptr && ctx.health->radar_score < 0.60f) {
        allow_payload = false;
        reasons |= supervisor_reason::kRadarLowDenied;
    }
    if (allow_payload && !ctx.mavlink_connected) {
        allow_payload = false;
        reasons |= supervisor_reason::kMavlinkDownNoPayload;
    }
    if (allow_payload && (ctx.bundle == nullptr || ctx.health == nullptr)) {
        allow_payload = false;
        reasons |= supervisor_reason::kProfileGateDenied;
        if (ctx.bundle == nullptr) {
            reasons |= supervisor_reason::kSensorLossFailsafe;
        }
    }
    if (allow_payload) {
        PayloadSafetyContext pctx{};
        if (ctx.bundle != nullptr) {
            pctx.altitude_agl_m = ctx.bundle->centroid_altitude_agl_m;
            const double roll_deg = static_cast<double>(ctx.bundle->motors.roll_cdeg) / 100.0;
            const double pitch_deg = static_cast<double>(ctx.bundle->motors.pitch_cdeg) / 100.0;
            pctx.tilt_deg = std::hypot(roll_deg, pitch_deg);
            pctx.abs_vz_mps =
                std::abs(static_cast<double>(ctx.bundle->radar.vertical_vel_mmps)) / 1000.0;
            // Fail-closed: sensors_healthy is ALWAYS false when ctx.health == nullptr
            pctx.sensors_healthy = (ctx.health != nullptr) &&
                                   (ctx.health->mode != DegradationMode::EmergencyHold) &&
                                   (ctx.health->mode != DegradationMode::RtlRequired);
        } else {
            pctx.sensors_healthy = false;
        }
        pctx.is_armed = ctx.is_armed;
        pctx.watchdog_ok =
            ctx.safetyd_link_ok &&
            (ctx.safetyd_status == nullptr || ctx.safetyd_status->watchdog_tripped == 0U);
        pctx.geofence_ok = ctx.geofence_ok;

        const PayloadActuatorMask mask =
            (ctx.requested_actuator_mask != kActuatorNone)
                ? ctx.requested_actuator_mask
                : profile_manager_.active_profile().allowed_actuator_mask();
        const ActuationDecision dec = profile_manager_.can_actuate(pctx, mask);
        if (!dec.allowed) {
            allow_payload = false;
            reasons |= supervisor_reason::kProfileGateDenied;
        }
    }
    safe.payload_act_approved = allow_payload ? 1U : 0U;

    // 2. SystemFaultMonitor enforcement (Battery Critical/Warn, GPS Fault/Spoof, Optional LiDAR)
    const uint8_t pre_fault_dom = safe.dominant_source_id;
    const uint8_t pre_fault_phase = safe.mission_phase;
    safe = fault_monitor_.enforce_command(safe);
    if (safe.dominant_source_id != pre_fault_dom || safe.mission_phase != pre_fault_phase) {
        reasons |= supervisor_reason::kFaultMonitorOverride;
    }
    const bool fault_mon_forced_emg =
        (safe.mission_phase == static_cast<uint8_t>(MissionPhase::EmergencyHold)) &&
        (safe.dominant_source_id == static_cast<uint8_t>(AlgorithmSourceId::FaultGuardGps) ||
         safe.dominant_source_id == static_cast<uint8_t>(AlgorithmSourceId::FaultGuardLidar) ||
         safe.dominant_source_id == static_cast<uint8_t>(AlgorithmSourceId::FaultGuardBattery));
    if (fault_mon_forced_emg) {
        reasons |= supervisor_reason::kFaultMonitorOverride;
    }

    // 2b. SensorHealth critical propulsion loss enforcement (FI-14, permanently latched)
    const bool active_propulsion_loss =
        (ctx.health != nullptr) &&
        ((ctx.health->reason_flags & health_reason::kPropulsionLoss) != 0U);
    if (active_propulsion_loss) {
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        reasons |= supervisor_reason::kFaultMonitorOverride | supervisor_reason::kPropulsionLoss;
    }

    // 2c. SensorHealth non-propulsion EmergencyHold (e.g., transient rangefinder/altimeter loss)
    const bool active_health_emg =
        !active_propulsion_loss &&
        (ctx.health != nullptr) &&
        (ctx.health->mode == DegradationMode::EmergencyHold);
    if (active_health_emg) {
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        reasons |= supervisor_reason::kHealthEmergencyHold;
    }

    // 2d. Catastrophic crash/flip tilt while armed (>= crash_tilt_deg -> permanent latch)
    bool active_crash_tilt = false;
    if (ctx.bundle != nullptr && ctx.is_armed) {
        const double roll_deg = static_cast<double>(ctx.bundle->motors.roll_cdeg) / 100.0;
        const double pitch_deg = static_cast<double>(ctx.bundle->motors.pitch_cdeg) / 100.0;
        const double tilt_deg = std::hypot(roll_deg, pitch_deg);
        if (tilt_deg >= cfg_.crash_tilt_deg) {
            active_crash_tilt = true;
            safe.braking_factor = 0.0f;
            safe.vx_mps = 0.0f;
            safe.vy_mps = 0.0f;
            safe.vz_mps = 0.0f;
            safe.yaw_rate_dps = 0.0f;
            safe.payload_act_approved = 0U;
            safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
            reasons |= supervisor_reason::kTiltLimit | supervisor_reason::kCrashTiltLatch;
        }
    }

    // 3. Independent gokay_safetyd (0x02) status gate (permanently latched)
    const bool safetyd_tripped =
        (!ctx.safetyd_link_ok) ||
        (ctx.safetyd_status != nullptr && ctx.safetyd_status->watchdog_tripped != 0U);
    if (safetyd_tripped) {
        safe.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::SafetyDaemonWatchdog);
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        safe.watchdog_tripped = 1U;
        safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        reasons |= supervisor_reason::kSafetyDaemonTrip;
    }

    // 4. MAVLink Link Loss Guard -> v=0 Hold + >= 1500 ms -> RTL Latch
    if (!ctx.mavlink_connected) {
        if (!has_mavlink_lost_ts_) {
            has_mavlink_lost_ts_ = true;
            mavlink_lost_since_ns_ = ts_ns;
        }
        reasons |= supervisor_reason::kMavlinkLossHold;
        const bool in_emg_hold =
            (safe.mission_phase == static_cast<uint8_t>(MissionPhase::EmergencyHold)) ||
            (mission_fsm_ != nullptr &&
             mission_fsm_->current_phase() == MissionPhase::EmergencyHold);
        uint8_t target_phase = safe.mission_phase;
        if (ts_ns >= mavlink_lost_since_ns_ &&
            (ts_ns - mavlink_lost_since_ns_) >= cfg_.mavlink_loss_rtl_timeout_ns) {
            reasons |= supervisor_reason::kMavlinkLossRtl;
            if (!in_emg_hold) {
                target_phase = static_cast<uint8_t>(MissionPhase::Rtl);
            }
            if (!mavlink_rtl_latched_) {
                mavlink_rtl_latched_ = true;
                if (mission_fsm_ != nullptr && !in_emg_hold) {
                    (void)mission_fsm_->transition_to(MissionPhase::Rtl, ts_ns);
                }
            }
        }
        if (!safetyd_tripped) {
            safe.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::SupervisorMavlinkGuard);
        }
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        safe.mission_phase = target_phase;
    } else {
        has_mavlink_lost_ts_ = false;
        mavlink_lost_since_ns_ = 0ULL;
        mavlink_rtl_latched_ = false;
    }

    // 4b. Explicit Sensor Loss Fail-Safe (missing/stale mandatory sensor bundle, transient)
    if (ctx.sensor_loss_failsafe) {
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        reasons |= supervisor_reason::kSensorLossFailsafe;
    }

    // 4c. Propagate EmergencyHold cause/latch to FSM and enforce zero motion during EmergencyHold
    const bool battery_crit_emg =
        fault_mon_forced_emg && (fault_monitor_.battery_state() == BatteryHealthState::Critical);
    const bool active_permanent_trip =
        safetyd_tripped || active_propulsion_loss || active_crash_tilt || battery_crit_emg;
    const bool active_transient_emg =
        !active_permanent_trip &&
        (ctx.sensor_loss_failsafe || active_health_emg || fault_mon_forced_emg);

    if (mission_fsm_ != nullptr) {
        if (safetyd_tripped) {
            (void)mission_fsm_->enter_emergency_hold(
                EmergencyHoldCause::PermanentSafetyDaemon, ts_ns);
        } else if (active_propulsion_loss) {
            (void)mission_fsm_->enter_emergency_hold(
                EmergencyHoldCause::PermanentPropulsion, ts_ns);
        } else if (active_crash_tilt || battery_crit_emg) {
            (void)mission_fsm_->enter_emergency_hold(
                EmergencyHoldCause::PermanentCriticalFault, ts_ns);
        } else if (active_transient_emg) {
            (void)mission_fsm_->enter_emergency_hold(EmergencyHoldCause::TransientFault, ts_ns);
        } else if (!ctx.mavlink_connected &&
                   mission_fsm_->current_phase() == MissionPhase::EmergencyHold) {
            mission_fsm_->reset_emergency_recovery_window();
        }

        if (mission_fsm_->current_phase() == MissionPhase::EmergencyHold) {
            safe.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        }
    }

    if (safe.mission_phase == static_cast<uint8_t>(MissionPhase::EmergencyHold)) {
        safe.braking_factor = 0.0f;
        safe.vx_mps = 0.0f;
        safe.vy_mps = 0.0f;
        safe.vz_mps = 0.0f;
        safe.yaw_rate_dps = 0.0f;
        safe.payload_act_approved = 0U;
        if (!active_permanent_trip && !active_transient_emg) {
            reasons |= supervisor_reason::kEmergencyHoldActive;
        }
    }

    // 5. Hard Physical Flight Envelope (cannot be exceeded by ANY source incl. Pilot 100p)
    // Velocity/climb/descent/yaw physical clamps ALWAYS run even when ctx.bundle == nullptr!
    if (safe.watchdog_tripped == 0U &&
        safe.mission_phase != static_cast<uint8_t>(MissionPhase::EmergencyHold)) {
        double vx = std::isfinite(safe.vx_mps) ? static_cast<double>(safe.vx_mps) : 0.0;
        double vy = std::isfinite(safe.vy_mps) ? static_cast<double>(safe.vy_mps) : 0.0;
        double vz = std::isfinite(safe.vz_mps) ? static_cast<double>(safe.vz_mps) : 0.0;
        double yaw_rate =
            std::isfinite(safe.yaw_rate_dps) ? static_cast<double>(safe.yaw_rate_dps) : 0.0;

        if (ctx.bundle != nullptr) {
            // A) Excessive body tilt (> 35 deg)
            const double roll_deg = static_cast<double>(ctx.bundle->motors.roll_cdeg) / 100.0;
            const double pitch_deg = static_cast<double>(ctx.bundle->motors.pitch_cdeg) / 100.0;
            const double tilt_deg = std::hypot(roll_deg, pitch_deg);
            if (tilt_deg > cfg_.max_tilt_deg) {
                vx = 0.0;
                vy = 0.0;
                vz = std::max(0.0, vz);
                yaw_rate = 0.0;
                safe.payload_act_approved = 0U;
                reasons |= supervisor_reason::kTiltLimit;
            }

            // B) Cylindrical Geofence (radius >= 120 m)
            const double dn = ctx.bundle->centroid_ned_m.x - ctx.home_n_m;
            const double de = ctx.bundle->centroid_ned_m.y - ctx.home_e_m;
            const double home_dist = std::hypot(dn, de);
            if (home_dist >= cfg_.max_radius_m && home_dist > 1e-6) {
                const double ux = dn / home_dist;
                const double uy = de / home_dist;
                const double yaw_rad =
                    (static_cast<double>(ctx.bundle->motors.yaw_cdeg) / 100.0) * (kPi / 180.0);
                const double cy = std::cos(yaw_rad);
                const double sy = std::sin(yaw_rad);
                double vn = cy * vx - sy * vy;
                double ve = sy * vx + cy * vy;
                const double v_out = vn * ux + ve * uy;
                if (v_out > 0.0) {
                    vn -= v_out * ux;
                    ve -= v_out * uy;
                    vx = cy * vn + sy * ve;
                    vy = -sy * vn + cy * ve;
                    reasons |= supervisor_reason::kGeofenceLimit;
                }
            }

            // C) Altitude Ceiling (>= 45 m AGL -> block negative NED vz climb)
            if (ctx.bundle->centroid_altitude_agl_m >= cfg_.max_alt_agl_m && vz < 0.0) {
                vz = 0.0;
                reasons |= supervisor_reason::kAltitudeCeiling;
            }
        } else {
            // Missing sensor bundle: fail-closed on payload and flag sensor loss
            safe.payload_act_approved = 0U;
            reasons |= supervisor_reason::kSensorLossFailsafe;
        }

        // D) Horizontal speed clamp (nominal 6.0 m/s; degraded 1.2 m/s if degraded or sensors absent)
        const bool is_degraded =
            (ctx.bundle == nullptr) ||
            (ctx.health == nullptr) ||
            (ctx.health->mode == DegradationMode::DegradedVisionOnly ||
             ctx.health->mode == DegradationMode::DegradedCautious ||
             ctx.health->mode == DegradationMode::RtlRequired);
        const double max_h =
            is_degraded ? cfg_.degraded_horiz_speed_mps : cfg_.max_horiz_speed_mps;
        const double h_spd = std::hypot(vx, vy);
        if (h_spd > max_h && h_spd > 1e-6) {
            const double scale = max_h / h_spd;
            vx *= scale;
            vy *= scale;
            reasons |= supervisor_reason::kSpeedClamp;
        }

        // E) Climb / Descent / Yaw Rate limits (always enforced)
        if (vz < -cfg_.max_climb_speed_mps) {
            vz = -cfg_.max_climb_speed_mps;
            reasons |= supervisor_reason::kClimbClamp;
        } else if (vz > cfg_.max_descent_speed_mps) {
            vz = cfg_.max_descent_speed_mps;
            reasons |= supervisor_reason::kDescentClamp;
        }
        if (std::abs(yaw_rate) > cfg_.max_yaw_rate_dps) {
            yaw_rate = std::copysign(cfg_.max_yaw_rate_dps, yaw_rate);
            reasons |= supervisor_reason::kYawClamp;
        }

        safe.vx_mps = static_cast<float>(vx);
        safe.vy_mps = static_cast<float>(vy);
        safe.vz_mps = static_cast<float>(vz);
        safe.yaw_rate_dps = static_cast<float>(yaw_rate);
    }

    stamp_slot_crc32(safe);

    if (reasons != supervisor_reason::kNone) {
        ++intervention_count_;
    }
    ++audit_count_;

    last_audit_.timestamp_ns = ts_ns;
    last_audit_.mission_phase = static_cast<MissionPhase>(safe.mission_phase);
    last_audit_.dominant_source = static_cast<AlgorithmSourceId>(safe.dominant_source_id);
    last_audit_.payload_act_approved = (safe.payload_act_approved != 0U);
    last_audit_.watchdog_tripped = (safe.watchdog_tripped != 0U);
    last_audit_.reason_flags = reasons;
    last_audit_.raw_vx_mps = raw_cmd.vx_mps;
    last_audit_.raw_vy_mps = raw_cmd.vy_mps;
    last_audit_.raw_vz_mps = raw_cmd.vz_mps;
    last_audit_.final_vx_mps = safe.vx_mps;
    last_audit_.final_vy_mps = safe.vy_mps;
    last_audit_.final_vz_mps = safe.vz_mps;
    last_audit_.final_yaw_rate_dps = safe.yaw_rate_dps;

    return safe;
}

}  // namespace gokay
