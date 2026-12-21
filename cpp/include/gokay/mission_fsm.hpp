#pragma once

#include "gokay/module_interface.hpp"
#include "gokay/time_sync.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <string_view>

namespace gokay {

inline constexpr MissionPhase kPayloadExecutePhase = MissionPhase::ReleasePayload;

/** Returns FSM phase string using PAYLOAD_EXECUTE for generic modular payload phase. */
constexpr std::string_view fsm_phase_name(MissionPhase phase) noexcept {
    if (phase == MissionPhase::ReleasePayload) {
        return "PAYLOAD_EXECUTE";
    }
    return to_string(phase);
}

struct PhaseTransitionRule {
    MissionPhase phase{MissionPhase::Idle};
    uint64_t timeout_ns{0ULL}; // 0 = no timeout
    MissionPhase on_timeout{MissionPhase::EmergencyHold};
    MissionPhase on_failure{MissionPhase::EmergencyHold};
};

struct PayloadExecutionReport {
    double altitude_agl_m{0.0};
    double tilt_deg{0.0};
    double vertical_speed_mps{0.0};
    ModuleMode active_mode{ModuleMode::None};
    bool profile_allowed{false};
    bool actuation_commanded{false};
    bool execution_confirmed{false};
    bool all_passed{false};
    std::string_view details{};
};

enum class EmergencyHoldCause : uint8_t {
    None = 0,
    TransientFault = 1,          // Recoverable GPS/link/sensor/rangefinder/timeout glitch
    PermanentPropulsion = 2,     // Critical propulsion / ESC / motor failure (latched)
    PermanentSafetyDaemon = 3,   // gokay_safetyd hardware/watchdog trip lock (latched)
    PermanentCriticalFault = 4,  // Crash tilt / critical battery ground latch
};

constexpr bool is_permanent_emergency_cause(EmergencyHoldCause cause) noexcept {
    return cause == EmergencyHoldCause::PermanentPropulsion ||
           cause == EmergencyHoldCause::PermanentSafetyDaemon ||
           cause == EmergencyHoldCause::PermanentCriticalFault;
}

constexpr std::string_view to_string(EmergencyHoldCause cause) noexcept {
    switch (cause) {
        case EmergencyHoldCause::None: return "NONE";
        case EmergencyHoldCause::TransientFault: return "TRANSIENT_FAULT";
        case EmergencyHoldCause::PermanentPropulsion: return "PERMANENT_PROPULSION";
        case EmergencyHoldCause::PermanentSafetyDaemon: return "PERMANENT_SAFETY_DAEMON";
        case EmergencyHoldCause::PermanentCriticalFault: return "PERMANENT_CRITICAL_FAULT";
    }
    return "UNKNOWN";
}

struct MissionFsmConfig {
    double takeoff_min_alt_m{2.0};
    double cruise_detect_max_alt_m{8.0};
    float min_camera_confidence{0.65f};
    double execute_entry_alt_m{15.0};
    double execute_entry_radius_m{0.35};
    double home_arrival_radius_m{2.0};
    double home_final_descent_alt_m{1.2};
    double touchdown_alt_m{0.25};
    uint64_t execution_confirm_timeout_ns{1'500'000'000ULL};
    uint64_t emergency_recovery_duration_ns{2'000'000'000ULL};  // >= 2.0 s continuous healthy window
    uint32_t emergency_recovery_min_samples{10U};               // >= 10 consecutive healthy samples
};

struct MissionInputs {
    bool is_armed{false};
    bool watchdog_ok{false};
    bool sensors_healthy{false};
    bool geofence_ok{false};
    bool mavlink_ok{true};
    bool battery_critical{false};
    bool propulsion_fault_active{false};
    bool safetyd_watchdog_tripped{false};
    bool target_verified{false};
    bool target_lost_timed_out{false};
    bool waypoints_completed{false};
    bool actuation_commanded{false};
    bool payload_execution_confirmed{false};
    double home_n_m{0.0};
    double home_e_m{0.0};
    PayloadActuatorMask requested_actuator_mask{kActuatorNone};
};

/**
 * Deterministic Mission State Machine (Issue #9, Issue #23).
 * Replaces legacy single-payload release with PAYLOAD_EXECUTE driven strictly by #3 IModuleProfile,
 * and supports debounced recovery from transient EmergencyHold faults while keeping critical
 * propulsion / gokay_safetyd trips permanently latched until explicit disarm & reset.
 */
class MissionStateMachine {
public:
    explicit MissionStateMachine(ModuleProfileManager& profile_manager,
                                 MissionFsmConfig cfg = {},
                                 MissionPhase initial_phase = MissionPhase::Idle,
                                 uint64_t init_ts_ns = 0ULL) noexcept;

    [[nodiscard]] static PhaseTransitionRule rule_for(MissionPhase phase) noexcept;

    /** Maps the pre-emergency phase to a safe resume target (unsafe phases fall back to RTL). */
    [[nodiscard]] static constexpr MissionPhase safe_resume_phase_for(
        MissionPhase prior_phase) noexcept {
        switch (prior_phase) {
            case MissionPhase::Takeoff:
            case MissionPhase::CruiseToTarget:
            case MissionPhase::TargetVerify:
            case MissionPhase::DescendAndAlign:
            case MissionPhase::ReturnToHome:
            case MissionPhase::Rtl:
            case MissionPhase::PrecisionLanding:
                return prior_phase;
            case MissionPhase::ReleasePayload:
            case MissionPhase::Idle:
            case MissionPhase::EmergencyHold:
            case MissionPhase::Completed:
                return MissionPhase::Rtl;
        }
        return MissionPhase::Rtl;
    }

    bool transition_to(MissionPhase new_phase, uint64_t now_ns) noexcept;

    /**
     * Enters (or upgrades while already in) EmergencyHold with an explicit fault severity.
     * Permanent causes latch EmergencyHold until explicit disarmed reset_emergency_latch(false).
     * Any call resets an in-progress recovery debounce window.
     */
    bool enter_emergency_hold(EmergencyHoldCause cause, uint64_t now_ns) noexcept;

    /** Clears a permanent EmergencyHold latch only when the vehicle is disarmed. */
    bool reset_emergency_latch(bool is_armed) noexcept;

    /** Resets the continuous healthy recovery debounce counter & start timestamp. */
    void reset_emergency_recovery_window() noexcept;

    void notify_actuation_commanded(uint64_t now_ns) noexcept;

    MissionPhase evaluate_bundle(const SyncedSensorBundle& bundle,
                                 const MissionInputs& inputs) noexcept;

    [[nodiscard]] MissionPhase current_phase() const noexcept { return current_phase_; }
    [[nodiscard]] MissionPhase pre_emergency_phase() const noexcept { return pre_emergency_phase_; }
    [[nodiscard]] bool emergency_latched() const noexcept { return emergency_latched_; }
    [[nodiscard]] EmergencyHoldCause emergency_cause() const noexcept { return emergency_cause_; }
    [[nodiscard]] uint32_t emergency_recovery_samples() const noexcept {
        return emergency_recovery_samples_;
    }
    [[nodiscard]] uint64_t emergency_recovery_count() const noexcept {
        return emergency_recovery_count_;
    }
    [[nodiscard]] bool execution_confirmed() const noexcept { return execution_confirmed_; }
    [[nodiscard]] bool execution_lockout() const noexcept { return execution_lockout_; }
    [[nodiscard]] uint32_t execution_attempts() const noexcept { return execution_attempts_; }
    [[nodiscard]] uint64_t transition_count() const noexcept { return transition_count_; }
    [[nodiscard]] const PayloadExecutionReport& last_execution_report() const noexcept {
        return last_report_;
    }

private:
    PayloadExecutionReport evaluate_payload_execution(const SyncedSensorBundle& bundle,
                                                      const MissionInputs& inputs) const noexcept;

    ModuleProfileManager& profile_manager_;
    MissionFsmConfig cfg_{};
    MissionPhase current_phase_{MissionPhase::Idle};
    MissionPhase pre_emergency_phase_{MissionPhase::Idle};
    uint64_t phase_entered_ns_{0ULL};
    bool has_act_cmd_ts_{false};
    uint64_t act_cmd_started_ns_{0ULL};
    uint32_t execution_attempts_{0U};
    bool execution_confirmed_{false};
    bool execution_lockout_{false};
    bool emergency_latched_{false};
    EmergencyHoldCause emergency_cause_{EmergencyHoldCause::None};
    bool has_emergency_recovery_start_{false};
    uint64_t emergency_recovery_start_ns_{0ULL};
    uint32_t emergency_recovery_samples_{0U};
    uint64_t emergency_recovery_count_{0ULL};
    uint64_t transition_count_{0ULL};
    PayloadExecutionReport last_report_{};
};

}  // namespace gokay
