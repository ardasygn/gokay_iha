#pragma once

#include "gokay/arbiter.hpp"
#include "gokay/config.hpp"
#include "gokay/fault_monitor.hpp"
#include "gokay/mission_fsm.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/sensor_health.hpp"
#include "gokay/time_sync.hpp"
#include "gokay/types.hpp"

#include <cstdint>

namespace gokay {

struct SafetyEnvelopeConfig {
    double max_radius_m{config::kGeofenceMaxRadiusM};              // 120.0 m
    double max_alt_agl_m{config::kGeofenceMaxAltAglM};            // 45.0 m
    double max_tilt_deg{config::kSupervisorMaxTiltDeg};           // 35.0 deg
    double crash_tilt_deg{70.0};                                  // >= 70 deg while armed -> permanent latch
    double max_horiz_speed_mps{config::kSupervisorMaxHorizSpeedMps};     // 6.0 m/s
    double degraded_horiz_speed_mps{config::kSupervisorDegradedSpeedMps};// 1.2 m/s
    double max_climb_speed_mps{config::kSupervisorMaxClimbSpeedMps};     // 2.5 m/s
    double max_descent_speed_mps{config::kSupervisorMaxDescentSpeedMps}; // 1.5 m/s
    double max_yaw_rate_dps{config::kSupervisorMaxYawRateDps};           // 60.0 dps
    uint64_t mavlink_loss_rtl_timeout_ns{1'500'000'000ULL};              // 1500 ms
};

namespace supervisor_reason {
inline constexpr uint32_t kNone = 0U;
inline constexpr uint32_t kPayloadLockoutDenied = 1U << 0U;
inline constexpr uint32_t kProfileGateDenied = 1U << 1U;
inline constexpr uint32_t kRadarLowDenied = 1U << 2U;
inline constexpr uint32_t kMavlinkDownNoPayload = 1U << 3U;
inline constexpr uint32_t kFaultMonitorOverride = 1U << 4U;
inline constexpr uint32_t kSafetyDaemonTrip = 1U << 5U;
inline constexpr uint32_t kMavlinkLossHold = 1U << 6U;
inline constexpr uint32_t kMavlinkLossRtl = 1U << 7U;
inline constexpr uint32_t kTiltLimit = 1U << 8U;
inline constexpr uint32_t kGeofenceLimit = 1U << 9U;
inline constexpr uint32_t kAltitudeCeiling = 1U << 10U;
inline constexpr uint32_t kSpeedClamp = 1U << 11U;
inline constexpr uint32_t kClimbClamp = 1U << 12U;
inline constexpr uint32_t kDescentClamp = 1U << 13U;
inline constexpr uint32_t kYawClamp = 1U << 14U;
inline constexpr uint32_t kSensorLossFailsafe = 1U << 15U;
inline constexpr uint32_t kPropulsionLoss = 1U << 16U;
inline constexpr uint32_t kHealthEmergencyHold = 1U << 17U;
inline constexpr uint32_t kEmergencyHoldActive = 1U << 18U;
inline constexpr uint32_t kCrashTiltLatch = 1U << 19U;
}  // namespace supervisor_reason

struct DecisionAuditRecord {
    uint64_t timestamp_ns{0ULL};
    MissionPhase mission_phase{MissionPhase::Idle};
    AlgorithmSourceId dominant_source{AlgorithmSourceId::None};
    bool payload_act_approved{false};
    bool watchdog_tripped{false};
    uint32_t reason_flags{supervisor_reason::kNone};
    float raw_vx_mps{0.0f};
    float raw_vy_mps{0.0f};
    float raw_vz_mps{0.0f};
    float final_vx_mps{0.0f};
    float final_vy_mps{0.0f};
    float final_vz_mps{0.0f};
    float final_yaw_rate_dps{0.0f};
};

struct SupervisorInputContext {
    const SyncedSensorBundle* bundle{nullptr};
    const SensorHealthSnapshot* health{nullptr};
    const SafetyStatus* safetyd_status{nullptr};
    bool safetyd_link_ok{true};
    bool mavlink_connected{true};
    bool is_armed{false};
    bool geofence_ok{true};
    bool sensor_loss_failsafe{false};
    bool payload_act_requested{false};
    PayloadActuatorMask requested_actuator_mask{kActuatorNone};
    double home_n_m{0.0};
    double home_e_m{0.0};
    uint64_t now_ns{0ULL};
};

/**
 * Independent highest-priority SafetySupervisor (Issue #9).
 * Enforces IModuleProfile interlocks, SystemFaultMonitor guards, gokay_safetyd (0x02)
 * watchdog state, 1500 ms MAVLink loss -> RTL, geofence 120 m, 45 m altitude ceiling,
 * 35 deg tilt limit, and nominal/degraded speed clamps over ALL sources (incl. Pilot).
 */
class SafetySupervisor {
public:
    SafetySupervisor(ModuleProfileManager& profile_manager,
                     SystemFaultMonitor& fault_monitor,
                     MissionStateMachine* mission_fsm = nullptr,
                     SafetyEnvelopeConfig cfg = {}) noexcept;

    [[nodiscard]] FlightCommand enforce(const FlightCommand& raw_cmd,
                                        const SupervisorInputContext& ctx) noexcept;

    [[nodiscard]] const SafetyEnvelopeConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] bool mavlink_rtl_latched() const noexcept { return mavlink_rtl_latched_; }
    [[nodiscard]] uint64_t intervention_count() const noexcept { return intervention_count_; }
    [[nodiscard]] uint64_t audit_count() const noexcept { return audit_count_; }
    [[nodiscard]] const DecisionAuditRecord& last_audit() const noexcept { return last_audit_; }

private:
    ModuleProfileManager& profile_manager_;
    SystemFaultMonitor& fault_monitor_;
    MissionStateMachine* mission_fsm_{nullptr};
    SafetyEnvelopeConfig cfg_{};

    bool has_mavlink_lost_ts_{false};
    uint64_t mavlink_lost_since_ns_{0ULL};
    bool mavlink_rtl_latched_{false};
    uint64_t intervention_count_{0ULL};
    uint64_t audit_count_{0ULL};
    DecisionAuditRecord last_audit_{};
};

}  // namespace gokay
