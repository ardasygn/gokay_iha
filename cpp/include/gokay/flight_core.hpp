#pragma once

#include "gokay/arbiter.hpp"
#include "gokay/config.hpp"
#include "gokay/density_filter.hpp"
#include "gokay/fault_monitor.hpp"
#include "gokay/mission_fsm.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/safety_supervisor.hpp"
#include "gokay/sensor_health.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/time_sync.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace gokay {

struct FlightCoreShmConfig {
    std::string shm_safety_state{std::string(config::kShmSafetyState)};
    std::string shm_safety_status{std::string(config::kShmSafetyStatus)};
    std::string shm_final_cmd{std::string(config::kShmFinalFlightCmd)};
    std::string shm_sensor_gps{std::string(config::kShmSensorGps)};
    std::string shm_sensor_radar{std::string(config::kShmSensorRadar)};
    std::string shm_sensor_motors{std::string(config::kShmSensorMotors)};
    std::string shm_sensor_lidar{std::string(config::kShmSensorLidar)};
    std::string shm_vision_target{std::string(config::kShmVisionTarget)};
    std::string shm_module_id{std::string(config::kShmModuleIdentity)};
    std::string shm_mavlink_hb{std::string(config::kShmMavlinkHeartbeat)};
    std::string shm_battery_status{std::string(config::kShmBatteryStatus)};
};

struct FlightCoreConfig {
    bool standby_5hz{false};
    bool require_safetyd_link{true};
    bool require_mavlink_link{true};
    double standby_cooldown_sec{config::kStandbyCooldownSec};
    uint64_t safety_status_timeout_ns{config::kSafetyStatusTimeoutUs * 1000ULL};
    uint64_t mavlink_hb_timeout_ns{1'000'000'000ULL};
    uint64_t battery_max_age_ns{config::kSensorMaxAgeBatteryMs * 1'000'000ULL};
    uint64_t shm_open_retry_interval_ns{1'000'000'000ULL};
    TimeSyncConfig time_sync{};
    DensityFilterConfig density{};
    SensorHealthConfig health{};
    FaultMonitorConfig fault{};
    MissionFsmConfig fsm{};
    SafetyEnvelopeConfig supervisor{};
};

struct FlightCoreStepResult {
    uint64_t timestamp_ns{0ULL};
    bool synced_bundle_ok{false};
    bool sensor_loss_failsafe{false};
    uint64_t consecutive_sensor_loss_ticks{0ULL};
    uint32_t supervisor_reason_flags{supervisor_reason::kNone};
    bool vision_available{false};
    bool safetyd_link_ok{false};
    bool mavlink_link_ok{false};
    bool battery_ok{false};
    bool battery_stale{false};
    bool emergency_latched{false};
    EmergencyHoldCause emergency_cause{EmergencyHoldCause::None};
    uint32_t emergency_recovery_samples{0U};
    MissionPhase phase{MissionPhase::Idle};
    DegradationMode degradation_mode{DegradationMode::Nominal};
    FlightCommand final_cmd{};
    SafetyState safety_state{};
};

/** Applies Core 3 CPU affinity, SCHED_FIFO priority = 60, and mlockall + 64 KB stack prefault. */
bool apply_flight_core_rt_hardening(int core_id = 3, int fifo_prio = 60) noexcept;

/**
 * Core 3 C++20 Autonomous Flight Decision Orchestrator (Issue #9).
 * Integrates TimeSynchronizer, ModuleProfileManager (#3), DensityConsensusFilter,
 * CommandArbiter, SensorHealthEvaluator, SystemFaultMonitor, MissionStateMachine,
 * and SafetySupervisor over POSIX SHM channels 0x01..0x0C without blocking on Vision (0x09).
 */
class FlightCore {
public:
    explicit FlightCore(const FlightCoreConfig& cfg = {});
    ~FlightCore();

    FlightCore(const FlightCore&) = delete;
    FlightCore& operator=(const FlightCore&) = delete;

    bool open_shm(const FlightCoreShmConfig& shm_cfg);
    void close(bool unlink_owned_shm = false) noexcept;

    void set_standby_5hz(bool standby) noexcept;
    [[nodiscard]] bool is_standby_5hz() const noexcept { return time_sync_.is_standby_5hz(); }

    void submit_raw_command(const AlgorithmCommand& raw_cmd, uint64_t now_ns = 0ULL) noexcept;
    void update_battery_status(float voltage_v,
                               float total_current_a,
                               float remaining_pct,
                               float pdb_temp_c) noexcept;
    void set_mission_inputs(const MissionInputs& inputs) noexcept { mission_inputs_ = inputs; }

    /** Executes one strictly bounded non-blocking control step and publishes 0x01 + 0x03. */
    FlightCoreStepResult step(uint64_t now_ns = 0ULL);

    /** Emits interim 0x01 watchdog heartbeat during 5 Hz sleep windows (<= 50 ms cadence). */
    void publish_watchdog_keepalive(uint64_t now_ns = 0ULL);

    [[nodiscard]] ModuleProfileManager& profile_manager() noexcept { return profile_mgr_; }
    [[nodiscard]] const ModuleProfileManager& profile_manager() const noexcept {
        return profile_mgr_;
    }
    [[nodiscard]] TimeSynchronizer& time_sync() noexcept { return time_sync_; }
    [[nodiscard]] const TimeSynchronizer& time_sync() const noexcept { return time_sync_; }
    [[nodiscard]] MissionStateMachine& mission_fsm() noexcept { return mission_fsm_; }
    [[nodiscard]] const MissionStateMachine& mission_fsm() const noexcept { return mission_fsm_; }
    [[nodiscard]] SafetySupervisor& safety_supervisor() noexcept { return supervisor_; }
    [[nodiscard]] const SafetySupervisor& safety_supervisor() const noexcept {
        return supervisor_;
    }
    [[nodiscard]] const SensorHealthEvaluator& sensor_health() const noexcept {
        return sensor_health_;
    }
    [[nodiscard]] const SystemFaultMonitor& fault_monitor() const noexcept {
        return fault_monitor_;
    }
    [[nodiscard]] const FlightCoreStepResult& last_step_result() const noexcept {
        return last_result_;
    }
    [[nodiscard]] bool sensor_loss_failsafe_active() const noexcept {
        return sensor_loss_failsafe_active_;
    }
    [[nodiscard]] uint64_t consecutive_sensor_loss_ticks() const noexcept {
        return consecutive_sensor_loss_ticks_;
    }
    [[nodiscard]] bool battery_telemetry_ok() const noexcept {
        return has_battery_telemetry_ &&
               battery_valid_ &&
               !battery_stale_ &&
               fault_monitor_.battery_state() != BatteryHealthState::Critical;
    }
    [[nodiscard]] bool battery_telemetry_stale() const noexcept { return battery_stale_; }
    [[nodiscard]] const std::optional<gokay_battery_status_t>& cached_battery() const noexcept {
        return cached_battery_;
    }
    [[nodiscard]] uint64_t shm_open_retry_attempts() const noexcept {
        return shm_open_retry_attempts_;
    }

private:
    void poll_shm_inputs(uint64_t now_ns) noexcept;
    void publish_safety_state(uint64_t now_ns,
                              const SyncedSensorBundle* bundle,
                              const FlightCommand& final_cmd,
                              const SensorHealthSnapshot* health,
                              bool geofence_ok) noexcept;

    FlightCoreConfig cfg_{};
    FlightCoreShmConfig shm_cfg_{};
    bool shm_opened_{false};

    TimeSynchronizer time_sync_;
    ModuleProfileManager profile_mgr_;
    DensityConsensusFilter density_filter_;
    CommandArbiter arbiter_;
    SensorHealthEvaluator sensor_health_;
    SystemFaultMonitor fault_monitor_;
    MissionStateMachine mission_fsm_;
    SafetySupervisor supervisor_;

    MissionInputs mission_inputs_{};
    FlightCoreStepResult last_result_{};

    // Non-blocking SHM Endpoints
    ShmTripleWriter<SafetyState> safety_state_writer_;
    ShmRingWriter<FlightCommand> flight_cmd_writer_;

    ShmTripleReader<SafetyStatus> safety_status_reader_;
    ShmTripleReader<GpsRtk> gps_reader_;
    ShmTripleReader<RadarAlt> radar_reader_;
    ShmTripleReader<MotorImu> motors_reader_;
    ShmTripleReader<LidarScan> lidar_reader_;
    ShmTripleReader<VisionTarget> vision_reader_;
    ShmTripleReader<ModuleIdentity> module_id_reader_;
    ShmTripleReader<MavlinkHeartbeat> mavlink_hb_reader_;
    ShmTripleReader<gokay_battery_status_t> battery_reader_;

    // Latest cached valid slots
    std::optional<GpsRtk> cached_gps_;
    std::optional<RadarAlt> cached_radar_;
    std::optional<MotorImu> cached_motors_;
    std::optional<LidarScan> cached_lidar_;
    std::optional<VisionTarget> cached_vision_;
    std::optional<SafetyStatus> cached_safety_status_;
    uint64_t last_safety_status_rx_ns_{0ULL};
    std::optional<MavlinkHeartbeat> cached_mavlink_hb_;
    uint64_t last_mavlink_hb_rx_ns_{0ULL};
    std::optional<gokay_battery_status_t> cached_battery_;
    uint64_t last_battery_rx_ns_{0ULL};

    bool has_battery_telemetry_{false};
    bool battery_from_shm_{false};
    bool battery_valid_{false};
    bool battery_stale_{false};
    bool last_geofence_ok_{false};
    bool sensor_loss_failsafe_active_{false};
    uint64_t consecutive_sensor_loss_ticks_{0ULL};
    std::array<uint64_t, 9U> last_open_attempt_ns_{};
    uint64_t shm_open_retry_attempts_{0ULL};

    uint64_t safety_state_seq_{0ULL};
    uint32_t watchdog_feed_seq_{0U};
};

}  // namespace gokay
