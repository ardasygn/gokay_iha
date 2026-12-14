#pragma once

#include "gokay/config.hpp"
#include "gokay/sensor_health.hpp"
#include "gokay/time_sync.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <string_view>

namespace gokay {

enum class BatteryHealthState : uint8_t {
    Nominal = 0,
    Warning = 1,
    Critical = 2,
};

constexpr std::string_view to_string(BatteryHealthState st) noexcept {
    switch (st) {
        case BatteryHealthState::Nominal: return "NOMINAL";
        case BatteryHealthState::Warning: return "WARNING";
        case BatteryHealthState::Critical: return "CRITICAL";
    }
    return "UNKNOWN";
}

struct FaultMonitorConfig {
    uint8_t min_gps_fix_type{3U};
    float max_gps_hdop{2.5f};
    double gps_spoof_jump_m{8.0};
    double gps_spoof_speed_mps{25.0};
    double gps_max_physical_speed_mps{15.0};

    bool lidar_installed{false}; // BOM: optional LiDAR
    uint16_t min_lidar_points{10U};

    float battery_warn_voltage_v{config::kBatteryWarnVoltageV};
    float battery_critical_voltage_v{config::kBatteryCriticalVoltageV};
    float battery_warn_pct{config::kBatteryWarnRemainingPct};
    float battery_critical_pct{config::kBatteryCriticalRemainingPct};
    float battery_max_current_a{config::kBatteryMaxContinuousCurrentA};
    float battery_max_temp_c{config::kBatteryMaxPdbTempC};

    bool allow_vision_gps_fallback{false};
    double vision_fallback_max_alt_m{8.0};
};

struct FaultCounts {
    uint64_t gps_fix_loss{0ULL};
    uint64_t gps_spoof{0ULL};
    uint64_t lidar_blinded{0ULL};
    uint64_t battery_warn{0ULL};
    uint64_t battery_critical{0ULL};
};

/**
 * Monitors GPS loss/spoofing, optional LiDAR blinding, and 12S8P battery /
 * Matek FCHUB-12S V2 PDB limits, gating FlightCommand outputs safely (Issue #9).
 */
class SystemFaultMonitor {
public:
    explicit SystemFaultMonitor(FaultMonitorConfig cfg = {}) noexcept : cfg_(cfg) {}

    void set_allow_vision_gps_fallback(bool allow) noexcept {
        cfg_.allow_vision_gps_fallback = allow;
    }

    void evaluate_bundle(const SyncedSensorBundle& bundle,
                         bool target_verified = false) noexcept;

    /** Returns true if warning/critical battery newly triggered RTL or emergency. */
    bool evaluate_battery(float voltage_v,
                          float total_current_a,
                          float remaining_pct,
                          float pdb_temp_c) noexcept;

    [[nodiscard]] FlightCommand enforce_command(const FlightCommand& cmd) noexcept;

    [[nodiscard]] bool gps_fault_active() const noexcept { return gps_fault_active_; }
    [[nodiscard]] bool gps_fix_lost_active() const noexcept { return gps_fix_lost_active_; }
    [[nodiscard]] bool gps_spoof_active() const noexcept { return gps_spoof_active_; }
    [[nodiscard]] bool lidar_fault_active() const noexcept { return lidar_fault_active_; }
    [[nodiscard]] bool vision_fallback_active() const noexcept { return vision_fallback_active_; }
    [[nodiscard]] BatteryHealthState battery_state() const noexcept { return battery_state_; }
    [[nodiscard]] const FaultCounts& counts() const noexcept { return counts_; }

private:
    FaultMonitorConfig cfg_{};
    bool has_last_valid_gps_{false};
    double last_valid_gps_n_m_{0.0};
    double last_valid_gps_e_m_{0.0};
    uint64_t last_valid_gps_ts_ns_{0ULL};

    bool gps_fault_active_{false};
    bool gps_fix_lost_active_{false};
    bool gps_spoof_active_{false};

    bool lidar_ever_healthy_{false};
    bool lidar_fault_active_{false};

    double latest_alt_agl_m_{0.0};
    bool target_verified_{false};
    bool vision_fallback_active_{false};

    BatteryHealthState battery_state_{BatteryHealthState::Nominal};
    FaultCounts counts_{};
};

}  // namespace gokay
