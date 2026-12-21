#pragma once

#include "gokay/shm_abi.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace gokay::config {

/* ============================================================================
 * 1. Propulsion & Hardware Platform Constants
 * ============================================================================ */

inline constexpr std::size_t kDefaultMotorCount = 4U;  // 4 active Quadcopter (+2 spare in BOM)
inline constexpr std::size_t kMaxEscChannels = GOKAY_MAX_ESC_CHANNELS;  // 8-channel ABI reserve
inline constexpr bool kHasThermal = false;  // FLIR Lepton removed from BOM

/* ============================================================================
 * 2. Camera Optical Parameters (Raspberry Pi Camera Module 3 - Sony IMX708)
 * ============================================================================ */

inline constexpr float kCameraHfovDeg = 66.0f;
inline constexpr float kCameraVfovDeg = 41.0f;
inline constexpr uint32_t kCameraWidthPx = 640U;
inline constexpr uint32_t kCameraHeightPx = 480U;
inline constexpr uint32_t kVisionInputWidthPx = 416U;
inline constexpr uint32_t kVisionInputHeightPx = 416U;

/* ============================================================================
 * 3. Real-Time Loop Rates & Watchdog Timeouts
 * ============================================================================ */

inline constexpr double kStandbyHz = 5.0;
inline constexpr double kActiveControlHz = 30.0;
inline constexpr double kFlightTargetHz = 50.0;     // 50..100 Hz active target
inline constexpr double kFlightMinTargetHz = 50.0;
inline constexpr double kFlightMaxTargetHz = 100.0;
inline constexpr double kSafetyDaemonHz = 200.0;
inline constexpr double kStandbyCooldownSec = 2.5;

inline constexpr uint64_t kSafetyWatchdogTimeoutUs = 200000ULL;    // 200 ms fixed
inline constexpr uint64_t kSafetyStatusTimeoutUs = 100000ULL;      // 100 ms
inline constexpr uint64_t kMavlinkHeartbeatTimeoutUs = 200000ULL;  // 200 ms fixed
inline constexpr uint64_t kStandby5HzMinMaxAgeMs = 350ULL;         // >= 1.75 * 200 ms

/* Active-mode sensor freshness thresholds (ms) */
inline constexpr uint64_t kSensorMaxAgeVisionMs = 150ULL;
inline constexpr uint64_t kSensorMaxAgeLidarMs = 150ULL;
inline constexpr uint64_t kSensorMaxAgeGpsMs = 300ULL;
inline constexpr uint64_t kSensorMaxAgeRadarMs = 150ULL;
inline constexpr uint64_t kSensorMaxAgeMotorsMs = 150ULL;
inline constexpr uint64_t kSensorMaxAgeBatteryMs = 2000ULL;
inline constexpr uint64_t kModuleIdentityMaxAgeMs = 2000ULL;

constexpr uint64_t effective_sensor_max_age_ms(uint64_t active_max_age_ms,
                                               bool standby_5hz) noexcept {
    return standby_5hz ? std::max(active_max_age_ms, kStandby5HzMinMaxAgeMs)
                       : active_max_age_ms;
}

/* ============================================================================
 * 4. SafetySupervisor Physical Envelope & Geofence Limits
 * ============================================================================ */

inline constexpr float kGeofenceMaxRadiusM = 120.0f;
inline constexpr float kGeofenceMaxAltAglM = 45.0f;
inline constexpr float kSupervisorMaxTiltDeg = 35.0f;
inline constexpr float kSupervisorMaxHorizSpeedMps = 6.0f;
inline constexpr float kSupervisorDegradedSpeedMps = 1.2f;
inline constexpr float kSupervisorMaxClimbSpeedMps = 2.5f;
inline constexpr float kSupervisorMaxDescentSpeedMps = 1.5f;
inline constexpr float kSupervisorMaxYawRateDps = 60.0f;

/* ============================================================================
 * 5. Payload Interlock & 12S8P Li-Ion Battery Thresholds
 *    BOM: Aspilsan INR18650A28 (3.7V 2800mAh, 96 active [12S8P] + 48 spare)
 *    PDB: Matek FCHUB-12S V2; BEC: Matek MikroBEC 5V/12V (1 active + 1 spare)
 *    CRITICAL SAFETY NOTE: XR 6S 30A BMS (x2) continuous 30A limit is far below
 *    28 kg Quadcopter hover/climb current (~70-140+ A) — charge/balance only or
 *    bypass/replace on main propulsion discharge path!
 * ============================================================================ */

inline constexpr float kPayloadReleaseMaxRadarAltM = 0.35f;
inline constexpr float kPayloadReleaseMaxVerticalSpeedMps = 0.20f;
inline constexpr float kPayloadReleaseMaxTiltDeg = 8.0f;

inline constexpr uint32_t kBatteryCellCount = 12U;
inline constexpr uint32_t kBatteryParallelCount = 8U;
inline constexpr uint32_t kBatteryCapacityMah = 22400U;    // 8 x 2800 mAh
inline constexpr float kBatteryNominalVoltageV = 44.4f;    // 12 x 3.7 V
inline constexpr float kBatteryFullVoltageV = 50.4f;       // 12 x 4.2 V
inline constexpr float kBatteryWarnVoltageV = 43.2f;       // 3.60 V/cell (12S)
inline constexpr float kBatteryCriticalVoltageV = 41.4f;   // 3.45 V/cell (12S)
inline constexpr float kBatteryWarnRemainingPct = 20.0f;
inline constexpr float kBatteryCriticalRemainingPct = 10.0f;
inline constexpr float kBatteryMaxContinuousCurrentA = 165.0f;
inline constexpr float kBatteryMaxPdbTempC = 80.0f;

/* ============================================================================
 * 6. GCS / Telemetry Endpoints & POSIX SHM Names
 * ============================================================================ */

inline constexpr uint16_t kMavlinkUdpPort = 14550U;
inline constexpr uint16_t kRfTelemetryUdpPort = 14555U;
inline constexpr uint16_t kRtspPort = 8554U;
inline constexpr uint16_t kHlsPort = 8888U;

inline constexpr std::string_view kShmSafetyState = "/gokay_safety_state";
inline constexpr std::string_view kShmSafetyStatus = "/gokay_safety_status";
inline constexpr std::string_view kShmFinalFlightCmd = "/gokay_final_cmd";
inline constexpr std::string_view kShmEmergencyOverride = "/gokay_emg_override";
inline constexpr std::string_view kShmSensorGps = "/gokay_sns_gps";
inline constexpr std::string_view kShmSensorRadar = "/gokay_sns_radar";
inline constexpr std::string_view kShmSensorMotors = "/gokay_sns_motors";
inline constexpr std::string_view kShmSensorLidar = "/gokay_sns_lidar";
inline constexpr std::string_view kShmVisionTarget = "/gokay_vision_target";
inline constexpr std::string_view kShmModuleIdentity = "/gokay_module_id";
inline constexpr std::string_view kShmMavlinkHeartbeat = "/gokay_mavlink_hb";
inline constexpr std::string_view kShmBatteryStatus = "/gokay_sns_battery";

}  // namespace gokay::config
