#pragma once

#include "gokay/shm_abi.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

namespace gokay {

/* ============================================================================
 * 1. Strongly-Typed C++20 Enum Wrappers Over C11 ABI Constants
 * ============================================================================ */

enum class ChannelId : uint32_t {
    SafetyState = GOKAY_CH_SAFETY_STATE,
    SafetyStatus = GOKAY_CH_SAFETY_STATUS,
    FinalFlightCmd = GOKAY_CH_FINAL_FLIGHT_CMD,
    EmergencyOverride = GOKAY_CH_EMERGENCY_OVERRIDE,
    SensorGps = GOKAY_CH_SENSOR_GPS,
    SensorRadar = GOKAY_CH_SENSOR_RADAR,
    SensorMotorsImu = GOKAY_CH_SENSOR_MOTORS_IMU,
    SensorLidar = GOKAY_CH_SENSOR_LIDAR,
    VisionTarget = GOKAY_CH_VISION_TARGET,
    ModuleIdentity = GOKAY_CH_MODULE_IDENTITY,
    CameraFrames = GOKAY_CH_CAMERA_FRAMES,
    MavlinkHeartbeat = GOKAY_CH_MAVLINK_HEARTBEAT,
    BatteryStatus = GOKAY_CH_BATTERY_STATUS,
};

enum class MissionPhase : uint8_t {
    Idle = GOKAY_PHASE_IDLE,
    Takeoff = GOKAY_PHASE_TAKEOFF,
    CruiseToTarget = GOKAY_PHASE_CRUISE_TO_TARGET,
    TargetVerify = GOKAY_PHASE_TARGET_VERIFY,
    DescendAndAlign = GOKAY_PHASE_DESCEND_AND_ALIGN,
    ReleasePayload = GOKAY_PHASE_RELEASE_PAYLOAD,
    ReturnToHome = GOKAY_PHASE_RETURN_TO_HOME,
    Rtl = GOKAY_PHASE_RTL,
    PrecisionLanding = GOKAY_PHASE_PRECISION_LANDING,
    EmergencyHold = GOKAY_PHASE_EMERGENCY_HOLD,
    Completed = GOKAY_PHASE_COMPLETED,
};

enum class ModuleMode : uint8_t {
    None = GOKAY_MODULE_NONE,
    Mode1 = GOKAY_MODULE_MODE1,
    Mode2 = GOKAY_MODULE_MODE2,
    Mode3 = GOKAY_MODULE_MODE3,
};

enum class InterlockState : uint8_t {
    Locked = GOKAY_INTERLOCK_LOCKED,
    ArmedReady = GOKAY_INTERLOCK_ARMED_READY,
    Actuating = GOKAY_INTERLOCK_ACTUATING,
};

enum class UartOwnerState : uint8_t {
    MavlinkProc = GOKAY_UART_OWNER_MAVLINK,
    SafetydTakeover = GOKAY_UART_OWNER_SAFETYD,
};

enum class SensorKind : uint8_t {
    TfminiS = GOKAY_SENSOR_KIND_TFMINI_S,
    Tf02Pro = GOKAY_SENSOR_KIND_TF02_PRO,
    MavDist = GOKAY_SENSOR_KIND_MAV_DIST,
    Radar24GHz = GOKAY_SENSOR_KIND_RADAR_24GHZ,
};

enum class ModuleProviderKind : uint8_t {
    None = GOKAY_MODULE_PROVIDER_NONE,
    SimFile = GOKAY_MODULE_PROVIDER_SIM_FILE,
    HwNfc = GOKAY_MODULE_PROVIDER_HW_NFC,
};

enum class TargetClass : uint8_t {
    Person = GOKAY_TARGET_CLASS_PERSON,
    Vehicle = GOKAY_TARGET_CLASS_VEHICLE,
    Drone = GOKAY_TARGET_CLASS_DRONE,
};

/* ============================================================================
 * 2. C++20 Aliases & Compile-Time ABI Parity Assertions
 * ============================================================================ */

using ShmTripleHeader = gokay_shm_triple_hdr_t;
using ShmRingHeader = gokay_shm_ring_hdr_t;
using SafetyState = gokay_safety_state_t;
using SafetyStatus = gokay_safety_status_t;
using FlightCommand = gokay_flight_cmd_t;
using EmergencyOverride = gokay_emg_override_t;
using GpsRtk = gokay_gps_rtk_t;
using RadarAlt = gokay_radar_alt_t;
using MotorImu = gokay_motor_imu_t;
using LidarScan = gokay_lidar_scan_t;
using VisionTarget = gokay_vision_target_t;
using ModuleIdentity = gokay_module_id_t;
using MavlinkHeartbeat = gokay_mavlink_hb_t;
using BatteryStatus = gokay_battery_status_t;

static_assert(sizeof(ShmTripleHeader) == 128U);
static_assert(alignof(ShmTripleHeader) == 64U);
static_assert(offsetof(ShmTripleHeader, ctrl_state) == 64U);
static_assert(std::is_standard_layout_v<ShmTripleHeader>);
static_assert(std::is_trivially_copyable_v<ShmTripleHeader>);

static_assert(sizeof(ShmRingHeader) == 192U);
static_assert(alignof(ShmRingHeader) == 64U);
static_assert(offsetof(ShmRingHeader, write_idx) == 64U);
static_assert(offsetof(ShmRingHeader, read_idx) == 128U);
static_assert(std::is_standard_layout_v<ShmRingHeader>);
static_assert(std::is_trivially_copyable_v<ShmRingHeader>);

static_assert(std::atomic_ref<uint32_t>::is_always_lock_free);
static_assert(std::atomic_ref<uint32_t>::required_alignment <= alignof(uint32_t));
static_assert(std::atomic_ref<uint64_t>::is_always_lock_free);
static_assert(std::atomic_ref<uint64_t>::required_alignment <= alignof(uint64_t));

template <typename SlotT>
constexpr bool validate_shm_slot_abi() noexcept {
    return sizeof(SlotT) == 64U &&
           offsetof(SlotT, crc32) == 60U &&
           std::is_standard_layout_v<SlotT> &&
           std::is_trivially_copyable_v<SlotT>;
}

static_assert(validate_shm_slot_abi<SafetyState>());
static_assert(validate_shm_slot_abi<SafetyStatus>());
static_assert(validate_shm_slot_abi<FlightCommand>());
static_assert(validate_shm_slot_abi<EmergencyOverride>());
static_assert(validate_shm_slot_abi<GpsRtk>());
static_assert(validate_shm_slot_abi<RadarAlt>());
static_assert(validate_shm_slot_abi<MotorImu>());
static_assert(validate_shm_slot_abi<LidarScan>());
static_assert(validate_shm_slot_abi<VisionTarget>());
static_assert(validate_shm_slot_abi<ModuleIdentity>());
static_assert(validate_shm_slot_abi<MavlinkHeartbeat>());
static_assert(validate_shm_slot_abi<BatteryStatus>());

/* ============================================================================
 * 3. CRC32 & String Helpers
 * ============================================================================ */

template <typename SlotT>
inline uint32_t compute_slot_crc32(const SlotT& slot) noexcept {
    static_assert(validate_shm_slot_abi<SlotT>());
    return gokay_crc32_ieee(&slot, offsetof(SlotT, crc32));
}

template <typename SlotT>
inline bool verify_slot_crc32(const SlotT& slot) noexcept {
    static_assert(validate_shm_slot_abi<SlotT>());
    return slot.crc32 == compute_slot_crc32(slot);
}

template <typename SlotT>
inline void stamp_slot_crc32(SlotT& slot) noexcept {
    static_assert(validate_shm_slot_abi<SlotT>());
    slot.crc32 = compute_slot_crc32(slot);
}

constexpr std::string_view to_string(MissionPhase phase) noexcept {
    switch (phase) {
        case MissionPhase::Idle: return "IDLE";
        case MissionPhase::Takeoff: return "TAKEOFF";
        case MissionPhase::CruiseToTarget: return "CRUISE_TO_TARGET";
        case MissionPhase::TargetVerify: return "TARGET_VERIFY";
        case MissionPhase::DescendAndAlign: return "DESCEND_AND_ALIGN";
        case MissionPhase::ReleasePayload: return "RELEASE_PAYLOAD";
        case MissionPhase::ReturnToHome: return "RETURN_TO_HOME";
        case MissionPhase::Rtl: return "RTL";
        case MissionPhase::PrecisionLanding: return "PRECISION_LANDING";
        case MissionPhase::EmergencyHold: return "EMERGENCY_HOLD";
        case MissionPhase::Completed: return "COMPLETED";
    }
    return "UNKNOWN";
}

constexpr std::string_view to_string(ModuleMode mode) noexcept {
    switch (mode) {
        case ModuleMode::None: return "NONE";
        case ModuleMode::Mode1: return "MODE1";
        case ModuleMode::Mode2: return "MODE2";
        case ModuleMode::Mode3: return "MODE3";
    }
    return "UNKNOWN";
}

}  // namespace gokay
