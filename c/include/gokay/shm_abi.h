#ifndef GOKAY_SHM_ABI_H
#define GOKAY_SHM_ABI_H

/*
 * GOKAY UAV - C11 / C++20 Fixed-Layout POSIX Shared Memory ABI Contract
 * Normative reference: docs/IPC_CONTRACT.md (sections 3.1 - 3.4, 4.1)
 *
 * Rules:
 *  - Pure C11 header; NO <stdatomic.h>, NO #pragma pack(1).
 *  - Only <stdint.h> and <stddef.h> are included.
 *  - Natural alignment with explicit padding (_pad*) fields.
 *  - Every struct is verified at compile time via GOKAY_STATIC_ASSERT.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __cplusplus
#define GOKAY_ALIGNAS(n) alignas(n)
#define GOKAY_ALIGNOF(t) alignof(t)
#define GOKAY_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define GOKAY_ALIGNAS(n) _Alignas(n)
#define GOKAY_ALIGNOF(t) _Alignof(t)
#define GOKAY_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

#define GOKAY_ALIGN64 GOKAY_ALIGNAS(64)

/* ============================================================================
 * 1. Global ABI Constants & Bitmasks
 * ============================================================================ */

#define GOKAY_SHM_MAGIC          0x474B5931U /* "GKY1" */
#define GOKAY_SHM_SCHEMA_VERSION 1U
#define GOKAY_MAX_ESC_CHANNELS   8U
#define GOKAY_TRIPLE_SLOT_COUNT  3U

/* Triple buffer ctrl_state bits: [bit 31: fresh | bits 1..0: latest_idx] */
#define GOKAY_TRIPLE_FRESH_MASK  0x80000000U
#define GOKAY_TRIPLE_IDX_MASK    0x00000003U

/* ============================================================================
 * 2. POSIX SHM Channel IDs (0x01 .. 0x0D)
 * ============================================================================ */

#define GOKAY_CH_SAFETY_STATE      0x01U
#define GOKAY_CH_SAFETY_STATUS     0x02U
#define GOKAY_CH_FINAL_FLIGHT_CMD  0x03U
#define GOKAY_CH_EMERGENCY_OVERRIDE 0x04U
#define GOKAY_CH_SENSOR_GPS        0x05U
#define GOKAY_CH_SENSOR_RADAR      0x06U
#define GOKAY_CH_SENSOR_MOTORS_IMU 0x07U
#define GOKAY_CH_SENSOR_LIDAR      0x08U
#define GOKAY_CH_VISION_TARGET     0x09U
#define GOKAY_CH_MODULE_IDENTITY   0x0AU
#define GOKAY_CH_CAMERA_FRAMES     0x0BU
#define GOKAY_CH_MAVLINK_HEARTBEAT 0x0CU
#define GOKAY_CH_BATTERY_STATUS    0x0DU
#define GOKAY_SHM_BATTERY_STATUS   0x0DU

/* Payload safety ok bitmask (gokay_safety_state_t.payload_safety_ok_mask) */
#define GOKAY_PAYLOAD_SAFETY_BIT_SENSOR_HEALTH (1U << 0U)
#define GOKAY_PAYLOAD_SAFETY_BIT_ACTIVE_MODULE (1U << 1U)
#define GOKAY_PAYLOAD_SAFETY_BIT_GEOFENCE_OK   (1U << 2U)
#define GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK    (1U << 3U)
#define GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK     (0x0FU)
#define GOKAY_PAYLOAD_SAFETY_VALID_MASK        (0x0FU)

/* ============================================================================
 * 3. Fixed Enum-Equivalent Constants (uint8_t ABI-safe)
 * ============================================================================ */

/* Mission phases (gokay_safety_state_t.mission_phase / gokay_flight_cmd_t.mission_phase) */
#define GOKAY_PHASE_IDLE              0U
#define GOKAY_PHASE_TAKEOFF           1U
#define GOKAY_PHASE_CRUISE_TO_TARGET  2U
#define GOKAY_PHASE_TARGET_VERIFY     3U
#define GOKAY_PHASE_DESCEND_AND_ALIGN 4U
#define GOKAY_PHASE_RELEASE_PAYLOAD   5U
#define GOKAY_PHASE_RETURN_TO_HOME    6U
#define GOKAY_PHASE_RTL               7U
#define GOKAY_PHASE_PRECISION_LANDING 8U
#define GOKAY_PHASE_EMERGENCY_HOLD    9U
#define GOKAY_PHASE_COMPLETED         10U

/* Modular payload modes (0=NONE, 1=MODE1, 2=MODE2, 3=MODE3) */
#define GOKAY_MODULE_NONE  0U
#define GOKAY_MODULE_MODE1 1U
#define GOKAY_MODULE_MODE2 2U
#define GOKAY_MODULE_MODE3 3U

/* Safety interlock states */
#define GOKAY_INTERLOCK_LOCKED      0U
#define GOKAY_INTERLOCK_ARMED_READY 1U
#define GOKAY_INTERLOCK_ACTUATING   2U

/* UART ownership states */
#define GOKAY_UART_OWNER_MAVLINK 0U
#define GOKAY_UART_OWNER_SAFETYD 1U

/* Rangefinder / radar sensor kinds */
#define GOKAY_SENSOR_KIND_TFMINI_S    0U
#define GOKAY_SENSOR_KIND_TF02_PRO    1U
#define GOKAY_SENSOR_KIND_MAV_DIST    2U
#define GOKAY_SENSOR_KIND_RADAR_24GHZ 3U

/* Module identity provider kinds */
#define GOKAY_MODULE_PROVIDER_NONE     0U
#define GOKAY_MODULE_PROVIDER_SIM_FILE 1U
#define GOKAY_MODULE_PROVIDER_HW_NFC   2U

/* Vision target classes */
#define GOKAY_TARGET_CLASS_PERSON  0U
#define GOKAY_TARGET_CLASS_VEHICLE 1U
#define GOKAY_TARGET_CLASS_DRONE   2U

/* ============================================================================
 * 4. SHM Region Headers (Cache-Line Aligned)
 * ============================================================================ */

/* Wait-Free Triple Buffer Header: 128 Bytes (2 x 64B cache lines) */
typedef struct {
    /* Cache Line 0: Read-only metadata */
    GOKAY_ALIGNAS(64) uint32_t magic;
    uint32_t schema_version;
    uint32_t channel_id;
    uint32_t slot_size;
    uint32_t writer_pid;
    uint32_t flags;
    uint64_t init_ts_ns;
    uint8_t  _pad_l0[32];

    /* Cache Line 1: Atomic control word (separate cache line) */
    GOKAY_ALIGNAS(64) uint32_t ctrl_state; /* [bit 31: fresh | bits 1..0: latest_idx] */
    uint32_t _pad_ctrl;
    uint64_t write_seq;
    uint8_t  _pad_l1[48];
} gokay_shm_triple_hdr_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_shm_triple_hdr_t) == 128U,
                    "gokay_shm_triple_hdr_t must be 128 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_shm_triple_hdr_t, ctrl_state) == 64U,
                    "gokay_shm_triple_hdr_t.ctrl_state must be at offset 64");

/* Lock-Free SPSC Ring Buffer Header: 192 Bytes (3 x 64B cache lines) */
typedef struct {
    /* Cache Line 0: Read-only metadata */
    GOKAY_ALIGNAS(64) uint32_t magic;
    uint32_t schema_version;
    uint32_t channel_id;
    uint32_t slot_size;
    uint32_t capacity;       /* 2^k, e.g., 16 or 8 */
    uint32_t capacity_mask;  /* capacity - 1 */
    uint32_t writer_pid;
    uint32_t overflow_policy;
    uint64_t init_ts_ns;
    uint8_t  _pad_l0[24];

    /* Cache Line 1: Writer-updated index */
    GOKAY_ALIGNAS(64) uint32_t write_idx;
    uint32_t _pad_w;
    uint64_t dropped_count;
    uint8_t  _pad_l1[48];

    /* Cache Line 2: Reader-updated index */
    GOKAY_ALIGNAS(64) uint32_t read_idx;
    uint8_t  _pad_l2[60];
} gokay_shm_ring_hdr_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_shm_ring_hdr_t) == 192U,
                    "gokay_shm_ring_hdr_t must be 192 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_shm_ring_hdr_t, write_idx) == 64U,
                    "gokay_shm_ring_hdr_t.write_idx must be at offset 64");
GOKAY_STATIC_ASSERT(offsetof(gokay_shm_ring_hdr_t, read_idx) == 128U,
                    "gokay_shm_ring_hdr_t.read_idx must be at offset 128");

/* ============================================================================
 * 5. Fixed 64-Byte Channel Payload Structures (crc32 at offset 60)
 * ============================================================================ */

/* 0x01 SHM_SAFETY_STATE (64B) - flight_core -> gokay_safetyd */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  alt_mm;
    int32_t  vertical_vel_mmps;
    int32_t  tilt_cdeg;               /* 0.01 deg */
    int32_t  cmd_vx_mmps;
    int32_t  cmd_vy_mmps;
    int32_t  cmd_vz_mmps;
    int32_t  cmd_yaw_cdps;            /* 0.01 deg/s */
    uint32_t payload_safety_ok_mask;
    uint8_t  mission_phase;           /* GOKAY_PHASE_* */
    uint8_t  active_module_mode;      /* 0=NONE, 1=MODE1, 2=MODE2, 3=MODE3 */
    uint8_t  is_armed;                /* 0 or 1 */
    uint8_t  request_payload_actuate; /* 0 or 1 */
    uint32_t watchdog_feed_seq;
    uint32_t _pad0;
    uint32_t crc32;                   /* offset 60 */
} gokay_safety_state_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_safety_state_t) == 64U,
                    "gokay_safety_state_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_safety_state_t, crc32) == 60U,
                    "gokay_safety_state_t.crc32 must be at offset 60");

/* 0x02 SHM_SAFETY_STATUS (64B) - gokay_safetyd -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t daemon_alive_seq;
    uint32_t daemon_pid;
    uint32_t fault_flags;
    uint32_t last_trip_reason;
    uint8_t  watchdog_tripped;        /* 0 or 1 */
    uint8_t  interlock_state;         /* GOKAY_INTERLOCK_* */
    uint8_t  relay_gpio_state;        /* 0=LOW(SAFE), 1=HIGH(ACTIVE) */
    uint8_t  uart_owner_state;        /* GOKAY_UART_OWNER_* */
    uint8_t  _pad0[20];
    uint32_t crc32;                   /* offset 60 */
} gokay_safety_status_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_safety_status_t) == 64U,
                    "gokay_safety_status_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_safety_status_t, crc32) == 60U,
                    "gokay_safety_status_t.crc32 must be at offset 60");

/* 0x03 SHM_FINAL_FLIGHT_CMD (64B) - flight_core -> pixhawk_mavlink */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t source_capture_ns;
    float    vx_mps;
    float    vy_mps;
    float    vz_mps;
    float    yaw_rate_dps;
    float    braking_factor;
    uint8_t  dominant_source_id;
    uint8_t  mission_phase;
    uint8_t  active_module_mode;
    uint8_t  payload_act_approved;
    uint8_t  watchdog_tripped;
    uint8_t  _pad0[11];
    uint32_t crc32;                   /* offset 60 */
} gokay_flight_cmd_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_flight_cmd_t) == 64U,
                    "gokay_flight_cmd_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_flight_cmd_t, crc32) == 60U,
                    "gokay_flight_cmd_t.crc32 must be at offset 60");

/* 0x04 SHM_EMERGENCY_OVERRIDE (64B) - gokay_safetyd -> pixhawk_mavlink */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint32_t reason_code;
    uint8_t  override_active;         /* 0 or 1 */
    uint8_t  target_mav_mode;         /* e.g., LOITER=5, LAND=9, RTL=6 */
    uint8_t  payload_lock_cmd;        /* 1=FORCE LOCK */
    uint8_t  _pad0[37];
    uint32_t crc32;                   /* offset 60 */
} gokay_emg_override_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_emg_override_t) == 64U,
                    "gokay_emg_override_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_emg_override_t, crc32) == 60U,
                    "gokay_emg_override_t.crc32 must be at offset 60");

/* 0x05 SHM_SENSOR_GPS (64B) - pixhawk_mavlink/gps_driver -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int64_t  north_mm;
    int64_t  east_mm;
    int32_t  down_mm;
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    int32_t  alt_msl_mm;
    uint16_t hdop_cm;
    uint8_t  fix_type;
    uint8_t  satellites_visible;
    uint8_t  valid;
    uint8_t  _pad0[7];
    uint32_t crc32;                   /* offset 60 */
} gokay_gps_rtk_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_gps_rtk_t) == 64U,
                    "gokay_gps_rtk_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_gps_rtk_t, crc32) == 60U,
                    "gokay_gps_rtk_t.crc32 must be at offset 60");

/* 0x06 SHM_SENSOR_RADAR (64B) - TFmini-S/TF02-Pro/MAVLink/Radar -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  surface_dist_mm;
    int32_t  vertical_vel_mmps;
    uint16_t signal_quality_pct;
    uint8_t  sensor_kind;             /* GOKAY_SENSOR_KIND_* */
    uint8_t  valid;
    uint8_t  _pad0[32];
    uint32_t crc32;                   /* offset 60 */
} gokay_radar_alt_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_radar_alt_t) == 64U,
                    "gokay_radar_alt_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_radar_alt_t, crc32) == 60U,
                    "gokay_radar_alt_t.crc32 must be at offset 60");

/* 0x07 SHM_SENSOR_MOTORS_IMU (64B) - pixhawk_mavlink -> flight_core
 * 4 active Quadcopter channels (2 spare in BOM) with 8-channel ABI reserve */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint16_t rpm[GOKAY_MAX_ESC_CHANNELS];        /* 16B: ch 0..3 Quad (reserved up to 8) */
    int16_t  current_ca[GOKAY_MAX_ESC_CHANNELS]; /* 16B: 0.01 A */
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    uint16_t yaw_cdeg;
    uint16_t throttle_cpct;
    uint8_t  motor_count;             /* 4 (Quadcopter BOM, 2 spare) or 6/8 */
    uint8_t  armed;
    uint8_t  mav_mode;
    uint8_t  valid;
    uint32_t crc32;                   /* offset 60 */
} gokay_motor_imu_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_motor_imu_t) == 64U,
                    "gokay_motor_imu_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_motor_imu_t, crc32) == 60U,
                    "gokay_motor_imu_t.crc32 must be at offset 60");

/* 0x08 SHM_SENSOR_LIDAR (64B) - optional obstacle range -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  min_dist_mm;
    int32_t  obs_x_mm;
    int32_t  obs_y_mm;
    int32_t  obs_z_mm;
    uint16_t points_count;
    uint8_t  valid;
    uint8_t  _pad0[25];
    uint32_t crc32;                   /* offset 60 */
} gokay_lidar_scan_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_lidar_scan_t) == 64U,
                    "gokay_lidar_scan_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_lidar_scan_t, crc32) == 60U,
                    "gokay_lidar_scan_t.crc32 must be at offset 60");

/* 0x09 SHM_VISION_TARGET (64B) - vision_proc (Core 1-2) -> flight_core (Core 3) */
typedef struct {
    uint64_t seq;
    uint64_t capture_ts_ns;
    uint64_t publish_ts_ns;
    uint32_t frame_id;
    uint32_t track_id;
    int32_t  u_px_q16;                /* Q16.16 fixed-point pixel X */
    int32_t  v_px_q16;                /* Q16.16 fixed-point pixel Y */
    uint32_t conf_q16;                /* Q16.16 confidence [0..65536] */
    uint32_t proc_time_us;
    uint16_t width_px;
    uint16_t height_px;
    uint8_t  target_detected;
    uint8_t  target_locked_3f;        /* 3 consecutive frames confirmed */
    uint8_t  target_class;            /* GOKAY_TARGET_CLASS_* */
    uint8_t  valid;
    uint8_t  _pad0[4];
    uint32_t crc32;                   /* offset 60 */
} gokay_vision_target_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_vision_target_t) == 64U,
                    "gokay_vision_target_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_vision_target_t, crc32) == 60U,
                    "gokay_vision_target_t.crc32 must be at offset 60");

/* 0x0A SHM_MODULE_IDENTITY (64B) - module_mgr (Core 0) -> flight_core (Core 3) */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint8_t  uid[16];
    uint8_t  mode_enum;               /* 0=NONE, 1=MODE1, 2=MODE2, 3=MODE3 */
    uint8_t  tag_present;
    uint8_t  provider_kind;           /* GOKAY_MODULE_PROVIDER_* */
    uint8_t  armed_lock_rejected;     /* 1 if change rejected while ARMED */
    uint8_t  _pad0[24];
    uint32_t crc32;                   /* offset 60 */
} gokay_module_id_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_module_id_t) == 64U,
                    "gokay_module_id_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_module_id_t, crc32) == 60U,
                    "gokay_module_id_t.crc32 must be at offset 60");

/* 0x0C SHM_MAVLINK_HEARTBEAT (64B) - pixhawk_mavlink -> gokay_safetyd */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t last_pixhawk_hb_ns;
    uint32_t mavlink_pid;             /* For SIGKILL/ESRCH prior to UART takeover */
    uint32_t tx_seq;
    uint32_t rx_packet_count;
    uint16_t autopilot_custom_mode;
    uint8_t  pixhawk_connected;
    uint8_t  autopilot_armed;
    uint8_t  uart_lock_held;          /* flock + TIOCEXCL status */
    uint8_t  self_failsafe_active;
    uint8_t  _pad0[18];
    uint32_t crc32;                   /* offset 60 */
} gokay_mavlink_hb_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_mavlink_hb_t) == 64U,
                    "gokay_mavlink_hb_t must be 64 bytes");
GOKAY_STATIC_ASSERT(offsetof(gokay_mavlink_hb_t, crc32) == 60U,
                    "gokay_mavlink_hb_t.crc32 must be at offset 60");

/* 0x0D SHM_BATTERY_STATUS (64B) - pixhawk_mavlink/power_mon -> flight_core */
typedef struct {
    GOKAY_ALIGN64 uint64_t seq;
    uint64_t timestamp_ns;            /* Host monotonic publish timestamp */
    uint64_t hw_timestamp_ns;         /* Hardware / autopilot sample timestamp */
    uint32_t voltage_mv;              /* Pack voltage in millivolts */
    int32_t  current_ma;              /* Pack discharge current in milliamps */
    int16_t  pdb_temp_cdeg;           /* Optional PDB temp in 0.01 deg C */
    uint8_t  remaining_pct;           /* Remaining capacity [0..100], 255=unknown */
    uint8_t  cells_count;             /* Battery series cell count (e.g. 12) */
    uint8_t  valid;                   /* 1=valid sample, 0=invalid */
    uint8_t  source_is_simulated;     /* 1=SITL/synthetic, 0=real hardware */
    uint8_t  _pad0[22];
    uint32_t crc32;                   /* offset 60 */
} gokay_battery_status_t;

GOKAY_STATIC_ASSERT(sizeof(gokay_battery_status_t) == 64U,
                    "gokay_battery_status_t must be 64 bytes");
GOKAY_STATIC_ASSERT(GOKAY_ALIGNOF(gokay_battery_status_t) == 64U,
                    "gokay_battery_status_t must be 64-byte aligned");
GOKAY_STATIC_ASSERT(offsetof(gokay_battery_status_t, crc32) == 60U,
                    "gokay_battery_status_t.crc32 must be at offset 60");

/* ============================================================================
 * 6. Heap-Free IEEE 802.3 CRC32 Declaration
 * ============================================================================ */

/**
 * Compute IEEE 802.3 CRC32 (poly 0xEDB88320, init 0xFFFFFFFF, xorout 0xFFFFFFFF)
 * over `len` bytes at `data`. Safe in C11 safety daemon (zero heap allocation).
 */
uint32_t gokay_crc32_ieee(const void* data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* GOKAY_SHM_ABI_H */
