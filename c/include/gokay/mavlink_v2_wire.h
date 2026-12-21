#ifndef GOKAY_MAVLINK_V2_WIRE_H
#define GOKAY_MAVLINK_V2_WIRE_H

/*
 * GOKAY UAV - Pure C11 MAVLink v2 Wire Codec (Zero Heap / Zero C++ Runtime)
 * Shared by C11 gokay_safetyd (Case B UART takeover) and C++20 pixhawk_mavlink.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GOKAY_MAV_STX_V2              0xFDU
#define GOKAY_MAV_HEADER_LEN          10U
#define GOKAY_MAV_CRC_LEN             2U
#define GOKAY_MAV_SIGNATURE_LEN       13U
#define GOKAY_MAV_MAX_PAYLOAD_LEN     255U
#define GOKAY_MAV_MAX_FRAME_LEN       (GOKAY_MAV_HEADER_LEN + GOKAY_MAV_MAX_PAYLOAD_LEN + GOKAY_MAV_CRC_LEN + GOKAY_MAV_SIGNATURE_LEN)
#define GOKAY_MAV_INCOMPAT_SIGNED     0x01U

/* ArduPilotMega v20 Message IDs */
#define GOKAY_MAVLINK_MSG_ID_HEARTBEAT                      0U
#define GOKAY_MAVLINK_MSG_ID_SYS_STATUS                     1U
#define GOKAY_MAVLINK_MSG_ID_SET_MODE                       11U
#define GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT                    24U
#define GOKAY_MAVLINK_MSG_ID_ATTITUDE                       30U
#define GOKAY_MAVLINK_MSG_ID_LOCAL_POSITION_NED             32U
#define GOKAY_MAVLINK_MSG_ID_GLOBAL_POSITION_INT            33U
#define GOKAY_MAVLINK_MSG_ID_SERVO_OUTPUT_RAW               36U
#define GOKAY_MAVLINK_MSG_ID_RC_CHANNELS                    65U
#define GOKAY_MAVLINK_MSG_ID_MANUAL_CONTROL                 69U
#define GOKAY_MAVLINK_MSG_ID_VFR_HUD                        74U
#define GOKAY_MAVLINK_MSG_ID_COMMAND_LONG                   76U
#define GOKAY_MAVLINK_MSG_ID_COMMAND_ACK                    77U
#define GOKAY_MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED  84U
#define GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW                   100U
#define GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD               106U
#define GOKAY_MAVLINK_MSG_ID_TIMESYNC                       111U
#define GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR                132U
#define GOKAY_MAVLINK_MSG_ID_BATTERY_STATUS                 147U
#define GOKAY_MAVLINK_MSG_ID_STATUSTEXT                     253U
#define GOKAY_MAVLINK_MSG_ID_OBSTACLE_DISTANCE              330U
#define GOKAY_MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4           11030U

/* Standard MAVLink Enums / Commands */
#define GOKAY_MAV_TYPE_QUADROTOR       2U
#define GOKAY_MAV_TYPE_GCS             6U
#define GOKAY_MAV_AUTOPILOT_ARDUPILOT  3U
#define GOKAY_MAV_AUTOPILOT_INVALID    8U
#define GOKAY_MAV_MODE_FLAG_CUSTOM     1U
#define GOKAY_MAV_MODE_FLAG_ARMED      128U
#define GOKAY_MAV_STATE_ACTIVE         4U
#define GOKAY_MAV_FRAME_BODY_NED       8U
#define GOKAY_MAV_FRAME_BODY_FRD       12U
#define GOKAY_MAV_CMD_NAV_LOITER_UNLIM 17U
#define GOKAY_MAV_CMD_NAV_LAND         21U
#define GOKAY_MAV_CMD_NAV_TAKEOFF      22U
#define GOKAY_MAV_CMD_DO_SET_MODE      176U
#define GOKAY_MAV_CMD_DO_SET_SERVO     183U
#define GOKAY_MAV_CMD_ARM_DISARM       400U
#define GOKAY_COPTER_MODE_GUIDED       4U
#define GOKAY_COPTER_MODE_LOITER       5U
#define GOKAY_COPTER_MODE_RTL          6U
#define GOKAY_COPTER_MODE_LAND         9U

/* Standard MAV_RESULT values for COMMAND_ACK */
#define GOKAY_MAV_RESULT_ACCEPTED             0U
#define GOKAY_MAV_RESULT_TEMPORARILY_REJECTED 1U
#define GOKAY_MAV_RESULT_DENIED               2U
#define GOKAY_MAV_RESULT_UNSUPPORTED          3U
#define GOKAY_MAV_RESULT_FAILED               4U
#define GOKAY_MAV_RESULT_IN_PROGRESS          5U
#define GOKAY_MAV_RESULT_CANCELLED            6U

/* Velocity + yaw-rate typemask for SET_POSITION_TARGET_LOCAL_NED:
 * ignore X/Y/Z pos (0x0007) | ignore AX/AY/AZ (0x01C0) | ignore YAW (0x0400) = 0x05C7.
 * Bit 9 (FORCE_SET = 0x0200) MUST remain 0 so ArduPilot accepts velocity targets.
 */
#define GOKAY_MAV_TYPEMASK_FORCE_SET   0x0200U
#define GOKAY_MAV_TYPEMASK_VEL_YAWRATE 0x05C7U

typedef struct {
    uint32_t msgid;
    uint8_t  sysid;
    uint8_t  compid;
    uint8_t  seq;
    uint8_t  incompat_flags;
    uint8_t  compat_flags;
    uint8_t  payload_len;
    uint8_t  payload[GOKAY_MAV_MAX_PAYLOAD_LEN];
    uint16_t crc;
} gokay_mavlink_msg_t;

typedef struct {
    uint8_t  state;
    uint8_t  payload_idx;
    uint8_t  sig_remaining;
    uint32_t crc_errors;
    uint32_t unknown_msgs;
    uint32_t parsed_msgs;
    gokay_mavlink_msg_t current;
} gokay_mavlink_parser_t;

/* Typed Decoded Structs */
typedef struct {
    uint32_t custom_mode;
    uint8_t  type;
    uint8_t  autopilot;
    uint8_t  base_mode;
    uint8_t  system_status;
    uint8_t  mavlink_version;
} gokay_mav_heartbeat_t;

typedef struct {
    int64_t tc1;
    int64_t ts1;
} gokay_mav_timesync_t;

typedef struct {
    uint64_t time_usec;
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    int32_t  alt_mm;
    uint16_t eph;
    uint16_t epv;
    uint16_t vel_cms;
    uint16_t cog_cdeg;
    uint8_t  fix_type;
    uint8_t  satellites_visible;
} gokay_mav_gps_raw_t;

typedef struct {
    uint32_t time_boot_ms;
    float    x;
    float    y;
    float    z;
    float    vx;
    float    vy;
    float    vz;
} gokay_mav_local_pos_ned_t;

typedef struct {
    uint32_t time_boot_ms;
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    int32_t  alt_mm;
    int32_t  relative_alt_mm;
    int16_t  vx_cms;
    int16_t  vy_cms;
    int16_t  vz_cms;
    uint16_t hdg_cdeg;
} gokay_mav_global_pos_int_t;

typedef struct {
    uint32_t time_boot_ms;
    float    roll;
    float    pitch;
    float    yaw;
    float    rollspeed;
    float    pitchspeed;
    float    yawspeed;
} gokay_mav_attitude_t;

typedef struct {
    float    airspeed;
    float    groundspeed;
    float    alt;
    float    climb;
    int16_t  heading;
    uint16_t throttle;
} gokay_mav_vfr_hud_t;

typedef struct {
    uint32_t time_boot_ms;
    uint16_t chan_raw[18];
    uint8_t  chancount;
    uint8_t  rssi;
} gokay_mav_rc_channels_t;

typedef struct {
    uint32_t time_usec;
    uint16_t servo_raw[16];
    uint8_t  port;
} gokay_mav_servo_output_raw_t;

typedef struct {
    uint32_t time_boot_ms;
    uint16_t min_distance_cm;
    uint16_t max_distance_cm;
    uint16_t current_distance_cm;
    uint8_t  type;
    uint8_t  id;
    uint8_t  orientation;
    uint8_t  covariance;
    uint8_t  signal_quality;
} gokay_mav_distance_sensor_t;

typedef struct {
    uint64_t time_usec;
    uint16_t distances[72];
    uint16_t min_distance_cm;
    uint16_t max_distance_cm;
    float    increment_f;
    float    angle_offset;
    uint8_t  sensor_type;
    uint8_t  increment;
    uint8_t  frame;
} gokay_mav_obstacle_distance_t;

typedef struct {
    uint16_t voltage_mv;
    int16_t  current_ca;
    int8_t   battery_remaining;
} gokay_mav_sys_status_t;

typedef struct {
    int32_t  current_consumed_mah;
    int32_t  energy_consumed_hj;
    int16_t  temperature_cdeg; /* INT16_MAX = invalid */
    uint16_t voltages_mv[10];
    uint16_t voltages_ext_mv[4];
    int16_t  current_battery_ca;
    uint8_t  id;
    int8_t   battery_remaining;
} gokay_mav_battery_status_t;

typedef struct {
    uint16_t voltage_cdeg[4];
    uint16_t current_ca[4];
    uint16_t totalcurrent_mah[4];
    uint16_t rpm[4];
    uint16_t count[4];
    uint8_t  temperature_c[4];
} gokay_mav_esc_telemetry_t;

typedef struct {
    uint64_t time_usec;
    uint32_t integration_time_us;
    float    integrated_x;
    float    integrated_y;
    float    integrated_xgyro;
    float    integrated_ygyro;
    float    integrated_zgyro;
    float    distance_m;
    int16_t  temperature_cdeg;
    uint8_t  sensor_id;
    uint8_t  quality;
} gokay_mav_optical_flow_rad_t;

typedef struct {
    uint64_t time_usec;
    float    flow_comp_m_x;
    float    flow_comp_m_y;
    float    ground_distance;
    int16_t  flow_x;
    int16_t  flow_y;
    uint8_t  sensor_id;
    uint8_t  quality;
} gokay_mav_optical_flow_t;

typedef struct {
    uint16_t command;
    uint8_t  result;
    uint8_t  progress;
    int32_t  result_param2;
    uint8_t  target_system;
    uint8_t  target_component;
} gokay_mav_command_ack_t;

typedef struct {
    float    param1;
    float    param2;
    float    param3;
    float    param4;
    float    param5;
    float    param6;
    float    param7;
    uint16_t command;
    uint8_t  target_system;
    uint8_t  target_component;
    uint8_t  confirmation;
} gokay_mav_command_long_t;

typedef struct {
    uint8_t  severity;
    char     text[51];
    uint16_t id;
    uint8_t  chunk_seq;
} gokay_mav_statustext_t;

typedef struct {
    int16_t  x;
    int16_t  y;
    int16_t  z;
    int16_t  r;
    uint16_t buttons;
    uint8_t  target;
} gokay_mav_manual_control_t;

/* CRC & Metadata Lookup */
int gokay_mavlink_crc_extra(uint32_t msgid);
uint16_t gokay_mavlink_crc_accumulate(uint8_t data, uint16_t crc);

/* Streaming Parser (returns 1 when a complete validated message is ready) */
void gokay_mavlink_parser_init(gokay_mavlink_parser_t* parser);
int gokay_mavlink_parse_byte(gokay_mavlink_parser_t* parser,
                             uint8_t byte,
                             gokay_mavlink_msg_t* out_msg);

/* Generic V2 Frame Encoder (returns encoded byte count, or 0 on error) */
size_t gokay_mavlink_encode_frame(uint8_t* out_buf,
                                  size_t buf_cap,
                                  uint8_t sysid,
                                  uint8_t compid,
                                  uint8_t seq,
                                  uint32_t msgid,
                                  const uint8_t* payload,
                                  uint8_t full_payload_len,
                                  uint8_t crc_extra);

/* Pure Stack Encoders (Safe in C11 gokay_safetyd Case B takeover) */
size_t gokay_mavlink_encode_heartbeat(uint8_t* out_buf,
                                      size_t buf_cap,
                                      uint8_t sysid,
                                      uint8_t compid,
                                      uint8_t seq,
                                      uint8_t type,
                                      uint8_t autopilot,
                                      uint8_t base_mode,
                                      uint32_t custom_mode,
                                      uint8_t system_status);

size_t gokay_mavlink_encode_command_long(uint8_t* out_buf,
                                         size_t buf_cap,
                                         uint8_t sysid,
                                         uint8_t compid,
                                         uint8_t seq,
                                         uint8_t target_sys,
                                         uint8_t target_comp,
                                         uint16_t command,
                                         uint8_t confirmation,
                                         float p1, float p2, float p3, float p4,
                                         float p5, float p6, float p7);

size_t gokay_mavlink_encode_do_set_mode(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        uint8_t target_sys,
                                        uint8_t target_comp,
                                        uint8_t confirmation,
                                        uint32_t custom_mode);

size_t gokay_mavlink_encode_loiter_unlim(uint8_t* out_buf,
                                         size_t buf_cap,
                                         uint8_t sysid,
                                         uint8_t compid,
                                         uint8_t seq,
                                         uint8_t target_sys,
                                         uint8_t target_comp);

size_t gokay_mavlink_encode_set_mode(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     uint8_t target_sys,
                                     uint8_t base_mode,
                                     uint32_t custom_mode);

size_t gokay_mavlink_encode_set_position_target_local_ned(uint8_t* out_buf,
                                                          size_t buf_cap,
                                                          uint8_t sysid,
                                                          uint8_t compid,
                                                          uint8_t seq,
                                                          uint32_t time_boot_ms,
                                                          uint8_t target_sys,
                                                          uint8_t target_comp,
                                                          uint8_t coordinate_frame,
                                                          uint16_t type_mask,
                                                          float vx,
                                                          float vy,
                                                          float vz,
                                                          float yaw_rate);

size_t gokay_mavlink_encode_timesync(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     int64_t tc1,
                                     int64_t ts1);

size_t gokay_mavlink_encode_gps_raw_int(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_gps_raw_t* gps);

size_t gokay_mavlink_encode_global_position_int(uint8_t* out_buf,
                                                size_t buf_cap,
                                                uint8_t sysid,
                                                uint8_t compid,
                                                uint8_t seq,
                                                const gokay_mav_global_pos_int_t* pos);

size_t gokay_mavlink_encode_rc_channels(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_rc_channels_t* rc);

size_t gokay_mavlink_encode_obstacle_distance(uint8_t* out_buf,
                                              size_t buf_cap,
                                              uint8_t sysid,
                                              uint8_t compid,
                                              uint8_t seq,
                                              const gokay_mav_obstacle_distance_t* obs);

size_t gokay_mavlink_encode_battery_status(uint8_t* out_buf,
                                           size_t buf_cap,
                                           uint8_t sysid,
                                           uint8_t compid,
                                           uint8_t seq,
                                           const gokay_mav_battery_status_t* batt);

size_t gokay_mavlink_encode_esc_telemetry(uint8_t* out_buf,
                                          size_t buf_cap,
                                          uint8_t sysid,
                                          uint8_t compid,
                                          uint8_t seq,
                                          const gokay_mav_esc_telemetry_t* esc);

size_t gokay_mavlink_encode_attitude(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     const gokay_mav_attitude_t* att);

size_t gokay_mavlink_encode_vfr_hud(uint8_t* out_buf,
                                    size_t buf_cap,
                                    uint8_t sysid,
                                    uint8_t compid,
                                    uint8_t seq,
                                    const gokay_mav_vfr_hud_t* hud);

size_t gokay_mavlink_encode_distance_sensor(uint8_t* out_buf,
                                            size_t buf_cap,
                                            uint8_t sysid,
                                            uint8_t compid,
                                            uint8_t seq,
                                            const gokay_mav_distance_sensor_t* dist);

size_t gokay_mavlink_encode_sys_status(uint8_t* out_buf,
                                       size_t buf_cap,
                                       uint8_t sysid,
                                       uint8_t compid,
                                       uint8_t seq,
                                       const gokay_mav_sys_status_t* sys);

size_t gokay_mavlink_encode_command_ack(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_command_ack_t* ack);

size_t gokay_mavlink_encode_statustext(uint8_t* out_buf,
                                       size_t buf_cap,
                                       uint8_t sysid,
                                       uint8_t compid,
                                       uint8_t seq,
                                       uint8_t severity,
                                       const char* text);

/* Decoders (return 1 on matching msgid, 0 otherwise; handles MAVLink v2 zero-trim) */
int gokay_mavlink_decode_heartbeat(const gokay_mavlink_msg_t* msg, gokay_mav_heartbeat_t* out);
int gokay_mavlink_decode_timesync(const gokay_mavlink_msg_t* msg, gokay_mav_timesync_t* out);
int gokay_mavlink_decode_gps_raw_int(const gokay_mavlink_msg_t* msg, gokay_mav_gps_raw_t* out);
int gokay_mavlink_decode_local_pos_ned(const gokay_mavlink_msg_t* msg, gokay_mav_local_pos_ned_t* out);
int gokay_mavlink_decode_global_position_int(const gokay_mavlink_msg_t* msg, gokay_mav_global_pos_int_t* out);
int gokay_mavlink_decode_attitude(const gokay_mavlink_msg_t* msg, gokay_mav_attitude_t* out);
int gokay_mavlink_decode_vfr_hud(const gokay_mavlink_msg_t* msg, gokay_mav_vfr_hud_t* out);
int gokay_mavlink_decode_rc_channels(const gokay_mavlink_msg_t* msg, gokay_mav_rc_channels_t* out);
int gokay_mavlink_decode_servo_output_raw(const gokay_mavlink_msg_t* msg, gokay_mav_servo_output_raw_t* out);
int gokay_mavlink_decode_distance_sensor(const gokay_mavlink_msg_t* msg, gokay_mav_distance_sensor_t* out);
int gokay_mavlink_decode_obstacle_distance(const gokay_mavlink_msg_t* msg, gokay_mav_obstacle_distance_t* out);
int gokay_mavlink_decode_sys_status(const gokay_mavlink_msg_t* msg, gokay_mav_sys_status_t* out);
int gokay_mavlink_decode_battery_status(const gokay_mavlink_msg_t* msg, gokay_mav_battery_status_t* out);
int gokay_mavlink_decode_esc_telemetry(const gokay_mavlink_msg_t* msg, gokay_mav_esc_telemetry_t* out);
int gokay_mavlink_decode_optical_flow(const gokay_mavlink_msg_t* msg, gokay_mav_optical_flow_t* out);
int gokay_mavlink_decode_optical_flow_rad(const gokay_mavlink_msg_t* msg, gokay_mav_optical_flow_rad_t* out);
int gokay_mavlink_decode_command_long(const gokay_mavlink_msg_t* msg, gokay_mav_command_long_t* out);
int gokay_mavlink_decode_command_ack(const gokay_mavlink_msg_t* msg, gokay_mav_command_ack_t* out);
int gokay_mavlink_decode_statustext(const gokay_mavlink_msg_t* msg, gokay_mav_statustext_t* out);
int gokay_mavlink_decode_manual_control(const gokay_mavlink_msg_t* msg, gokay_mav_manual_control_t* out);

#ifdef __cplusplus
}
#endif

#endif /* GOKAY_MAVLINK_V2_WIRE_H */
