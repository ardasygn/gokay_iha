#include "gokay/mavlink_v2_wire.h"

#include <string.h>

/* ============================================================================
 * 1. Little-Endian Serialization Helpers (Strict Alignment & UBSan Safe)
 * ============================================================================ */

static uint16_t get_u16_le(const uint8_t* p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

static int16_t get_i16_le(const uint8_t* p) {
    uint16_t u = get_u16_le(p);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static uint32_t get_u32_le(const uint8_t* p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static int32_t get_i32_le(const uint8_t* p) {
    uint32_t u = get_u32_le(p);
    int32_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static uint64_t get_u64_le(const uint8_t* p) {
    return (uint64_t)get_u32_le(p) | ((uint64_t)get_u32_le(p + 4) << 32U);
}

static int64_t get_i64_le(const uint8_t* p) {
    uint64_t u = get_u64_le(p);
    int64_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static float get_f32_le(const uint8_t* p) {
    uint32_t u = get_u32_le(p);
    float f = 0.0f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void put_u16_le(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static void put_i16_le(uint8_t* p, int16_t v) {
    uint16_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    put_u16_le(p, u);
}

static void put_u32_le(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static void put_i32_le(uint8_t* p, int32_t v) {
    uint32_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    put_u32_le(p, u);
}

static void put_u64_le(uint8_t* p, uint64_t v) {
    put_u32_le(p, (uint32_t)(v & 0xFFFFFFFFULL));
    put_u32_le(p + 4, (uint32_t)(v >> 32U));
}

static void put_i64_le(uint8_t* p, int64_t v) {
    uint64_t u = 0ULL;
    memcpy(&u, &v, sizeof(u));
    put_u64_le(p, u);
}

static void put_f32_le(uint8_t* p, float f) {
    uint32_t u = 0U;
    memcpy(&u, &f, sizeof(u));
    put_u32_le(p, u);
}

static void zero_extend_payload(const gokay_mavlink_msg_t* msg,
                                uint8_t* dst,
                                size_t expected_len) {
    memset(dst, 0, expected_len);
    size_t copy_len = msg->payload_len;
    if (copy_len > expected_len) {
        copy_len = expected_len;
    }
    if (copy_len > 0U) {
        memcpy(dst, msg->payload, copy_len);
    }
}

/* ============================================================================
 * 2. X.25 CRC16-MCRF4XX & ArduPilotMega v20 CRC_EXTRA Table
 * ============================================================================ */

uint16_t gokay_mavlink_crc_accumulate(uint8_t data, uint16_t crc) {
    uint8_t tmp = (uint8_t)(data ^ (uint8_t)(crc & 0xFFU));
    tmp = (uint8_t)(tmp ^ (uint8_t)(tmp << 4U));
    return (uint16_t)((crc >> 8U) ^
                      ((uint16_t)tmp << 8U) ^
                      ((uint16_t)tmp << 3U) ^
                      ((uint16_t)tmp >> 4U));
}

int gokay_mavlink_crc_extra(uint32_t msgid) {
    switch (msgid) {
        case GOKAY_MAVLINK_MSG_ID_HEARTBEAT:                     return 50;
        case GOKAY_MAVLINK_MSG_ID_SYS_STATUS:                    return 124;
        case GOKAY_MAVLINK_MSG_ID_SET_MODE:                      return 89;
        case GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT:                   return 24;
        case GOKAY_MAVLINK_MSG_ID_ATTITUDE:                      return 39;
        case GOKAY_MAVLINK_MSG_ID_LOCAL_POSITION_NED:            return 185;
        case GOKAY_MAVLINK_MSG_ID_GLOBAL_POSITION_INT:           return 104;
        case GOKAY_MAVLINK_MSG_ID_SERVO_OUTPUT_RAW:              return 222;
        case GOKAY_MAVLINK_MSG_ID_RC_CHANNELS:                   return 118;
        case GOKAY_MAVLINK_MSG_ID_MANUAL_CONTROL:                return 243;
        case GOKAY_MAVLINK_MSG_ID_VFR_HUD:                       return 20;
        case GOKAY_MAVLINK_MSG_ID_COMMAND_LONG:                  return 152;
        case GOKAY_MAVLINK_MSG_ID_COMMAND_ACK:                   return 143;
        case GOKAY_MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED: return 143;
        case GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW:                  return 175;
        case GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD:              return 138;
        case GOKAY_MAVLINK_MSG_ID_TIMESYNC:                      return 34;
        case GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR:               return 85;
        case GOKAY_MAVLINK_MSG_ID_BATTERY_STATUS:                return 154;
        case GOKAY_MAVLINK_MSG_ID_STATUSTEXT:                    return 83;
        case GOKAY_MAVLINK_MSG_ID_OBSTACLE_DISTANCE:             return 23;
        case GOKAY_MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4:          return 144;
        default:                                                 return -1;
    }
}

/* ============================================================================
 * 3. Streaming MAVLink v2 Parser State Machine
 * ============================================================================ */

enum {
    PARSE_STX = 0,
    PARSE_LEN = 1,
    PARSE_INCOMPAT = 2,
    PARSE_COMPAT = 3,
    PARSE_SEQ = 4,
    PARSE_SYSID = 5,
    PARSE_COMPID = 6,
    PARSE_MSGID_0 = 7,
    PARSE_MSGID_1 = 8,
    PARSE_MSGID_2 = 9,
    PARSE_PAYLOAD = 10,
    PARSE_CRC_LO = 11,
    PARSE_CRC_HI = 12,
    PARSE_SIGNATURE = 13
};

void gokay_mavlink_parser_init(gokay_mavlink_parser_t* parser) {
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->state = PARSE_STX;
}

static uint16_t compute_rx_crc(const gokay_mavlink_msg_t* m, uint8_t crc_extra) {
    uint16_t crc = 0xFFFFU;
    crc = gokay_mavlink_crc_accumulate(m->payload_len, crc);
    crc = gokay_mavlink_crc_accumulate(m->incompat_flags, crc);
    crc = gokay_mavlink_crc_accumulate(m->compat_flags, crc);
    crc = gokay_mavlink_crc_accumulate(m->seq, crc);
    crc = gokay_mavlink_crc_accumulate(m->sysid, crc);
    crc = gokay_mavlink_crc_accumulate(m->compid, crc);
    crc = gokay_mavlink_crc_accumulate((uint8_t)(m->msgid & 0xFFU), crc);
    crc = gokay_mavlink_crc_accumulate((uint8_t)((m->msgid >> 8U) & 0xFFU), crc);
    crc = gokay_mavlink_crc_accumulate((uint8_t)((m->msgid >> 16U) & 0xFFU), crc);
    for (uint8_t i = 0U; i < m->payload_len; ++i) {
        crc = gokay_mavlink_crc_accumulate(m->payload[i], crc);
    }
    crc = gokay_mavlink_crc_accumulate(crc_extra, crc);
    return crc;
}

int gokay_mavlink_parse_byte(gokay_mavlink_parser_t* parser,
                             uint8_t byte,
                             gokay_mavlink_msg_t* out_msg) {
    if (parser == NULL) {
        return 0;
    }

    switch (parser->state) {
        case PARSE_STX:
            if (byte == GOKAY_MAV_STX_V2) {
                memset(&parser->current, 0, sizeof(parser->current));
                parser->payload_idx = 0U;
                parser->sig_remaining = 0U;
                parser->state = PARSE_LEN;
            }
            return 0;

        case PARSE_LEN:
            parser->current.payload_len = byte;
            parser->state = PARSE_INCOMPAT;
            return 0;

        case PARSE_INCOMPAT:
            parser->current.incompat_flags = byte;
            parser->state = PARSE_COMPAT;
            return 0;

        case PARSE_COMPAT:
            parser->current.compat_flags = byte;
            parser->state = PARSE_SEQ;
            return 0;

        case PARSE_SEQ:
            parser->current.seq = byte;
            parser->state = PARSE_SYSID;
            return 0;

        case PARSE_SYSID:
            parser->current.sysid = byte;
            parser->state = PARSE_COMPID;
            return 0;

        case PARSE_COMPID:
            parser->current.compid = byte;
            parser->state = PARSE_MSGID_0;
            return 0;

        case PARSE_MSGID_0:
            parser->current.msgid = (uint32_t)byte;
            parser->state = PARSE_MSGID_1;
            return 0;

        case PARSE_MSGID_1:
            parser->current.msgid |= ((uint32_t)byte << 8U);
            parser->state = PARSE_MSGID_2;
            return 0;

        case PARSE_MSGID_2:
            parser->current.msgid |= ((uint32_t)byte << 16U);
            parser->payload_idx = 0U;
            if (parser->current.payload_len == 0U) {
                parser->state = PARSE_CRC_LO;
            } else {
                parser->state = PARSE_PAYLOAD;
            }
            return 0;

        case PARSE_PAYLOAD:
            parser->current.payload[parser->payload_idx++] = byte;
            if (parser->payload_idx >= parser->current.payload_len) {
                parser->state = PARSE_CRC_LO;
            }
            return 0;

        case PARSE_CRC_LO:
            parser->current.crc = (uint16_t)byte;
            parser->state = PARSE_CRC_HI;
            return 0;

        case PARSE_CRC_HI: {
            parser->current.crc |= ((uint16_t)byte << 8U);
            if ((parser->current.incompat_flags & GOKAY_MAV_INCOMPAT_SIGNED) != 0U) {
                parser->sig_remaining = GOKAY_MAV_SIGNATURE_LEN;
                parser->state = PARSE_SIGNATURE;
                return 0;
            }
            parser->state = PARSE_STX;
            int crc_extra = gokay_mavlink_crc_extra(parser->current.msgid);
            if (crc_extra < 0) {
                parser->unknown_msgs++;
                return 0;
            }
            uint16_t expected = compute_rx_crc(&parser->current, (uint8_t)crc_extra);
            if (expected != parser->current.crc) {
                parser->crc_errors++;
                return 0;
            }
            parser->parsed_msgs++;
            if (out_msg != NULL) {
                *out_msg = parser->current;
            }
            return 1;
        }

        case PARSE_SIGNATURE:
            if (parser->sig_remaining > 1U) {
                parser->sig_remaining--;
                return 0;
            }
            parser->sig_remaining = 0U;
            parser->state = PARSE_STX;
            {
                int crc_extra = gokay_mavlink_crc_extra(parser->current.msgid);
                if (crc_extra < 0) {
                    parser->unknown_msgs++;
                    return 0;
                }
                uint16_t expected = compute_rx_crc(&parser->current, (uint8_t)crc_extra);
                if (expected != parser->current.crc) {
                    parser->crc_errors++;
                    return 0;
                }
                parser->parsed_msgs++;
                if (out_msg != NULL) {
                    *out_msg = parser->current;
                }
                return 1;
            }

        default:
            parser->state = PARSE_STX;
            return 0;
    }
}

/* ============================================================================
 * 4. Frame Encoder & Typed Message Builders
 * ============================================================================ */

size_t gokay_mavlink_encode_frame(uint8_t* out_buf,
                                  size_t buf_cap,
                                  uint8_t sysid,
                                  uint8_t compid,
                                  uint8_t seq,
                                  uint32_t msgid,
                                  const uint8_t* payload,
                                  uint8_t full_payload_len,
                                  uint8_t crc_extra) {
    if (out_buf == NULL || (full_payload_len > 0U && payload == NULL)) {
        return 0U;
    }

    uint8_t trimmed_len = full_payload_len;
    while (trimmed_len > 1U && payload[trimmed_len - 1U] == 0U) {
        trimmed_len--;
    }

    const size_t total_len = GOKAY_MAV_HEADER_LEN + (size_t)trimmed_len + GOKAY_MAV_CRC_LEN;
    if (buf_cap < total_len) {
        return 0U;
    }

    out_buf[0] = GOKAY_MAV_STX_V2;
    out_buf[1] = trimmed_len;
    out_buf[2] = 0U;
    out_buf[3] = 0U;
    out_buf[4] = seq;
    out_buf[5] = sysid;
    out_buf[6] = compid;
    out_buf[7] = (uint8_t)(msgid & 0xFFU);
    out_buf[8] = (uint8_t)((msgid >> 8U) & 0xFFU);
    out_buf[9] = (uint8_t)((msgid >> 16U) & 0xFFU);

    if (trimmed_len > 0U) {
        memcpy(out_buf + GOKAY_MAV_HEADER_LEN, payload, trimmed_len);
    }

    uint16_t crc = 0xFFFFU;
    const size_t crc_end = GOKAY_MAV_HEADER_LEN + (size_t)trimmed_len;
    for (size_t i = 1U; i < crc_end; ++i) {
        crc = gokay_mavlink_crc_accumulate(out_buf[i], crc);
    }
    crc = gokay_mavlink_crc_accumulate(crc_extra, crc);

    out_buf[crc_end] = (uint8_t)(crc & 0xFFU);
    out_buf[crc_end + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    return total_len;
}

size_t gokay_mavlink_encode_heartbeat(uint8_t* out_buf,
                                      size_t buf_cap,
                                      uint8_t sysid,
                                      uint8_t compid,
                                      uint8_t seq,
                                      uint8_t type,
                                      uint8_t autopilot,
                                      uint8_t base_mode,
                                      uint32_t custom_mode,
                                      uint8_t system_status) {
    uint8_t payload[9];
    put_u32_le(payload + 0, custom_mode);
    payload[4] = type;
    payload[5] = autopilot;
    payload[6] = base_mode;
    payload[7] = system_status;
    payload[8] = 3U; /* mavlink_version = 3 */
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_HEARTBEAT, payload, 9U, 50U);
}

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
                                         float p5, float p6, float p7) {
    uint8_t payload[33];
    put_f32_le(payload + 0, p1);
    put_f32_le(payload + 4, p2);
    put_f32_le(payload + 8, p3);
    put_f32_le(payload + 12, p4);
    put_f32_le(payload + 16, p5);
    put_f32_le(payload + 20, p6);
    put_f32_le(payload + 24, p7);
    put_u16_le(payload + 28, command);
    payload[30] = target_sys;
    payload[31] = target_comp;
    payload[32] = confirmation;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_COMMAND_LONG, payload, 33U, 152U);
}

size_t gokay_mavlink_encode_do_set_mode(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        uint8_t target_sys,
                                        uint8_t target_comp,
                                        uint8_t confirmation,
                                        uint32_t custom_mode) {
    return gokay_mavlink_encode_command_long(
        out_buf, buf_cap, sysid, compid, seq,
        target_sys, target_comp, GOKAY_MAV_CMD_DO_SET_MODE, confirmation,
        (float)GOKAY_MAV_MODE_FLAG_CUSTOM,
        (float)custom_mode,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

size_t gokay_mavlink_encode_loiter_unlim(uint8_t* out_buf,
                                         size_t buf_cap,
                                         uint8_t sysid,
                                         uint8_t compid,
                                         uint8_t seq,
                                         uint8_t target_sys,
                                         uint8_t target_comp) {
    return gokay_mavlink_encode_do_set_mode(
        out_buf, buf_cap, sysid, compid, seq,
        target_sys, target_comp, 0U, GOKAY_COPTER_MODE_LOITER);
}

size_t gokay_mavlink_encode_set_mode(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     uint8_t target_sys,
                                     uint8_t base_mode,
                                     uint32_t custom_mode) {
    uint8_t payload[6];
    put_u32_le(payload + 0, custom_mode);
    payload[4] = target_sys;
    payload[5] = base_mode;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_SET_MODE, payload, 6U, 89U);
}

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
                                                          float yaw_rate) {
    uint8_t payload[53];
    memset(payload, 0, sizeof(payload));
    put_u32_le(payload + 0, time_boot_ms);
    put_f32_le(payload + 16, vx);
    put_f32_le(payload + 20, vy);
    put_f32_le(payload + 24, vz);
    put_f32_le(payload + 44, yaw_rate);
    put_u16_le(payload + 48, type_mask);
    payload[50] = target_sys;
    payload[51] = target_comp;
    payload[52] = coordinate_frame;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED, payload, 53U, 143U);
}

size_t gokay_mavlink_encode_timesync(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     int64_t tc1,
                                     int64_t ts1) {
    uint8_t payload[16];
    put_i64_le(payload + 0, tc1);
    put_i64_le(payload + 8, ts1);
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_TIMESYNC, payload, 16U, 34U);
}

size_t gokay_mavlink_encode_gps_raw_int(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_gps_raw_t* gps) {
    if (gps == NULL) {
        return 0U;
    }
    uint8_t payload[52];
    memset(payload, 0, sizeof(payload));
    put_u64_le(payload + 0, gps->time_usec);
    put_i32_le(payload + 8, gps->lat_1e7);
    put_i32_le(payload + 12, gps->lon_1e7);
    put_i32_le(payload + 16, gps->alt_mm);
    put_u16_le(payload + 20, gps->eph);
    put_u16_le(payload + 22, gps->epv);
    put_u16_le(payload + 24, gps->vel_cms);
    put_u16_le(payload + 26, gps->cog_cdeg);
    payload[28] = gps->fix_type;
    payload[29] = gps->satellites_visible;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT, payload, 52U, 24U);
}

size_t gokay_mavlink_encode_global_position_int(uint8_t* out_buf,
                                                size_t buf_cap,
                                                uint8_t sysid,
                                                uint8_t compid,
                                                uint8_t seq,
                                                const gokay_mav_global_pos_int_t* pos) {
    if (pos == NULL) {
        return 0U;
    }
    uint8_t payload[28];
    put_u32_le(payload + 0, pos->time_boot_ms);
    put_i32_le(payload + 4, pos->lat_1e7);
    put_i32_le(payload + 8, pos->lon_1e7);
    put_i32_le(payload + 12, pos->alt_mm);
    put_i32_le(payload + 16, pos->relative_alt_mm);
    put_i16_le(payload + 20, pos->vx_cms);
    put_i16_le(payload + 22, pos->vy_cms);
    put_i16_le(payload + 24, pos->vz_cms);
    put_u16_le(payload + 26, pos->hdg_cdeg);
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_GLOBAL_POSITION_INT, payload, 28U, 104U);
}

size_t gokay_mavlink_encode_rc_channels(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_rc_channels_t* rc) {
    if (rc == NULL) {
        return 0U;
    }
    uint8_t payload[42];
    put_u32_le(payload + 0, rc->time_boot_ms);
    for (size_t i = 0U; i < 18U; ++i) {
        put_u16_le(payload + 4U + i * 2U, rc->chan_raw[i]);
    }
    payload[40] = rc->chancount;
    payload[41] = rc->rssi;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_RC_CHANNELS, payload, 42U, 118U);
}

size_t gokay_mavlink_encode_obstacle_distance(uint8_t* out_buf,
                                              size_t buf_cap,
                                              uint8_t sysid,
                                              uint8_t compid,
                                              uint8_t seq,
                                              const gokay_mav_obstacle_distance_t* obs) {
    if (obs == NULL) {
        return 0U;
    }
    uint8_t payload[167];
    put_u64_le(payload + 0, obs->time_usec);
    for (size_t i = 0U; i < 72U; ++i) {
        put_u16_le(payload + 8U + i * 2U, obs->distances[i]);
    }
    put_u16_le(payload + 152, obs->min_distance_cm);
    put_u16_le(payload + 154, obs->max_distance_cm);
    payload[156] = obs->sensor_type;
    payload[157] = obs->increment;
    put_f32_le(payload + 158, obs->increment_f);
    put_f32_le(payload + 162, obs->angle_offset);
    payload[166] = obs->frame;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_OBSTACLE_DISTANCE, payload, 167U, 23U);
}

size_t gokay_mavlink_encode_battery_status(uint8_t* out_buf,
                                           size_t buf_cap,
                                           uint8_t sysid,
                                           uint8_t compid,
                                           uint8_t seq,
                                           const gokay_mav_battery_status_t* batt) {
    if (batt == NULL) {
        return 0U;
    }
    uint8_t payload[54];
    memset(payload, 0, sizeof(payload));
    put_i32_le(payload + 0, batt->current_consumed_mah);
    put_i32_le(payload + 4, batt->energy_consumed_hj);
    put_i16_le(payload + 8, batt->temperature_cdeg);
    for (size_t i = 0U; i < 10U; ++i) {
        put_u16_le(payload + 10U + i * 2U, batt->voltages_mv[i]);
    }
    put_i16_le(payload + 30, batt->current_battery_ca);
    payload[32] = batt->id;
    payload[35] = (uint8_t)batt->battery_remaining;
    for (size_t i = 0U; i < 4U; ++i) {
        put_u16_le(payload + 41U + i * 2U, batt->voltages_ext_mv[i]);
    }
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_BATTERY_STATUS, payload, 54U, 154U);
}

size_t gokay_mavlink_encode_esc_telemetry(uint8_t* out_buf,
                                          size_t buf_cap,
                                          uint8_t sysid,
                                          uint8_t compid,
                                          uint8_t seq,
                                          const gokay_mav_esc_telemetry_t* esc) {
    if (esc == NULL) {
        return 0U;
    }
    uint8_t payload[44];
    for (size_t i = 0U; i < 4U; ++i) {
        put_u16_le(payload + 0U + i * 2U, esc->voltage_cdeg[i]);
        put_u16_le(payload + 8U + i * 2U, esc->current_ca[i]);
        put_u16_le(payload + 16U + i * 2U, esc->totalcurrent_mah[i]);
        put_u16_le(payload + 24U + i * 2U, esc->rpm[i]);
        put_u16_le(payload + 32U + i * 2U, esc->count[i]);
        payload[40U + i] = esc->temperature_c[i];
    }
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4, payload, 44U, 144U);
}

size_t gokay_mavlink_encode_attitude(uint8_t* out_buf,
                                     size_t buf_cap,
                                     uint8_t sysid,
                                     uint8_t compid,
                                     uint8_t seq,
                                     const gokay_mav_attitude_t* att) {
    if (att == NULL) {
        return 0U;
    }
    uint8_t payload[28];
    put_u32_le(payload + 0, att->time_boot_ms);
    put_f32_le(payload + 4, att->roll);
    put_f32_le(payload + 8, att->pitch);
    put_f32_le(payload + 12, att->yaw);
    put_f32_le(payload + 16, att->rollspeed);
    put_f32_le(payload + 20, att->pitchspeed);
    put_f32_le(payload + 24, att->yawspeed);
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_ATTITUDE, payload, 28U, 39U);
}

size_t gokay_mavlink_encode_vfr_hud(uint8_t* out_buf,
                                    size_t buf_cap,
                                    uint8_t sysid,
                                    uint8_t compid,
                                    uint8_t seq,
                                    const gokay_mav_vfr_hud_t* hud) {
    if (hud == NULL) {
        return 0U;
    }
    uint8_t payload[20];
    put_f32_le(payload + 0, hud->airspeed);
    put_f32_le(payload + 4, hud->groundspeed);
    put_f32_le(payload + 8, hud->alt);
    put_f32_le(payload + 12, hud->climb);
    put_i16_le(payload + 16, hud->heading);
    put_u16_le(payload + 18, hud->throttle);
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_VFR_HUD, payload, 20U, 20U);
}

size_t gokay_mavlink_encode_distance_sensor(uint8_t* out_buf,
                                            size_t buf_cap,
                                            uint8_t sysid,
                                            uint8_t compid,
                                            uint8_t seq,
                                            const gokay_mav_distance_sensor_t* dist) {
    if (dist == NULL) {
        return 0U;
    }
    uint8_t payload[39];
    memset(payload, 0, sizeof(payload));
    put_u32_le(payload + 0, dist->time_boot_ms);
    put_u16_le(payload + 4, dist->min_distance_cm);
    put_u16_le(payload + 6, dist->max_distance_cm);
    put_u16_le(payload + 8, dist->current_distance_cm);
    payload[10] = dist->type;
    payload[11] = dist->id;
    payload[12] = dist->orientation;
    payload[13] = dist->covariance;
    payload[38] = dist->signal_quality;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR, payload, 39U, 85U);
}

size_t gokay_mavlink_encode_sys_status(uint8_t* out_buf,
                                       size_t buf_cap,
                                       uint8_t sysid,
                                       uint8_t compid,
                                       uint8_t seq,
                                       const gokay_mav_sys_status_t* sys) {
    if (sys == NULL) {
        return 0U;
    }
    uint8_t payload[43];
    memset(payload, 0, sizeof(payload));
    put_u16_le(payload + 14, sys->voltage_mv);
    put_i16_le(payload + 16, sys->current_ca);
    {
        uint8_t rem_u8 = 0U;
        memcpy(&rem_u8, &sys->battery_remaining, sizeof(rem_u8));
        payload[30] = rem_u8;
    }
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_SYS_STATUS, payload, 43U, 124U);
}

size_t gokay_mavlink_encode_command_ack(uint8_t* out_buf,
                                        size_t buf_cap,
                                        uint8_t sysid,
                                        uint8_t compid,
                                        uint8_t seq,
                                        const gokay_mav_command_ack_t* ack) {
    if (ack == NULL) {
        return 0U;
    }
    uint8_t payload[10];
    put_u16_le(payload + 0, ack->command);
    payload[2] = ack->result;
    payload[3] = ack->progress;
    put_i32_le(payload + 4, ack->result_param2);
    payload[8] = ack->target_system;
    payload[9] = ack->target_component;
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_COMMAND_ACK, payload, 10U, 143U);
}

size_t gokay_mavlink_encode_statustext(uint8_t* out_buf,
                                       size_t buf_cap,
                                       uint8_t sysid,
                                       uint8_t compid,
                                       uint8_t seq,
                                       uint8_t severity,
                                       const char* text) {
    if (text == NULL) {
        return 0U;
    }
    uint8_t payload[54];
    memset(payload, 0, sizeof(payload));
    payload[0] = severity;
    for (size_t i = 0U; i < 50U && text[i] != '\0'; ++i) {
        payload[1U + i] = (uint8_t)text[i];
    }
    return gokay_mavlink_encode_frame(
        out_buf, buf_cap, sysid, compid, seq,
        GOKAY_MAVLINK_MSG_ID_STATUSTEXT, payload, 54U, 83U);
}

/* ============================================================================
 * 5. Typed Message Decoders (with MAVLink v2 Zero-Extension)
 * ============================================================================ */

int gokay_mavlink_decode_heartbeat(const gokay_mavlink_msg_t* msg, gokay_mav_heartbeat_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_HEARTBEAT) {
        return 0;
    }
    uint8_t buf[9];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->custom_mode = get_u32_le(buf + 0);
    out->type = buf[4];
    out->autopilot = buf[5];
    out->base_mode = buf[6];
    out->system_status = buf[7];
    out->mavlink_version = buf[8];
    return 1;
}

int gokay_mavlink_decode_timesync(const gokay_mavlink_msg_t* msg, gokay_mav_timesync_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_TIMESYNC) {
        return 0;
    }
    uint8_t buf[16];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->tc1 = get_i64_le(buf + 0);
    out->ts1 = get_i64_le(buf + 8);
    return 1;
}

int gokay_mavlink_decode_gps_raw_int(const gokay_mavlink_msg_t* msg, gokay_mav_gps_raw_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT) {
        return 0;
    }
    uint8_t buf[52];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_usec = get_u64_le(buf + 0);
    out->lat_1e7 = get_i32_le(buf + 8);
    out->lon_1e7 = get_i32_le(buf + 12);
    out->alt_mm = get_i32_le(buf + 16);
    out->eph = get_u16_le(buf + 20);
    out->epv = get_u16_le(buf + 22);
    out->vel_cms = get_u16_le(buf + 24);
    out->cog_cdeg = get_u16_le(buf + 26);
    out->fix_type = buf[28];
    out->satellites_visible = buf[29];
    return 1;
}

int gokay_mavlink_decode_local_pos_ned(const gokay_mavlink_msg_t* msg, gokay_mav_local_pos_ned_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
        return 0;
    }
    uint8_t buf[28];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_boot_ms = get_u32_le(buf + 0);
    out->x = get_f32_le(buf + 4);
    out->y = get_f32_le(buf + 8);
    out->z = get_f32_le(buf + 12);
    out->vx = get_f32_le(buf + 16);
    out->vy = get_f32_le(buf + 20);
    out->vz = get_f32_le(buf + 24);
    return 1;
}

int gokay_mavlink_decode_global_position_int(const gokay_mavlink_msg_t* msg, gokay_mav_global_pos_int_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
        return 0;
    }
    uint8_t buf[28];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_boot_ms = get_u32_le(buf + 0);
    out->lat_1e7 = get_i32_le(buf + 4);
    out->lon_1e7 = get_i32_le(buf + 8);
    out->alt_mm = get_i32_le(buf + 12);
    out->relative_alt_mm = get_i32_le(buf + 16);
    out->vx_cms = get_i16_le(buf + 20);
    out->vy_cms = get_i16_le(buf + 22);
    out->vz_cms = get_i16_le(buf + 24);
    out->hdg_cdeg = get_u16_le(buf + 26);
    return 1;
}

int gokay_mavlink_decode_attitude(const gokay_mavlink_msg_t* msg, gokay_mav_attitude_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_ATTITUDE) {
        return 0;
    }
    uint8_t buf[28];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_boot_ms = get_u32_le(buf + 0);
    out->roll = get_f32_le(buf + 4);
    out->pitch = get_f32_le(buf + 8);
    out->yaw = get_f32_le(buf + 12);
    out->rollspeed = get_f32_le(buf + 16);
    out->pitchspeed = get_f32_le(buf + 20);
    out->yawspeed = get_f32_le(buf + 24);
    return 1;
}

int gokay_mavlink_decode_vfr_hud(const gokay_mavlink_msg_t* msg, gokay_mav_vfr_hud_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_VFR_HUD) {
        return 0;
    }
    uint8_t buf[20];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->airspeed = get_f32_le(buf + 0);
    out->groundspeed = get_f32_le(buf + 4);
    out->alt = get_f32_le(buf + 8);
    out->climb = get_f32_le(buf + 12);
    out->heading = get_i16_le(buf + 16);
    out->throttle = get_u16_le(buf + 18);
    return 1;
}

int gokay_mavlink_decode_rc_channels(const gokay_mavlink_msg_t* msg, gokay_mav_rc_channels_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_RC_CHANNELS) {
        return 0;
    }
    uint8_t buf[42];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_boot_ms = get_u32_le(buf + 0);
    for (size_t i = 0U; i < 18U; ++i) {
        out->chan_raw[i] = get_u16_le(buf + 4U + i * 2U);
    }
    out->chancount = buf[40];
    out->rssi = buf[41];
    return 1;
}

int gokay_mavlink_decode_servo_output_raw(const gokay_mavlink_msg_t* msg, gokay_mav_servo_output_raw_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_SERVO_OUTPUT_RAW) {
        return 0;
    }
    uint8_t buf[37];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_usec = get_u32_le(buf + 0);
    for (size_t i = 0U; i < 8U; ++i) {
        out->servo_raw[i] = get_u16_le(buf + 4U + i * 2U);
    }
    out->port = buf[20];
    for (size_t i = 0U; i < 8U; ++i) {
        out->servo_raw[8U + i] = get_u16_le(buf + 21U + i * 2U);
    }
    return 1;
}

int gokay_mavlink_decode_distance_sensor(const gokay_mavlink_msg_t* msg, gokay_mav_distance_sensor_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR) {
        return 0;
    }
    uint8_t buf[39];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_boot_ms = get_u32_le(buf + 0);
    out->min_distance_cm = get_u16_le(buf + 4);
    out->max_distance_cm = get_u16_le(buf + 6);
    out->current_distance_cm = get_u16_le(buf + 8);
    out->type = buf[10];
    out->id = buf[11];
    out->orientation = buf[12];
    out->covariance = buf[13];
    out->signal_quality = buf[38];
    return 1;
}

int gokay_mavlink_decode_obstacle_distance(const gokay_mavlink_msg_t* msg, gokay_mav_obstacle_distance_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_OBSTACLE_DISTANCE) {
        return 0;
    }
    uint8_t buf[167];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_usec = get_u64_le(buf + 0);
    for (size_t i = 0U; i < 72U; ++i) {
        out->distances[i] = get_u16_le(buf + 8U + i * 2U);
    }
    out->min_distance_cm = get_u16_le(buf + 152);
    out->max_distance_cm = get_u16_le(buf + 154);
    out->sensor_type = buf[156];
    out->increment = buf[157];
    out->increment_f = get_f32_le(buf + 158);
    out->angle_offset = get_f32_le(buf + 162);
    out->frame = buf[166];
    return 1;
}

int gokay_mavlink_decode_sys_status(const gokay_mavlink_msg_t* msg, gokay_mav_sys_status_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_SYS_STATUS) {
        return 0;
    }
    uint8_t buf[43];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->voltage_mv = get_u16_le(buf + 14);
    out->current_ca = get_i16_le(buf + 16);
    {
        int8_t rem = 0;
        memcpy(&rem, buf + 30, sizeof(rem));
        out->battery_remaining = rem;
    }
    return 1;
}

int gokay_mavlink_decode_battery_status(const gokay_mavlink_msg_t* msg, gokay_mav_battery_status_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_BATTERY_STATUS) {
        return 0;
    }
    uint8_t buf[54];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->current_consumed_mah = get_i32_le(buf + 0);
    out->energy_consumed_hj = get_i32_le(buf + 4);
    out->temperature_cdeg = get_i16_le(buf + 8);
    for (size_t i = 0U; i < 10U; ++i) {
        out->voltages_mv[i] = get_u16_le(buf + 10U + i * 2U);
    }
    out->current_battery_ca = get_i16_le(buf + 30);
    out->id = buf[32];
    {
        int8_t rem = 0;
        memcpy(&rem, buf + 35, sizeof(rem));
        out->battery_remaining = rem;
    }
    for (size_t i = 0U; i < 4U; ++i) {
        out->voltages_ext_mv[i] = get_u16_le(buf + 41U + i * 2U);
    }
    return 1;
}

int gokay_mavlink_decode_esc_telemetry(const gokay_mavlink_msg_t* msg, gokay_mav_esc_telemetry_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4) {
        return 0;
    }
    uint8_t buf[44];
    zero_extend_payload(msg, buf, sizeof(buf));
    for (size_t i = 0U; i < 4U; ++i) {
        out->voltage_cdeg[i] = get_u16_le(buf + 0U + i * 2U);
        out->current_ca[i] = get_u16_le(buf + 8U + i * 2U);
        out->totalcurrent_mah[i] = get_u16_le(buf + 16U + i * 2U);
        out->rpm[i] = get_u16_le(buf + 24U + i * 2U);
        out->count[i] = get_u16_le(buf + 32U + i * 2U);
        out->temperature_c[i] = buf[40U + i];
    }
    return 1;
}

int gokay_mavlink_decode_optical_flow(const gokay_mavlink_msg_t* msg, gokay_mav_optical_flow_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW) {
        return 0;
    }
    uint8_t buf[34];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_usec = get_u64_le(buf + 0);
    out->flow_comp_m_x = get_f32_le(buf + 8);
    out->flow_comp_m_y = get_f32_le(buf + 12);
    out->ground_distance = get_f32_le(buf + 16);
    out->flow_x = get_i16_le(buf + 20);
    out->flow_y = get_i16_le(buf + 22);
    out->sensor_id = buf[24];
    out->quality = buf[25];
    return 1;
}

int gokay_mavlink_decode_optical_flow_rad(const gokay_mavlink_msg_t* msg, gokay_mav_optical_flow_rad_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD) {
        return 0;
    }
    uint8_t buf[44];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->time_usec = get_u64_le(buf + 0);
    out->integration_time_us = get_u32_le(buf + 8);
    out->integrated_x = get_f32_le(buf + 12);
    out->integrated_y = get_f32_le(buf + 16);
    out->integrated_xgyro = get_f32_le(buf + 20);
    out->integrated_ygyro = get_f32_le(buf + 24);
    out->integrated_zgyro = get_f32_le(buf + 28);
    out->distance_m = get_f32_le(buf + 36);
    out->temperature_cdeg = get_i16_le(buf + 40);
    out->sensor_id = buf[42];
    out->quality = buf[43];
    return 1;
}

int gokay_mavlink_decode_command_long(const gokay_mavlink_msg_t* msg, gokay_mav_command_long_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_COMMAND_LONG) {
        return 0;
    }
    uint8_t buf[33];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->param1 = get_f32_le(buf + 0);
    out->param2 = get_f32_le(buf + 4);
    out->param3 = get_f32_le(buf + 8);
    out->param4 = get_f32_le(buf + 12);
    out->param5 = get_f32_le(buf + 16);
    out->param6 = get_f32_le(buf + 20);
    out->param7 = get_f32_le(buf + 24);
    out->command = get_u16_le(buf + 28);
    out->target_system = buf[30];
    out->target_component = buf[31];
    out->confirmation = buf[32];
    return 1;
}

int gokay_mavlink_decode_command_ack(const gokay_mavlink_msg_t* msg, gokay_mav_command_ack_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_COMMAND_ACK) {
        return 0;
    }
    uint8_t buf[10];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->command = get_u16_le(buf + 0);
    out->result = buf[2];
    out->progress = buf[3];
    out->result_param2 = get_i32_le(buf + 4);
    out->target_system = buf[8];
    out->target_component = buf[9];
    return 1;
}

int gokay_mavlink_decode_statustext(const gokay_mavlink_msg_t* msg, gokay_mav_statustext_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_STATUSTEXT) {
        return 0;
    }
    uint8_t buf[54];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->severity = buf[0];
    memcpy(out->text, buf + 1, 50U);
    out->text[50] = '\0';
    out->id = get_u16_le(buf + 51);
    out->chunk_seq = buf[53];
    return 1;
}

int gokay_mavlink_decode_manual_control(const gokay_mavlink_msg_t* msg, gokay_mav_manual_control_t* out) {
    if (msg == NULL || out == NULL || msg->msgid != GOKAY_MAVLINK_MSG_ID_MANUAL_CONTROL) {
        return 0;
    }
    uint8_t buf[11];
    zero_extend_payload(msg, buf, sizeof(buf));
    out->x = get_i16_le(buf + 0);
    out->y = get_i16_le(buf + 2);
    out->z = get_i16_le(buf + 4);
    out->r = get_i16_le(buf + 6);
    out->buttons = get_u16_le(buf + 8);
    out->target = buf[10];
    return 1;
}
