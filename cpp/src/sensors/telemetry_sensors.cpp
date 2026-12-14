#include "gokay/telemetry_sensors.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gokay {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

/* ============================================================================
 * 1. GpsSensorPublisher
 * ============================================================================ */

GpsSensorPublisher::GpsSensorPublisher(bool simulation_mode)
    : simulation_mode_(simulation_mode) {}

bool GpsSensorPublisher::open_shm(std::string_view shm_name) {
    return shm_writer_.open(shm_name, ChannelId::SensorGps);
}

void GpsSensorPublisher::close(bool unlink_shm) noexcept {
    shm_writer_.close(unlink_shm);
}

void GpsSensorPublisher::set_simulated_position_ned(double north_m,
                                                    double east_m,
                                                    double down_m,
                                                    uint8_t fix_type,
                                                    float hdop,
                                                    uint8_t satellites_visible) noexcept {
    sim_north_m_ = north_m;
    sim_east_m_ = east_m;
    sim_down_m_ = down_m;
    sim_fix_type_ = fix_type;
    sim_hdop_ = hdop;
    sim_satellites_ = satellites_visible;
}

void GpsSensorPublisher::ingest_mavlink_gps_raw(const gokay_mav_gps_raw_t& gps,
                                                uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    const double lat_deg = static_cast<double>(gps.lat_1e7) / 1e7;
    const double lon_deg = static_cast<double>(gps.lon_1e7) / 1e7;
    const double alt_m = static_cast<double>(gps.alt_mm) / 1000.0;
    if (!has_home_ref_ && gps.fix_type >= 3U && (gps.lat_1e7 != 0 || gps.lon_1e7 != 0)) {
        home_lat_deg_ = lat_deg;
        home_lon_deg_ = lon_deg;
        home_alt_m_ = alt_m;
        has_home_ref_ = true;
    }

    double north_m = 0.0;
    double east_m = 0.0;
    double down_m = 0.0;
    if (has_home_ref_) {
        north_m = (lat_deg - home_lat_deg_) * 111111.0;
        east_m = (lon_deg - home_lon_deg_) * 111111.0 *
                 std::max(0.1, std::cos(home_lat_deg_ * kPi / 180.0));
        down_m = -(alt_m - home_alt_m_);
    }

    latest_slot_ = GpsRtk{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = now_ns;
    latest_slot_.north_mm = static_cast<int64_t>(std::llround(north_m * 1000.0));
    latest_slot_.east_mm = static_cast<int64_t>(std::llround(east_m * 1000.0));
    latest_slot_.down_mm = static_cast<int32_t>(std::llround(down_m * 1000.0));
    latest_slot_.lat_1e7 = gps.lat_1e7;
    latest_slot_.lon_1e7 = gps.lon_1e7;
    latest_slot_.alt_msl_mm = gps.alt_mm;
    latest_slot_.hdop_cm = gps.eph;
    latest_slot_.fix_type = gps.fix_type;
    latest_slot_.satellites_visible = gps.satellites_visible;
    latest_slot_.valid = (gps.fix_type >= 2U) ? 1U : 0U;
    stamp_slot_crc32(latest_slot_);

    if (!simulation_mode_ && shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
}

GpsRtk GpsSensorPublisher::step_and_publish(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    if (!simulation_mode_) {
        if (shm_writer_.is_open() && latest_slot_.seq > 0ULL) {
            latest_slot_.timestamp_ns = now_ns;
            stamp_slot_crc32(latest_slot_);
            (void)shm_writer_.publish(latest_slot_);
        }
        return latest_slot_;
    }

    const double lat_deg = home_lat_deg_ + (sim_north_m_ / 111111.0);
    const double lon_deg =
        home_lon_deg_ +
        (sim_east_m_ / (111111.0 * std::max(0.1, std::cos(home_lat_deg_ * kPi / 180.0))));
    const double alt_msl_m = home_alt_m_ - sim_down_m_;

    latest_slot_ = GpsRtk{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = now_ns;
    latest_slot_.north_mm = static_cast<int64_t>(std::llround(sim_north_m_ * 1000.0));
    latest_slot_.east_mm = static_cast<int64_t>(std::llround(sim_east_m_ * 1000.0));
    latest_slot_.down_mm = static_cast<int32_t>(std::llround(sim_down_m_ * 1000.0));
    latest_slot_.lat_1e7 = static_cast<int32_t>(std::llround(lat_deg * 1e7));
    latest_slot_.lon_1e7 = static_cast<int32_t>(std::llround(lon_deg * 1e7));
    latest_slot_.alt_msl_mm = static_cast<int32_t>(std::llround(alt_msl_m * 1000.0));
    latest_slot_.hdop_cm = static_cast<uint16_t>(std::llround(std::max(0.0f, sim_hdop_) * 100.0f));
    latest_slot_.fix_type = sim_fix_type_;
    latest_slot_.satellites_visible = sim_satellites_;
    latest_slot_.valid = (sim_fix_type_ >= 2U) ? 1U : 0U;
    stamp_slot_crc32(latest_slot_);

    if (shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
    return latest_slot_;
}

/* ============================================================================
 * 2. OpticalFlowSensorDriver
 * ============================================================================ */

OpticalFlowSensorDriver::OpticalFlowSensorDriver(bool simulation_mode, uint8_t min_quality)
    : simulation_mode_(simulation_mode), min_quality_(min_quality) {}

void OpticalFlowSensorDriver::set_simulated_flow(float vel_x_mps,
                                                 float vel_y_mps,
                                                 float ground_distance_m,
                                                 uint8_t quality) noexcept {
    sim_vx_ = vel_x_mps;
    sim_vy_ = vel_y_mps;
    sim_dist_ = std::max(0.0f, ground_distance_m);
    sim_quality_ = quality;
}

void OpticalFlowSensorDriver::ingest_mavlink_flow(const gokay_mav_optical_flow_t& msg,
                                                  uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    latest_.vel_x_mps = msg.flow_comp_m_x;
    latest_.vel_y_mps = msg.flow_comp_m_y;
    latest_.ground_distance_m = msg.ground_distance;
    latest_.quality = msg.quality;
    latest_.timestamp_ns = now_ns;
    latest_.valid = (msg.quality >= min_quality_ && msg.ground_distance > 0.0f);
}

void OpticalFlowSensorDriver::ingest_mavlink_flow_rad(const gokay_mav_optical_flow_rad_t& msg,
                                                      uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    const float dt_s = static_cast<float>(msg.integration_time_us) / 1e6f;
    float vx = 0.0f;
    float vy = 0.0f;
    if (dt_s > 1e-4f && msg.distance_m > 0.0f) {
        vx = ((msg.integrated_x - msg.integrated_xgyro) / dt_s) * msg.distance_m;
        vy = ((msg.integrated_y - msg.integrated_ygyro) / dt_s) * msg.distance_m;
    }
    latest_.vel_x_mps = vx;
    latest_.vel_y_mps = vy;
    latest_.ground_distance_m = msg.distance_m;
    latest_.quality = msg.quality;
    latest_.timestamp_ns = now_ns;
    latest_.valid = (msg.quality >= min_quality_ && msg.distance_m > 0.0f);
}

OpticalFlowState OpticalFlowSensorDriver::sample(uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    if (simulation_mode_) {
        latest_.vel_x_mps = sim_vx_;
        latest_.vel_y_mps = sim_vy_;
        latest_.ground_distance_m = sim_dist_;
        latest_.quality = sim_quality_;
        latest_.timestamp_ns = now_ns;
        latest_.valid = (sim_quality_ >= min_quality_);
    }
    return latest_;
}

bool OpticalFlowSensorDriver::is_healthy(uint64_t now_ns, uint64_t max_age_ns) const noexcept {
    if (!latest_.valid || now_ns < latest_.timestamp_ns) {
        return false;
    }
    return (now_ns - latest_.timestamp_ns) <= max_age_ns;
}

/* ============================================================================
 * 3. MotorEscImuPublisher (4x Active Quadcopter, 8-Channel ABI Reserve)
 * ============================================================================ */

MotorEscImuPublisher::MotorEscImuPublisher(bool simulation_mode)
    : simulation_mode_(simulation_mode) {
    rpms_.fill(0U);
    currents_ca_.fill(0);
    for (std::size_t i = 0U; i < kActiveMotorCount; ++i) {
        rpms_[i] = 3450U;
        currents_ca_[i] = 1800; // 18.0 A per motor at ~66% hover throttle
    }
}

bool MotorEscImuPublisher::open_shm(std::string_view shm_name) {
    return shm_writer_.open(shm_name, ChannelId::SensorMotorsImu);
}

void MotorEscImuPublisher::close(bool unlink_shm) noexcept {
    shm_writer_.close(unlink_shm);
}

void MotorEscImuPublisher::set_simulated_state(const std::array<uint16_t, 4>& rpms,
                                               const std::array<float, 4>& currents_a,
                                               float throttle_pct,
                                               float roll_deg,
                                               float pitch_deg,
                                               float yaw_deg,
                                               bool armed,
                                               uint8_t mav_mode) noexcept {
    rpms_.fill(0U);
    currents_ca_.fill(0);
    for (std::size_t i = 0U; i < kActiveMotorCount; ++i) {
        rpms_[i] = rpms[i];
        currents_ca_[i] = static_cast<int16_t>(std::llround(currents_a[i] * 100.0f));
    }
    throttle_cpct_ = static_cast<uint16_t>(
        std::clamp(std::llround(throttle_pct * 100.0f), 0LL, 10000LL));
    roll_cdeg_ = static_cast<int16_t>(std::llround(roll_deg * 100.0f));
    pitch_cdeg_ = static_cast<int16_t>(std::llround(pitch_deg * 100.0f));
    double yd = std::fmod(static_cast<double>(yaw_deg), 360.0);
    if (yd < 0.0) {
        yd += 360.0;
    }
    yaw_cdeg_ = static_cast<uint16_t>(std::llround(yd * 100.0));
    armed_ = armed ? 1U : 0U;
    mav_mode_ = mav_mode;
}

void MotorEscImuPublisher::fill_slot_header_and_crc(uint64_t now_ns) noexcept {
    latest_slot_ = MotorImu{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = now_ns;
    for (std::size_t i = 0U; i < GOKAY_MAX_ESC_CHANNELS; ++i) {
        latest_slot_.rpm[i] = (i < kActiveMotorCount) ? rpms_[i] : 0U;
        latest_slot_.current_ca[i] = (i < kActiveMotorCount) ? currents_ca_[i] : 0;
    }
    latest_slot_.roll_cdeg = roll_cdeg_;
    latest_slot_.pitch_cdeg = pitch_cdeg_;
    latest_slot_.yaw_cdeg = yaw_cdeg_;
    latest_slot_.throttle_cpct = throttle_cpct_;
    latest_slot_.motor_count = static_cast<uint8_t>(kActiveMotorCount); // 4U Quadcopter
    latest_slot_.armed = armed_;
    latest_slot_.mav_mode = mav_mode_;
    latest_slot_.valid = 1U;
    stamp_slot_crc32(latest_slot_);
}

void MotorEscImuPublisher::ingest_esc_telemetry(const gokay_mav_esc_telemetry_t& esc,
                                                uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    rpms_.fill(0U);
    currents_ca_.fill(0);
    for (std::size_t i = 0U; i < kActiveMotorCount && i < 4U; ++i) {
        rpms_[i] = esc.rpm[i];
        currents_ca_[i] = static_cast<int16_t>(std::min<uint16_t>(esc.current_ca[i], 32767U));
    }
    fill_slot_header_and_crc(now_ns);
    if (!simulation_mode_ && shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
}

void MotorEscImuPublisher::ingest_attitude(float roll_deg,
                                           float pitch_deg,
                                           float yaw_deg,
                                           bool armed,
                                           uint8_t mav_mode,
                                           uint64_t now_ns) noexcept {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    roll_cdeg_ = static_cast<int16_t>(std::llround(roll_deg * 100.0f));
    pitch_cdeg_ = static_cast<int16_t>(std::llround(pitch_deg * 100.0f));
    double yd = std::fmod(static_cast<double>(yaw_deg), 360.0);
    if (yd < 0.0) {
        yd += 360.0;
    }
    yaw_cdeg_ = static_cast<uint16_t>(std::llround(yd * 100.0));
    armed_ = armed ? 1U : 0U;
    mav_mode_ = mav_mode;
    fill_slot_header_and_crc(now_ns);
    if (!simulation_mode_ && shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
}

MotorImu MotorEscImuPublisher::step_and_publish(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    fill_slot_header_and_crc(now_ns);
    if (shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
    return latest_slot_;
}

/* ============================================================================
 * 4. LidarObstaclePublisher
 * ============================================================================ */

LidarObstaclePublisher::LidarObstaclePublisher(bool enabled, bool simulation_mode)
    : enabled_(enabled), simulation_mode_(simulation_mode) {}

bool LidarObstaclePublisher::open_shm(std::string_view shm_name) {
    return shm_writer_.open(shm_name, ChannelId::SensorLidar);
}

void LidarObstaclePublisher::close(bool unlink_shm) noexcept {
    shm_writer_.close(unlink_shm);
}

void LidarObstaclePublisher::set_simulated_obstacle(int32_t obs_x_mm,
                                                    int32_t obs_y_mm,
                                                    int32_t obs_z_mm,
                                                    uint16_t points_count) noexcept {
    obs_x_mm_ = obs_x_mm;
    obs_y_mm_ = obs_y_mm;
    obs_z_mm_ = obs_z_mm;
    points_count_ = points_count;
}

LidarScan LidarObstaclePublisher::step_and_publish(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    latest_slot_ = LidarScan{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = now_ns;
    if (!enabled_) {
        latest_slot_.min_dist_mm = 99999;
        latest_slot_.valid = 0U;
    } else {
        const double dx = static_cast<double>(obs_x_mm_);
        const double dy = static_cast<double>(obs_y_mm_);
        const double dz = static_cast<double>(obs_z_mm_);
        latest_slot_.min_dist_mm = static_cast<int32_t>(std::llround(std::sqrt(dx * dx + dy * dy + dz * dz)));
        latest_slot_.obs_x_mm = obs_x_mm_;
        latest_slot_.obs_y_mm = obs_y_mm_;
        latest_slot_.obs_z_mm = obs_z_mm_;
        latest_slot_.points_count = points_count_;
        latest_slot_.valid = (points_count_ > 0U) ? 1U : 0U;
    }
    stamp_slot_crc32(latest_slot_);
    if (shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
    return latest_slot_;
}

/* ============================================================================
 * 5. BatteryPdbPublisher (12S8P Aspilsan + Matek FCHUB-12S V2 -> Z01 ZMQ)
 * ============================================================================ */

BatteryPdbPublisher::BatteryPdbPublisher(bool simulation_mode)
    : simulation_mode_(simulation_mode) {}

void BatteryPdbPublisher::set_reading(float voltage_v,
                                      float total_current_a,
                                      float remaining_pct,
                                      float pdb_temp_c) noexcept {
    voltage_v_ = voltage_v;
    total_current_a_ = std::max(0.0f, total_current_a);
    remaining_pct_ = std::clamp(remaining_pct, 0.0f, 100.0f);
    pdb_temp_c_ = pdb_temp_c;
}

void BatteryPdbPublisher::ingest_mavlink_battery(const gokay_mav_battery_status_t& batt,
                                                 uint64_t /*now_ns*/) noexcept {
    uint32_t total_mv = 0U;
    for (uint16_t v : batt.voltages_mv) {
        if (v != 0U && v != 65535U) {
            total_mv += v;
        }
    }
    for (uint16_t v : batt.voltages_ext_mv) {
        if (v != 0U && v != 65535U) {
            total_mv += v;
        }
    }
    if (total_mv > 0U) {
        voltage_v_ = static_cast<float>(total_mv) / 1000.0f;
    }
    if (batt.current_battery_ca >= 0) {
        total_current_a_ = static_cast<float>(batt.current_battery_ca) / 100.0f;
    }
    if (batt.battery_remaining >= 0) {
        remaining_pct_ = static_cast<float>(batt.battery_remaining);
    }
    if (batt.temperature_cdeg != INT16_MAX) {
        pdb_temp_c_ = static_cast<float>(batt.temperature_cdeg) / 100.0f;
    }
}

BatteryPdbSample BatteryPdbPublisher::evaluate(uint64_t now_ns) const noexcept {
    BatteryPdbSample s{};
    s.timestamp_ns = (now_ns != 0ULL) ? now_ns : monotonic_now_ns();
    s.voltage_v = voltage_v_;
    s.total_current_a = total_current_a_;
    s.remaining_pct = remaining_pct_;
    s.pdb_temp_c = pdb_temp_c_;
    s.low_voltage_warn = (voltage_v_ <= config::kBatteryWarnVoltageV) ||
                         (remaining_pct_ <= config::kBatteryWarnRemainingPct);
    s.critical_voltage = (voltage_v_ <= config::kBatteryCriticalVoltageV) ||
                         (remaining_pct_ <= config::kBatteryCriticalRemainingPct);
    s.pdb_overtemp = (pdb_temp_c_ >= config::kBatteryMaxPdbTempC);
    s.bms_30a_overcurrent_risk = (total_current_a_ > 30.0f);
    return s;
}

std::string BatteryPdbPublisher::serialize_json(uint64_t now_ns) const {
    const BatteryPdbSample s = evaluate(now_ns);
    char buf[384];
    const int n = std::snprintf(
        buf,
        sizeof(buf),
        "{\"ts_ns\":%llu,\"voltage_v\":%.2f,\"current_a\":%.2f,\"remaining_pct\":%.1f,"
        "\"pdb_temp_c\":%.1f,\"warn_low\":%s,\"critical_low\":%s,"
        "\"pdb_overtemp\":%s,\"bms_30a_risk\":%s}",
        static_cast<unsigned long long>(s.timestamp_ns),
        static_cast<double>(s.voltage_v),
        static_cast<double>(s.total_current_a),
        static_cast<double>(s.remaining_pct),
        static_cast<double>(s.pdb_temp_c),
        s.low_voltage_warn ? "true" : "false",
        s.critical_voltage ? "true" : "false",
        s.pdb_overtemp ? "true" : "false",
        s.bms_30a_overcurrent_risk ? "true" : "false");
    if (n <= 0) {
        return "{}";
    }
    return std::string(buf, static_cast<std::size_t>(n));
}

ZmqStatus BatteryPdbPublisher::publish_zmq(ZmqControlSocket& sock, uint64_t now_ns) const {
    if (!sock.is_open()) {
        return ZmqStatus::Error;
    }
    return sock.send_nonblocking(serialize_json(now_ns));
}

}  // namespace gokay
