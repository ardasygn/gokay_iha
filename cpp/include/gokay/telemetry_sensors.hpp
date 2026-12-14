#pragma once

#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"
#include "gokay/zmq_control_bus.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>

namespace gokay {

/* ============================================================================
 * 1. ZED-F9P GNSS / RTK Publisher -> 0x05 SHM_SENSOR_GPS
 * ============================================================================ */
class GpsSensorPublisher {
public:
    explicit GpsSensorPublisher(bool simulation_mode = true);

    bool open_shm(std::string_view shm_name = config::kShmSensorGps);
    void close(bool unlink_shm = false) noexcept;

    void set_simulated_position_ned(double north_m,
                                    double east_m,
                                    double down_m,
                                    uint8_t fix_type = 6U,
                                    float hdop = 0.45f,
                                    uint8_t satellites_visible = 18U) noexcept;

    void ingest_mavlink_gps_raw(const gokay_mav_gps_raw_t& gps, uint64_t now_ns = 0ULL) noexcept;
    GpsRtk step_and_publish(uint64_t now_ns = 0ULL);

    [[nodiscard]] bool simulation_mode() const noexcept { return simulation_mode_; }
    [[nodiscard]] const GpsRtk& latest_slot() const noexcept { return latest_slot_; }

private:
    bool simulation_mode_{true};
    bool has_home_ref_{false};
    double home_lat_deg_{39.9334};
    double home_lon_deg_{32.8597};
    double home_alt_m_{850.0};

    double sim_north_m_{0.0};
    double sim_east_m_{0.0};
    double sim_down_m_{-10.0};
    uint8_t sim_fix_type_{6U};
    float sim_hdop_{0.45f};
    uint8_t sim_satellites_{18U};

    GpsRtk latest_slot_{};
    uint64_t seq_{0ULL};
    ShmTripleWriter<GpsRtk> shm_writer_;
};

/* ============================================================================
 * 2. HereFlow / PMW3901 Optical Flow Driver
 * ============================================================================ */
struct OpticalFlowState {
    bool valid{false};
    float vel_x_mps{0.0f};
    float vel_y_mps{0.0f};
    float ground_distance_m{0.0f};
    uint8_t quality{0U};
    uint64_t timestamp_ns{0ULL};
};

class OpticalFlowSensorDriver {
public:
    explicit OpticalFlowSensorDriver(bool simulation_mode = true, uint8_t min_quality = 80U);

    void set_simulated_flow(float vel_x_mps,
                            float vel_y_mps,
                            float ground_distance_m,
                            uint8_t quality) noexcept;
    void ingest_mavlink_flow(const gokay_mav_optical_flow_t& msg, uint64_t now_ns = 0ULL) noexcept;
    void ingest_mavlink_flow_rad(const gokay_mav_optical_flow_rad_t& msg,
                                 uint64_t now_ns = 0ULL) noexcept;

    [[nodiscard]] OpticalFlowState sample(uint64_t now_ns = 0ULL) noexcept;
    [[nodiscard]] bool is_healthy(uint64_t now_ns, uint64_t max_age_ns = 250'000'000ULL) const noexcept;
    [[nodiscard]] const OpticalFlowState& latest() const noexcept { return latest_; }

private:
    bool simulation_mode_{true};
    uint8_t min_quality_{80U};
    float sim_vx_{0.0f};
    float sim_vy_{0.0f};
    float sim_dist_{1.5f};
    uint8_t sim_quality_{180U};
    OpticalFlowState latest_{};
};

/* ============================================================================
 * 3. Quadcopter (4x Active X8 G2 + 8-ch ABI Reserve) ESC & IMU -> 0x07 SHM
 * ============================================================================ */
class MotorEscImuPublisher {
public:
    static constexpr std::size_t kActiveMotorCount = config::kDefaultMotorCount; // 4 Quadcopter

    explicit MotorEscImuPublisher(bool simulation_mode = true);

    bool open_shm(std::string_view shm_name = config::kShmSensorMotors);
    void close(bool unlink_shm = false) noexcept;

    void set_simulated_state(const std::array<uint16_t, 4>& rpms,
                             const std::array<float, 4>& currents_a,
                             float throttle_pct,
                             float roll_deg,
                             float pitch_deg,
                             float yaw_deg,
                             bool armed = false,
                             uint8_t mav_mode = 0U) noexcept;

    void ingest_esc_telemetry(const gokay_mav_esc_telemetry_t& esc, uint64_t now_ns = 0ULL) noexcept;
    void ingest_attitude(float roll_deg, float pitch_deg, float yaw_deg,
                         bool armed, uint8_t mav_mode, uint64_t now_ns = 0ULL) noexcept;

    MotorImu step_and_publish(uint64_t now_ns = 0ULL);

    [[nodiscard]] bool simulation_mode() const noexcept { return simulation_mode_; }
    [[nodiscard]] const MotorImu& latest_slot() const noexcept { return latest_slot_; }

private:
    void fill_slot_header_and_crc(uint64_t now_ns) noexcept;

    bool simulation_mode_{true};
    std::array<uint16_t, GOKAY_MAX_ESC_CHANNELS> rpms_{};
    std::array<int16_t, GOKAY_MAX_ESC_CHANNELS> currents_ca_{};
    uint16_t throttle_cpct_{6600U};
    int16_t roll_cdeg_{0};
    int16_t pitch_cdeg_{0};
    uint16_t yaw_cdeg_{0U};
    uint8_t armed_{0U};
    uint8_t mav_mode_{0U};

    MotorImu latest_slot_{};
    uint64_t seq_{0ULL};
    ShmTripleWriter<MotorImu> shm_writer_;
};

/* ============================================================================
 * 4. Optional LiDAR Obstacle Range Publisher -> 0x08 SHM_SENSOR_LIDAR
 * ============================================================================ */
class LidarObstaclePublisher {
public:
    explicit LidarObstaclePublisher(bool enabled = false, bool simulation_mode = true);

    bool open_shm(std::string_view shm_name = config::kShmSensorLidar);
    void close(bool unlink_shm = false) noexcept;

    void set_enabled(bool enabled) noexcept { enabled_ = enabled; }
    void set_simulated_obstacle(int32_t obs_x_mm, int32_t obs_y_mm, int32_t obs_z_mm,
                                uint16_t points_count = 72U) noexcept;
    LidarScan step_and_publish(uint64_t now_ns = 0ULL);

    [[nodiscard]] const LidarScan& latest_slot() const noexcept { return latest_slot_; }

private:
    bool enabled_{false};
    bool simulation_mode_{true};
    int32_t obs_x_mm_{99000};
    int32_t obs_y_mm_{0};
    int32_t obs_z_mm_{0};
    uint16_t points_count_{0U};
    LidarScan latest_slot_{};
    uint64_t seq_{0ULL};
    ShmTripleWriter<LidarScan> shm_writer_;
};

/* ============================================================================
 * 5. 12S8P Aspilsan + Matek FCHUB-12S V2 Battery/PDB Telemetry -> ZeroMQ Z01
 * ============================================================================ */
struct BatteryPdbSample {
    uint64_t timestamp_ns{0ULL};
    float voltage_v{config::kBatteryNominalVoltageV};
    float total_current_a{72.0f};
    float remaining_pct{95.0f};
    float pdb_temp_c{34.0f};
    bool low_voltage_warn{false};
    bool critical_voltage{false};
    bool pdb_overtemp{false};
    bool bms_30a_overcurrent_risk{false};
};

class BatteryPdbPublisher {
public:
    explicit BatteryPdbPublisher(bool simulation_mode = true);

    void set_reading(float voltage_v,
                     float total_current_a,
                     float remaining_pct,
                     float pdb_temp_c) noexcept;
    void ingest_mavlink_battery(const gokay_mav_battery_status_t& batt,
                                uint64_t now_ns = 0ULL) noexcept;

    [[nodiscard]] BatteryPdbSample evaluate(uint64_t now_ns = 0ULL) const noexcept;
    [[nodiscard]] std::string serialize_json(uint64_t now_ns = 0ULL) const;

    /** Non-blocking ZeroMQ Z01 publish (only sends if socket is open). */
    ZmqStatus publish_zmq(ZmqControlSocket& sock, uint64_t now_ns = 0ULL) const;

private:
    bool simulation_mode_{true};
    float voltage_v_{48.8f};
    float total_current_a_{72.0f};
    float remaining_pct_{95.0f};
    float pdb_temp_c_{34.0f};
};

}  // namespace gokay
