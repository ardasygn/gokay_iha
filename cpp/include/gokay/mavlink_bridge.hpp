#pragma once

#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>

namespace gokay {

struct ObstacleSectorInput {
    float azimuth_deg{0.0f};
    uint16_t distance_cm{65535U};
};

struct RttStats {
    double last_ms{0.0};
    double avg_ms{0.0};
    double p95_ms{0.0};
    double max_ms{0.0};
    std::size_t sample_count{0U};
};

struct BridgeBatteryTelemetry {
    bool valid{false};
    float voltage_v{0.0f};
    float current_a{0.0f};
    float remaining_pct{100.0f};
    float pdb_temp_c{0.0f};
    uint64_t timestamp_ns{0ULL};
};

using BatteryTelemetry = BridgeBatteryTelemetry;

/**
 * Decoded optical flow telemetry from MAVLink OPTICAL_FLOW / OPTICAL_FLOW_RAD.
 * TELEMETRY-ONLY: exposed for logging/diagnostics and NOT fused into the FlightCore
 * primary navigation/control loop.
 */
struct BridgeOpticalFlowTelemetry {
    bool valid{false};
    float flow_comp_m_x{0.0f};
    float flow_comp_m_y{0.0f};
    float ground_distance_m{0.0f};
    uint8_t quality{0U};
    uint64_t timestamp_ns{0ULL};
};

struct BridgeCommandAck {
    bool valid{false};
    uint16_t command{0U};
    uint8_t result{0U};
    uint8_t progress{0U};
    int32_t result_param2{0};
    uint64_t timestamp_ns{0ULL};
    uint64_t ack_count{0ULL};
};

struct PendingCommandStatus {
    bool active{false};
    bool acked{false};
    bool rejected{false};
    uint16_t command{0U};
    uint8_t attempts{0U};
    uint8_t last_ack_result{0U};
    uint64_t last_tx_ns{0ULL};
    uint64_t last_ack_ns{0ULL};
    uint32_t expected_custom_mode{0U};
    bool has_expected_custom_mode{false};
    float p1{0.0f};
    float p2{0.0f};
    float p3{0.0f};
    float p4{0.0f};
    float p5{0.0f};
    float p6{0.0f};
    float p7{0.0f};
};

struct BridgeShmConfig {
    std::string shm_final_cmd{std::string(config::kShmFinalFlightCmd)};
    std::string shm_emg_override{std::string(config::kShmEmergencyOverride)};
    std::string shm_mavlink_hb{std::string(config::kShmMavlinkHeartbeat)};
    std::string shm_sensor_gps{std::string(config::kShmSensorGps)};
    std::string shm_sensor_radar{std::string(config::kShmSensorRadar)};
    std::string shm_sensor_motors{std::string(config::kShmSensorMotors)};
    std::string shm_sensor_lidar{std::string(config::kShmSensorLidar)};
    std::string shm_battery_status{std::string(config::kShmBatteryStatus)};
    std::string shm_safety_status{std::string(config::kShmSafetyStatus)};
};

struct MavlinkBridgeConfig {
    uint8_t sysid{255U};
    uint8_t compid{190U};
    uint8_t target_sysid{1U};
    uint8_t target_compid{1U};
    uint8_t actuator_servo_channel{9U};
    uint16_t actuator_pwm_locked{1100U};
    uint16_t actuator_pwm_open{1900U};
    uint64_t cmd_timeout_ns{200'000'000ULL};            // 200 ms self-failsafe
    uint64_t heartbeat_timeout_ns{1'000'000'000ULL};
    uint64_t command_retry_interval_ns{200'000'000ULL}; // 200 ms COMMAND_LONG retry
    uint8_t command_max_attempts{5U};                   // bounded max 5 attempts (confirmation 0..4)
};

/** Applies Core 3 SCHED_FIFO priority = 65 and mlockall (non-fatal if unprivileged). */
bool apply_mavlink_rt_hardening(int core_id = 3, int fifo_prio = 65) noexcept;

/**
 * Pure C++20 Pixhawk 6C MAVLink v2 single-writer bridge (Issue #7).
 * - Owns /dev/ttyAMA0 with flock(LOCK_EX|LOCK_NB) + ioctl(TIOCEXCL) OR UDP SITL/HIL socket.
 * - Bounded non-blocking poll (< 0.5 ms).
 * - Consumes 0x04 SHM_EMERGENCY_OVERRIDE (highest priority) and 0x03 SHM_FINAL_FLIGHT_CMD.
 * - Enforces 200 ms self-failsafe (v=0 + LOITER + locked actuator) on command dropout.
 * - Preserves full 72-sector OBSTACLE_DISTANCE geometry, decodes PDB temp, and safe-arms without 21196.
 */
class PixhawkMavlinkBridge {
public:
    using BatteryCallback = std::function<void(const BatteryTelemetry&)>;

    explicit PixhawkMavlinkBridge(MavlinkBridgeConfig cfg = {});
    ~PixhawkMavlinkBridge();

    PixhawkMavlinkBridge(const PixhawkMavlinkBridge&) = delete;
    PixhawkMavlinkBridge& operator=(const PixhawkMavlinkBridge&) = delete;

    /** Registers a callback invoked on every valid SYS_STATUS / BATTERY_STATUS update. */
    void set_battery_callback(BatteryCallback cb);

    /** Opens serial port exclusively via flock(LOCK_EX|LOCK_NB) + ioctl(TIOCEXCL). */
    bool open_serial(std::string_view device_path, int baudrate = 921600);

    /**
     * Checks 0x02 SHM_SAFETY_STATUS for active safetyd UART ownership (non-destructive peek).
     * Returns true only when uart_owner_state == GOKAY_UART_OWNER_SAFETYD, daemon_pid > 1 is alive,
     * and timestamp_ns is within `stale_timeout_ns` of `now_ns`. Absent SHM returns false.
     */
    [[nodiscard]] static bool is_safetyd_holding_uart(
        std::string_view shm_safety_status_name,
        uint64_t now_ns,
        uint64_t stale_timeout_ns = 500'000'000ULL);

    /**
     * Single-writer guarded serial open (Issue #30): refuses with EBUSY if gokay_safetyd is
     * actively holding the UART per 0x02 SHM_SAFETY_STATUS (even under root/CAP_SYS_ADMIN).
     */
    bool open_serial_guarded(std::string_view device_path,
                             int baudrate,
                             std::string_view shm_safety_status_name,
                             uint64_t now_ns,
                             uint64_t stale_timeout_ns = 500'000'000ULL);

    /** Opens non-blocking UDP socket bound to `bind_port` (0 = ephemeral) targeting `peer_ip:peer_port`. */
    bool open_udp(std::string_view bind_ip,
                  uint16_t bind_port,
                  std::string_view peer_ip,
                  uint16_t peer_port);

    void set_udp_peer(std::string_view peer_ip, uint16_t peer_port);

    /**
     * Attaches POSIX SHM channels (0x0C heartbeat writer; 0x03, 0x04 lazy/existing readers).
     * `create_sensor_writers` defaults to FALSE to avoid single-writer SHM collisions with
     * standalone sensor drivers (0x05..0x08). Pass `true` only when MAVLink is the exclusive
     * producer for those sensor channels (also enables 0x0D battery writer).
     * Pass `create_battery_writer = true` to own 0x0D SHM_BATTERY_STATUS even when standalone
     * drivers own 0x05..0x08.
     */
    bool open_shm(const BridgeShmConfig& shm_cfg,
                  bool create_sensor_writers = false,
                  bool create_battery_writer = false);

    void close(bool unlink_owned_shm = false) noexcept;

    /** Non-blocking poll + MAVLink v2 decode + sensor SHM publish. Returns packet count processed. */
    std::size_t poll_telemetry(uint64_t now_ns = 0ULL, std::size_t max_packets = 64U);

    /**
     * Reads 0x04 override + 0x03 flight command, checks 200 ms self-failsafe,
     * sends MAVLink v2 control/actuator frames cleanly, and updates 0x0C heartbeat SHM.
     */
    void step(uint64_t now_ns = 0ULL);

    /** Outbound MAVLink v2 commands */
    bool send_heartbeat(uint64_t now_ns = 0ULL);
    bool send_timesync_ping(int64_t tc1_ns = 0);
    bool send_set_mode(uint32_t custom_mode, uint64_t now_ns = 0ULL);
    bool send_do_set_mode(uint32_t custom_mode,
                          uint8_t confirmation = 0U,
                          uint64_t now_ns = 0ULL);
    bool send_arm(bool arm_motors = true,
                  bool force_magic = false,
                  uint64_t now_ns = 0ULL);
    bool send_takeoff(float altitude_m);
    bool send_land(uint64_t now_ns = 0ULL);
    bool send_message_interval(uint32_t msg_id, float interval_us);
    bool send_velocity_body_ned(uint32_t time_boot_ms,
                                float vx_mps,
                                float vy_mps,
                                float vz_mps,
                                float yaw_rate_dps);
    bool send_actuator_pwm_if_changed(uint16_t pwm_us);
    bool send_loiter_unlim(uint8_t confirmation = 0U);
    bool send_obstacle_distance(std::span<const ObstacleSectorInput> sectors,
                                uint64_t time_usec,
                                uint16_t min_distance_cm = 20U,
                                uint16_t max_distance_cm = 4000U,
                                uint8_t frame = GOKAY_MAV_FRAME_BODY_FRD);

    /** Pure helper: maps sectors into 72-slot OBSTACLE_DISTANCE preserving lateral angles. */
    [[nodiscard]] static gokay_mav_obstacle_distance_t build_obstacle_distance_msg(
        std::span<const ObstacleSectorInput> sectors,
        uint64_t time_usec,
        uint16_t min_distance_cm = 20U,
        uint16_t max_distance_cm = 4000U,
        uint8_t frame = GOKAY_MAV_FRAME_BODY_FRD) noexcept;

    [[nodiscard]] bool is_transport_open() const noexcept { return fd_ >= 0; }
    [[nodiscard]] bool uart_lock_held() const noexcept { return uart_lock_held_; }
    [[nodiscard]] bool owns_sensor_writers() const noexcept { return owns_sensor_writers_; }
    [[nodiscard]] bool owns_battery_writer() const noexcept { return owns_battery_writer_; }
    [[nodiscard]] uint16_t local_udp_port() const noexcept { return local_udp_port_; }
    [[nodiscard]] int last_errno() const noexcept { return last_errno_; }

    [[nodiscard]] bool pixhawk_connected() const noexcept { return pixhawk_connected_; }
    [[nodiscard]] bool autopilot_armed() const noexcept { return autopilot_armed_; }
    [[nodiscard]] uint32_t autopilot_custom_mode() const noexcept { return autopilot_custom_mode_; }
    [[nodiscard]] bool self_failsafe_active() const noexcept { return self_failsafe_active_; }
    [[nodiscard]] bool emergency_override_active() const noexcept {
        return emergency_override_active_;
    }
    [[nodiscard]] const BridgeCommandAck& last_command_ack() const noexcept {
        return last_command_ack_;
    }
    [[nodiscard]] bool emergency_loiter_pending() const noexcept {
        return emergency_loiter_pending_;
    }
    [[nodiscard]] bool emergency_loiter_acked() const noexcept {
        return emergency_loiter_acked_;
    }
    [[nodiscard]] bool emergency_loiter_confirmed() const noexcept {
        return emergency_loiter_confirmed_;
    }
    [[nodiscard]] bool emergency_loiter_rejected() const noexcept {
        return emergency_loiter_rejected_;
    }
    [[nodiscard]] uint8_t emergency_loiter_attempts() const noexcept {
        return emergency_loiter_attempts_;
    }
    [[nodiscard]] uint8_t emergency_loiter_last_ack_result() const noexcept {
        return emergency_loiter_last_ack_result_;
    }
    [[nodiscard]] const PendingCommandStatus& pending_command_status() const noexcept {
        return pending_cmd_;
    }

    [[nodiscard]] uint64_t tx_packet_count() const noexcept { return tx_seq_; }
    [[nodiscard]] uint64_t rx_packet_count() const noexcept { return rx_packets_; }
    [[nodiscard]] uint32_t crc_error_count() const noexcept { return parser_.crc_errors; }
    [[nodiscard]] uint64_t actuator_tx_count() const noexcept { return actuator_tx_count_; }
    [[nodiscard]] uint16_t last_actuator_pwm() const noexcept { return last_actuator_pwm_; }

    [[nodiscard]] RttStats timesync_rtt_stats() const noexcept;
    [[nodiscard]] const gokay_mav_rc_channels_t& last_rc_channels() const noexcept {
        return last_rc_;
    }
    [[nodiscard]] bool rc_channels_valid() const noexcept { return rc_valid_; }
    [[nodiscard]] const gokay_mav_obstacle_distance_t& last_obstacle_distance() const noexcept {
        return last_obstacle_;
    }
    [[nodiscard]] bool obstacle_distance_valid() const noexcept { return obstacle_valid_; }
    [[nodiscard]] const BridgeBatteryTelemetry& last_battery() const noexcept {
        return last_battery_;
    }
    /** Telemetry-only optical flow snapshot (not fused into FlightCore control loop). */
    [[nodiscard]] const BridgeOpticalFlowTelemetry& last_optical_flow() const noexcept {
        return last_flow_;
    }
    [[nodiscard]] const GpsRtk& last_gps_slot() const noexcept { return last_gps_slot_; }
    [[nodiscard]] const RadarAlt& last_radar_slot() const noexcept { return last_radar_slot_; }
    [[nodiscard]] const MotorImu& last_motor_slot() const noexcept { return last_motor_slot_; }
    [[nodiscard]] const LidarScan& last_lidar_slot() const noexcept { return last_lidar_slot_; }
    [[nodiscard]] const BatteryStatus& last_battery_slot() const noexcept {
        return last_battery_slot_;
    }

    [[nodiscard]] int tx_raw_bytes_for_test(const uint8_t* data, std::size_t len) noexcept {
        return write_transport(data, len);
    }

private:
    int write_transport(const uint8_t* data, std::size_t len) noexcept;
    void handle_decoded_message(const gokay_mavlink_msg_t& msg, uint64_t now_ns);
    void handle_command_ack(const gokay_mav_command_ack_t& ack, uint64_t now_ns) noexcept;
    bool send_do_set_mode_raw(uint32_t custom_mode, uint8_t confirmation);
    void trigger_or_retry_emergency_loiter(uint64_t now_ns);
    void reset_emergency_loiter_state() noexcept;
    void service_pending_command_retry(uint64_t now_ns);
    void publish_heartbeat_shm(uint64_t now_ns);
    void publish_battery_shm(uint64_t now_ns);

    MavlinkBridgeConfig cfg_;
    BridgeShmConfig shm_cfg_;

    int fd_{-1};
    bool is_serial_{false};
    bool uart_lock_held_{false};
    bool is_udp_{false};
    bool has_udp_peer_{false};
    uint16_t local_udp_port_{0U};
    uint32_t peer_ipv4_be_{0U};
    uint16_t peer_port_be_{0U};
    int last_errno_{0};

    gokay_mavlink_parser_t parser_{};
    uint8_t wire_seq_{0U};
    uint64_t tx_seq_{0ULL};
    uint64_t rx_packets_{0ULL};
    uint64_t gps_seq_{0ULL};
    uint64_t radar_seq_{0ULL};
    uint64_t motors_seq_{0ULL};
    uint64_t lidar_seq_{0ULL};
    uint64_t hb_shm_seq_{0ULL};
    uint64_t battery_seq_{0ULL};

    bool pixhawk_connected_{false};
    bool autopilot_armed_{false};
    uint32_t autopilot_custom_mode_{0U};
    uint64_t last_pixhawk_hb_ns_{0ULL};

    bool seen_cmd_ever_{false};
    uint64_t last_cmd_rx_ns_{0ULL};
    bool self_failsafe_active_{false};
    bool emergency_override_active_{false};

    // Bounded COMMAND_ACK / HEARTBEAT verification & retry state (Issue #32)
    BridgeCommandAck last_command_ack_{};
    bool emergency_loiter_active_{false};
    bool emergency_loiter_pending_{false};
    bool emergency_loiter_acked_{false};
    bool emergency_loiter_confirmed_{false};
    bool emergency_loiter_rejected_{false};
    uint8_t emergency_loiter_attempts_{0U};
    uint8_t emergency_loiter_last_ack_result_{0U};
    uint64_t emergency_loiter_last_tx_ns_{0ULL};
    PendingCommandStatus pending_cmd_{};

    bool has_actuator_sent_{false};
    uint16_t last_actuator_pwm_{1100U};
    uint64_t actuator_tx_count_{0ULL};

    // Home reference for GPS NED projection
    bool has_home_ref_{false};
    bool has_local_ned_{false};
    double home_lat_deg_{0.0};
    double home_lon_deg_{0.0};
    double home_alt_m_{0.0};

    // Cached attitude / ESC telemetry for 0x07
    int16_t roll_cdeg_{0};
    int16_t pitch_cdeg_{0};
    uint16_t yaw_cdeg_{0U};
    uint16_t throttle_cpct_{0U};
    std::array<uint16_t, GOKAY_MAX_ESC_CHANNELS> esc_rpm_{};
    std::array<int16_t, GOKAY_MAX_ESC_CHANNELS> esc_current_ca_{};

    // RTT ring buffer (256 fixed samples, zero heap)
    static constexpr std::size_t kRttCap = 256U;
    std::array<double, kRttCap> rtt_samples_ms_{};
    std::size_t rtt_write_idx_{0U};
    std::size_t rtt_count_{0U};
    double last_rtt_ms_{0.0};

    gokay_mav_rc_channels_t last_rc_{};
    bool rc_valid_{false};
    gokay_mav_obstacle_distance_t last_obstacle_{};
    bool obstacle_valid_{false};
    BridgeBatteryTelemetry last_battery_{};
    BatteryCallback battery_cb_{};
    BridgeOpticalFlowTelemetry last_flow_{};

    GpsRtk last_gps_slot_{};
    RadarAlt last_radar_slot_{};
    MotorImu last_motor_slot_{};
    LidarScan last_lidar_slot_{};
    BatteryStatus last_battery_slot_{};

    // POSIX SHM channels
    bool shm_opened_{false};
    bool owns_sensor_writers_{false};
    bool owns_battery_writer_{false};
    ShmRingReader<FlightCommand> cmd_reader_;
    ShmRingReader<EmergencyOverride> override_reader_;
    ShmTripleWriter<MavlinkHeartbeat> hb_writer_;
    ShmTripleWriter<GpsRtk> gps_writer_;
    ShmTripleWriter<RadarAlt> radar_writer_;
    ShmTripleWriter<MotorImu> motors_writer_;
    ShmTripleWriter<LidarScan> lidar_writer_;
    ShmTripleWriter<BatteryStatus> battery_writer_;
};

}  // namespace gokay
