#pragma once

#include "gokay/mavlink_v2_wire.h"
#include "gokay/types.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace gokay {

enum class ControlAuthority : uint8_t {
    AutonomousNav = 0,
    ExternalGcsOverride = 1,
    ManualMode = 2,
    CollisionAvoidance = 3,
    SafetyFailsafe = 4,
};

constexpr std::string_view to_string(ControlAuthority a) noexcept {
    switch (a) {
        case ControlAuthority::AutonomousNav: return "AUTO_NAV";
        case ControlAuthority::ExternalGcsOverride: return "EXT_YKI";
        case ControlAuthority::ManualMode: return "MANUAL";
        case ControlAuthority::CollisionAvoidance: return "COLLISION";
        case ControlAuthority::SafetyFailsafe: return "FAILSAFE";
    }
    return "AUTO_NAV";
}

struct GcsGatewayConfig {
    std::string bind_ip{"0.0.0.0"};
    uint16_t udp_port{14550U};
    uint8_t sysid{1U};
    uint8_t compid{1U};
};

struct GcsTelemetrySnapshot {
    uint64_t time_usec{0ULL};
    uint32_t time_boot_ms{0U};
    int32_t lat_1e7{-353632610};
    int32_t lon_1e7{1491652300};
    int32_t alt_mm{0};
    int32_t relative_alt_mm{0};
    uint8_t gps_fix_type{3U};
    uint8_t satellites_visible{14U};

    float roll_rad{0.0f};
    float pitch_rad{0.0f};
    float yaw_rad{0.0f};

    uint16_t altimeter_distance_cm{0U};
    uint16_t altimeter_min_cm{20U};
    uint16_t altimeter_max_cm{4000U};

    float vx_mps{0.0f};
    float vy_mps{0.0f};
    float vz_mps{0.0f};
    float groundspeed_mps{0.0f};
    float alt_m{0.0f};
    float climb_mps{0.0f};
    int16_t heading_deg{0};
    uint16_t heading_cdeg{0U};
    uint16_t throttle_pct{0U};

    uint16_t battery_mv{24600U};
    int16_t current_ca{120};
    int8_t battery_remaining_pct{96};

    bool armed{false};
    uint32_t custom_mode{GOKAY_COPTER_MODE_GUIDED};
    MissionPhase phase{MissionPhase::Idle};
    ModuleMode module_mode{ModuleMode::None};
    ControlAuthority control_authority{ControlAuthority::AutonomousNav};
    uint16_t override_resume_ms{0U};
};

using GcsCommandHandler = std::function<uint8_t(const gokay_mav_command_long_t&)>;
using GcsManualControlHandler = std::function<void(const gokay_mav_manual_control_t&)>;

/**
 * Core 0 C++20 MAVLink v2 UDP GCS Gateway (Issue #14).
 * Streams HEARTBEAT, GPS_RAW_INT, GLOBAL_POSITION_INT, ATTITUDE, DISTANCE_SENSOR,
 * VFR_HUD, SYS_STATUS, and STATUSTEXT (MissionPhase + ModuleMode) to GCS / VDS peers on UDP 14550,
 * receives incoming COMMAND_LONG & MANUAL_CONTROL frames, and replies with real COMMAND_ACK.
 */
class GcsGateway {
public:
    explicit GcsGateway(GcsGatewayConfig cfg = {}) noexcept;
    ~GcsGateway();

    GcsGateway(const GcsGateway&) = delete;
    GcsGateway& operator=(const GcsGateway&) = delete;

    bool open();
    void close() noexcept;

    void add_peer(const std::string& ip, uint16_t port);
    bool add_peer_hostname(const std::string& host,
                           uint16_t port,
                           std::string* resolved_ip_out = nullptr);
    [[nodiscard]] std::size_t peer_count() const noexcept { return peers_.size(); }
    [[nodiscard]] uint16_t bound_port() const noexcept { return bound_port_; }
    [[nodiscard]] bool is_open() const noexcept { return sock_fd_ >= 0; }

    std::size_t send_telemetry(const GcsTelemetrySnapshot& snap);
    bool send_status_text(uint8_t severity, std::string_view text);
    std::size_t poll_rx(const GcsCommandHandler& handler,
                        const GcsManualControlHandler& manual_handler = {});

    [[nodiscard]] uint64_t tx_packet_count() const noexcept { return tx_packets_; }
    [[nodiscard]] uint64_t rx_command_count() const noexcept { return rx_commands_; }

private:
    struct PeerAddr {
        uint32_t ip_net_order{0U};
        uint16_t port_net_order{0U};
    };

    bool register_peer_addr(uint32_t ip_net, uint16_t port_net);
    bool send_bytes_to_peer(const PeerAddr& peer, const uint8_t* data, std::size_t len);
    std::size_t broadcast_bytes(const uint8_t* data, std::size_t len);

    GcsGatewayConfig cfg_{};
    int sock_fd_{-1};
    uint16_t bound_port_{0U};
    uint8_t tx_seq_{0U};
    uint64_t tx_packets_{0ULL};
    uint64_t rx_commands_{0ULL};
    gokay_mavlink_parser_t parser_{};
    std::vector<PeerAddr> peers_{};
};

}  // namespace gokay
