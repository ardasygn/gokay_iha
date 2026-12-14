#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace gokay {

struct RfBridgeConfig {
    std::string gcs_ip{"127.0.0.1"};
    uint16_t gcs_udp_port{14555U};
    uint16_t rx_bind_port{0U};
    bool simulation_mode{false};

    [[nodiscard]] static RfBridgeConfig from_env();
};

struct RfSpectrumPacket {
    double freq_mhz{2442.0};
    std::string band{"2.4G"};
    double rssi_dbm{-68.5};
    double snr_db{14.2};
    double volt_v{3.30};
    double temp_c{41.5};
};

/**
 * Core 0 C++20 4-Band RF Spectrum Telemetry & Gain Control Bridge (Issue #14).
 * Sends Esp32RfPacket JSON frames to configurable GCS IP:port (default 14555)
 * across 2.4G, 5.8G, 915M, and 433M bands and processes SET_GAIN commands.
 */
class RfSpectrumBridge {
public:
    explicit RfSpectrumBridge(RfBridgeConfig cfg = {}) noexcept;
    ~RfSpectrumBridge();

    RfSpectrumBridge(const RfSpectrumBridge&) = delete;
    RfSpectrumBridge& operator=(const RfSpectrumBridge&) = delete;

    bool open();
    void close() noexcept;

    bool set_target(const std::string& ip, uint16_t port);
    [[nodiscard]] uint16_t rx_bound_port() const noexcept { return rx_bound_port_; }
    [[nodiscard]] bool is_open() const noexcept { return sock_fd_ >= 0; }
    [[nodiscard]] const RfBridgeConfig& config() const noexcept { return cfg_; }

    [[nodiscard]] static std::string serialize_packet_json(const RfSpectrumPacket& pkt);
    [[nodiscard]] std::array<RfSpectrumPacket, 4> generate_sim_sweep(uint32_t tick) const;

    bool send_packet(const RfSpectrumPacket& pkt);
    std::size_t poll_rx_commands();

    [[nodiscard]] int current_gain_db() const noexcept { return gain_db_; }
    [[nodiscard]] uint64_t tx_packet_count() const noexcept { return tx_packets_; }

private:
    bool apply_gain_command(const std::string& msg) noexcept;

    RfBridgeConfig cfg_{};
    int sock_fd_{-1};
    uint16_t rx_bound_port_{0U};
    uint32_t target_ip_net_{0U};
    uint16_t target_port_net_{0U};
    int gain_db_{15};
    uint64_t tx_packets_{0ULL};
};

}  // namespace gokay
