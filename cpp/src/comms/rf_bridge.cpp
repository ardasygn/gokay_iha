#include "gokay/rf_bridge.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace gokay {

RfBridgeConfig RfBridgeConfig::from_env() {
    RfBridgeConfig cfg{};
    if (const char* ip = std::getenv("GOKAY_GCS_IP"); ip != nullptr && ip[0] != '\0') {
        cfg.gcs_ip = ip;
    }
    if (const char* port = std::getenv("GOKAY_RF_PORT"); port != nullptr && port[0] != '\0') {
        const long parsed = std::strtol(port, nullptr, 10);
        if (parsed > 0L && parsed <= 65535L) {
            cfg.gcs_udp_port = static_cast<uint16_t>(parsed);
        }
    }
    if (const char* sim = std::getenv("GOKAY_RF_SIM"); sim != nullptr && sim[0] == '1') {
        cfg.simulation_mode = true;
    }
    return cfg;
}

RfSpectrumBridge::RfSpectrumBridge(RfBridgeConfig cfg) noexcept
    : cfg_(std::move(cfg)) {}

RfSpectrumBridge::~RfSpectrumBridge() {
    close();
}

bool RfSpectrumBridge::set_target(const std::string& ip, uint16_t port) {
    in_addr addr{};
    if (::inet_pton(AF_INET, ip.c_str(), &addr) != 1 || port == 0U) {
        return false;
    }
    cfg_.gcs_ip = ip;
    cfg_.gcs_udp_port = port;
    target_ip_net_ = addr.s_addr;
    target_port_net_ = htons(port);
    return true;
}

bool RfSpectrumBridge::open() {
    if (sock_fd_ >= 0) {
        return true;
    }
    if (!set_target(cfg_.gcs_ip, cfg_.gcs_udp_port)) {
        return false;
    }

    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }

    const int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return false;
    }

    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(cfg_.rx_bind_port);

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0) {
        ::close(fd);
        return false;
    }

    sockaddr_in actual{};
    socklen_t len = sizeof(actual);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &len) == 0) {
        rx_bound_port_ = ntohs(actual.sin_port);
    } else {
        rx_bound_port_ = cfg_.rx_bind_port;
    }

    sock_fd_ = fd;
    return true;
}

void RfSpectrumBridge::close() noexcept {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    rx_bound_port_ = 0U;
}

std::string RfSpectrumBridge::serialize_packet_json(const RfSpectrumPacket& pkt) {
    char buf[256]{};
    std::snprintf(
        buf, sizeof(buf),
        "{\"freq\":%.2f,\"band\":\"%s\",\"rssi\":%.2f,\"snr\":%.2f,\"volt\":%.2f,\"temp\":%.2f}",
        pkt.freq_mhz,
        pkt.band.c_str(),
        pkt.rssi_dbm,
        pkt.snr_db,
        pkt.volt_v,
        pkt.temp_c);
    return std::string(buf);
}

std::array<RfSpectrumPacket, 4> RfSpectrumBridge::generate_sim_sweep(uint32_t tick) const {
    const double jitter = static_cast<double>(tick % 7U) * 0.5;
    return {{
        RfSpectrumPacket{2442.0, "2.4G", -62.0 - jitter, 16.0, 3.30, 41.0},
        RfSpectrumPacket{5805.0, "5.8G", -68.0 - jitter, 14.0, 3.30, 41.2},
        RfSpectrumPacket{915.0, "915M", -71.0 - jitter, 12.5, 3.29, 41.1},
        RfSpectrumPacket{433.9, "433M", -74.0 - jitter, 11.0, 3.29, 41.0},
    }};
}

bool RfSpectrumBridge::send_packet(const RfSpectrumPacket& pkt) {
    if (sock_fd_ < 0 || target_port_net_ == 0U) {
        return false;
    }
    const std::string payload = serialize_packet_json(pkt);
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = target_ip_net_;
    dst.sin_port = target_port_net_;
    const ssize_t sent = ::sendto(
        sock_fd_, payload.data(), payload.size(), 0,
        reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
    if (sent == static_cast<ssize_t>(payload.size())) {
        ++tx_packets_;
        return true;
    }
    return false;
}

bool RfSpectrumBridge::apply_gain_command(const std::string& msg) noexcept {
    const std::size_t key_pos = msg.find("SET_GAIN");
    if (key_pos == std::string::npos) {
        return false;
    }
    const char* p = msg.c_str() + key_pos + 8;
    while (*p != '\0' && !std::isdigit(static_cast<unsigned char>(*p)) && *p != '-') {
        ++p;
    }
    if (*p == '\0') {
        return false;
    }
    char* endptr = nullptr;
    const long val = std::strtol(p, &endptr, 10);
    if (endptr == p) {
        return false;
    }
    gain_db_ = static_cast<int>(std::max(0L, std::min(30L, val)));
    return true;
}

std::size_t RfSpectrumBridge::poll_rx_commands() {
    if (sock_fd_ < 0) {
        return 0U;
    }
    std::size_t count = 0U;
    char rx_buf[512]{};

    while (true) {
        sockaddr_in src{};
        socklen_t slen = sizeof(src);
        const ssize_t nread = ::recvfrom(
            sock_fd_, rx_buf, sizeof(rx_buf) - 1U, 0,
            reinterpret_cast<sockaddr*>(&src), &slen);
        if (nread < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            break;
        }
        if (nread == 0) {
            break;
        }
        rx_buf[nread] = '\0';
        if (apply_gain_command(std::string(rx_buf, static_cast<std::size_t>(nread)))) {
            ++count;
        }
    }
    return count;
}

}  // namespace gokay
