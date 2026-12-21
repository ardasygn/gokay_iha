#include "gokay/gcs_gateway.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace gokay {

GcsGateway::GcsGateway(GcsGatewayConfig cfg) noexcept
    : cfg_(std::move(cfg)) {
    gokay_mavlink_parser_init(&parser_);
}

GcsGateway::~GcsGateway() {
    close();
}

bool GcsGateway::open() {
    if (sock_fd_ >= 0) {
        return true;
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

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cfg_.udp_port);
    if (cfg_.bind_ip.empty() || cfg_.bind_ip == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, cfg_.bind_ip.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        return false;
    }

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return false;
    }

    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &len) == 0) {
        bound_port_ = ntohs(bound.sin_port);
    } else {
        bound_port_ = cfg_.udp_port;
    }

    sock_fd_ = fd;
    gokay_mavlink_parser_init(&parser_);
    return true;
}

void GcsGateway::close() noexcept {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_ = 0U;
}

void GcsGateway::add_peer(const std::string& ip, uint16_t port) {
    in_addr addr{};
    if (::inet_pton(AF_INET, ip.c_str(), &addr) != 1 || port == 0U) {
        return;
    }
    (void)register_peer_addr(addr.s_addr, htons(port));
}

bool GcsGateway::add_peer_hostname(const std::string& host,
                                   uint16_t port,
                                   std::string* resolved_ip_out) {
    if (host.empty() || port == 0U) {
        return false;
    }
    in_addr direct{};
    if (::inet_pton(AF_INET, host.c_str(), &direct) == 1) {
        if (resolved_ip_out != nullptr) {
            *resolved_ip_out = host;
        }
        (void)register_peer_addr(direct.s_addr, htons(port));
        return true;
    }

    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (::getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || res == nullptr) {
        return false;
    }

    bool resolved = false;
    for (addrinfo* it = res; it != nullptr; it = it->ai_next) {
        if (it->ai_family == AF_INET && it->ai_addr != nullptr) {
            const auto* sin = reinterpret_cast<const sockaddr_in*>(it->ai_addr);
            char ip_buf[INET_ADDRSTRLEN]{};
            if (::inet_ntop(AF_INET, &sin->sin_addr, ip_buf, sizeof(ip_buf)) != nullptr) {
                if (resolved_ip_out != nullptr) {
                    *resolved_ip_out = ip_buf;
                }
                (void)register_peer_addr(sin->sin_addr.s_addr, htons(port));
                resolved = true;
                break;
            }
        }
    }
    ::freeaddrinfo(res);
    return resolved;
}

bool GcsGateway::register_peer_addr(uint32_t ip_net, uint16_t port_net) {
    if (port_net == 0U) {
        return false;
    }
    if (bound_port_ != 0U && ip_net == htonl(INADDR_LOOPBACK) && port_net == htons(bound_port_)) {
        return false;
    }
    for (const auto& p : peers_) {
        if (p.ip_net_order == ip_net && p.port_net_order == port_net) {
            return false;
        }
    }
    peers_.push_back(PeerAddr{ip_net, port_net});
    return true;
}

bool GcsGateway::send_bytes_to_peer(const PeerAddr& peer, const uint8_t* data, std::size_t len) {
    if (sock_fd_ < 0 || data == nullptr || len == 0U) {
        return false;
    }
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = peer.ip_net_order;
    dst.sin_port = peer.port_net_order;
    const ssize_t sent = ::sendto(
        sock_fd_, data, len, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
    if (sent == static_cast<ssize_t>(len)) {
        ++tx_packets_;
        return true;
    }
    return false;
}

std::size_t GcsGateway::broadcast_bytes(const uint8_t* data, std::size_t len) {
    std::size_t count = 0U;
    for (const auto& p : peers_) {
        if (send_bytes_to_peer(p, data, len)) {
            ++count;
        }
    }
    return count;
}

std::size_t GcsGateway::send_telemetry(const GcsTelemetrySnapshot& snap) {
    if (sock_fd_ < 0 || peers_.empty()) {
        return 0U;
    }

    std::size_t frames_sent = 0U;
    uint8_t buf[GOKAY_MAV_MAX_FRAME_LEN]{};

    // 1. HEARTBEAT
    {
        uint8_t base_mode = GOKAY_MAV_MODE_FLAG_CUSTOM;
        if (snap.armed) {
            base_mode |= GOKAY_MAV_MODE_FLAG_ARMED;
        }
        const std::size_t n = gokay_mavlink_encode_heartbeat(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++,
            GOKAY_MAV_TYPE_QUADROTOR, GOKAY_MAV_AUTOPILOT_ARDUPILOT,
            base_mode, snap.custom_mode, GOKAY_MAV_STATE_ACTIVE);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 2. GPS_RAW_INT
    {
        gokay_mav_gps_raw_t gps{};
        gps.time_usec = snap.time_usec;
        gps.lat_1e7 = snap.lat_1e7;
        gps.lon_1e7 = snap.lon_1e7;
        gps.alt_mm = snap.alt_mm;
        gps.eph = 100U;
        gps.epv = 120U;
        gps.fix_type = snap.gps_fix_type;
        gps.satellites_visible = snap.satellites_visible;
        const std::size_t n = gokay_mavlink_encode_gps_raw_int(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &gps);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 2b. GLOBAL_POSITION_INT (#33 - Live GPS + relative_alt + heading for YKI/Mobile Map)
    {
        gokay_mav_global_pos_int_t gp{};
        gp.time_boot_ms = snap.time_boot_ms;
        gp.lat_1e7 = snap.lat_1e7;
        gp.lon_1e7 = snap.lon_1e7;
        gp.alt_mm = snap.alt_mm;
        gp.relative_alt_mm = (snap.relative_alt_mm != 0 || snap.alt_m == 0.0f)
                                 ? snap.relative_alt_mm
                                 : static_cast<int32_t>(std::llround(snap.alt_m * 1000.0f));
        gp.vx_cms = static_cast<int16_t>(std::clamp(snap.vx_mps * 100.0f, -32000.0f, 32000.0f));
        gp.vy_cms = static_cast<int16_t>(std::clamp(snap.vy_mps * 100.0f, -32000.0f, 32000.0f));
        gp.vz_cms = static_cast<int16_t>(std::clamp(snap.vz_mps * 100.0f, -32000.0f, 32000.0f));
        gp.hdg_cdeg = snap.heading_cdeg;
        const std::size_t n = gokay_mavlink_encode_global_position_int(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &gp);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 3. ATTITUDE
    {
        gokay_mav_attitude_t att{};
        att.time_boot_ms = snap.time_boot_ms;
        att.roll = snap.roll_rad;
        att.pitch = snap.pitch_rad;
        att.yaw = snap.yaw_rad;
        const std::size_t n = gokay_mavlink_encode_attitude(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &att);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 4. DISTANCE_SENSOR (altimeter / LiDAR)
    {
        gokay_mav_distance_sensor_t dist{};
        dist.time_boot_ms = snap.time_boot_ms;
        dist.min_distance_cm = snap.altimeter_min_cm;
        dist.max_distance_cm = snap.altimeter_max_cm;
        dist.current_distance_cm = snap.altimeter_distance_cm;
        dist.type = 0U;
        dist.id = 0U;
        dist.orientation = 25U;  // MAV_SENSOR_ROTATION_PITCH_270 (downward)
        const std::size_t n = gokay_mavlink_encode_distance_sensor(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &dist);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 5. VFR_HUD
    {
        gokay_mav_vfr_hud_t hud{};
        hud.airspeed = snap.groundspeed_mps;
        hud.groundspeed = snap.groundspeed_mps;
        hud.alt = snap.alt_m;
        hud.climb = snap.climb_mps;
        hud.heading = snap.heading_deg;
        hud.throttle = snap.throttle_pct;
        const std::size_t n = gokay_mavlink_encode_vfr_hud(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &hud);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 6. SYS_STATUS
    {
        gokay_mav_sys_status_t sys{};
        sys.voltage_mv = snap.battery_mv;
        sys.current_ca = snap.current_ca;
        sys.battery_remaining = snap.battery_remaining_pct;
        const std::size_t n = gokay_mavlink_encode_sys_status(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, &sys);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 7. STATUSTEXT carrying MissionPhase + active ModuleMode
    {
        char text[51]{};
        const auto phase_sv = to_string(snap.phase);
        const auto mode_sv = to_string(snap.module_mode);
        std::snprintf(
            text, sizeof(text), "GOKAY PHASE=%.*s MODE=%.*s",
            static_cast<int>(phase_sv.size()), phase_sv.data(),
            static_cast<int>(mode_sv.size()), mode_sv.data());
        const std::size_t n = gokay_mavlink_encode_statustext(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, 6U /* MAV_SEVERITY_INFO */, text);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    // 8. STATUSTEXT carrying active ControlAuthority (and optional 2000ms auto-resume countdown)
    {
        char text[51]{};
        const auto ctrl_sv = to_string(snap.control_authority);
        if (snap.control_authority == ControlAuthority::ExternalGcsOverride &&
            snap.override_resume_ms > 0U) {
            std::snprintf(
                text, sizeof(text), "GOKAY CTRL=%.*s RESUME_MS=%u",
                static_cast<int>(ctrl_sv.size()), ctrl_sv.data(),
                static_cast<unsigned>(snap.override_resume_ms));
        } else {
            std::snprintf(
                text, sizeof(text), "GOKAY CTRL=%.*s",
                static_cast<int>(ctrl_sv.size()), ctrl_sv.data());
        }
        const uint8_t severity =
            (snap.control_authority == ControlAuthority::ExternalGcsOverride ||
             snap.control_authority == ControlAuthority::CollisionAvoidance ||
             snap.control_authority == ControlAuthority::SafetyFailsafe)
                ? 4U /* MAV_SEVERITY_WARNING */
                : 6U /* MAV_SEVERITY_INFO */;
        const std::size_t n = gokay_mavlink_encode_statustext(
            buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, severity, text);
        if (n > 0U && broadcast_bytes(buf, n) > 0U) {
            ++frames_sent;
        }
    }

    return frames_sent;
}

bool GcsGateway::send_status_text(uint8_t severity, std::string_view text) {
    if (sock_fd_ < 0 || peers_.empty() || text.empty()) {
        return false;
    }
    char buf_txt[51]{};
    const std::size_t copy_len = std::min<std::size_t>(text.size(), 50U);
    std::memcpy(buf_txt, text.data(), copy_len);
    buf_txt[copy_len] = '\0';

    uint8_t buf[GOKAY_MAV_MAX_FRAME_LEN]{};
    const std::size_t n = gokay_mavlink_encode_statustext(
        buf, sizeof(buf), cfg_.sysid, cfg_.compid, tx_seq_++, severity, buf_txt);
    if (n == 0U) {
        return false;
    }
    return broadcast_bytes(buf, n) > 0U;
}

std::size_t GcsGateway::poll_rx(const GcsCommandHandler& handler,
                                const GcsManualControlHandler& manual_handler) {
    if (sock_fd_ < 0) {
        return 0U;
    }

    std::size_t processed = 0U;
    uint8_t rx_buf[1024]{};

    while (true) {
        sockaddr_in src{};
        socklen_t slen = sizeof(src);
        const ssize_t nread = ::recvfrom(
            sock_fd_, rx_buf, sizeof(rx_buf), 0,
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

        const PeerAddr sender{src.sin_addr.s_addr, src.sin_port};
        (void)register_peer_addr(sender.ip_net_order, sender.port_net_order);

        gokay_mavlink_msg_t msg{};
        for (ssize_t i = 0; i < nread; ++i) {
            if (gokay_mavlink_parse_byte(&parser_, rx_buf[i], &msg) == 1) {
                gokay_mav_command_long_t cmd{};
                if (gokay_mavlink_decode_command_long(&msg, &cmd) == 1) {
                    ++rx_commands_;
                    ++processed;
                    const uint8_t result = handler ? handler(cmd) : 3U;

                    gokay_mav_command_ack_t ack{};
                    ack.command = cmd.command;
                    ack.result = result;
                    ack.progress = 100U;
                    ack.target_system = msg.sysid;
                    ack.target_component = msg.compid;

                    uint8_t ack_buf[GOKAY_MAV_MAX_FRAME_LEN]{};
                    const std::size_t ack_len = gokay_mavlink_encode_command_ack(
                        ack_buf, sizeof(ack_buf), cfg_.sysid, cfg_.compid, tx_seq_++, &ack);
                    if (ack_len > 0U) {
                        (void)send_bytes_to_peer(sender, ack_buf, ack_len);
                    }
                } else {
                    gokay_mav_manual_control_t mc{};
                    if (gokay_mavlink_decode_manual_control(&msg, &mc) == 1) {
                        ++processed;
                        if (manual_handler) {
                            manual_handler(mc);
                        }
                    }
                }
            }
        }
    }

    return processed;
}

}  // namespace gokay
