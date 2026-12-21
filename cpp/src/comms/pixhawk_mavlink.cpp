#include "gokay/mavlink_bridge.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace gokay {

namespace {

constexpr double kPi = 3.14159265358979323846;

int map_baud_constant(int baudrate) noexcept {
    switch (baudrate) {
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
        case 460800:
            return B460800;
        case 921600:
#ifdef B921600
            return B921600;
#else
            return B115200;
#endif
        default:
#ifdef B921600
            return B921600;
#else
            return B115200;
#endif
    }
}

uint16_t sanitize_pwm(uint16_t pwm, const MavlinkBridgeConfig& cfg) noexcept {
    return std::clamp(pwm, cfg.actuator_pwm_locked, cfg.actuator_pwm_open);
}

}  // namespace

bool apply_mavlink_rt_hardening(int core_id, int fifo_prio) noexcept {
    bool ok = true;
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        ok = false;
    }
    if (core_id >= 0) {
        cpu_set_t set{};
        CPU_ZERO(&set);
        CPU_SET(core_id, &set);
        if (sched_setaffinity(0, sizeof(set), &set) != 0) {
            ok = false;
        }
    }
    if (fifo_prio > 0) {
        struct sched_param sp{};
        sp.sched_priority = fifo_prio;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
            ok = false;
        }
    }
    return ok;
}

PixhawkMavlinkBridge::PixhawkMavlinkBridge(MavlinkBridgeConfig cfg) : cfg_(cfg) {
    gokay_mavlink_parser_init(&parser_);
    last_actuator_pwm_ = cfg_.actuator_pwm_locked;
}

PixhawkMavlinkBridge::~PixhawkMavlinkBridge() {
    close(false);
}

void PixhawkMavlinkBridge::set_battery_callback(BatteryCallback cb) {
    battery_cb_ = std::move(cb);
}

bool PixhawkMavlinkBridge::open_serial(std::string_view device_path, int baudrate) {
    close(false);
    const std::string path_str(device_path);
    const int fd = ::open(path_str.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        last_errno_ = errno;
        return false;
    }

    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        last_errno_ = errno;
        ::close(fd);
        return false;
    }

#ifdef TIOCEXCL
    if (::ioctl(fd, TIOCEXCL) != 0 && errno != ENOTTY && errno != EINVAL) {
        last_errno_ = errno;
        ::flock(fd, LOCK_UN);
        ::close(fd);
        return false;
    }
#endif

    struct termios tio{};
    if (::tcgetattr(fd, &tio) == 0) {
        tio.c_iflag &= ~static_cast<unsigned>(IGNBRK | BRKINT | PARMRK | ISTRIP |
                                             INLCR | IGNCR | ICRNL | IXON);
        tio.c_oflag &= ~static_cast<unsigned>(OPOST);
        tio.c_lflag &= ~static_cast<unsigned>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        tio.c_cflag &= ~static_cast<unsigned>(CSIZE | PARENB);
        tio.c_cflag |= (CS8 | CREAD | CLOCAL);
        const speed_t spd = static_cast<speed_t>(map_baud_constant(baudrate));
        ::cfsetispeed(&tio, spd);
        ::cfsetospeed(&tio, spd);
        (void)::tcsetattr(fd, TCSANOW, &tio);
    }

    fd_ = fd;
    is_serial_ = true;
    uart_lock_held_ = true;
    is_udp_ = false;
    has_udp_peer_ = false;
    has_home_ref_ = false;
    has_local_ned_ = false;
    local_udp_port_ = 0U;
    last_errno_ = 0;
    return true;
}

bool PixhawkMavlinkBridge::is_safetyd_holding_uart(std::string_view shm_safety_status_name,
                                                   uint64_t now_ns,
                                                   uint64_t stale_timeout_ns) {
    if (shm_safety_status_name.empty()) {
        return false;
    }
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }

    ShmMapping mapping;
    if (!mapping.open_existing_rw(shm_safety_status_name, sizeof(ShmTripleRegion<SafetyStatus>))) {
        return false;
    }

    const auto* reg = static_cast<const ShmTripleRegion<SafetyStatus>*>(mapping.data());
    if (reg == nullptr ||
        reg->hdr.magic != GOKAY_SHM_MAGIC ||
        reg->hdr.schema_version != GOKAY_SHM_SCHEMA_VERSION ||
        reg->hdr.slot_size != sizeof(SafetyStatus) ||
        reg->hdr.channel_id != static_cast<uint32_t>(ChannelId::SafetyStatus)) {
        return false;
    }

    // Non-destructive peek of the latest published triple-buffer slot (avoids mutating ctrl_state,
    // which would steal the FRESH bit from flight_core and break repeated guard checks).
    // When FRESH is set, (ctrl_state & IDX_MASK) is guaranteed to hold the newest published slot.
    // When FRESH is clear (flight_core already swapped the latest slot into its private reader
    // index), inspect all 3 slots and pick the valid CRC-verified slot with the highest (seq, ts).
    if (gokay_atomic_load_u64_acquire(&reg->hdr.write_seq) == 0ULL) {
        return false;
    }

    SafetyStatus status{};
    bool valid = false;
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint32_t ctrl1 = gokay_atomic_load_u32_acquire(&reg->hdr.ctrl_state);
        const uint64_t seq1 = gokay_atomic_load_u64_acquire(&reg->hdr.write_seq);
        const uint32_t latest_idx = ctrl1 & GOKAY_TRIPLE_IDX_MASK;
        if (seq1 == 0ULL || latest_idx >= GOKAY_TRIPLE_SLOT_COUNT) {
            return false;
        }

        SafetyStatus best{};
        bool found = false;
        if ((ctrl1 & GOKAY_TRIPLE_FRESH_MASK) != 0U) {
            const SafetyStatus candidate = reg->slots[latest_idx];
            if (verify_slot_crc32(candidate)) {
                best = candidate;
                found = true;
            }
        } else {
            for (uint32_t i = 0U; i < GOKAY_TRIPLE_SLOT_COUNT; ++i) {
                const SafetyStatus candidate = reg->slots[i];
                if (!verify_slot_crc32(candidate)) {
                    continue;
                }
                if (!found ||
                    candidate.seq > best.seq ||
                    (candidate.seq == best.seq && candidate.timestamp_ns > best.timestamp_ns)) {
                    best = candidate;
                    found = true;
                }
            }
        }

        const uint64_t seq2 = gokay_atomic_load_u64_acquire(&reg->hdr.write_seq);
        const uint32_t ctrl2 = gokay_atomic_load_u32_acquire(&reg->hdr.ctrl_state);
        if (seq1 == seq2 && ctrl1 == ctrl2) {
            if (found) {
                status = best;
                valid = true;
            }
            break;
        }
    }
    if (!valid) {
        return false;
    }

    if (status.uart_owner_state != GOKAY_UART_OWNER_SAFETYD) {
        return false;
    }
    if (status.daemon_pid <= 1U) {
        return false;
    }
    if (::kill(static_cast<pid_t>(status.daemon_pid), 0) != 0 && errno == ESRCH) {
        return false;
    }
    const uint64_t age_ns =
        (now_ns >= status.timestamp_ns) ? (now_ns - status.timestamp_ns) : 0ULL;
    return age_ns <= stale_timeout_ns;
}

bool PixhawkMavlinkBridge::open_serial_guarded(std::string_view device_path,
                                               int baudrate,
                                               std::string_view shm_safety_status_name,
                                               uint64_t now_ns,
                                               uint64_t stale_timeout_ns) {
    if (is_safetyd_holding_uart(shm_safety_status_name, now_ns, stale_timeout_ns)) {
        last_errno_ = EBUSY;
        return false;
    }
    return open_serial(device_path, baudrate);
}

bool PixhawkMavlinkBridge::open_udp(std::string_view bind_ip,
                                    uint16_t bind_port,
                                    std::string_view peer_ip,
                                    uint16_t peer_port) {
    close(false);
    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        last_errno_ = errno;
        return false;
    }

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(bind_port);
    if (bind_ip.empty() || bind_ip == "0.0.0.0") {
        local.sin_addr.s_addr = htonl(INADDR_ANY);
    } else {
        const std::string ip_str(bind_ip);
        if (::inet_pton(AF_INET, ip_str.c_str(), &local.sin_addr) != 1) {
            last_errno_ = EINVAL;
            ::close(fd);
            return false;
        }
    }

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
        last_errno_ = errno;
        ::close(fd);
        return false;
    }

    socklen_t len = sizeof(local);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len) == 0) {
        local_udp_port_ = ntohs(local.sin_port);
    }

    fd_ = fd;
    is_serial_ = false;
    uart_lock_held_ = false;
    is_udp_ = true;
    has_udp_peer_ = false;
    last_errno_ = 0;

    if (!peer_ip.empty() && peer_port > 0U) {
        set_udp_peer(peer_ip, peer_port);
    }
    return true;
}

void PixhawkMavlinkBridge::set_udp_peer(std::string_view peer_ip, uint16_t peer_port) {
    in_addr addr{};
    const std::string ip_str(peer_ip);
    if (::inet_pton(AF_INET, ip_str.c_str(), &addr) == 1 && peer_port > 0U) {
        peer_ipv4_be_ = addr.s_addr;
        peer_port_be_ = htons(peer_port);
        has_udp_peer_ = true;
    }
}

bool PixhawkMavlinkBridge::open_shm(const BridgeShmConfig& shm_cfg,
                                    bool create_sensor_writers,
                                    bool create_battery_writer) {
    if (shm_opened_) {
        hb_writer_.close(false);
        if (owns_sensor_writers_) {
            gps_writer_.close(false);
            radar_writer_.close(false);
            motors_writer_.close(false);
            lidar_writer_.close(false);
        }
        if (owns_battery_writer_) {
            battery_writer_.close(false);
        }
        cmd_reader_.close();
        override_reader_.close();
        shm_opened_ = false;
        owns_sensor_writers_ = false;
        owns_battery_writer_ = false;
    }

    shm_cfg_ = shm_cfg;
    owns_sensor_writers_ = create_sensor_writers;
    const bool want_battery_writer = create_sensor_writers || create_battery_writer;
    owns_battery_writer_ = want_battery_writer;

    if (!hb_writer_.open(shm_cfg_.shm_mavlink_hb, ChannelId::MavlinkHeartbeat)) {
        owns_sensor_writers_ = false;
        owns_battery_writer_ = false;
        return false;
    }

    if (create_sensor_writers) {
        if (!gps_writer_.open(shm_cfg_.shm_sensor_gps, ChannelId::SensorGps) ||
            !radar_writer_.open(shm_cfg_.shm_sensor_radar, ChannelId::SensorRadar) ||
            !motors_writer_.open(shm_cfg_.shm_sensor_motors, ChannelId::SensorMotorsImu) ||
            !lidar_writer_.open(shm_cfg_.shm_sensor_lidar, ChannelId::SensorLidar)) {
            gps_writer_.close(false);
            radar_writer_.close(false);
            motors_writer_.close(false);
            lidar_writer_.close(false);
            hb_writer_.close(false);
            owns_sensor_writers_ = false;
            owns_battery_writer_ = false;
            return false;
        }
    }

    if (want_battery_writer) {
        if (!battery_writer_.open(shm_cfg_.shm_battery_status, ChannelId::BatteryStatus)) {
            if (create_sensor_writers) {
                gps_writer_.close(false);
                radar_writer_.close(false);
                motors_writer_.close(false);
                lidar_writer_.close(false);
            }
            hb_writer_.close(false);
            owns_sensor_writers_ = false;
            owns_battery_writer_ = false;
            return false;
        }
    }

    // Readers are best-effort (producers may start after mavlink_bridge)
    (void)cmd_reader_.open(shm_cfg_.shm_final_cmd, ChannelId::FinalFlightCmd, 16U);
    (void)override_reader_.open(shm_cfg_.shm_emg_override, ChannelId::EmergencyOverride, 8U);

    shm_opened_ = true;
    publish_heartbeat_shm(monotonic_now_ns());
    return true;
}

void PixhawkMavlinkBridge::close(bool unlink_owned_shm) noexcept {
    if (fd_ >= 0) {
        if (is_serial_) {
#ifdef TIOCNXCL
            (void)::ioctl(fd_, TIOCNXCL);
#endif
            (void)::flock(fd_, LOCK_UN);
        }
        ::close(fd_);
        fd_ = -1;
    }
    is_serial_ = false;
    uart_lock_held_ = false;
    is_udp_ = false;
    has_udp_peer_ = false;
    has_home_ref_ = false;
    has_local_ned_ = false;
    local_udp_port_ = 0U;

    if (shm_opened_) {
        hb_writer_.close(unlink_owned_shm);
        if (owns_sensor_writers_) {
            gps_writer_.close(unlink_owned_shm);
            radar_writer_.close(unlink_owned_shm);
            motors_writer_.close(unlink_owned_shm);
            lidar_writer_.close(unlink_owned_shm);
        }
        if (owns_battery_writer_) {
            battery_writer_.close(unlink_owned_shm);
        }
        cmd_reader_.close();
        override_reader_.close();
        shm_opened_ = false;
        owns_sensor_writers_ = false;
        owns_battery_writer_ = false;
    }
}

int PixhawkMavlinkBridge::write_transport(const uint8_t* data, std::size_t len) noexcept {
    if (fd_ < 0 || data == nullptr || len == 0U) {
        return -1;
    }

    if (is_udp_) {
        if (!has_udp_peer_) {
            return -1;
        }
        sockaddr_in peer{};
        peer.sin_family = AF_INET;
        peer.sin_addr.s_addr = peer_ipv4_be_;
        peer.sin_port = peer_port_be_;
        const ssize_t sent = ::sendto(
            fd_, data, len, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&peer), sizeof(peer));
        if (sent < 0) {
            last_errno_ = errno;
            return -1;
        }
        ++tx_seq_;
        return static_cast<int>(sent);
    }

    std::size_t written = 0U;
    for (uint32_t attempt = 0U; attempt < 16U && written < len; ++attempt) {
        const ssize_t n = ::write(fd_, data + written, len - written);
        if (n > 0) {
            written += static_cast<std::size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd{fd_, POLLOUT, 0};
            if (::poll(&pfd, 1, 1) <= 0) {
                break;
            }
        } else {
            last_errno_ = errno;
            return -1;
        }
    }
    if (written == len) {
        ++tx_seq_;
        return static_cast<int>(written);
    }
    return -1;
}

std::size_t PixhawkMavlinkBridge::poll_telemetry(uint64_t now_ns, std::size_t max_packets) {
    if (fd_ < 0 || max_packets == 0U) {
        return 0U;
    }
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }

    std::size_t processed = 0U;
    uint8_t buf[512];

    for (std::size_t round = 0U; round < max_packets; ++round) {
        struct pollfd pfd{fd_, POLLIN, 0};
        if (::poll(&pfd, 1, 0) <= 0 || (pfd.revents & POLLIN) == 0) {
            break;
        }

        ssize_t n = 0;
        if (is_udp_) {
            sockaddr_in src{};
            socklen_t src_len = sizeof(src);
            n = ::recvfrom(
                fd_, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&src), &src_len);
            if (n > 0 && !has_udp_peer_ && src.sin_port != 0U) {
                peer_ipv4_be_ = src.sin_addr.s_addr;
                peer_port_be_ = src.sin_port;
                has_udp_peer_ = true;
            }
        } else {
            n = ::read(fd_, buf, sizeof(buf));
        }

        if (n <= 0) {
            break;
        }

        for (ssize_t i = 0; i < n && processed < max_packets; ++i) {
            gokay_mavlink_msg_t msg{};
            if (gokay_mavlink_parse_byte(&parser_, buf[i], &msg) != 0) {
                ++rx_packets_;
                ++processed;
                handle_decoded_message(msg, now_ns);
            }
        }
    }

    if (last_pixhawk_hb_ns_ > 0ULL && now_ns > last_pixhawk_hb_ns_ &&
        (now_ns - last_pixhawk_hb_ns_) > cfg_.heartbeat_timeout_ns) {
        pixhawk_connected_ = false;
    }

    if (shm_opened_) {
        publish_heartbeat_shm(now_ns);
    }

    return processed;
}

void PixhawkMavlinkBridge::handle_decoded_message(const gokay_mavlink_msg_t& msg, uint64_t now_ns) {
    switch (msg.msgid) {
        case GOKAY_MAVLINK_MSG_ID_HEARTBEAT: {
            gokay_mav_heartbeat_t hb{};
            if (gokay_mavlink_decode_heartbeat(&msg, &hb) != 0 &&
                hb.type != GOKAY_MAV_TYPE_GCS &&
                hb.autopilot != GOKAY_MAV_AUTOPILOT_INVALID) {
                pixhawk_connected_ = true;
                last_pixhawk_hb_ns_ = now_ns;
                autopilot_armed_ = (hb.base_mode & GOKAY_MAV_MODE_FLAG_ARMED) != 0U;
                autopilot_custom_mode_ = hb.custom_mode;
                if (emergency_loiter_active_ && hb.custom_mode == GOKAY_COPTER_MODE_LOITER) {
                    emergency_loiter_confirmed_ = true;
                    emergency_loiter_pending_ = false;
                }
                if (pending_cmd_.active &&
                    pending_cmd_.has_expected_custom_mode &&
                    hb.custom_mode == pending_cmd_.expected_custom_mode) {
                    pending_cmd_.active = false;
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_COMMAND_ACK: {
            gokay_mav_command_ack_t ack{};
            if (gokay_mavlink_decode_command_ack(&msg, &ack) != 0) {
                last_command_ack_.valid = true;
                last_command_ack_.command = ack.command;
                last_command_ack_.result = ack.result;
                last_command_ack_.progress = ack.progress;
                last_command_ack_.result_param2 = ack.result_param2;
                last_command_ack_.timestamp_ns = now_ns;
                ++last_command_ack_.ack_count;
                handle_command_ack(ack, now_ns);
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_TIMESYNC: {
            gokay_mav_timesync_t ts{};
            if (gokay_mavlink_decode_timesync(&msg, &ts) != 0) {
                if (ts.tc1 != 0 && ts.ts1 > 0) {
                    const int64_t now_i = static_cast<int64_t>(monotonic_now_ns());
                    if (now_i >= ts.ts1) {
                        const double rtt_ms = static_cast<double>(now_i - ts.ts1) / 1e6;
                        last_rtt_ms_ = rtt_ms;
                        rtt_samples_ms_[rtt_write_idx_] = rtt_ms;
                        rtt_write_idx_ = (rtt_write_idx_ + 1U) % kRttCap;
                        if (rtt_count_ < kRttCap) {
                            ++rtt_count_;
                        }
                    }
                } else if (ts.tc1 == 0 && ts.ts1 > 0) {
                    uint8_t reply[GOKAY_MAV_MAX_FRAME_LEN];
                    const std::size_t flen = gokay_mavlink_encode_timesync(
                        reply, sizeof(reply), cfg_.sysid, cfg_.compid, wire_seq_++,
                        static_cast<int64_t>(monotonic_now_ns()), ts.ts1);
                    if (flen > 0U) {
                        (void)write_transport(reply, flen);
                    }
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_RC_CHANNELS: {
            if (gokay_mavlink_decode_rc_channels(&msg, &last_rc_) != 0) {
                rc_valid_ = true;
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_GPS_RAW_INT: {
            gokay_mav_gps_raw_t gps{};
            if (gokay_mavlink_decode_gps_raw_int(&msg, &gps) != 0) {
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
                last_gps_slot_.seq = ++gps_seq_;
                last_gps_slot_.timestamp_ns = now_ns;
                if (!has_local_ned_) {
                    last_gps_slot_.north_mm = static_cast<int64_t>(std::llround(north_m * 1000.0));
                    last_gps_slot_.east_mm = static_cast<int64_t>(std::llround(east_m * 1000.0));
                    last_gps_slot_.down_mm = static_cast<int32_t>(std::llround(down_m * 1000.0));
                }
                last_gps_slot_.lat_1e7 = gps.lat_1e7;
                last_gps_slot_.lon_1e7 = gps.lon_1e7;
                last_gps_slot_.alt_msl_mm = gps.alt_mm;
                last_gps_slot_.hdop_cm = gps.eph;
                last_gps_slot_.fix_type = gps.fix_type;
                last_gps_slot_.satellites_visible = gps.satellites_visible;
                last_gps_slot_.valid = (gps.fix_type >= 2U) ? 1U : 0U;
                stamp_slot_crc32(last_gps_slot_);
                if (shm_opened_ && gps_writer_.is_open()) {
                    (void)gps_writer_.publish(last_gps_slot_);
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
            gokay_mav_local_pos_ned_t ned{};
            if (gokay_mavlink_decode_local_pos_ned(&msg, &ned) != 0) {
                last_gps_slot_.seq = ++gps_seq_;
                last_gps_slot_.timestamp_ns = now_ns;
                last_gps_slot_.north_mm = static_cast<int64_t>(std::llround(ned.x * 1000.0));
                last_gps_slot_.east_mm = static_cast<int64_t>(std::llround(ned.y * 1000.0));
                last_gps_slot_.down_mm = static_cast<int32_t>(std::llround(ned.z * 1000.0));
                has_local_ned_ = true;
                last_gps_slot_.valid = 1U;
                stamp_slot_crc32(last_gps_slot_);
                if (shm_opened_ && gps_writer_.is_open()) {
                    (void)gps_writer_.publish(last_gps_slot_);
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_DISTANCE_SENSOR: {
            gokay_mav_distance_sensor_t ds{};
            if (gokay_mavlink_decode_distance_sensor(&msg, &ds) != 0) {
                const int32_t dist_mm = static_cast<int32_t>(ds.current_distance_cm) * 10;
                if (ds.orientation == 25U) {
                    last_radar_slot_.seq = ++radar_seq_;
                    last_radar_slot_.timestamp_ns = now_ns;
                    last_radar_slot_.surface_dist_mm = dist_mm;
                    last_radar_slot_.vertical_vel_mmps = 0;
                    last_radar_slot_.signal_quality_pct =
                        ds.signal_quality > 0U ? ds.signal_quality : 95U;
                    last_radar_slot_.sensor_kind = GOKAY_SENSOR_KIND_MAV_DIST;
                    last_radar_slot_.valid =
                        (ds.current_distance_cm >= ds.min_distance_cm &&
                         ds.current_distance_cm <= ds.max_distance_cm)
                            ? 1U
                            : 0U;
                    stamp_slot_crc32(last_radar_slot_);
                    if (shm_opened_ && radar_writer_.is_open()) {
                        (void)radar_writer_.publish(last_radar_slot_);
                    }
                } else {
                    last_lidar_slot_.seq = ++lidar_seq_;
                    last_lidar_slot_.timestamp_ns = now_ns;
                    last_lidar_slot_.min_dist_mm = dist_mm;
                    last_lidar_slot_.obs_x_mm = dist_mm;
                    last_lidar_slot_.obs_y_mm = 0;
                    last_lidar_slot_.obs_z_mm = 0;
                    last_lidar_slot_.points_count = 1U;
                    last_lidar_slot_.valid = 1U;
                    stamp_slot_crc32(last_lidar_slot_);
                    if (shm_opened_ && lidar_writer_.is_open()) {
                        (void)lidar_writer_.publish(last_lidar_slot_);
                    }
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_OBSTACLE_DISTANCE: {
            gokay_mav_obstacle_distance_t obs{};
            if (gokay_mavlink_decode_obstacle_distance(&msg, &obs) != 0) {
                last_obstacle_ = obs;
                obstacle_valid_ = true;

                const double step_deg =
                    (obs.increment_f > 0.0f) ? static_cast<double>(obs.increment_f)
                    : (obs.increment > 0U)   ? static_cast<double>(obs.increment)
                                             : 5.0;

                uint16_t min_cm = 65535U;
                std::size_t best_idx = 0U;
                uint16_t valid_pts = 0U;
                for (std::size_t i = 0U; i < 72U; ++i) {
                    const uint16_t d = obs.distances[i];
                    if (d > 0U && d < 65535U &&
                        d >= obs.min_distance_cm &&
                        (obs.max_distance_cm == 0U || d <= obs.max_distance_cm)) {
                        ++valid_pts;
                        if (d < min_cm) {
                            min_cm = d;
                            best_idx = i;
                        }
                    }
                }

                last_lidar_slot_.seq = ++lidar_seq_;
                last_lidar_slot_.timestamp_ns = now_ns;
                last_lidar_slot_.points_count = valid_pts;
                if (valid_pts > 0U && min_cm < 65535U) {
                    const int32_t dist_mm = static_cast<int32_t>(min_cm) * 10;
                    const double theta_deg =
                        static_cast<double>(obs.angle_offset) + static_cast<double>(best_idx) * step_deg;
                    const double theta_rad = theta_deg * (kPi / 180.0);
                    last_lidar_slot_.min_dist_mm = dist_mm;
                    last_lidar_slot_.obs_x_mm =
                        static_cast<int32_t>(std::llround(static_cast<double>(dist_mm) * std::cos(theta_rad)));
                    last_lidar_slot_.obs_y_mm =
                        static_cast<int32_t>(std::llround(static_cast<double>(dist_mm) * std::sin(theta_rad)));
                    last_lidar_slot_.obs_z_mm = 0;
                    last_lidar_slot_.valid = 1U;
                } else {
                    last_lidar_slot_.min_dist_mm = 99999;
                    last_lidar_slot_.obs_x_mm = 99999;
                    last_lidar_slot_.obs_y_mm = 0;
                    last_lidar_slot_.obs_z_mm = 0;
                    last_lidar_slot_.valid = 0U;
                }
                stamp_slot_crc32(last_lidar_slot_);
                if (shm_opened_ && lidar_writer_.is_open()) {
                    (void)lidar_writer_.publish(last_lidar_slot_);
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_ATTITUDE: {
            gokay_mav_attitude_t att{};
            if (gokay_mavlink_decode_attitude(&msg, &att) != 0) {
                roll_cdeg_ = static_cast<int16_t>(std::llround(att.roll * (180.0 / kPi) * 100.0));
                pitch_cdeg_ = static_cast<int16_t>(std::llround(att.pitch * (180.0 / kPi) * 100.0));
                double yaw_deg = att.yaw * (180.0 / kPi);
                yaw_deg = std::fmod(yaw_deg, 360.0);
                if (yaw_deg < 0.0) {
                    yaw_deg += 360.0;
                }
                yaw_cdeg_ = static_cast<uint16_t>(std::llround(yaw_deg * 100.0));
                last_motor_slot_.seq = ++motors_seq_;
                last_motor_slot_.timestamp_ns = now_ns;
                last_motor_slot_.roll_cdeg = roll_cdeg_;
                last_motor_slot_.pitch_cdeg = pitch_cdeg_;
                last_motor_slot_.yaw_cdeg = yaw_cdeg_;
                last_motor_slot_.motor_count = static_cast<uint8_t>(config::kDefaultMotorCount);
                last_motor_slot_.armed = autopilot_armed_ ? 1U : 0U;
                last_motor_slot_.mav_mode = static_cast<uint8_t>(autopilot_custom_mode_ & 0xFFU);
                last_motor_slot_.valid = 1U;
                stamp_slot_crc32(last_motor_slot_);
                if (shm_opened_ && motors_writer_.is_open()) {
                    (void)motors_writer_.publish(last_motor_slot_);
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_VFR_HUD: {
            gokay_mav_vfr_hud_t hud{};
            if (gokay_mavlink_decode_vfr_hud(&msg, &hud) != 0) {
                throttle_cpct_ = static_cast<uint16_t>(std::min<uint32_t>(10000U, hud.throttle * 100U));
                last_motor_slot_.throttle_cpct = throttle_cpct_;
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4: {
            gokay_mav_esc_telemetry_t esc{};
            if (gokay_mavlink_decode_esc_telemetry(&msg, &esc) != 0) {
                esc_rpm_.fill(0U);
                esc_current_ca_.fill(0);
                for (std::size_t i = 0U; i < config::kDefaultMotorCount && i < 4U; ++i) {
                    esc_rpm_[i] = esc.rpm[i];
                    esc_current_ca_[i] = static_cast<int16_t>(
                        std::min<uint16_t>(esc.current_ca[i], 32767U));
                    last_motor_slot_.rpm[i] = esc_rpm_[i];
                    last_motor_slot_.current_ca[i] = esc_current_ca_[i];
                }
                for (std::size_t i = config::kDefaultMotorCount; i < GOKAY_MAX_ESC_CHANNELS; ++i) {
                    last_motor_slot_.rpm[i] = 0U;
                    last_motor_slot_.current_ca[i] = 0;
                }
                last_motor_slot_.seq = ++motors_seq_;
                last_motor_slot_.timestamp_ns = now_ns;
                last_motor_slot_.motor_count = static_cast<uint8_t>(config::kDefaultMotorCount);
                last_motor_slot_.throttle_cpct = throttle_cpct_;
                last_motor_slot_.roll_cdeg = roll_cdeg_;
                last_motor_slot_.pitch_cdeg = pitch_cdeg_;
                last_motor_slot_.yaw_cdeg = yaw_cdeg_;
                last_motor_slot_.armed = autopilot_armed_ ? 1U : 0U;
                last_motor_slot_.mav_mode = static_cast<uint8_t>(autopilot_custom_mode_ & 0xFFU);
                last_motor_slot_.valid = 1U;
                stamp_slot_crc32(last_motor_slot_);
                if (shm_opened_ && motors_writer_.is_open()) {
                    (void)motors_writer_.publish(last_motor_slot_);
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_SYS_STATUS: {
            gokay_mav_sys_status_t sys{};
            if (gokay_mavlink_decode_sys_status(&msg, &sys) != 0) {
                bool any_valid = false;
                if (sys.voltage_mv > 0U && sys.voltage_mv < 65535U) {
                    last_battery_.voltage_v = static_cast<float>(sys.voltage_mv) / 1000.0f;
                    any_valid = true;
                }
                if (sys.current_ca >= 0) {
                    last_battery_.current_a = static_cast<float>(sys.current_ca) / 100.0f;
                    any_valid = true;
                }
                if (sys.battery_remaining >= 0) {
                    last_battery_.remaining_pct = static_cast<float>(sys.battery_remaining);
                    any_valid = true;
                }
                if (any_valid) {
                    last_battery_.valid = true;
                    const uint64_t ts = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
                    last_battery_.timestamp_ns = std::max(last_battery_.timestamp_ns, ts);
                    publish_battery_shm(ts);
                    if (battery_cb_) {
                        battery_cb_(last_battery_);
                    }
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_BATTERY_STATUS: {
            gokay_mav_battery_status_t batt{};
            if (gokay_mavlink_decode_battery_status(&msg, &batt) != 0) {
                bool any_valid = false;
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
                    last_battery_.voltage_v = static_cast<float>(total_mv) / 1000.0f;
                    any_valid = true;
                }
                if (batt.current_battery_ca >= 0) {
                    last_battery_.current_a = static_cast<float>(batt.current_battery_ca) / 100.0f;
                    any_valid = true;
                }
                if (batt.battery_remaining >= 0) {
                    last_battery_.remaining_pct = static_cast<float>(batt.battery_remaining);
                    any_valid = true;
                }
                if (batt.temperature_cdeg != INT16_MAX) {
                    last_battery_.pdb_temp_c = static_cast<float>(batt.temperature_cdeg) / 100.0f;
                    any_valid = true;
                }
                if (any_valid) {
                    last_battery_.valid = true;
                    const uint64_t ts = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
                    last_battery_.timestamp_ns = std::max(last_battery_.timestamp_ns, ts);
                    publish_battery_shm(ts);
                    if (battery_cb_) {
                        battery_cb_(last_battery_);
                    }
                }
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW: {
            gokay_mav_optical_flow_t fl{};
            if (gokay_mavlink_decode_optical_flow(&msg, &fl) != 0) {
                const bool ok = std::isfinite(fl.flow_comp_m_x) &&
                                std::isfinite(fl.flow_comp_m_y) &&
                                std::isfinite(fl.ground_distance) &&
                                fl.ground_distance > 0.0f;
                last_flow_.valid = ok;
                last_flow_.flow_comp_m_x = ok ? fl.flow_comp_m_x : 0.0f;
                last_flow_.flow_comp_m_y = ok ? fl.flow_comp_m_y : 0.0f;
                last_flow_.ground_distance_m =
                    (std::isfinite(fl.ground_distance) && fl.ground_distance > 0.0f)
                        ? fl.ground_distance
                        : 0.0f;
                last_flow_.quality = fl.quality;
                last_flow_.timestamp_ns = now_ns;
            }
            break;
        }

        case GOKAY_MAVLINK_MSG_ID_OPTICAL_FLOW_RAD: {
            gokay_mav_optical_flow_rad_t fl{};
            if (gokay_mavlink_decode_optical_flow_rad(&msg, &fl) != 0) {
                const bool inputs_ok =
                    (fl.integration_time_us > 0U) &&
                    std::isfinite(fl.distance_m) && (fl.distance_m > 0.0f) &&
                    std::isfinite(fl.integrated_x) && std::isfinite(fl.integrated_y) &&
                    std::isfinite(fl.integrated_xgyro) && std::isfinite(fl.integrated_ygyro);
                if (inputs_ok) {
                    const double dt_s = static_cast<double>(fl.integration_time_us) * 1e-6;
                    const double rate_x =
                        (static_cast<double>(fl.integrated_x) -
                         static_cast<double>(fl.integrated_xgyro)) / dt_s;
                    const double rate_y =
                        (static_cast<double>(fl.integrated_y) -
                         static_cast<double>(fl.integrated_ygyro)) / dt_s;
                    last_flow_.flow_comp_m_x =
                        static_cast<float>(rate_x * static_cast<double>(fl.distance_m));
                    last_flow_.flow_comp_m_y =
                        static_cast<float>(rate_y * static_cast<double>(fl.distance_m));
                    last_flow_.ground_distance_m = fl.distance_m;
                    last_flow_.quality = fl.quality;
                    last_flow_.valid = true;
                } else {
                    // Missing integration_time_us or distance_m <= 0: never fabricate velocities.
                    last_flow_.valid = false;
                    last_flow_.flow_comp_m_x = 0.0f;
                    last_flow_.flow_comp_m_y = 0.0f;
                    last_flow_.ground_distance_m =
                        (std::isfinite(fl.distance_m) && fl.distance_m > 0.0f) ? fl.distance_m : 0.0f;
                    last_flow_.quality = fl.quality;
                }
                last_flow_.timestamp_ns = now_ns;
            }
            break;
        }

        default:
            break;
    }
}

void PixhawkMavlinkBridge::handle_command_ack(const gokay_mav_command_ack_t& ack,
                                              uint64_t now_ns) noexcept {
    if (emergency_loiter_active_ && ack.command == GOKAY_MAV_CMD_DO_SET_MODE) {
        emergency_loiter_last_ack_result_ = ack.result;
        if (ack.result == GOKAY_MAV_RESULT_ACCEPTED) {
            emergency_loiter_acked_ = true;
            emergency_loiter_rejected_ = false;
            emergency_loiter_pending_ = false;
        } else {
            emergency_loiter_rejected_ = true;
        }
    }

    if (pending_cmd_.active && ack.command == pending_cmd_.command) {
        pending_cmd_.last_ack_result = ack.result;
        pending_cmd_.last_ack_ns = now_ns;
        if (ack.result == GOKAY_MAV_RESULT_ACCEPTED) {
            pending_cmd_.acked = true;
            pending_cmd_.rejected = false;
            pending_cmd_.active = false;
        } else {
            pending_cmd_.rejected = true;
        }
    }
}

bool PixhawkMavlinkBridge::send_do_set_mode_raw(uint32_t custom_mode, uint8_t confirmation) {
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_do_set_mode(frame,
                                                           sizeof(frame),
                                                           cfg_.sysid,
                                                           cfg_.compid,
                                                           wire_seq_++,
                                                           cfg_.target_sysid,
                                                           cfg_.target_compid,
                                                           confirmation,
                                                           custom_mode);
    return n > 0U && write_transport(frame, n) > 0;
}

void PixhawkMavlinkBridge::reset_emergency_loiter_state() noexcept {
    emergency_loiter_active_ = false;
    emergency_loiter_pending_ = false;
    emergency_loiter_acked_ = false;
    emergency_loiter_confirmed_ = false;
    emergency_loiter_rejected_ = false;
    emergency_loiter_attempts_ = 0U;
    emergency_loiter_last_ack_result_ = 0U;
    emergency_loiter_last_tx_ns_ = 0ULL;
}

void PixhawkMavlinkBridge::trigger_or_retry_emergency_loiter(uint64_t now_ns) {
    const uint8_t max_attempts = (cfg_.command_max_attempts > 0U) ? cfg_.command_max_attempts : 5U;
    const uint64_t retry_ns =
        (cfg_.command_retry_interval_ns > 0ULL) ? cfg_.command_retry_interval_ns : 200'000'000ULL;

    if (!emergency_loiter_active_) {
        emergency_loiter_active_ = true;
        emergency_loiter_acked_ = false;
        emergency_loiter_rejected_ = false;
        emergency_loiter_last_ack_result_ = 0U;
        emergency_loiter_confirmed_ =
            (pixhawk_connected_ && autopilot_custom_mode_ == GOKAY_COPTER_MODE_LOITER);
        emergency_loiter_attempts_ = 0U;
        emergency_loiter_last_tx_ns_ = 0ULL;
        emergency_loiter_pending_ = !emergency_loiter_confirmed_;

        if (send_do_set_mode_raw(GOKAY_COPTER_MODE_LOITER, 0U)) {
            emergency_loiter_attempts_ = 1U;
            emergency_loiter_last_tx_ns_ = now_ns;
            if (emergency_loiter_attempts_ >= max_attempts) {
                emergency_loiter_pending_ = false;
            }
        }
        return;
    }

    if (pixhawk_connected_ && autopilot_custom_mode_ == GOKAY_COPTER_MODE_LOITER) {
        emergency_loiter_confirmed_ = true;
        emergency_loiter_pending_ = false;
        return;
    }

    if (!emergency_loiter_pending_ || emergency_loiter_acked_ || emergency_loiter_confirmed_) {
        emergency_loiter_pending_ = false;
        return;
    }

    if (emergency_loiter_attempts_ >= max_attempts) {
        emergency_loiter_pending_ = false;
        return;
    }

    if (emergency_loiter_attempts_ == 0U ||
        (now_ns >= emergency_loiter_last_tx_ns_ &&
         (now_ns - emergency_loiter_last_tx_ns_) >= retry_ns)) {
        const uint8_t confirmation = emergency_loiter_attempts_;
        if (send_do_set_mode_raw(GOKAY_COPTER_MODE_LOITER, confirmation)) {
            ++emergency_loiter_attempts_;
            emergency_loiter_last_tx_ns_ = now_ns;
            if (emergency_loiter_attempts_ >= max_attempts) {
                emergency_loiter_pending_ = false;
            }
        }
    }
}

void PixhawkMavlinkBridge::service_pending_command_retry(uint64_t now_ns) {
    if (!pending_cmd_.active || pending_cmd_.acked) {
        pending_cmd_.active = false;
        return;
    }

    if (pending_cmd_.has_expected_custom_mode &&
        pixhawk_connected_ &&
        autopilot_custom_mode_ == pending_cmd_.expected_custom_mode) {
        pending_cmd_.active = false;
        return;
    }

    const uint8_t max_attempts = (cfg_.command_max_attempts > 0U) ? cfg_.command_max_attempts : 5U;
    const uint64_t retry_ns =
        (cfg_.command_retry_interval_ns > 0ULL) ? cfg_.command_retry_interval_ns : 200'000'000ULL;

    if (pending_cmd_.attempts >= max_attempts) {
        pending_cmd_.active = false;
        return;
    }

    if (now_ns >= pending_cmd_.last_tx_ns && (now_ns - pending_cmd_.last_tx_ns) >= retry_ns) {
        const uint8_t confirmation = pending_cmd_.attempts;
        uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
        const std::size_t n = gokay_mavlink_encode_command_long(frame,
                                                                sizeof(frame),
                                                                cfg_.sysid,
                                                                cfg_.compid,
                                                                wire_seq_++,
                                                                cfg_.target_sysid,
                                                                cfg_.target_compid,
                                                                pending_cmd_.command,
                                                                confirmation,
                                                                pending_cmd_.p1,
                                                                pending_cmd_.p2,
                                                                pending_cmd_.p3,
                                                                pending_cmd_.p4,
                                                                pending_cmd_.p5,
                                                                pending_cmd_.p6,
                                                                pending_cmd_.p7);
        if (n > 0U && write_transport(frame, n) > 0) {
            ++pending_cmd_.attempts;
            pending_cmd_.last_tx_ns = now_ns;
            if (pending_cmd_.attempts >= max_attempts) {
                pending_cmd_.active = false;
            }
        }
    }
}

void PixhawkMavlinkBridge::step(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    if (!shm_opened_) {
        if (emergency_loiter_active_) {
            trigger_or_retry_emergency_loiter(now_ns);
        } else {
            service_pending_command_retry(now_ns);
        }
        return;
    }

    // Lazily attach readers if producers started after bridge init
    if (!override_reader_.is_open()) {
        (void)override_reader_.open(shm_cfg_.shm_emg_override, ChannelId::EmergencyOverride, 8U);
    }
    if (!cmd_reader_.is_open()) {
        (void)cmd_reader_.open(shm_cfg_.shm_final_cmd, ChannelId::FinalFlightCmd, 16U);
    }

    // 1. Highest priority: 0x04 SHM_EMERGENCY_OVERRIDE from gokay_safetyd
    bool got_override = false;
    EmergencyOverride ovrd{};
    for (int i = 0; i < 8; ++i) {
        EmergencyOverride next{};
        if (override_reader_.pop(next, 0ULL, now_ns, false) == ShmReadStatus::Ok) {
            ovrd = next;
            got_override = true;
        } else {
            break;
        }
    }
    if (got_override && ovrd.override_active != 0U) {
        emergency_override_active_ = true;
        pending_cmd_.active = false;
        (void)send_velocity_body_ned(
            static_cast<uint32_t>(now_ns / 1'000'000ULL), 0.0f, 0.0f, 0.0f, 0.0f);
        if (ovrd.payload_lock_cmd != 0U) {
            (void)send_actuator_pwm_if_changed(cfg_.actuator_pwm_locked);
        }
        trigger_or_retry_emergency_loiter(now_ns);
        publish_heartbeat_shm(now_ns);
        return;
    }
    if (!got_override && emergency_override_active_) {
        // Keep hold until fresh non-emergency command stream confirms recovery
    }

    // 2. Drain 0x03 SHM_FINAL_FLIGHT_CMD ring to most recent valid command
    bool got_cmd = false;
    FlightCommand cmd{};
    for (int i = 0; i < 16; ++i) {
        FlightCommand next{};
        const ShmReadStatus st = cmd_reader_.pop(next, cfg_.cmd_timeout_ns, now_ns, false);
        if (st == ShmReadStatus::Ok) {
            cmd = next;
            got_cmd = true;
        } else {
            break;
        }
    }

    if (got_cmd) {
        seen_cmd_ever_ = true;
        last_cmd_rx_ns_ = now_ns;
        const bool is_cmd_emg =
            (cmd.watchdog_tripped != 0U || cmd.mission_phase == GOKAY_PHASE_EMERGENCY_HOLD);
        if (is_cmd_emg) {
            self_failsafe_active_ = true;
            pending_cmd_.active = false;
            (void)send_velocity_body_ned(
                static_cast<uint32_t>(now_ns / 1'000'000ULL), 0.0f, 0.0f, 0.0f, 0.0f);
            (void)send_actuator_pwm_if_changed(cfg_.actuator_pwm_locked);
            trigger_or_retry_emergency_loiter(now_ns);
        } else {
            self_failsafe_active_ = false;
            emergency_override_active_ = false;
            reset_emergency_loiter_state();
            (void)send_velocity_body_ned(static_cast<uint32_t>(now_ns / 1'000'000ULL),
                                         cmd.vx_mps,
                                         cmd.vy_mps,
                                         cmd.vz_mps,
                                         cmd.yaw_rate_dps);
            const uint16_t pwm =
                (cmd.payload_act_approved != 0U) ? cfg_.actuator_pwm_open : cfg_.actuator_pwm_locked;
            (void)send_actuator_pwm_if_changed(pwm);
            service_pending_command_retry(now_ns);
        }
    } else if (seen_cmd_ever_ && now_ns > last_cmd_rx_ns_ &&
               (now_ns - last_cmd_rx_ns_) > cfg_.cmd_timeout_ns) {
        // 3. Autonomous 200 ms self-failsafe when 0x03 stops arriving
        self_failsafe_active_ = true;
        pending_cmd_.active = false;
        (void)send_velocity_body_ned(
            static_cast<uint32_t>(now_ns / 1'000'000ULL), 0.0f, 0.0f, 0.0f, 0.0f);
        (void)send_actuator_pwm_if_changed(cfg_.actuator_pwm_locked);
        trigger_or_retry_emergency_loiter(now_ns);
    } else if (emergency_override_active_ || self_failsafe_active_) {
        trigger_or_retry_emergency_loiter(now_ns);
    } else {
        service_pending_command_retry(now_ns);
    }

    publish_heartbeat_shm(now_ns);
}

void PixhawkMavlinkBridge::publish_heartbeat_shm(uint64_t now_ns) {
    if (!hb_writer_.is_open()) {
        return;
    }
    MavlinkHeartbeat hb{};
    hb.seq = ++hb_shm_seq_;
    hb.timestamp_ns = now_ns;
    hb.last_pixhawk_hb_ns = last_pixhawk_hb_ns_;
    hb.mavlink_pid = static_cast<uint32_t>(::getpid());
    hb.tx_seq = static_cast<uint32_t>(tx_seq_);
    hb.rx_packet_count = static_cast<uint32_t>(rx_packets_);
    hb.autopilot_custom_mode = static_cast<uint16_t>(autopilot_custom_mode_ & 0xFFFFU);
    hb.pixhawk_connected = pixhawk_connected_ ? 1U : 0U;
    hb.autopilot_armed = autopilot_armed_ ? 1U : 0U;
    hb.uart_lock_held = uart_lock_held_ ? 1U : 0U;
    hb.self_failsafe_active = (self_failsafe_active_ || emergency_override_active_) ? 1U : 0U;
    stamp_slot_crc32(hb);
    (void)hb_writer_.publish(hb);
}

void PixhawkMavlinkBridge::publish_battery_shm(uint64_t now_ns) {
    BatteryStatus slot{};
    slot.seq = ++battery_seq_;
    slot.timestamp_ns = now_ns;
    slot.hw_timestamp_ns = last_battery_.timestamp_ns;
    if (std::isfinite(last_battery_.voltage_v) && last_battery_.voltage_v > 0.0f) {
        const long long mv = std::llround(static_cast<double>(last_battery_.voltage_v) * 1000.0);
        slot.voltage_mv = static_cast<uint32_t>(std::clamp<long long>(mv, 0LL, 1000000LL));
    }
    if (std::isfinite(last_battery_.current_a)) {
        const long long ma = std::llround(static_cast<double>(last_battery_.current_a) * 1000.0);
        slot.current_ma = static_cast<int32_t>(std::clamp<long long>(ma, -1000000LL, 1000000LL));
    }
    if (std::isfinite(last_battery_.pdb_temp_c)) {
        const long long cdeg = std::llround(static_cast<double>(last_battery_.pdb_temp_c) * 100.0);
        slot.pdb_temp_cdeg = static_cast<int16_t>(std::clamp<long long>(cdeg, -32768LL, 32767LL));
    }
    if (std::isfinite(last_battery_.remaining_pct) &&
        last_battery_.remaining_pct >= 0.0f &&
        last_battery_.remaining_pct <= 100.0f) {
        slot.remaining_pct = static_cast<uint8_t>(std::llround(last_battery_.remaining_pct));
    } else {
        slot.remaining_pct = 255U;
    }
    slot.cells_count = static_cast<uint8_t>(config::kBatteryCellCount);
    slot.valid = (last_battery_.valid && slot.voltage_mv > 0U) ? 1U : 0U;
    slot.source_is_simulated = is_udp_ ? 1U : 0U;
    stamp_slot_crc32(slot);
    last_battery_slot_ = slot;
    if (shm_opened_ && battery_writer_.is_open()) {
        (void)battery_writer_.publish(last_battery_slot_);
    }
}

bool PixhawkMavlinkBridge::send_heartbeat(uint64_t /*now_ns*/) {
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_heartbeat(frame,
                                                         sizeof(frame),
                                                         cfg_.sysid,
                                                         cfg_.compid,
                                                         wire_seq_++,
                                                         GOKAY_MAV_TYPE_GCS,
                                                         GOKAY_MAV_AUTOPILOT_INVALID,
                                                         0U,
                                                         0U,
                                                         GOKAY_MAV_STATE_ACTIVE);
    return n > 0U && write_transport(frame, n) > 0;
}

bool PixhawkMavlinkBridge::send_timesync_ping(int64_t tc1_ns) {
    const int64_t ts1 = static_cast<int64_t>(monotonic_now_ns());
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_timesync(
        frame, sizeof(frame), cfg_.sysid, cfg_.compid, wire_seq_++, tc1_ns, ts1);
    return n > 0U && write_transport(frame, n) > 0;
}

bool PixhawkMavlinkBridge::send_set_mode(uint32_t custom_mode, uint64_t now_ns) {
    return send_do_set_mode(custom_mode, 0U, now_ns);
}

bool PixhawkMavlinkBridge::send_do_set_mode(uint32_t custom_mode,
                                            uint8_t confirmation,
                                            uint64_t now_ns) {
    if (!send_do_set_mode_raw(custom_mode, confirmation)) {
        return false;
    }
    if (confirmation == 0U) {
        const uint64_t ts = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
        pending_cmd_ = PendingCommandStatus{};
        pending_cmd_.active = true;
        pending_cmd_.command = GOKAY_MAV_CMD_DO_SET_MODE;
        pending_cmd_.attempts = 1U;
        pending_cmd_.last_tx_ns = ts;
        pending_cmd_.expected_custom_mode = custom_mode;
        pending_cmd_.has_expected_custom_mode = true;
        pending_cmd_.p1 = static_cast<float>(GOKAY_MAV_MODE_FLAG_CUSTOM);
        pending_cmd_.p2 = static_cast<float>(custom_mode);
        const uint8_t max_attempts =
            (cfg_.command_max_attempts > 0U) ? cfg_.command_max_attempts : 5U;
        if (pending_cmd_.attempts >= max_attempts) {
            pending_cmd_.active = false;
        }
    }
    return true;
}

bool PixhawkMavlinkBridge::send_arm(bool arm_motors, bool force_magic, uint64_t now_ns) {
    const float p1 = arm_motors ? 1.0f : 0.0f;
    // Safe default: force_magic == false -> param2 = 0.0f (NEVER 21196 unless explicit!)
    const float p2 = force_magic ? 21196.0f : 0.0f;
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_command_long(frame,
                                                            sizeof(frame),
                                                            cfg_.sysid,
                                                            cfg_.compid,
                                                            wire_seq_++,
                                                            cfg_.target_sysid,
                                                            cfg_.target_compid,
                                                            GOKAY_MAV_CMD_ARM_DISARM,
                                                            0U,
                                                            p1, p2, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (n == 0U || write_transport(frame, n) <= 0) {
        return false;
    }
    const uint64_t ts = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
    pending_cmd_ = PendingCommandStatus{};
    pending_cmd_.active = true;
    pending_cmd_.command = GOKAY_MAV_CMD_ARM_DISARM;
    pending_cmd_.attempts = 1U;
    pending_cmd_.last_tx_ns = ts;
    pending_cmd_.p1 = p1;
    pending_cmd_.p2 = p2;
    const uint8_t max_attempts =
        (cfg_.command_max_attempts > 0U) ? cfg_.command_max_attempts : 5U;
    if (pending_cmd_.attempts >= max_attempts) {
        pending_cmd_.active = false;
    }
    return true;
}

bool PixhawkMavlinkBridge::send_takeoff(float altitude_m) {
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_command_long(frame,
                                                            sizeof(frame),
                                                            cfg_.sysid,
                                                            cfg_.compid,
                                                            wire_seq_++,
                                                            cfg_.target_sysid,
                                                            cfg_.target_compid,
                                                            GOKAY_MAV_CMD_NAV_TAKEOFF,
                                                            0U,
                                                            0.0f, 0.0f, 0.0f, 0.0f,
                                                            0.0f, 0.0f, altitude_m);
    return n > 0U && write_transport(frame, n) > 0;
}

bool PixhawkMavlinkBridge::send_land(uint64_t now_ns) {
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_command_long(frame,
                                                            sizeof(frame),
                                                            cfg_.sysid,
                                                            cfg_.compid,
                                                            wire_seq_++,
                                                            cfg_.target_sysid,
                                                            cfg_.target_compid,
                                                            GOKAY_MAV_CMD_NAV_LAND,
                                                            0U,
                                                            0.0f, 0.0f, 0.0f, 0.0f,
                                                            0.0f, 0.0f, 0.0f);
    if (n == 0U || write_transport(frame, n) <= 0) {
        return false;
    }
    const uint64_t ts = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
    pending_cmd_ = PendingCommandStatus{};
    pending_cmd_.active = true;
    pending_cmd_.command = GOKAY_MAV_CMD_NAV_LAND;
    pending_cmd_.attempts = 1U;
    pending_cmd_.last_tx_ns = ts;
    const uint8_t max_attempts =
        (cfg_.command_max_attempts > 0U) ? cfg_.command_max_attempts : 5U;
    if (pending_cmd_.attempts >= max_attempts) {
        pending_cmd_.active = false;
    }
    return true;
}

bool PixhawkMavlinkBridge::send_message_interval(uint32_t msg_id, float interval_us) {
    constexpr uint16_t kMavCmdSetMessageInterval = 511U;
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_command_long(frame,
                                                            sizeof(frame),
                                                            cfg_.sysid,
                                                            cfg_.compid,
                                                            wire_seq_++,
                                                            cfg_.target_sysid,
                                                            cfg_.target_compid,
                                                            kMavCmdSetMessageInterval,
                                                            0U,
                                                            static_cast<float>(msg_id),
                                                            interval_us,
                                                            0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    return n > 0U && write_transport(frame, n) > 0;
}

bool PixhawkMavlinkBridge::send_velocity_body_ned(uint32_t time_boot_ms,
                                                  float vx_mps,
                                                  float vy_mps,
                                                  float vz_mps,
                                                  float yaw_rate_dps) {
    const float yaw_rad_s = yaw_rate_dps * static_cast<float>(kPi / 180.0);
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_set_position_target_local_ned(
        frame,
        sizeof(frame),
        cfg_.sysid,
        cfg_.compid,
        wire_seq_++,
        time_boot_ms,
        cfg_.target_sysid,
        cfg_.target_compid,
        GOKAY_MAV_FRAME_BODY_NED,
        GOKAY_MAV_TYPEMASK_VEL_YAWRATE,
        vx_mps,
        vy_mps,
        vz_mps,
        yaw_rad_s);
    return n > 0U && write_transport(frame, n) > 0;
}

bool PixhawkMavlinkBridge::send_actuator_pwm_if_changed(uint16_t pwm_us) {
    const uint16_t clamped = sanitize_pwm(pwm_us, cfg_);
    if (has_actuator_sent_ && clamped == last_actuator_pwm_) {
        return true;
    }
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_command_long(
        frame,
        sizeof(frame),
        cfg_.sysid,
        cfg_.compid,
        wire_seq_++,
        cfg_.target_sysid,
        cfg_.target_compid,
        GOKAY_MAV_CMD_DO_SET_SERVO,
        0U,
        static_cast<float>(cfg_.actuator_servo_channel),
        static_cast<float>(clamped),
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (n > 0U && write_transport(frame, n) > 0) {
        has_actuator_sent_ = true;
        last_actuator_pwm_ = clamped;
        ++actuator_tx_count_;
        return true;
    }
    return false;
}

bool PixhawkMavlinkBridge::send_loiter_unlim(uint8_t confirmation) {
    return send_do_set_mode_raw(GOKAY_COPTER_MODE_LOITER, confirmation);
}

gokay_mav_obstacle_distance_t PixhawkMavlinkBridge::build_obstacle_distance_msg(
    std::span<const ObstacleSectorInput> sectors,
    uint64_t time_usec,
    uint16_t min_distance_cm,
    uint16_t max_distance_cm,
    uint8_t frame) noexcept {
    gokay_mav_obstacle_distance_t obs{};
    obs.time_usec = time_usec;
    for (uint16_t& d : obs.distances) {
        d = 65535U;
    }
    obs.min_distance_cm = min_distance_cm;
    obs.max_distance_cm = max_distance_cm;
    obs.sensor_type = 0U;
    obs.increment = 5U;
    obs.increment_f = 5.0f;
    obs.angle_offset = 0.0f;
    obs.frame = frame;

    for (const auto& s : sectors) {
        double deg = std::fmod(static_cast<double>(s.azimuth_deg), 360.0);
        if (deg < 0.0) {
            deg += 360.0;
        }
        const std::size_t idx =
            static_cast<std::size_t>(std::llround(deg / 5.0)) % 72U;
        if (s.distance_cm > 0U && s.distance_cm < obs.distances[idx]) {
            obs.distances[idx] = s.distance_cm;
        }
    }
    return obs;
}

bool PixhawkMavlinkBridge::send_obstacle_distance(std::span<const ObstacleSectorInput> sectors,
                                                  uint64_t time_usec,
                                                  uint16_t min_distance_cm,
                                                  uint16_t max_distance_cm,
                                                  uint8_t frame_type) {
    const auto obs = build_obstacle_distance_msg(
        sectors, time_usec, min_distance_cm, max_distance_cm, frame_type);
    uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
    const std::size_t n = gokay_mavlink_encode_obstacle_distance(
        frame, sizeof(frame), cfg_.sysid, cfg_.compid, wire_seq_++, &obs);
    return n > 0U && write_transport(frame, n) > 0;
}

RttStats PixhawkMavlinkBridge::timesync_rtt_stats() const noexcept {
    RttStats stats{};
    stats.last_ms = last_rtt_ms_;
    stats.sample_count = rtt_count_;
    if (rtt_count_ == 0U) {
        return stats;
    }

    std::array<double, kRttCap> sorted{};
    double sum = 0.0;
    for (std::size_t i = 0U; i < rtt_count_; ++i) {
        sorted[i] = rtt_samples_ms_[i];
        sum += rtt_samples_ms_[i];
    }
    std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(rtt_count_));
    const std::size_t p95_idx = std::min(
        rtt_count_ - 1U,
        static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(rtt_count_))) - 1U);
    stats.avg_ms = sum / static_cast<double>(rtt_count_);
    stats.p95_ms = sorted[p95_idx];
    stats.max_ms = sorted[rtt_count_ - 1U];
    return stats;
}

}  // namespace gokay
