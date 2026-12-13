#include "gokay/zmq_control_bus.hpp"

#include <cerrno>
#include <cstring>
#include <utility>

#if GOKAY_HAS_ZMQ
#include <zmq.h>
#endif

namespace gokay {

ZmqChannelSpec get_zmq_channel_spec(ZmqChannel channel) noexcept {
    switch (channel) {
        case ZmqChannel::BatteryPdb:
            return {ZmqChannel::BatteryPdb, "telemetry/battery_pdb", "battery.sock",
                    ZmqPattern::PubSub, true, 4, ""};
        case ZmqChannel::SafetyEvents:
            return {ZmqChannel::SafetyEvents, "telemetry/safety_events", "safety_events.sock",
                    ZmqPattern::PushPull, false, 512, ""};
        case ZmqChannel::DecisionAudit:
            return {ZmqChannel::DecisionAudit, "telemetry/decision_audit", "decision_audit.sock",
                    ZmqPattern::PubSub, false, 256, ""};
        case ZmqChannel::SystemHealth:
            return {ZmqChannel::SystemHealth, "telemetry/system_health", "system_health.sock",
                    ZmqPattern::PubSub, true, 4, ""};
        case ZmqChannel::BlackboxSnapshot:
            return {ZmqChannel::BlackboxSnapshot, "telemetry/blackbox_snapshot", "bb_snapshot.sock",
                    ZmqPattern::PubSub, false, 128, ""};
        case ZmqChannel::GcsCmd:
            return {ZmqChannel::GcsCmd, "gcs/pilot_cmd", "gcs_cmd.sock",
                    ZmqPattern::PubSub, false, 64, ""};
        case ZmqChannel::FlightCoreStatus:
            return {ZmqChannel::FlightCoreStatus, "flight_core/status", "fc_status.sock",
                    ZmqPattern::PubSub, true, 4, ""};
        case ZmqChannel::SitlTelemetry:
            return {ZmqChannel::SitlTelemetry, "sitl/telemetry", "",
                    ZmqPattern::PubSub, true, 4, "tcp://127.0.0.1:5669"};
    }
    return {ZmqChannel::BatteryPdb, "telemetry/battery_pdb", "battery.sock",
            ZmqPattern::PubSub, true, 4, ""};
}

std::string make_zmq_endpoint(ZmqChannel channel,
                              std::string_view base_dir,
                              std::string_view sitl_tcp_override) {
    const ZmqChannelSpec spec = get_zmq_channel_spec(channel);
    if (channel == ZmqChannel::SitlTelemetry) {
        if (!sitl_tcp_override.empty()) {
            return std::string(sitl_tcp_override);
        }
        return std::string(spec.default_tcp_endpoint);
    }
    std::string dir(base_dir.empty() ? "/run/gokay" : base_dir);
    while (dir.size() > 1U && dir.back() == '/') {
        dir.pop_back();
    }
    std::string out = "ipc://";
    out.append(dir);
    if (out.back() != '/') {
        out.push_back('/');
    }
    out.append(spec.sock_filename);
    return out;
}

/* ============================================================================
 * ZmqContext
 * ============================================================================ */

ZmqContext::ZmqContext() {
#if GOKAY_HAS_ZMQ
    ctx_ = zmq_ctx_new();
#else
    ctx_ = nullptr;
#endif
}

ZmqContext::~ZmqContext() {
    close();
}

ZmqContext::ZmqContext(ZmqContext&& other) noexcept
    : ctx_(std::exchange(other.ctx_, nullptr)) {}

ZmqContext& ZmqContext::operator=(ZmqContext&& other) noexcept {
    if (this != &other) {
        close();
        ctx_ = std::exchange(other.ctx_, nullptr);
    }
    return *this;
}

void ZmqContext::close() noexcept {
#if GOKAY_HAS_ZMQ
    if (ctx_ != nullptr) {
        zmq_ctx_term(ctx_);
        ctx_ = nullptr;
    }
#else
    ctx_ = nullptr;
#endif
}

/* ============================================================================
 * ZmqControlSocket
 * ============================================================================ */

ZmqControlSocket::~ZmqControlSocket() {
    close();
}

ZmqControlSocket::ZmqControlSocket(ZmqControlSocket&& other) noexcept
    : sock_(std::exchange(other.sock_, nullptr)),
      channel_(other.channel_),
      role_(other.role_),
      last_errno_(other.last_errno_),
      endpoint_(std::move(other.endpoint_)) {}

ZmqControlSocket& ZmqControlSocket::operator=(ZmqControlSocket&& other) noexcept {
    if (this != &other) {
        close();
        sock_ = std::exchange(other.sock_, nullptr);
        channel_ = other.channel_;
        role_ = other.role_;
        last_errno_ = other.last_errno_;
        endpoint_ = std::move(other.endpoint_);
    }
    return *this;
}

ZmqStatus ZmqControlSocket::open(ZmqContext& ctx,
                                 ZmqChannel channel,
                                 ZmqRole role,
                                 std::string_view endpoint,
                                 int bind_override,
                                 std::string_view subscribe_prefix) {
    close();
#if !GOKAY_HAS_ZMQ
    (void)ctx;
    (void)channel;
    (void)role;
    (void)endpoint;
    (void)bind_override;
    (void)subscribe_prefix;
    last_errno_ = ENOTSUP;
    return ZmqStatus::Unsupported;
#else
    if (!ctx.is_valid() || endpoint.empty()) {
        last_errno_ = EINVAL;
        return ZmqStatus::Error;
    }

    const ZmqChannelSpec spec = get_zmq_channel_spec(channel);
    if (spec.pattern == ZmqPattern::PushPull &&
        (role != ZmqRole::Push && role != ZmqRole::Pull)) {
        last_errno_ = EINVAL;
        return ZmqStatus::Error;
    }
    if (spec.pattern == ZmqPattern::PubSub &&
        (role != ZmqRole::Publisher && role != ZmqRole::Subscriber)) {
        last_errno_ = EINVAL;
        return ZmqStatus::Error;
    }

    int zmq_type = ZMQ_PUB;
    bool default_bind = true;
    switch (role) {
        case ZmqRole::Publisher:
            zmq_type = ZMQ_PUB;
            default_bind = true;
            break;
        case ZmqRole::Subscriber:
            zmq_type = ZMQ_SUB;
            default_bind = false;
            break;
        case ZmqRole::Push:
            zmq_type = ZMQ_PUSH;
            default_bind = false; // Multi-producer connects to single PULL bind
            break;
        case ZmqRole::Pull:
            zmq_type = ZMQ_PULL;
            default_bind = true;
            break;
    }

    void* sock = zmq_socket(ctx.raw(), zmq_type);
    if (sock == nullptr) {
        last_errno_ = zmq_errno();
        return ZmqStatus::Error;
    }

    const int linger = 0;
    if (zmq_setsockopt(sock, ZMQ_LINGER, &linger, sizeof(linger)) != 0) {
        last_errno_ = zmq_errno();
        zmq_close(sock);
        return ZmqStatus::Error;
    }

    const int hwm = spec.hwm;
    const int hwm_opt =
        (role == ZmqRole::Publisher || role == ZmqRole::Push) ? ZMQ_SNDHWM : ZMQ_RCVHWM;
    if (zmq_setsockopt(sock, hwm_opt, &hwm, sizeof(hwm)) != 0) {
        last_errno_ = zmq_errno();
        zmq_close(sock);
        return ZmqStatus::Error;
    }

    if (spec.conflate) {
        const int conflate = 1;
        if (zmq_setsockopt(sock, ZMQ_CONFLATE, &conflate, sizeof(conflate)) != 0) {
            last_errno_ = zmq_errno();
            zmq_close(sock);
            return ZmqStatus::Error;
        }
    }

    if (role == ZmqRole::Subscriber) {
        if (zmq_setsockopt(sock,
                           ZMQ_SUBSCRIBE,
                           subscribe_prefix.data(),
                           subscribe_prefix.size()) != 0) {
            last_errno_ = zmq_errno();
            zmq_close(sock);
            return ZmqStatus::Error;
        }
    }

    const std::string ep(endpoint);
    const bool should_bind = (bind_override < 0) ? default_bind : (bind_override != 0);
    const int rc = should_bind ? zmq_bind(sock, ep.c_str()) : zmq_connect(sock, ep.c_str());
    if (rc != 0) {
        last_errno_ = zmq_errno();
        zmq_close(sock);
        return ZmqStatus::Error;
    }

    sock_ = sock;
    channel_ = channel;
    role_ = role;
    endpoint_ = ep;
    last_errno_ = 0;
    return ZmqStatus::Ok;
#endif
}

void ZmqControlSocket::close() noexcept {
#if GOKAY_HAS_ZMQ
    if (sock_ != nullptr) {
        zmq_close(sock_);
        sock_ = nullptr;
    }
#else
    sock_ = nullptr;
#endif
    endpoint_.clear();
}

ZmqStatus ZmqControlSocket::send_nonblocking(std::span<const uint8_t> payload) noexcept {
#if !GOKAY_HAS_ZMQ
    (void)payload;
    last_errno_ = ENOTSUP;
    return ZmqStatus::Unsupported;
#else
    if (sock_ == nullptr) {
        last_errno_ = EBADF;
        return ZmqStatus::Error;
    }
    const int rc = zmq_send(sock_, payload.data(), payload.size(), ZMQ_DONTWAIT);
    if (rc >= 0) {
        last_errno_ = 0;
        return ZmqStatus::Ok;
    }
    last_errno_ = zmq_errno();
    if (last_errno_ == EAGAIN) {
        return ZmqStatus::WouldBlock;
    }
    return ZmqStatus::Error;
#endif
}

ZmqStatus ZmqControlSocket::send_nonblocking(std::string_view payload) noexcept {
    return send_nonblocking(std::span<const uint8_t>(
        reinterpret_cast<const uint8_t*>(payload.data()), payload.size()));
}

ZmqStatus ZmqControlSocket::recv_nonblocking(std::vector<uint8_t>& out_payload) noexcept {
    out_payload.clear();
#if !GOKAY_HAS_ZMQ
    last_errno_ = ENOTSUP;
    return ZmqStatus::Unsupported;
#else
    if (sock_ == nullptr) {
        last_errno_ = EBADF;
        return ZmqStatus::Error;
    }
    zmq_msg_t msg;
    if (zmq_msg_init(&msg) != 0) {
        last_errno_ = zmq_errno();
        return ZmqStatus::Error;
    }
    const int nbytes = zmq_msg_recv(&msg, sock_, ZMQ_DONTWAIT);
    if (nbytes < 0) {
        last_errno_ = zmq_errno();
        zmq_msg_close(&msg);
        if (last_errno_ == EAGAIN) {
            return ZmqStatus::WouldBlock;
        }
        return ZmqStatus::Error;
    }

    const std::size_t len = zmq_msg_size(&msg);
    out_payload.resize(len);
    if (len > 0U) {
        std::memcpy(out_payload.data(), zmq_msg_data(&msg), len);
    }
    zmq_msg_close(&msg);
    last_errno_ = 0;
    return ZmqStatus::Ok;
#endif
}

ZmqStatus ZmqControlSocket::recv_nonblocking(std::string& out_payload) noexcept {
    out_payload.clear();
    std::vector<uint8_t> buf;
    const ZmqStatus st = recv_nonblocking(buf);
    if (st == ZmqStatus::Ok && !buf.empty()) {
        out_payload.assign(reinterpret_cast<const char*>(buf.data()), buf.size());
    }
    return st;
}

}  // namespace gokay
