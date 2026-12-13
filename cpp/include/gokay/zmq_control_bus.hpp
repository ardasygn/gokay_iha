#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#ifndef GOKAY_HAS_ZMQ
#define GOKAY_HAS_ZMQ 0
#endif

namespace gokay {

enum class ZmqChannel : uint8_t {
    BatteryPdb = 0,       // Z01 telemetry/battery_pdb
    SafetyEvents = 1,     // Z02 telemetry/safety_events (PUSH connect -> PULL bind)
    DecisionAudit = 2,    // Z03 telemetry/decision_audit
    SystemHealth = 3,     // Z04 telemetry/system_health
    BlackboxSnapshot = 4, // Z05 telemetry/blackbox_snapshot
    GcsCmd = 5,           // Z06 gcs/pilot_cmd & mission/control
    FlightCoreStatus = 6, // Z07 flight_core/status
    SitlTelemetry = 7,    // Z08 sitl/telemetry
};

enum class ZmqPattern : uint8_t {
    PubSub = 0,
    PushPull = 1,
};

enum class ZmqRole : uint8_t {
    Publisher = 0,  // ZMQ_PUB (binds by default)
    Subscriber = 1, // ZMQ_SUB (connects by default)
    Push = 2,       // ZMQ_PUSH (connects by default — Z02 multi-producer)
    Pull = 3,       // ZMQ_PULL (binds by default — Z02 single-consumer)
};

enum class ZmqStatus : uint8_t {
    Ok = 0,
    WouldBlock = 1,
    Unsupported = 2,
    Error = 3,
};

struct ZmqChannelSpec {
    ZmqChannel channel;
    std::string_view topic;
    std::string_view sock_filename;
    ZmqPattern pattern;
    bool conflate;
    int hwm;
    std::string_view default_tcp_endpoint;
};

/** Returns the normative Z01..Z08 channel specification (docs/IPC_CONTRACT.md §4.2). */
ZmqChannelSpec get_zmq_channel_spec(ZmqChannel channel) noexcept;

/**
 * Resolves the IPC/TCP endpoint for a channel.
 * For IPC channels (Z01..Z07), returns `ipc://<base_dir>/<sock_filename>`.
 * For Z08 (SitlTelemetry), returns `tcp://127.0.0.1:5669` (or `sitl_tcp_override`).
 */
std::string make_zmq_endpoint(ZmqChannel channel,
                              std::string_view base_dir = "/run/gokay",
                              std::string_view sitl_tcp_override = "");

/** RAII wrapper over a ZeroMQ context (safe stub when GOKAY_HAS_ZMQ == 0). */
class ZmqContext {
public:
    ZmqContext();
    ~ZmqContext();

    ZmqContext(const ZmqContext&) = delete;
    ZmqContext& operator=(const ZmqContext&) = delete;
    ZmqContext(ZmqContext&& other) noexcept;
    ZmqContext& operator=(ZmqContext&& other) noexcept;

    [[nodiscard]] bool is_valid() const noexcept { return ctx_ != nullptr; }
    [[nodiscard]] static constexpr bool is_supported() noexcept {
        return GOKAY_HAS_ZMQ != 0;
    }
    [[nodiscard]] void* raw() noexcept { return ctx_; }
    void close() noexcept;

private:
    void* ctx_ = nullptr;
};

/**
 * Non-blocking ZeroMQ control-plane socket enforcing ZMQ_LINGER=0,
 * ZMQ_DONTWAIT, and normative CONFLATE/HWM options per channel.
 */
class ZmqControlSocket {
public:
    ZmqControlSocket() noexcept = default;
    ~ZmqControlSocket();

    ZmqControlSocket(const ZmqControlSocket&) = delete;
    ZmqControlSocket& operator=(const ZmqControlSocket&) = delete;
    ZmqControlSocket(ZmqControlSocket&& other) noexcept;
    ZmqControlSocket& operator=(ZmqControlSocket&& other) noexcept;

    /**
     * Opens the socket for `channel` and `role`, configuring LINGER=0, HWM,
     * CONFLATE (if spec.conflate), and SUBSCRIBE (if Subscriber).
     * By default: Publisher & Pull bind; Subscriber & Push connect.
     * Override via `bind_override` (-1 = default, 0 = connect, 1 = bind).
     */
    ZmqStatus open(ZmqContext& ctx,
                   ZmqChannel channel,
                   ZmqRole role,
                   std::string_view endpoint,
                   int bind_override = -1,
                   std::string_view subscribe_prefix = "");

    void close() noexcept;

    /** Non-blocking single-frame send (ZMQ_DONTWAIT). */
    ZmqStatus send_nonblocking(std::span<const uint8_t> payload) noexcept;
    ZmqStatus send_nonblocking(std::string_view payload) noexcept;

    /** Non-blocking single-frame receive (ZMQ_DONTWAIT). */
    ZmqStatus recv_nonblocking(std::vector<uint8_t>& out_payload) noexcept;
    ZmqStatus recv_nonblocking(std::string& out_payload) noexcept;

    [[nodiscard]] bool is_open() const noexcept { return sock_ != nullptr; }
    [[nodiscard]] int last_errno() const noexcept { return last_errno_; }
    [[nodiscard]] ZmqChannel channel() const noexcept { return channel_; }
    [[nodiscard]] ZmqRole role() const noexcept { return role_; }
    [[nodiscard]] const std::string& endpoint() const noexcept { return endpoint_; }

private:
    void* sock_ = nullptr;
    ZmqChannel channel_ = ZmqChannel::BatteryPdb;
    ZmqRole role_ = ZmqRole::Publisher;
    int last_errno_ = 0;
    std::string endpoint_;
};

}  // namespace gokay
