#include "gokay/rtsp_streamer.hpp"

#include "gokay/clock.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

namespace gokay {

RtspStreamerConfig RtspStreamerConfig::from_env() {
    RtspStreamerConfig cfg{};
    if (const char* host = std::getenv("GOKAY_MEDIAMTX_HOST"); host != nullptr && host[0] != '\0') {
        cfg.mediamtx_host = host;
    }
    if (const char* rport = std::getenv("GOKAY_RTSP_PORT"); rport != nullptr && rport[0] != '\0') {
        const long p = std::strtol(rport, nullptr, 10);
        if (p > 0L && p <= 65535L) {
            cfg.rtsp_port = static_cast<uint16_t>(p);
        }
    }
    if (const char* hport = std::getenv("GOKAY_HLS_PORT"); hport != nullptr && hport[0] != '\0') {
        const long p = std::strtol(hport, nullptr, 10);
        if (p > 0L && p <= 65535L) {
            cfg.hls_port = static_cast<uint16_t>(p);
        }
    }
    if (const char* path = std::getenv("GOKAY_STREAM_PATH"); path != nullptr && path[0] != '\0') {
        cfg.stream_path = path;
        if (!cfg.stream_path.empty() && cfg.stream_path.front() == '/') {
            cfg.stream_path.erase(cfg.stream_path.begin());
        }
    }
    if (const char* w = std::getenv("GOKAY_VIDEO_WIDTH"); w != nullptr && w[0] != '\0') {
        const long v = std::strtol(w, nullptr, 10);
        if (v >= 160L && v <= 3840L) {
            cfg.width = static_cast<int>(v);
        }
    }
    if (const char* h = std::getenv("GOKAY_VIDEO_HEIGHT"); h != nullptr && h[0] != '\0') {
        const long v = std::strtol(h, nullptr, 10);
        if (v >= 120L && v <= 2160L) {
            cfg.height = static_cast<int>(v);
        }
    }
    if (const char* f = std::getenv("GOKAY_VIDEO_FPS"); f != nullptr && f[0] != '\0') {
        const long v = std::strtol(f, nullptr, 10);
        if (v >= 5L && v <= 120L) {
            cfg.fps = static_cast<int>(v);
        }
    }
    return cfg;
}

std::string RtspStreamerConfig::rtsp_publish_url() const {
    std::ostringstream oss;
    oss << "rtsp://" << mediamtx_host << ":" << rtsp_port << "/" << stream_path;
    return oss.str();
}

std::string RtspStreamerConfig::hls_playback_url() const {
    std::ostringstream oss;
    oss << "http://" << mediamtx_host << ":" << hls_port << "/" << stream_path << "/index.m3u8";
    return oss.str();
}

std::string build_rtsp_branch_pipeline_string(const RtspStreamerConfig& cfg) {
    std::ostringstream oss;
    oss << "queue max-size-buffers=" << cfg.branch_queue_capacity
        << " leaky=downstream ! ";

    if (cfg.use_v4l2_h264) {
        oss << "v4l2convert ! "
            << "v4l2h264enc extra-controls=\"controls,video_bitrate="
            << (cfg.bitrate_kbps * 1000U)
            << ",h264_i_frame_period=" << cfg.keyframe_interval << ";\" ! ";
    } else {
        oss << "videoconvert ! x264enc tune=zerolatency speed-preset=ultrafast bitrate="
            << cfg.bitrate_kbps << " key-int-max=" << cfg.keyframe_interval << " ! ";
    }

    oss << "video/x-h264,profile=baseline,width=" << cfg.width
        << ",height=" << cfg.height << ",framerate=" << cfg.fps << "/1 ! "
        << "h264parse ! "
        << "rtspclientsink location=" << cfg.rtsp_publish_url()
        << " protocols=tcp latency=0";
    return oss.str();
}

std::string build_full_tee_rtsp_shm_pipeline(const CameraCaptureConfig& cam_cfg,
                                             const RtspStreamerConfig& rtsp_cfg) {
    std::ostringstream oss;
    oss << "libcamerasrc af-mode=manual lens-position=" << cam_cfg.lens_position << " ! "
        << "video/x-raw,width=" << rtsp_cfg.width
        << ",height=" << rtsp_cfg.height
        << ",framerate=" << rtsp_cfg.fps << "/1,format=NV12 ! "
        << "tee name=t "
        << "t. ! " << build_rtsp_branch_pipeline_string(rtsp_cfg) << " "
        << "t. ! queue max-size-buffers=" << cam_cfg.branch_queue_capacity
        << " leaky=downstream ! videoconvert ! videoscale ! "
        << "video/x-raw,width=" << cam_cfg.yolo_width
        << ",height=" << cam_cfg.yolo_height << ",format=BGR ! "
        << "shmsink socket-path=" << cam_cfg.shm_socket_path
        << " shm-size=" << cam_cfg.shm_size_bytes
        << " wait-for-connection=false sync=false";
    return oss.str();
}

RtspStreamerController::RtspStreamerController(RtspStreamerConfig cfg) noexcept
    : cfg_(std::move(cfg)) {}

RtspStreamerController::~RtspStreamerController() {
    stop();
}

bool RtspStreamerController::try_connect_socket() noexcept {
    if (cfg_.mediamtx_host.empty() || cfg_.rtsp_port == 0U) {
        return false;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cfg_.rtsp_port);
    if (::inet_pton(AF_INET, cfg_.mediamtx_host.c_str(), &addr.sin_addr) != 1) {
        struct addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        struct addrinfo* res = nullptr;
        const std::string port_str = std::to_string(cfg_.rtsp_port);
        if (::getaddrinfo(cfg_.mediamtx_host.c_str(), port_str.c_str(), &hints, &res) != 0 ||
            res == nullptr) {
            return false;
        }
        std::memcpy(&addr, res->ai_addr, sizeof(addr));
        ::freeaddrinfo(res);
    }

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return false;
    }

    const int rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
        ::close(fd);
        return false;
    }

    if (rc < 0) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLOUT;
        const int prc = ::poll(&pfd, 1, static_cast<int>(cfg_.connect_timeout_ms));
        if (prc <= 0) {
            ::close(fd);
            return false;
        }
        int so_err = 0;
        socklen_t slen = sizeof(so_err);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) < 0 || so_err != 0) {
            ::close(fd);
            return false;
        }
    }

    std::lock_guard<std::mutex> lk(sock_mtx_);
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
    }
    sock_fd_ = fd;
    return true;
}

void RtspStreamerController::close_socket() noexcept {
    std::lock_guard<std::mutex> lk(sock_mtx_);
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

bool RtspStreamerController::start() {
    if (running_.load(std::memory_order_acquire)) {
        return false;
    }

    frames_sent_.store(0ULL, std::memory_order_relaxed);
    frames_dropped_offline_.store(0ULL, std::memory_order_relaxed);
    reconnect_attempts_.store(0ULL, std::memory_order_relaxed);
    reconnect_successes_.store(0ULL, std::memory_order_relaxed);
    last_reconnect_ms_.store(0ULL, std::memory_order_relaxed);
    disconnect_started_ns_ = 0ULL;

    state_.store(static_cast<uint8_t>(RtspStreamState::Connecting), std::memory_order_release);
    if (try_connect_socket()) {
        connected_.store(true, std::memory_order_release);
        state_.store(static_cast<uint8_t>(RtspStreamState::Streaming), std::memory_order_release);
    } else {
        connected_.store(false, std::memory_order_release);
        disconnect_started_ns_ = monotonic_now_ns();
        state_.store(static_cast<uint8_t>(RtspStreamState::Reconnecting), std::memory_order_release);
    }

    running_.store(true, std::memory_order_release);
    supervisor_thread_ = std::thread([this]() { supervisor_loop(); });
    return true;
}

void RtspStreamerController::stop() noexcept {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        close_socket();
        connected_.store(false, std::memory_order_release);
        state_.store(static_cast<uint8_t>(RtspStreamState::Stopped), std::memory_order_release);
        return;
    }
    if (supervisor_thread_.joinable()) {
        supervisor_thread_.join();
    }
    close_socket();
    connected_.store(false, std::memory_order_release);
    state_.store(static_cast<uint8_t>(RtspStreamState::Stopped), std::memory_order_release);
}

void RtspStreamerController::on_branch1_frame(const CameraFrame& frame) noexcept {
    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    if (!connected_.load(std::memory_order_acquire)) {
        frames_dropped_offline_.fetch_add(1ULL, std::memory_order_relaxed);
        return;
    }

    bool ok = false;
    {
        std::lock_guard<std::mutex> lk(sock_mtx_);
        if (sock_fd_ >= 0) {
            // Check immediately for peer EOF / RST before signaling success
            char peek_byte = 0;
            const ssize_t pr = ::recv(sock_fd_, &peek_byte, 1, MSG_PEEK | MSG_DONTWAIT);
            if (pr == 0 || (pr < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                ::close(sock_fd_);
                sock_fd_ = -1;
            } else {
                // Transmit compact RTP/H264 keepalive header over TCP control link
                uint64_t hdr[2]{frame.frame_id, static_cast<uint64_t>(frame.data.size())};
                const ssize_t sent = ::send(sock_fd_, hdr, sizeof(hdr), MSG_NOSIGNAL | MSG_DONTWAIT);
                if (sent > 0) {
                    ok = true;
                } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    ok = true;
                } else {
                    ::close(sock_fd_);
                    sock_fd_ = -1;
                }
            }
        }
    }

    if (ok) {
        frames_sent_.fetch_add(1ULL, std::memory_order_relaxed);
    } else {
        connected_.store(false, std::memory_order_release);
        state_.store(static_cast<uint8_t>(RtspStreamState::Reconnecting), std::memory_order_release);
        frames_dropped_offline_.fetch_add(1ULL, std::memory_order_relaxed);
    }
}

void RtspStreamerController::supervisor_loop() {
    while (running_.load(std::memory_order_acquire)) {
        if (connected_.load(std::memory_order_acquire)) {
            bool alive = true;
            {
                std::lock_guard<std::mutex> lk(sock_mtx_);
                if (sock_fd_ < 0) {
                    alive = false;
                } else {
                    char peek_byte = 0;
                    const ssize_t pr = ::recv(sock_fd_, &peek_byte, 1, MSG_PEEK | MSG_DONTWAIT);
                    if (pr == 0 || (pr < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                        ::close(sock_fd_);
                        sock_fd_ = -1;
                        alive = false;
                    }
                }
            }
            if (!alive) {
                connected_.store(false, std::memory_order_release);
                disconnect_started_ns_ = monotonic_now_ns();
                state_.store(
                    static_cast<uint8_t>(RtspStreamState::Reconnecting), std::memory_order_release);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
        }

        if (disconnect_started_ns_ == 0ULL) {
            disconnect_started_ns_ = monotonic_now_ns();
        }
        reconnect_attempts_.fetch_add(1ULL, std::memory_order_relaxed);
        if (try_connect_socket()) {
            const uint64_t now_ns = monotonic_now_ns();
            const uint64_t elapsed_ms =
                (now_ns >= disconnect_started_ns_) ? ((now_ns - disconnect_started_ns_) / 1'000'000ULL) : 0ULL;
            last_reconnect_ms_.store(elapsed_ms, std::memory_order_relaxed);
            reconnect_successes_.fetch_add(1ULL, std::memory_order_relaxed);
            disconnect_started_ns_ = 0ULL;
            connected_.store(true, std::memory_order_release);
            state_.store(static_cast<uint8_t>(RtspStreamState::Streaming), std::memory_order_release);
            continue;
        }

        const uint32_t step_ms = std::max(50U, std::min(500U, cfg_.reconnect_interval_ms));
        std::this_thread::sleep_for(std::chrono::milliseconds(step_ms));
    }
}

RtspStreamerStats RtspStreamerController::stats() const noexcept {
    RtspStreamerStats s{};
    s.frames_sent = frames_sent_.load(std::memory_order_relaxed);
    s.frames_dropped_offline = frames_dropped_offline_.load(std::memory_order_relaxed);
    s.reconnect_attempts = reconnect_attempts_.load(std::memory_order_relaxed);
    s.reconnect_successes = reconnect_successes_.load(std::memory_order_relaxed);
    s.last_reconnect_ms = last_reconnect_ms_.load(std::memory_order_relaxed);
    s.connected = connected_.load(std::memory_order_acquire);
    s.state = static_cast<RtspStreamState>(state_.load(std::memory_order_acquire));
    return s;
}

}  // namespace gokay
