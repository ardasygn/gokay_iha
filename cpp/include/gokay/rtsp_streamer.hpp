#pragma once

#include "gokay/camera_capture.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace gokay {

enum class RtspStreamState : uint8_t {
    Stopped = 0,
    Connecting = 1,
    Streaming = 2,
    Reconnecting = 3,
};

struct RtspStreamerConfig {
    std::string mediamtx_host{"127.0.0.1"};
    uint16_t rtsp_port{8554U};
    uint16_t hls_port{8888U};
    std::string stream_path{"live/kamera"};
    int width{1280};
    int height{720};
    int fps{30};
    uint32_t bitrate_kbps{2000U};
    uint32_t keyframe_interval{30U};
    bool use_v4l2_h264{true};
    std::size_t branch_queue_capacity{2U};
    uint32_t reconnect_interval_ms{250U};
    uint32_t connect_timeout_ms{400U};

    [[nodiscard]] static RtspStreamerConfig from_env();
    [[nodiscard]] std::string rtsp_publish_url() const;
    [[nodiscard]] std::string hls_playback_url() const;
};

struct RtspStreamerStats {
    uint64_t frames_sent{0ULL};
    uint64_t frames_dropped_offline{0ULL};
    uint64_t reconnect_attempts{0ULL};
    uint64_t reconnect_successes{0ULL};
    uint64_t last_reconnect_ms{0ULL};
    bool connected{false};
    RtspStreamState state{RtspStreamState::Stopped};
};

/** Builds Core 0 Branch 1 GStreamer encoding/publish pipeline (v4l2convert -> v4l2h264enc -> rtspclientsink). */
[[nodiscard]] std::string build_rtsp_branch_pipeline_string(const RtspStreamerConfig& cfg);

/** Builds unified single-camera libcamerasrc -> tee -> (Branch 1 RTSP, Branch 2 SHM YOLO) pipeline string. */
[[nodiscard]] std::string build_full_tee_rtsp_shm_pipeline(
    const CameraCaptureConfig& cam_cfg,
    const RtspStreamerConfig& rtsp_cfg);

/**
 * Core 0 C++20 GStreamer/MediaMTX Live RTSP/HLS Streamer Controller (Issue #13).
 * Connects purely over native Linux POSIX sockets + GStreamer without legacy
 * subprocess wrappers, handles Branch 1 frames without blocking Branch 2, and
 * auto-reconnects within <= 5 s when the MediaMTX server restarts.
 */
class RtspStreamerController {
public:
    explicit RtspStreamerController(RtspStreamerConfig cfg = {}) noexcept;
    ~RtspStreamerController();

    RtspStreamerController(const RtspStreamerController&) = delete;
    RtspStreamerController& operator=(const RtspStreamerController&) = delete;

    bool start();
    void stop() noexcept;

    /** Non-blocking Branch 1 frame sink callback; transitions to Reconnecting on peer drop. */
    void on_branch1_frame(const CameraFrame& frame) noexcept;

    [[nodiscard]] RtspStreamerStats stats() const noexcept;
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_connected() const noexcept {
        return connected_.load(std::memory_order_acquire);
    }
    [[nodiscard]] const RtspStreamerConfig& config() const noexcept { return cfg_; }

private:
    bool try_connect_socket() noexcept;
    void close_socket() noexcept;
    void supervisor_loop();

    RtspStreamerConfig cfg_{};
    mutable std::mutex sock_mtx_;
    int sock_fd_{-1};

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<uint8_t> state_{static_cast<uint8_t>(RtspStreamState::Stopped)};

    std::atomic<uint64_t> frames_sent_{0ULL};
    std::atomic<uint64_t> frames_dropped_offline_{0ULL};
    std::atomic<uint64_t> reconnect_attempts_{0ULL};
    std::atomic<uint64_t> reconnect_successes_{0ULL};
    std::atomic<uint64_t> last_reconnect_ms_{0ULL};
    uint64_t disconnect_started_ns_{0ULL};

    std::thread supervisor_thread_;
};

}  // namespace gokay
