#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <string>
#include <thread>
#include <vector>

#ifndef GOKAY_HAS_THERMAL
#define GOKAY_HAS_THERMAL 0
#endif

#ifndef GOKAY_HAS_GSTREAMER
#define GOKAY_HAS_GSTREAMER 0
#endif

namespace gokay {

enum class CameraSourceMode : uint8_t {
    RpiLibcamera = 0,
    DesktopTestSrc = 1,
    VideoFile = 2,
    SyntheticMemory = 3,
};

struct CameraCaptureConfig {
    int width{1280};
    int height{720};
    int fps{30};
    int yolo_width{640};
    int yolo_height{640};
    float lens_position{0.0f};  // Manual infinity focus (af-mode=manual lens-position=0.0)
    std::string shm_socket_path{"/run/gokay/cam_shm.sock"};
    uint32_t shm_size_bytes{16777216U};
    uint16_t rtsp_udp_port{5600U};
    uint32_t rtsp_bitrate_kbps{2000U};
    bool use_v4l2_h264{true};
    std::size_t branch_queue_capacity{2U};
    CameraSourceMode source_mode{CameraSourceMode::RpiLibcamera};
    std::string video_file_path{};
};

struct CameraFrame {
    uint64_t frame_id{0ULL};
    uint64_t capture_ts_ns{0ULL};
    int width{0};
    int height{0};
    int channels{3};
    std::vector<uint8_t> data{};
};

struct CameraTeeStats {
    uint64_t produced_frames{0ULL};
    uint64_t rtsp_delivered{0ULL};
    uint64_t rtsp_dropped{0ULL};
    uint64_t yolo_delivered{0ULL};
    uint64_t yolo_dropped{0ULL};
    double achieved_fps{0.0};
};

/**
 * Generates the canonical GStreamer pipeline description for single-camera dual-branch
 * capture (libcamerasrc af-mode=manual lens-position=0.0 -> tee -> leaky RTSP + SHM YOLO),
 * plus desktop videotestsrc / filesrc equivalents.
 */
[[nodiscard]] std::string build_gstreamer_pipeline_string(const CameraCaptureConfig& cfg);

[[nodiscard]] constexpr bool is_thermal_pipeline_enabled() noexcept {
    return (GOKAY_HAS_THERMAL != 0);
}

[[nodiscard]] bool is_gstreamer_runtime_compiled() noexcept;
[[nodiscard]] bool check_gstreamer_element_available(const std::string& element_name) noexcept;

/**
 * Isolated Dual-Branch Non-Blocking Camera Tee Dispatcher (Issue #11).
 * Models `tee` -> two independent `queue max-size-buffers=N leaky=downstream` worker loops:
 *  - Branch 1 (RTSP streaming)
 *  - Branch 2 (SHM / YOLO / ArUco inference)
 * If Branch 1 stalls or fills its bounded queue, oldest frames are dropped downstream on
 * Branch 1 only — producer and Branch 2 never block or drop frames due to Branch 1 stall.
 */
class CameraTeePipeline {
public:
    using FrameCallback = std::function<void(const CameraFrame&)>;

    explicit CameraTeePipeline(CameraCaptureConfig cfg = {});
    ~CameraTeePipeline();

    CameraTeePipeline(const CameraTeePipeline&) = delete;
    CameraTeePipeline& operator=(const CameraTeePipeline&) = delete;

    bool start(FrameCallback rtsp_cb, FrameCallback yolo_cb);
    void stop() noexcept;

    /** Non-blocking O(1) push into both branch queues with leaky=downstream eviction. */
    bool push_frame(std::shared_ptr<const CameraFrame> frame);

    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }
    [[nodiscard]] CameraTeeStats stats() const noexcept;

private:
    struct BranchQueue {
        std::mutex mtx;
        std::condition_variable cv;
        std::deque<std::shared_ptr<const CameraFrame>> frames;
        std::atomic<uint64_t> delivered{0ULL};
        std::atomic<uint64_t> dropped{0ULL};
    };

    void branch_worker(BranchQueue& q, const FrameCallback& cb);

    CameraCaptureConfig cfg_{};
    BranchQueue rtsp_q_{};
    BranchQueue yolo_q_{};
    FrameCallback rtsp_cb_{};
    FrameCallback yolo_cb_{};

    std::atomic<bool> running_{false};
    std::atomic<uint64_t> produced_frames_{0ULL};
    uint64_t start_ts_ns_{0ULL};
    std::atomic<uint64_t> last_frame_ts_ns_{0ULL};

    std::thread rtsp_thread_;
    std::thread yolo_thread_;
};

}  // namespace gokay
