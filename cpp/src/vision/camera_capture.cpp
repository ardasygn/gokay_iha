#include "gokay/camera_capture.hpp"

#include "gokay/clock.hpp"

#include <algorithm>
#include <chrono>
#include <sstream>

#if GOKAY_HAS_GSTREAMER
#include <gst/gst.h>
#endif

namespace gokay {

std::string build_gstreamer_pipeline_string(const CameraCaptureConfig& cfg) {
    std::ostringstream oss;

    if (cfg.source_mode == CameraSourceMode::DesktopTestSrc) {
        oss << "videotestsrc is-live=true ! "
            << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
            << ",framerate=" << cfg.fps << "/1,format=NV12";
    } else if (cfg.source_mode == CameraSourceMode::VideoFile) {
        oss << "filesrc location=\"" << cfg.video_file_path << "\" ! "
            << "decodebin ! videoconvert ! video/x-raw,format=NV12";
    } else {
        oss << "libcamerasrc af-mode=manual lens-position=" << cfg.lens_position << " ! "
            << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
            << ",framerate=" << cfg.fps << "/1,format=NV12";
    }

    oss << " ! tee name=t "
        << "t. ! queue max-size-buffers=" << cfg.branch_queue_capacity
        << " leaky=downstream ! ";

    if (cfg.use_v4l2_h264) {
        oss << "v4l2h264enc extra-controls=\"controls,video_bitrate="
            << (cfg.rtsp_bitrate_kbps * 1000U) << ";\" ! ";
    } else {
        oss << "videoconvert ! x264enc tune=zerolatency bitrate="
            << cfg.rtsp_bitrate_kbps << " speed-preset=ultrafast ! ";
    }

    oss << "h264parse ! rtph264pay config-interval=1 pt=96 ! "
        << "udpsink host=127.0.0.1 port=" << cfg.rtsp_udp_port
        << " sync=false async=false "
        << "t. ! queue max-size-buffers=" << cfg.branch_queue_capacity
        << " leaky=downstream ! videoconvert ! videoscale ! "
        << "video/x-raw,width=" << cfg.yolo_width << ",height=" << cfg.yolo_height
        << ",format=BGR ! "
        << "shmsink socket-path=" << cfg.shm_socket_path
        << " shm-size=" << cfg.shm_size_bytes
        << " wait-for-connection=false sync=false";

    return oss.str();
}

bool is_gstreamer_runtime_compiled() noexcept {
    return (GOKAY_HAS_GSTREAMER != 0);
}

bool check_gstreamer_element_available(const std::string& element_name) noexcept {
#if GOKAY_HAS_GSTREAMER
    if (element_name.empty()) {
        return false;
    }
    if (!gst_is_initialized()) {
        GError* err = nullptr;
        if (!gst_init_check(nullptr, nullptr, &err)) {
            if (err != nullptr) {
                g_error_free(err);
            }
            return false;
        }
    }
    GstElementFactory* factory = gst_element_factory_find(element_name.c_str());
    if (factory != nullptr) {
        gst_object_unref(factory);
        return true;
    }
    return false;
#else
    (void)element_name;
    return false;
#endif
}

CameraTeePipeline::CameraTeePipeline(CameraCaptureConfig cfg)
    : cfg_(std::move(cfg)) {
    if (cfg_.branch_queue_capacity == 0U) {
        cfg_.branch_queue_capacity = 2U;
    }
}

CameraTeePipeline::~CameraTeePipeline() {
    stop();
}

bool CameraTeePipeline::start(FrameCallback rtsp_cb, FrameCallback yolo_cb) {
    if (running_.load(std::memory_order_acquire)) {
        return false;
    }

    rtsp_cb_ = std::move(rtsp_cb);
    yolo_cb_ = std::move(yolo_cb);

    {
        std::lock_guard<std::mutex> lk(rtsp_q_.mtx);
        rtsp_q_.frames.clear();
        rtsp_q_.delivered.store(0ULL, std::memory_order_relaxed);
        rtsp_q_.dropped.store(0ULL, std::memory_order_relaxed);
    }
    {
        std::lock_guard<std::mutex> lk(yolo_q_.mtx);
        yolo_q_.frames.clear();
        yolo_q_.delivered.store(0ULL, std::memory_order_relaxed);
        yolo_q_.dropped.store(0ULL, std::memory_order_relaxed);
    }

    produced_frames_.store(0ULL, std::memory_order_relaxed);
    start_ts_ns_ = monotonic_now_ns();
    last_frame_ts_ns_.store(start_ts_ns_, std::memory_order_relaxed);
    running_.store(true, std::memory_order_release);

    rtsp_thread_ = std::thread([this]() { branch_worker(rtsp_q_, rtsp_cb_); });
    yolo_thread_ = std::thread([this]() { branch_worker(yolo_q_, yolo_cb_); });
    return true;
}

void CameraTeePipeline::stop() noexcept {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    rtsp_q_.cv.notify_all();
    yolo_q_.cv.notify_all();

    if (rtsp_thread_.joinable()) {
        rtsp_thread_.join();
    }
    if (yolo_thread_.joinable()) {
        yolo_thread_.join();
    }
}

bool CameraTeePipeline::push_frame(std::shared_ptr<const CameraFrame> frame) {
    if (!running_.load(std::memory_order_acquire) || !frame) {
        return false;
    }

    produced_frames_.fetch_add(1ULL, std::memory_order_relaxed);
    last_frame_ts_ns_.store(monotonic_now_ns(), std::memory_order_relaxed);

    const std::size_t cap = cfg_.branch_queue_capacity;

    auto enqueue_leaky = [cap](BranchQueue& q, const std::shared_ptr<const CameraFrame>& f) {
        {
            std::lock_guard<std::mutex> lk(q.mtx);
            while (q.frames.size() >= cap) {
                q.frames.pop_front();  // leaky=downstream: evict oldest frame, never block
                q.dropped.fetch_add(1ULL, std::memory_order_relaxed);
            }
            q.frames.push_back(f);
        }
        q.cv.notify_one();
    };

    enqueue_leaky(rtsp_q_, frame);
    enqueue_leaky(yolo_q_, frame);
    return true;
}

void CameraTeePipeline::branch_worker(BranchQueue& q, const FrameCallback& cb) {
    while (true) {
        std::shared_ptr<const CameraFrame> item;
        {
            std::unique_lock<std::mutex> lk(q.mtx);
            q.cv.wait(lk, [&]() {
                return !q.frames.empty() || !running_.load(std::memory_order_acquire);
            });
            if (q.frames.empty() && !running_.load(std::memory_order_acquire)) {
                break;
            }
            item = std::move(q.frames.front());
            q.frames.pop_front();
        }
        if (item && cb) {
            cb(*item);
            q.delivered.fetch_add(1ULL, std::memory_order_relaxed);
        } else if (item) {
            q.delivered.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }
}

CameraTeeStats CameraTeePipeline::stats() const noexcept {
    CameraTeeStats s{};
    s.produced_frames = produced_frames_.load(std::memory_order_relaxed);
    s.rtsp_delivered = rtsp_q_.delivered.load(std::memory_order_relaxed);
    s.rtsp_dropped = rtsp_q_.dropped.load(std::memory_order_relaxed);
    s.yolo_delivered = yolo_q_.delivered.load(std::memory_order_relaxed);
    s.yolo_dropped = yolo_q_.dropped.load(std::memory_order_relaxed);

    const uint64_t end_ns = last_frame_ts_ns_.load(std::memory_order_relaxed);
    if (s.produced_frames > 0ULL && end_ns > start_ts_ns_) {
        const double sec = static_cast<double>(end_ns - start_ts_ns_) * 1e-9;
        if (sec > 1e-6) {
            s.achieved_fps = static_cast<double>(s.produced_frames) / sec;
        }
    }
    return s;
}

}  // namespace gokay
