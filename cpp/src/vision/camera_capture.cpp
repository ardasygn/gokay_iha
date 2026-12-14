#include "gokay/camera_capture.hpp"

#include "gokay/clock.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <sstream>

#if GOKAY_HAS_GSTREAMER
#include <gst/gst.h>
#endif

#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#endif

namespace gokay {

namespace {

#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void copy_gst_mapped_frame(uint8_t* dst,
                           const uint8_t* src,
                           int height,
                           std::size_t row_bytes,
                           std::size_t stride_bytes,
                           std::size_t tight_bytes) noexcept {
    if (stride_bytes == row_bytes) {
        std::memcpy(dst, src, tight_bytes);
    } else {
        for (int r = 0; r < height; ++r) {
            std::memcpy(dst + static_cast<std::size_t>(r) * row_bytes,
                        src + static_cast<std::size_t>(r) * stride_bytes,
                        row_bytes);
        }
    }
}

int channels_for_format(const char* fmt) noexcept {
    if (fmt == nullptr) {
        return 3;
    }
    if (std::strcmp(fmt, "GRAY8") == 0) {
        return 1;
    }
    if (std::strcmp(fmt, "BGRA") == 0 || std::strcmp(fmt, "RGBA") == 0 ||
        std::strcmp(fmt, "BGRx") == 0 || std::strcmp(fmt, "RGBx") == 0) {
        return 4;
    }
    return 3;
}

bool ensure_gst_initialized(std::string& err_out) {
    if (gst_is_initialized()) {
        return true;
    }
    GError* err = nullptr;
    if (!gst_init_check(nullptr, nullptr, &err)) {
        if (err != nullptr) {
            err_out = std::string("gst_init_check failed: ") + err->message;
            g_error_free(err);
        } else {
            err_out = "gst_init_check failed";
        }
        return false;
    }
    return true;
}
#endif

}  // namespace

struct CameraTeePipeline::GstContext {
#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
    GstElement* pipeline{nullptr};
    GstElement* appsink{nullptr};
    GstBus* bus{nullptr};
#endif
};

std::string build_gstreamer_pipeline_string(const CameraCaptureConfig& cfg) {
    if (cfg.source_mode == CameraSourceMode::SyntheticMemory) {
        // SyntheticMemory is an in-memory test source; NEVER fall through to libcamerasrc.
        return {};
    }

    std::ostringstream oss;

    switch (cfg.source_mode) {
        case CameraSourceMode::DesktopTestSrc:
            oss << "videotestsrc is-live=true ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",framerate=" << cfg.fps << "/1,format=NV12";
            break;
        case CameraSourceMode::VideoFile:
            oss << "filesrc location=\"" << cfg.video_file_path << "\" ! "
                << "decodebin ! videoconvert ! video/x-raw,format=NV12";
            break;
        case CameraSourceMode::UsbV4l2:
            oss << "v4l2src device=" << cfg.v4l2_device << " ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",framerate=" << cfg.fps << "/1 ! videoconvert ! video/x-raw,format=NV12";
            break;
        case CameraSourceMode::RpiLibcamera:
            oss << "libcamerasrc af-mode=manual lens-position=" << cfg.lens_position << " ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",framerate=" << cfg.fps << "/1,format=NV12";
            break;
        case CameraSourceMode::SyntheticMemory:
            return {};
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

std::string build_gstreamer_appsink_pipeline_string(const CameraCaptureConfig& cfg) {
    if (cfg.source_mode == CameraSourceMode::SyntheticMemory) {
        return {};
    }

    std::ostringstream oss;
    switch (cfg.source_mode) {
        case CameraSourceMode::DesktopTestSrc:
            oss << "videotestsrc is-live=true ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",framerate=" << cfg.fps << "/1 ! videoconvert ! video/x-raw,format=BGR";
            break;
        case CameraSourceMode::VideoFile:
            oss << "filesrc location=\"" << cfg.video_file_path << "\" ! "
                << "decodebin ! videoconvert ! videoscale ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",format=BGR";
            break;
        case CameraSourceMode::UsbV4l2:
            oss << "v4l2src device=" << cfg.v4l2_device << " ! "
                << "videoconvert ! videoscale ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",format=BGR";
            break;
        case CameraSourceMode::RpiLibcamera:
            oss << "libcamerasrc af-mode=manual lens-position=" << cfg.lens_position << " ! "
                << "video/x-raw,width=" << cfg.width << ",height=" << cfg.height
                << ",framerate=" << cfg.fps << "/1 ! videoconvert ! video/x-raw,format=BGR";
            break;
        case CameraSourceMode::SyntheticMemory:
            return {};
    }

    oss << " ! appsink name=gokay_appsink emit-signals=false max-buffers="
        << std::max<std::size_t>(1U, cfg.branch_queue_capacity)
        << " drop=true sync=false";
    return oss.str();
}

bool is_gstreamer_runtime_compiled() noexcept {
    return (GOKAY_HAS_GSTREAMER != 0);
}

bool is_gstreamer_app_compiled() noexcept {
#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
    return true;
#else
    return false;
#endif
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
    : cfg_(std::move(cfg)), gst_(std::make_unique<GstContext>()) {
    if (cfg_.branch_queue_capacity == 0U) {
        cfg_.branch_queue_capacity = 2U;
    }
}

CameraTeePipeline::~CameraTeePipeline() {
    stop();
}

void CameraTeePipeline::set_last_error(std::string msg) {
    std::lock_guard<std::mutex> lk(err_mtx_);
    last_error_ = std::move(msg);
}

std::string CameraTeePipeline::last_error() const {
    std::lock_guard<std::mutex> lk(err_mtx_);
    return last_error_;
}

bool CameraTeePipeline::is_source_stale(uint64_t now_ns, uint64_t max_age_ns) const noexcept {
    if (!running_.load(std::memory_order_acquire) ||
        !source_connected_.load(std::memory_order_acquire)) {
        return true;
    }
    const uint64_t limit = (max_age_ns > 0ULL) ? max_age_ns : cfg_.frame_timeout_ns;
    if (limit == 0ULL) {
        return false;
    }
    const uint64_t ref_now = (now_ns > 0ULL) ? now_ns : monotonic_now_ns();
    const uint64_t last_ts = last_frame_ts_ns_.load(std::memory_order_acquire);
    return (ref_now > last_ts) && ((ref_now - last_ts) > limit);
}

bool CameraTeePipeline::start(FrameCallback rtsp_cb, FrameCallback yolo_cb) {
    if (running_.load(std::memory_order_acquire)) {
        set_last_error("CameraTeePipeline is already running");
        return false;
    }

    set_last_error({});
    source_connected_.store(false, std::memory_order_release);
    capture_timeouts_.store(0ULL, std::memory_order_relaxed);
    capture_errors_.store(0ULL, std::memory_order_relaxed);

    if (cfg_.source_mode != CameraSourceMode::SyntheticMemory) {
        if (cfg_.source_mode == CameraSourceMode::VideoFile && cfg_.video_file_path.empty()) {
            set_last_error("CameraSourceMode::VideoFile requires a non-empty video_file_path");
            return false;
        }
        if (cfg_.source_mode == CameraSourceMode::UsbV4l2 && cfg_.v4l2_device.empty()) {
            set_last_error("CameraSourceMode::UsbV4l2 requires a non-empty v4l2_device");
            return false;
        }
#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
        std::string init_err;
        if (!ensure_gst_initialized(init_err)) {
            set_last_error(std::move(init_err));
            return false;
        }

        const std::string desc = build_gstreamer_appsink_pipeline_string(cfg_);
        if (desc.empty()) {
            set_last_error("Failed to build GStreamer appsink pipeline description");
            return false;
        }

        GError* parse_err = nullptr;
        GstElement* pipeline = gst_parse_launch(desc.c_str(), &parse_err);
        if (parse_err != nullptr || pipeline == nullptr) {
            std::string msg = "gst_parse_launch failed";
            if (parse_err != nullptr) {
                msg += ": ";
                msg += parse_err->message;
                g_error_free(parse_err);
            }
            if (pipeline != nullptr) {
                gst_element_set_state(pipeline, GST_STATE_NULL);
                gst_object_unref(pipeline);
            }
            set_last_error(std::move(msg));
            return false;
        }

        GstElement* appsink = gst_bin_get_by_name(GST_BIN(pipeline), "gokay_appsink");
        if (appsink == nullptr) {
            gst_element_set_state(pipeline, GST_STATE_NULL);
            gst_object_unref(pipeline);
            set_last_error("GStreamer pipeline missing expected appsink element 'gokay_appsink'");
            return false;
        }

        GstBus* bus = gst_element_get_bus(pipeline);
        const GstStateChangeReturn sret = gst_element_set_state(pipeline, GST_STATE_PLAYING);
        if (sret == GST_STATE_CHANGE_FAILURE) {
            std::string err_msg = "GStreamer pipeline failed to transition to PLAYING";
            if (bus != nullptr) {
                GstMessage* m = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
                if (m != nullptr) {
                    GError* gerr = nullptr;
                    gchar* dbg = nullptr;
                    gst_message_parse_error(m, &gerr, &dbg);
                    if (gerr != nullptr) {
                        err_msg += ": ";
                        err_msg += gerr->message;
                        g_error_free(gerr);
                    }
                    if (dbg != nullptr) {
                        g_free(dbg);
                    }
                    gst_message_unref(m);
                }
                gst_object_unref(bus);
            }
            gst_element_set_state(pipeline, GST_STATE_NULL);
            gst_object_unref(appsink);
            gst_object_unref(pipeline);
            set_last_error(std::move(err_msg));
            return false;
        }

        if (sret == GST_STATE_CHANGE_ASYNC) {
            GstState cur_state = GST_STATE_NULL;
            GstState pending = GST_STATE_VOID_PENDING;
            const GstStateChangeReturn wait_ret =
                gst_element_get_state(pipeline, &cur_state, &pending, 2 * GST_SECOND);
            if (wait_ret == GST_STATE_CHANGE_FAILURE) {
                std::string err_msg = "GStreamer pipeline async preroll failed";
                if (bus != nullptr) {
                    GstMessage* m = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
                    if (m != nullptr) {
                        GError* gerr = nullptr;
                        gchar* dbg = nullptr;
                        gst_message_parse_error(m, &gerr, &dbg);
                        if (gerr != nullptr) {
                            err_msg += ": ";
                            err_msg += gerr->message;
                            g_error_free(gerr);
                        }
                        if (dbg != nullptr) {
                            g_free(dbg);
                        }
                        gst_message_unref(m);
                    }
                    gst_object_unref(bus);
                }
                gst_element_set_state(pipeline, GST_STATE_NULL);
                gst_object_unref(appsink);
                gst_object_unref(pipeline);
                set_last_error(std::move(err_msg));
                return false;
            }
        }

        gst_->pipeline = pipeline;
        gst_->appsink = appsink;
        gst_->bus = bus;
#else
        set_last_error(
            "GStreamer appsink runtime (GOKAY_HAS_GSTREAMER_APP) is not compiled in; "
            "cannot start hardware/GStreamer camera source");
        return false;
#endif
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
    last_frame_ts_ns_.store(start_ts_ns_, std::memory_order_release);
    source_connected_.store(true, std::memory_order_release);
    running_.store(true, std::memory_order_release);

    rtsp_thread_ = std::thread([this]() { branch_worker(rtsp_q_, rtsp_cb_); });
    yolo_thread_ = std::thread([this]() { branch_worker(yolo_q_, yolo_cb_); });

#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
    if (cfg_.source_mode != CameraSourceMode::SyntheticMemory) {
        capture_thread_ = std::thread([this]() { capture_worker(); });
    }
#endif
    return true;
}

#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
void CameraTeePipeline::capture_worker() {
    uint64_t frame_counter = 0ULL;
    uint64_t last_rx_ns = monotonic_now_ns();
    const uint64_t step_timeout_ns =
        (cfg_.frame_timeout_ns > 0ULL)
            ? std::min<uint64_t>(100'000'000ULL, std::max<uint64_t>(10'000'000ULL, cfg_.frame_timeout_ns))
            : 100'000'000ULL;

    while (running_.load(std::memory_order_acquire)) {
        if (gst_->bus != nullptr) {
            GstMessage* msg = gst_bus_pop_filtered(
                gst_->bus,
                static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
            if (msg != nullptr) {
                const GstMessageType mtype = GST_MESSAGE_TYPE(msg);
                if (mtype == GST_MESSAGE_ERROR) {
                    GError* gerr = nullptr;
                    gchar* dbg = nullptr;
                    gst_message_parse_error(msg, &gerr, &dbg);
                    std::string err_text = "GStreamer bus error";
                    if (gerr != nullptr) {
                        err_text += ": ";
                        err_text += gerr->message;
                        g_error_free(gerr);
                    }
                    if (dbg != nullptr) {
                        g_free(dbg);
                    }
                    gst_message_unref(msg);
                    capture_errors_.fetch_add(1ULL, std::memory_order_relaxed);
                    source_connected_.store(false, std::memory_order_release);
                    set_last_error(std::move(err_text));
                    break;
                }
                if (mtype == GST_MESSAGE_EOS) {
                    gst_message_unref(msg);
                    source_connected_.store(false, std::memory_order_release);
                    set_last_error("GStreamer pipeline reached EOS");
                    break;
                }
                gst_message_unref(msg);
            }
        }

        GstSample* sample = gst_app_sink_try_pull_sample(
            GST_APP_SINK(gst_->appsink), static_cast<GstClockTime>(step_timeout_ns));
        if (sample == nullptr) {
            if (!running_.load(std::memory_order_acquire)) {
                break;
            }
            if (gst_app_sink_is_eos(GST_APP_SINK(gst_->appsink))) {
                source_connected_.store(false, std::memory_order_release);
                set_last_error("GStreamer appsink reached EOS");
                break;
            }
            const uint64_t now_ns = monotonic_now_ns();
            if (cfg_.frame_timeout_ns > 0ULL && now_ns > last_rx_ns &&
                (now_ns - last_rx_ns) >= cfg_.frame_timeout_ns) {
                capture_timeouts_.fetch_add(1ULL, std::memory_order_relaxed);
                source_connected_.store(false, std::memory_order_release);
                set_last_error("GStreamer capture timeout: frame deadline exceeded");
                // Do NOT recycle stale frames; wait for fresh sample or stop().
            }
            continue;
        }

        const uint64_t rx_ts_ns = monotonic_now_ns();
        GstCaps* caps = gst_sample_get_caps(sample);
        GstBuffer* buf = gst_sample_get_buffer(sample);

        int width = cfg_.width;
        int height = cfg_.height;
        std::string pixel_format = "BGR";
        int channels = 3;
        if (caps != nullptr && gst_caps_get_size(caps) > 0U) {
            const GstStructure* st = gst_caps_get_structure(caps, 0U);
            if (st != nullptr) {
                (void)gst_structure_get_int(st, "width", &width);
                (void)gst_structure_get_int(st, "height", &height);
                const char* fmt = gst_structure_get_string(st, "format");
                if (fmt != nullptr) {
                    pixel_format = fmt;
                    channels = channels_for_format(fmt);
                }
            }
        }

        std::shared_ptr<CameraFrame> frame;
        if (buf != nullptr && width > 0 && height > 0 && channels > 0) {
            GstMapInfo map{};
            if (gst_buffer_map(buf, &map, GST_MAP_READ)) {
                const std::size_t row_bytes =
                    static_cast<std::size_t>(width) * static_cast<std::size_t>(channels);
                const std::size_t tight_bytes = row_bytes * static_cast<std::size_t>(height);
                const std::size_t stride_bytes =
                    (map.size >= tight_bytes && height > 0)
                        ? (map.size / static_cast<std::size_t>(height))
                        : row_bytes;

                if (map.data != nullptr && map.size >= tight_bytes && stride_bytes >= row_bytes) {
                    frame = std::make_shared<CameraFrame>();
                    frame->frame_id = ++frame_counter;
                    frame->capture_ts_ns = rx_ts_ns;
                    frame->width = width;
                    frame->height = height;
                    frame->channels = channels;
                    frame->stride_bytes = static_cast<int>(stride_bytes);
                    frame->pixel_format = std::move(pixel_format);
                    frame->data.resize(tight_bytes);
                    copy_gst_mapped_frame(
                        frame->data.data(), map.data, height, row_bytes, stride_bytes, tight_bytes);
                }
                gst_buffer_unmap(buf, &map);
            }
        }

        gst_sample_unref(sample);

        if (frame && running_.load(std::memory_order_acquire)) {
            last_rx_ns = rx_ts_ns;
            source_connected_.store(true, std::memory_order_release);
            (void)push_frame(std::move(frame));
        } else if (!frame) {
            capture_errors_.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }
}

void CameraTeePipeline::teardown_gstreamer() noexcept {
    if (!gst_) {
        return;
    }
    if (gst_->pipeline != nullptr) {
        (void)gst_element_set_state(gst_->pipeline, GST_STATE_NULL);
    }
    if (gst_->bus != nullptr) {
        gst_object_unref(gst_->bus);
        gst_->bus = nullptr;
    }
    if (gst_->appsink != nullptr) {
        gst_object_unref(gst_->appsink);
        gst_->appsink = nullptr;
    }
    if (gst_->pipeline != nullptr) {
        gst_object_unref(gst_->pipeline);
        gst_->pipeline = nullptr;
    }
}
#endif

void CameraTeePipeline::stop() noexcept {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    source_connected_.store(false, std::memory_order_release);

    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }

#if defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
    teardown_gstreamer();
#endif
    source_connected_.store(false, std::memory_order_release);

    if (!was_running) {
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
    last_frame_ts_ns_.store(monotonic_now_ns(), std::memory_order_release);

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
    s.capture_timeouts = capture_timeouts_.load(std::memory_order_relaxed);
    s.capture_errors = capture_errors_.load(std::memory_order_relaxed);
    s.source_connected = source_connected_.load(std::memory_order_acquire);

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
