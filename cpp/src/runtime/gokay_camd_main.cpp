#include "gokay/camera_capture.hpp"
#include "gokay/clock.hpp"
#include "gokay/launcher.hpp"
#include "gokay/rtsp_streamer.hpp"

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

#if defined(GOKAY_HAS_GSTREAMER) && GOKAY_HAS_GSTREAMER
#include <gst/gst.h>
#endif

namespace {

std::atomic<bool> g_stop_requested{false};

void handle_signal(int /*sig*/) {
    g_stop_requested.store(true, std::memory_order_release);
}

void install_signal_handlers() noexcept {
#ifdef __unix__
    struct sigaction sa {};
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    (void)::sigaction(SIGINT, &sa, nullptr);
    (void)::sigaction(SIGTERM, &sa, nullptr);
#else
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
#endif
}

struct CamdCliArgs {
    gokay::CameraSourceMode source_mode{gokay::CameraSourceMode::RpiLibcamera};
    std::string video_file{};
    std::string shm_socket{"/run/gokay/cam_shm.sock"};
    int width{1280};
    int height{720};
    int fps{30};
    bool use_v4l2_h264{true};
    bool fail_if_no_camera{false};
    bool self_check{false};
};

void print_usage() {
    std::cout << "Usage: gokay_camd [OPTIONS]\n"
              << "  --source MODE          libcamera|usb|testsrc|file (default: libcamera)\n"
              << "  --video-file PATH      Video file path when --source file\n"
              << "  --shm-socket PATH      SHM socket path for Branch 2 (default: /run/gokay/cam_shm.sock)\n"
              << "  --width PX             Capture width (default: 1280)\n"
              << "  --height PX            Capture height (default: 720)\n"
              << "  --fps RATE             Capture FPS (default: 30)\n"
              << "  --sw-h264              Use x264enc software encoder instead of v4l2h264enc\n"
              << "  --fail-if-no-camera    Exit non-zero if GStreamer/camera elements are missing\n"
              << "  --self-check           Inspect GStreamer elements & pipeline strings without HW\n"
              << "  -h, --help             Show this help\n";
}

std::string required_source_element(gokay::CameraSourceMode mode) {
    switch (mode) {
        case gokay::CameraSourceMode::RpiLibcamera:
            return "libcamerasrc";
        case gokay::CameraSourceMode::DesktopTestSrc:
            return "videotestsrc";
        case gokay::CameraSourceMode::VideoFile:
            return "filesrc";
        case gokay::CameraSourceMode::SyntheticMemory:
            return "";
        case gokay::CameraSourceMode::UsbV4l2:
            return "v4l2src";
    }
    return "libcamerasrc";
}

int run_self_check(const CamdCliArgs& args) {
    gokay::CameraCaptureConfig cam_cfg{};
    cam_cfg.width = args.width;
    cam_cfg.height = args.height;
    cam_cfg.fps = args.fps;
    cam_cfg.shm_socket_path = args.shm_socket;
    cam_cfg.use_v4l2_h264 = args.use_v4l2_h264;
    cam_cfg.source_mode = args.source_mode;
    cam_cfg.video_file_path = args.video_file;

    gokay::RtspStreamerConfig rtsp_cfg = gokay::RtspStreamerConfig::from_env();
    rtsp_cfg.width = args.width;
    rtsp_cfg.height = args.height;
    rtsp_cfg.fps = args.fps;
    rtsp_cfg.use_v4l2_h264 = args.use_v4l2_h264;

    const std::string tee_str = gokay::build_full_tee_rtsp_shm_pipeline(cam_cfg, rtsp_cfg);
    if (tee_str.empty()) {
        std::cerr << "gokay_camd --self-check FAILED: empty GStreamer tee pipeline\n";
        return 1;
    }

    // Verify CameraTeePipeline and RtspStreamerController instantiate cleanly
    gokay::CameraTeePipeline tee(cam_cfg);
    gokay::RtspStreamerController rtsp(rtsp_cfg);

    const bool gst_compiled = gokay::is_gstreamer_runtime_compiled();
    const bool has_tee = gokay::check_gstreamer_element_available("tee");
    const bool has_shmsink = gokay::check_gstreamer_element_available("shmsink");
    const bool has_libcamera = gokay::check_gstreamer_element_available("libcamerasrc");
    const bool has_v4l2 = gokay::check_gstreamer_element_available("v4l2h264enc");

    std::cout << "gokay_camd --self-check OK (gst_compiled=" << (gst_compiled ? 1 : 0)
              << ", tee=" << (has_tee ? 1 : 0) << ", shmsink=" << (has_shmsink ? 1 : 0)
              << ", libcamerasrc=" << (has_libcamera ? 1 : 0)
              << ", v4l2h264enc=" << (has_v4l2 ? 1 : 0)
              << ", rtsp_url=" << rtsp.config().rtsp_publish_url()
              << ", tee_running=" << (tee.is_running() ? 1 : 0) << ")\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    CamdCliArgs args{};

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--source" && (i + 1) < argc) {
            const std::string_view mode_sv(argv[++i]);
            if (mode_sv == "testsrc") {
                args.source_mode = gokay::CameraSourceMode::DesktopTestSrc;
            } else if (mode_sv == "file") {
                args.source_mode = gokay::CameraSourceMode::VideoFile;
            } else if (mode_sv == "usb" || mode_sv == "v4l2") {
                args.source_mode = gokay::CameraSourceMode::UsbV4l2;
            } else {
                args.source_mode = gokay::CameraSourceMode::RpiLibcamera;
            }
        } else if (arg == "--video-file" && (i + 1) < argc) {
            args.video_file = argv[++i];
        } else if (arg == "--shm-socket" && (i + 1) < argc) {
            args.shm_socket = argv[++i];
        } else if (arg == "--width" && (i + 1) < argc) {
            args.width = std::atoi(argv[++i]);
        } else if (arg == "--height" && (i + 1) < argc) {
            args.height = std::atoi(argv[++i]);
        } else if (arg == "--fps" && (i + 1) < argc) {
            args.fps = std::atoi(argv[++i]);
        } else if (arg == "--sw-h264") {
            args.use_v4l2_h264 = false;
        } else if (arg == "--fail-if-no-camera") {
            args.fail_if_no_camera = true;
        } else if (arg == "--self-check") {
            args.self_check = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::cerr << "gokay_camd: unknown argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    if (args.self_check) {
        return run_self_check(args);
    }

    install_signal_handlers();

    // Pin camera daemon to Core 0 (SCHED_OTHER) as defined in default_rpi4_process_plan()
    (void)gokay::apply_process_affinity_and_scheduler(0, {0}, false, 0);

    gokay::CameraCaptureConfig cam_cfg{};
    cam_cfg.width = args.width;
    cam_cfg.height = args.height;
    cam_cfg.fps = args.fps;
    cam_cfg.shm_socket_path = args.shm_socket;
    cam_cfg.use_v4l2_h264 = args.use_v4l2_h264;
    cam_cfg.source_mode = args.source_mode;
    cam_cfg.video_file_path = args.video_file;

    gokay::RtspStreamerConfig rtsp_cfg = gokay::RtspStreamerConfig::from_env();
    rtsp_cfg.width = args.width;
    rtsp_cfg.height = args.height;
    rtsp_cfg.fps = args.fps;
    rtsp_cfg.use_v4l2_h264 = args.use_v4l2_h264;

    const std::string src_elem = required_source_element(args.source_mode);
    const bool gst_compiled = gokay::is_gstreamer_runtime_compiled();
    const bool has_src = !src_elem.empty() && gokay::check_gstreamer_element_available(src_elem);
    const bool has_tee = gokay::check_gstreamer_element_available("tee");
    const bool has_shmsink = gokay::check_gstreamer_element_available("shmsink");
    const std::string enc_elem = args.use_v4l2_h264 ? "v4l2h264enc" : "x264enc";
    const bool has_enc = gokay::check_gstreamer_element_available(enc_elem);

    const bool hw_ready = gst_compiled && has_src && has_tee && has_shmsink && has_enc;

    if (!hw_ready) {
        std::cerr << "gokay_camd: [SAFE_DISABLED_MODE] GStreamer or camera hardware unavailable "
                  << "(gst_compiled=" << (gst_compiled ? 1 : 0) << ", " << src_elem << "="
                  << (has_src ? 1 : 0) << ", tee=" << (has_tee ? 1 : 0)
                  << ", shmsink=" << (has_shmsink ? 1 : 0) << ", " << enc_elem << "="
                  << (has_enc ? 1 : 0) << "). Zero fake frames emitted.\n"
                  << std::flush;
        if (args.fail_if_no_camera) {
            return 1;
        }
        gokay::FixedRateTimer idle_timer(2.0);
        while (!g_stop_requested.load(std::memory_order_acquire)) {
            (void)idle_timer.wait_next();
        }
        std::cout << "gokay_camd: safe disabled mode exited cleanly.\n";
        return 0;
    }

    gokay::RtspStreamerController rtsp(rtsp_cfg);
    gokay::CameraTeePipeline tee(cam_cfg);
    (void)rtsp.start();
    (void)tee.start(
        [&rtsp](const gokay::CameraFrame& f) { rtsp.on_branch1_frame(f); },
        [](const gokay::CameraFrame&) {});

#if defined(GOKAY_HAS_GSTREAMER) && GOKAY_HAS_GSTREAMER
    const std::string pipeline_str =
        (args.source_mode == gokay::CameraSourceMode::RpiLibcamera)
            ? gokay::build_full_tee_rtsp_shm_pipeline(cam_cfg, rtsp_cfg)
            : gokay::build_gstreamer_pipeline_string(cam_cfg);

    GError* parse_err = nullptr;
    GstElement* pipeline = gst_parse_launch(pipeline_str.c_str(), &parse_err);
    if (pipeline == nullptr || parse_err != nullptr) {
        std::cerr << "gokay_camd: [SAFE_DISABLED_MODE] gst_parse_launch failed: "
                  << (parse_err != nullptr ? parse_err->message : "unknown") << "\n";
        if (parse_err != nullptr) {
            g_error_free(parse_err);
        }
        if (pipeline != nullptr) {
            gst_object_unref(pipeline);
        }
        tee.stop();
        rtsp.stop();
        return 1;
    }

    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
        std::cerr << "gokay_camd: [SAFE_DISABLED_MODE] camera pipeline failed to reach PLAYING\n";
        gst_object_unref(pipeline);
        tee.stop();
        rtsp.stop();
        return 1;
    }

    std::cout << "gokay_camd: active dual-branch pipeline (" << args.width << "x" << args.height
              << "@" << args.fps << "fps, rtsp=" << rtsp.config().rtsp_publish_url()
              << ", shm=" << args.shm_socket << ")\n"
              << std::flush;

    GstBus* bus = gst_element_get_bus(pipeline);
    while (!g_stop_requested.load(std::memory_order_acquire)) {
        GstMessage* msg =
            gst_bus_timed_pop_filtered(bus,
                                       200ULL * GST_MSECOND,
                                       static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
        if (msg != nullptr) {
            if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
                GError* err = nullptr;
                gchar* dbg = nullptr;
                gst_message_parse_error(msg, &err, &dbg);
                std::cerr << "gokay_camd: GStreamer pipeline error: "
                          << (err != nullptr ? err->message : "unknown") << "\n";
                if (err != nullptr) {
                    g_error_free(err);
                }
                if (dbg != nullptr) {
                    g_free(dbg);
                }
            }
            gst_message_unref(msg);
            break;
        }
    }

    gst_object_unref(bus);
    (void)gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(pipeline);
#endif

    tee.stop();
    rtsp.stop();
    const auto rstats = rtsp.stats();
    std::cout << "gokay_camd: shutting down cleanly (rtsp_sent=" << rstats.frames_sent
              << ", rtsp_dropped_offline=" << rstats.frames_dropped_offline << ")\n";
    return 0;
}
