#include "gokay/aruco_detector.hpp"
#include "gokay/camera_capture.hpp"
#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/kalman_iou_tracker.hpp"
#include "gokay/launcher.hpp"
#include "gokay/ncnn_yolo.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/target_verifier.hpp"

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>

#if defined(GOKAY_HAS_GSTREAMER) && GOKAY_HAS_GSTREAMER && \
    defined(GOKAY_HAS_GSTREAMER_APP) && GOKAY_HAS_GSTREAMER_APP
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#define GOKAY_VISION_HAS_GST_APPSINK 1
#else
#define GOKAY_VISION_HAS_GST_APPSINK 0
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

struct VisionCliArgs {
    std::string param_path{"/opt/gokay/models/yolov8n.param"};
    std::string bin_path{"/opt/gokay/models/yolov8n.bin"};
    std::string cam_socket{"/run/gokay/cam_shm.sock"};
    std::string shm_vision{std::string(gokay::config::kShmVisionTarget)};
    std::string shm_radar{std::string(gokay::config::kShmSensorRadar)};
    int width{640};
    int height{480};
    int aruco_marker_id{-1};
    double fps{25.0};
    bool self_check{false};
};

void print_usage() {
    std::cout << "Usage: gokay_vision_proc [OPTIONS]\n"
              << "  --param PATH        NCNN .param model path (default: /opt/gokay/models/yolov8n.param)\n"
              << "  --bin PATH          NCNN .bin model path (default: /opt/gokay/models/yolov8n.bin)\n"
              << "  --cam-socket PATH   Camera shmsrc socket (default: /run/gokay/cam_shm.sock)\n"
              << "  --shm-vision NAME   SHM_VISION_TARGET name (default: /gokay_vision_target)\n"
              << "  --shm-radar NAME    SHM_SENSOR_RADAR name (default: /gokay_sns_radar)\n"
              << "  --width PX          Expected frame width (default: 640)\n"
              << "  --height PX         Expected frame height (default: 480)\n"
              << "  --aruco-id ID       Specific ArUco DICT_4X4_50 marker ID (-1 = any)\n"
              << "  --fps RATE          Processing cadence in Hz (default: 25)\n"
              << "  --self-check        Verify vision pipeline components with ZERO fake detections\n"
              << "  -h, --help          Show this help\n";
}

int run_self_check(const VisionCliArgs& args) {
    gokay::ArucoDetector aruco;
    gokay::NcnnYoloConfig ycfg{};
    ycfg.param_path = args.param_path;
    ycfg.bin_path = args.bin_path;
    ycfg.shm_socket_path = args.cam_socket;
    gokay::VisionPipelineRunner runner(ycfg);

    // Feed an empty frame to verify zero fake detections when no real camera/model is loaded
    gokay::CameraFrame empty_frame{};
    empty_frame.frame_id = 1U;
    empty_frame.capture_ts_ns = gokay::monotonic_now_ns();
    empty_frame.width = args.width;
    empty_frame.height = args.height;
    empty_frame.channels = 3;

    const auto aruco_res = aruco.detect(empty_frame, args.aruco_marker_id);
    const auto step_res =
        runner.process_frame(empty_frame, 5.0f, 0.04f, empty_frame.capture_ts_ns);

    if (aruco_res.detected || step_res.verification.is_locked ||
        step_res.shm_slot.target_detected != 0U) {
        std::cerr << "gokay_vision_proc --self-check FAILED: unexpected synthetic detection on empty frame!\n";
        return 1;
    }

    const std::string pipe_str =
        gokay::NcnnYoloEngine::build_shmsrc_pipeline_string(args.cam_socket, args.width, args.height);
    if (pipe_str.empty()) {
        std::cerr << "gokay_vision_proc --self-check FAILED: empty shmsrc pipeline string\n";
        return 1;
    }

    std::cout << "gokay_vision_proc --self-check OK ("
              << "opencv_aruco=" << (gokay::ArucoDetector::is_opencv_aruco_enabled() ? 1 : 0)
              << ", ncnn=" << (gokay::NcnnYoloEngine::is_ncnn_compiled() ? 1 : 0)
              << ", gst=" << (gokay::is_gstreamer_runtime_compiled() ? 1 : 0)
              << ", gst_appsink=" << GOKAY_VISION_HAS_GST_APPSINK
              << ", zero_fake_detections=VERIFIED)\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    VisionCliArgs args{};

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--param" && (i + 1) < argc) {
            args.param_path = argv[++i];
        } else if (arg == "--bin" && (i + 1) < argc) {
            args.bin_path = argv[++i];
        } else if (arg == "--cam-socket" && (i + 1) < argc) {
            args.cam_socket = argv[++i];
        } else if (arg == "--shm-vision" && (i + 1) < argc) {
            args.shm_vision = argv[++i];
        } else if (arg == "--shm-radar" && (i + 1) < argc) {
            args.shm_radar = argv[++i];
        } else if (arg == "--width" && (i + 1) < argc) {
            args.width = std::atoi(argv[++i]);
        } else if (arg == "--height" && (i + 1) < argc) {
            args.height = std::atoi(argv[++i]);
        } else if (arg == "--aruco-id" && (i + 1) < argc) {
            args.aruco_marker_id = std::atoi(argv[++i]);
        } else if (arg == "--fps" && (i + 1) < argc) {
            args.fps = std::strtod(argv[++i], nullptr);
        } else if (arg == "--self-check") {
            args.self_check = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::cerr << "gokay_vision_proc: unknown argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    if (args.fps < 1.0) {
        args.fps = 25.0;
    }

    if (args.self_check) {
        return run_self_check(args);
    }

    install_signal_handlers();

    // Pin worker to Core 1-2 (SCHED_OTHER) as defined in default_rpi4_process_plan()
    (void)gokay::apply_process_affinity_and_scheduler(0, {1, 2}, false, 0);

    gokay::ArucoDetector aruco;
    gokay::NcnnYoloConfig ycfg{};
    ycfg.param_path = args.param_path;
    ycfg.bin_path = args.bin_path;
    ycfg.shm_socket_path = args.cam_socket;
    gokay::VisionPipelineRunner runner(ycfg);

    if (!runner.open_shm_writer(args.shm_vision)) {
        std::cerr << "gokay_vision_proc: failed to open SHM_VISION_TARGET writer '"
                  << args.shm_vision << "'\n";
        return 1;
    }

    gokay::ShmTripleReader<gokay::RadarAlt> radar_reader;
    (void)radar_reader.open(args.shm_radar, gokay::ChannelId::SensorRadar);

    const bool model_files_present =
        std::filesystem::exists(args.param_path) && std::filesystem::exists(args.bin_path);
    bool ncnn_loaded = false;
    if (model_files_present) {
        ncnn_loaded = runner.detector().load_model(args.param_path, args.bin_path);
    }

    const bool cam_socket_present = std::filesystem::exists(args.cam_socket);
    const bool has_shmsrc = gokay::check_gstreamer_element_available("shmsrc");
    const bool has_appsink = gokay::check_gstreamer_element_available("appsink");

    const bool vision_ready =
        cam_socket_present && (GOKAY_VISION_HAS_GST_APPSINK != 0) && has_shmsrc && has_appsink &&
        (ncnn_loaded || gokay::ArucoDetector::is_opencv_aruco_enabled());

    if (!vision_ready) {
        std::cerr
            << "gokay_vision_proc: [SAFE_DEGRADED_MODE] Vision disabled (ZERO fake detections). "
            << "Diagnostics: cam_socket(" << args.cam_socket << ")=" << (cam_socket_present ? "OK" : "MISSING")
            << ", model_files=" << (model_files_present ? "OK" : "MISSING")
            << ", ncnn_loaded=" << (ncnn_loaded ? "OK" : "NO")
            << ", opencv_aruco=" << (gokay::ArucoDetector::is_opencv_aruco_enabled() ? "OK" : "NO")
            << ", gst_appsink=" << ((GOKAY_VISION_HAS_GST_APPSINK && has_shmsrc && has_appsink) ? "OK" : "NO")
            << "\n"
            << std::flush;

        // Safe degraded standby: publish no-target slots so FlightCore knows vision is alive but unlocked
        gokay::ShmTripleWriter<gokay::VisionTarget> status_pub;
        runner.close_shm(false);
        const bool status_pub_ok =
            status_pub.open(args.shm_vision, gokay::ChannelId::VisionTarget);

        gokay::FixedRateTimer idle_timer(5.0);
        uint64_t idle_seq = 0ULL;
        while (!g_stop_requested.load(std::memory_order_acquire)) {
            (void)idle_timer.wait_next();
            if (status_pub_ok) {
                const uint64_t now_ns = gokay::monotonic_now_ns();
                gokay::VisionTarget empty_vt{};
                empty_vt.seq = ++idle_seq;
                empty_vt.capture_ts_ns = now_ns;
                empty_vt.publish_ts_ns = now_ns;
                empty_vt.conf_q16 = 0U;
                empty_vt.target_detected = 0U;
                empty_vt.target_locked_3f = 0U;
                empty_vt.valid = 0U;
                gokay::stamp_slot_crc32(empty_vt);
                (void)status_pub.publish(empty_vt);
            }
        }
        status_pub.close(false);
        radar_reader.close();
        std::cout << "gokay_vision_proc: safe degraded standby exited cleanly.\n";
        return 0;
    }

#if GOKAY_VISION_HAS_GST_APPSINK
    if (!gst_is_initialized()) {
        GError* init_err = nullptr;
        if (!gst_init_check(nullptr, nullptr, &init_err)) {
            if (init_err != nullptr) {
                g_error_free(init_err);
            }
            std::cerr << "gokay_vision_proc: [SAFE_DEGRADED_MODE] gst_init_check failed; exiting.\n";
            runner.close_shm(false);
            radar_reader.close();
            return 1;
        }
    }

    const std::string pipe_desc =
        gokay::NcnnYoloEngine::build_shmsrc_pipeline_string(args.cam_socket, args.width, args.height);
    GError* parse_err = nullptr;
    GstElement* pipeline = gst_parse_launch(pipe_desc.c_str(), &parse_err);
    if (pipeline == nullptr || parse_err != nullptr) {
        std::cerr << "gokay_vision_proc: [SAFE_DEGRADED_MODE] gst_parse_launch failed: "
                  << (parse_err != nullptr ? parse_err->message : "unknown error") << "\n";
        if (parse_err != nullptr) {
            g_error_free(parse_err);
        }
        if (pipeline != nullptr) {
            gst_object_unref(pipeline);
        }
        runner.close_shm(false);
        radar_reader.close();
        return 1;
    }

    GstElement* sink_elem = gst_bin_get_by_name(GST_BIN(pipeline), "vision_sink");
    if (sink_elem == nullptr) {
        // Fallback: find any appsink inside the pipeline
        GstIterator* it = gst_bin_iterate_elements(GST_BIN(pipeline));
        GValue item = G_VALUE_INIT;
        while (gst_iterator_next(it, &item) == GST_ITERATOR_OK) {
            GstElement* elem = GST_ELEMENT(g_value_get_object(&item));
            if (GST_IS_APP_SINK(elem)) {
                sink_elem = GST_ELEMENT(gst_object_ref(elem));
                g_value_unset(&item);
                break;
            }
            g_value_unset(&item);
        }
        gst_iterator_free(it);
    }

    if (sink_elem == nullptr) {
        std::cerr << "gokay_vision_proc: [SAFE_DEGRADED_MODE] no appsink element in shmsrc pipeline\n";
        gst_object_unref(pipeline);
        runner.close_shm(false);
        radar_reader.close();
        return 1;
    }

    const GstStateChangeReturn st_ret = gst_element_set_state(pipeline, GST_STATE_PLAYING);
    if (st_ret == GST_STATE_CHANGE_FAILURE) {
        std::cerr << "gokay_vision_proc: [SAFE_DEGRADED_MODE] failed to transition shmsrc pipeline to PLAYING\n";
        gst_object_unref(sink_elem);
        gst_object_unref(pipeline);
        runner.close_shm(false);
        radar_reader.close();
        return 1;
    }

    std::cout << "gokay_vision_proc: active (ncnn_loaded=" << (ncnn_loaded ? 1 : 0)
              << ", opencv_aruco=" << (gokay::ArucoDetector::is_opencv_aruco_enabled() ? 1 : 0)
              << ", socket=" << args.cam_socket << ")\n"
              << std::flush;

    uint64_t frame_id = 0ULL;
    uint64_t aruco_seq = 0ULL;
    uint64_t prev_ts_ns = gokay::monotonic_now_ns();

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        GstSample* sample =
            gst_app_sink_try_pull_sample(GST_APP_SINK(sink_elem), 100ULL * GST_MSECOND);
        if (sample == nullptr) {
            continue;
        }
        const uint64_t now_ns = gokay::monotonic_now_ns();
        GstBuffer* buf = gst_sample_get_buffer(sample);
        GstMapInfo map{};
        if (buf != nullptr && gst_buffer_map(buf, &map, GST_MAP_READ)) {
            gokay::CameraFrame frame{};
            frame.frame_id = ++frame_id;
            frame.capture_ts_ns = now_ns;
            frame.width = args.width;
            frame.height = args.height;
            frame.channels = 3;
            frame.data.assign(map.data, map.data + map.size);
            gst_buffer_unmap(buf, &map);

            float alt_agl_m = 5.0f;
            gokay::RadarAlt rad{};
            if (radar_reader.is_open() &&
                radar_reader.read(rad, 500'000'000ULL, now_ns, false) == gokay::ShmReadStatus::Ok &&
                rad.valid != 0U) {
                alt_agl_m = static_cast<float>(rad.surface_dist_mm) / 1000.0f;
            }
            const float dt_sec =
                static_cast<float>(std::max<uint64_t>(1'000'000ULL, now_ns - prev_ts_ns)) * 1e-9f;
            prev_ts_ns = now_ns;

            if (gokay::ArucoDetector::is_opencv_aruco_enabled()) {
                const auto ares = aruco.detect(frame, args.aruco_marker_id);
                if (ares.detected) {
                    (void)gokay::ArucoDetector::to_vision_target(ares, ++aruco_seq);
                }
            }
            (void)runner.process_frame(frame, alt_agl_m, dt_sec, now_ns);
        }
        gst_sample_unref(sample);
    }

    (void)gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(sink_elem);
    gst_object_unref(pipeline);
#endif

    runner.close_shm(false);
    radar_reader.close();
    std::cout << "gokay_vision_proc: shutting down cleanly.\n";
    return 0;
}
