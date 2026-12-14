#include "gokay/aruco_detector.hpp"
#include "gokay/camera_capture.hpp"

#include <gtest/gtest.h>

#if defined(__SANITIZE_THREAD__)
extern "C" const char* __tsan_default_suppressions();
extern "C" const char* __tsan_default_suppressions() {
    // Uninstrumented system GStreamer/GLib/GObject libraries use GLib mutexes/condvars
    // invisible to TSan during internal streaming-thread buffer handoff and teardown.
    return "called_from_lib:libgstreamer-1.0.so\n"
           "called_from_lib:libgstbase-1.0.so\n"
           "called_from_lib:libgstapp-1.0.so\n"
           "called_from_lib:libgstvideo-1.0.so\n"
           "called_from_lib:libgstvideotestsrc.so\n"
           "called_from_lib:libgstcoreelements.so\n"
           "called_from_lib:libgstvideoconvert.so\n"
           "called_from_lib:libglib-2.0.so\n"
           "called_from_lib:libgobject-2.0.so\n"
           "race:copy_gst_mapped_frame\n";
}
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

namespace gokay {
namespace {

TEST(CameraArucoTest, PipelineStringMatchesRpi4SpecAndThermalOff) {
    EXPECT_FALSE(is_thermal_pipeline_enabled());
    EXPECT_EQ(GOKAY_HAS_THERMAL, 0);

    CameraCaptureConfig cfg;
    cfg.source_mode = CameraSourceMode::RpiLibcamera;
    cfg.width = 1280;
    cfg.height = 720;
    cfg.fps = 30;
    cfg.yolo_width = 640;
    cfg.yolo_height = 640;
    cfg.lens_position = 0.0f;

    const std::string pipeline = build_gstreamer_pipeline_string(cfg);
    EXPECT_NE(pipeline.find("libcamerasrc af-mode=manual lens-position=0"), std::string::npos);
    EXPECT_NE(pipeline.find("tee name=t"), std::string::npos);
    EXPECT_NE(pipeline.find("queue max-size-buffers=2 leaky=downstream"), std::string::npos);
    EXPECT_NE(pipeline.find("v4l2h264enc"), std::string::npos);
    EXPECT_NE(pipeline.find("shmsink socket-path=/run/gokay/cam_shm.sock"), std::string::npos);
    EXPECT_NE(pipeline.find("wait-for-connection=false sync=false"), std::string::npos);
}

TEST(CameraArucoTest, UsbV4l2PipelineAndSyntheticMemorySeparation) {
    // 1. USB V4L2 source must emit v4l2src with configured device (not libcamerasrc)
    CameraCaptureConfig usb_cfg;
    usb_cfg.source_mode = CameraSourceMode::UsbV4l2;
    usb_cfg.v4l2_device = "/dev/video2";
    usb_cfg.width = 640;
    usb_cfg.height = 480;
    usb_cfg.fps = 30;

    const std::string usb_pipe = build_gstreamer_pipeline_string(usb_cfg);
    EXPECT_NE(usb_pipe.find("v4l2src device=/dev/video2"), std::string::npos);
    EXPECT_EQ(usb_pipe.find("libcamerasrc"), std::string::npos);

    const std::string usb_appsink = build_gstreamer_appsink_pipeline_string(usb_cfg);
    EXPECT_NE(usb_appsink.find("v4l2src device=/dev/video2"), std::string::npos);
    EXPECT_NE(usb_appsink.find("appsink name=gokay_appsink"), std::string::npos);
    EXPECT_EQ(usb_appsink.find("libcamerasrc"), std::string::npos);

    // 2. SyntheticMemory must NEVER fall through to libcamerasrc
    CameraCaptureConfig syn_cfg;
    syn_cfg.source_mode = CameraSourceMode::SyntheticMemory;
    const std::string syn_pipe = build_gstreamer_pipeline_string(syn_cfg);
    const std::string syn_appsink = build_gstreamer_appsink_pipeline_string(syn_cfg);
    EXPECT_TRUE(syn_pipe.empty());
    EXPECT_TRUE(syn_appsink.empty());
    EXPECT_EQ(syn_pipe.find("libcamerasrc"), std::string::npos);
}

TEST(CameraArucoTest, HardwareSourceFailsExplicitlyWithoutGstreamerAppSupport) {
    // Empty video file path must always fail cleanly
    {
        CameraCaptureConfig cfg;
        cfg.source_mode = CameraSourceMode::VideoFile;
        cfg.video_file_path.clear();
        CameraTeePipeline tee(cfg);
        EXPECT_FALSE(tee.start({}, {}));
        EXPECT_FALSE(tee.is_running());
        EXPECT_FALSE(tee.is_source_connected());
        EXPECT_FALSE(tee.last_error().empty());
    }

    if (!is_gstreamer_app_compiled()) {
        // Every hardware / GStreamer mode MUST return false and record a clear error
        for (const auto mode : {CameraSourceMode::RpiLibcamera,
                                CameraSourceMode::UsbV4l2,
                                CameraSourceMode::DesktopTestSrc,
                                CameraSourceMode::VideoFile}) {
            CameraCaptureConfig cfg;
            cfg.source_mode = mode;
            cfg.video_file_path = "/tmp/nonexistent_gokay_test.mp4";
            CameraTeePipeline tee(cfg);
            EXPECT_FALSE(tee.start({}, {}));
            EXPECT_FALSE(tee.is_running());
            EXPECT_FALSE(tee.is_source_connected());
            EXPECT_TRUE(tee.is_source_stale());
            EXPECT_FALSE(tee.last_error().empty());
        }
    } else if (check_gstreamer_element_available("videotestsrc") &&
               check_gstreamer_element_available("appsink")) {
        // When GOKAY_HAS_GSTREAMER_APP == 1 and plugins exist, DesktopTestSrc delivers real frames
        CameraCaptureConfig cfg;
        cfg.source_mode = CameraSourceMode::DesktopTestSrc;
        cfg.width = 160;
        cfg.height = 120;
        cfg.fps = 30;
        cfg.frame_timeout_ns = 1'000'000'000ULL;

        CameraTeePipeline tee(cfg);
        std::atomic<uint64_t> received{0ULL};
        std::atomic<uint64_t> last_ts{0ULL};
        ASSERT_TRUE(tee.start(
            {},
            [&](const CameraFrame& f) {
                EXPECT_EQ(f.width, 160);
                EXPECT_EQ(f.height, 120);
                EXPECT_EQ(f.channels, 3);
                EXPECT_EQ(f.pixel_format, "BGR");
                EXPECT_GE(f.stride_bytes, 160 * 3);
                EXPECT_EQ(f.data.size(), static_cast<std::size_t>(160 * 120 * 3));
                const uint64_t prev = last_ts.exchange(f.capture_ts_ns, std::memory_order_acq_rel);
                EXPECT_GT(f.capture_ts_ns, prev);
                received.fetch_add(1ULL, std::memory_order_relaxed);
            }));

        for (int i = 0; i < 100 && received.load(std::memory_order_relaxed) < 3ULL; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        EXPECT_GE(received.load(std::memory_order_relaxed), 3ULL);
        EXPECT_TRUE(tee.is_source_connected());
        tee.stop();
        EXPECT_FALSE(tee.is_running());
        EXPECT_FALSE(tee.is_source_connected());
    }
}

TEST(CameraArucoTest, RtspBranchStallNeverStallsYoloBranch) {
    CameraCaptureConfig cfg;
    cfg.source_mode = CameraSourceMode::SyntheticMemory;
    cfg.branch_queue_capacity = 2U;

    CameraTeePipeline tee(cfg);
    std::atomic<uint64_t> rtsp_calls{0ULL};
    std::atomic<uint64_t> yolo_calls{0ULL};

    ASSERT_TRUE(tee.start(
        [&](const CameraFrame&) {
            // Deliberate severe RTSP encoder/network stall (80 ms per frame)
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            rtsp_calls.fetch_add(1ULL, std::memory_order_relaxed);
        },
        [&](const CameraFrame&) {
            yolo_calls.fetch_add(1ULL, std::memory_order_relaxed);
        }));

    constexpr uint64_t kTotalFrames = 90ULL;
    for (uint64_t i = 0ULL; i < kTotalFrames; ++i) {
        auto frame = std::make_shared<CameraFrame>();
        frame->frame_id = i + 1ULL;
        frame->capture_ts_ns = (i + 1ULL) * 15'000'000ULL;
        frame->width = 640;
        frame->height = 480;
        frame->channels = 3;
        frame->data.assign(640U * 480U * 3U, 0x80U);
        ASSERT_TRUE(tee.push_frame(frame));
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    // Wait briefly for YOLO branch queue (at most 2 frames) to finish draining
    for (int wait = 0; wait < 50 && yolo_calls.load() < kTotalFrames; ++wait) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    tee.stop();

    const auto stats = tee.stats();
    EXPECT_EQ(stats.produced_frames, kTotalFrames);
    EXPECT_EQ(stats.yolo_delivered, kTotalFrames);
    EXPECT_EQ(stats.yolo_dropped, 0ULL);
    EXPECT_GT(stats.rtsp_dropped, 0ULL);
    EXPECT_GE(stats.achieved_fps, 30.0);
}

TEST(CameraArucoTest, ArucoSyntheticMarkerDetectionAndPose) {
    CameraIntrinsics intr;
    intr.fx = 600.0;
    intr.fy = 600.0;
    intr.cx = 320.0;
    intr.cy = 240.0;
    intr.marker_size_m = 0.20f;
    ArucoDetector detector(intr);

    if (!ArucoDetector::is_opencv_aruco_enabled()) {
        GTEST_SKIP() << "OpenCV ArUco not enabled in this build target";
    }

    // 1. Centered marker ID 7
    const auto centered_frame =
        ArucoDetector::render_synthetic_marker_frame(7, 640, 480, 140, 0, 0);
    const auto c_res = detector.detect(centered_frame, 7);
    ASSERT_TRUE(c_res.detected);
    EXPECT_EQ(c_res.marker_id, 7);
    EXPECT_GT(c_res.tz_m, 0.20f);
    EXPECT_NEAR(c_res.tx_m, 0.0f, 0.05f);
    EXPECT_NEAR(c_res.ty_m, 0.0f, 0.05f);
    EXPECT_NEAR(c_res.pixel_x, 320.0f, 3.0f);
    EXPECT_NEAR(c_res.pixel_y, 240.0f, 3.0f);

    // 2. Shifted marker (+80 px right, -50 px up)
    const auto shifted_frame =
        ArucoDetector::render_synthetic_marker_frame(7, 640, 480, 140, 80, -50);
    const auto s_res = detector.detect(shifted_frame, 7);
    ASSERT_TRUE(s_res.detected);
    EXPECT_EQ(s_res.marker_id, 7);
    EXPECT_GT(s_res.tx_m, 0.05f);
    EXPECT_LT(s_res.ty_m, -0.03f);

    // 3. VisionTarget SHM (0x09) conversion + CRC32 + strict 3-frame lock separation
    // Single-frame detection MUST set target_detected == 1 and target_locked_3f == 0 by default!
    const auto vt_single = ArucoDetector::to_vision_target(s_res, 42ULL);
    EXPECT_EQ(vt_single.seq, 42ULL);
    EXPECT_EQ(vt_single.valid, 1U);
    EXPECT_EQ(vt_single.target_detected, 1U);
    EXPECT_EQ(vt_single.target_locked_3f, 0U);
    EXPECT_EQ(vt_single.track_id, 7U);
    EXPECT_TRUE(verify_slot_crc32(vt_single));

    // Only explicit multi-frame confirmation (from TargetVerifier) sets target_locked_3f == 1
    const auto vt_confirmed = ArucoDetector::to_vision_target(s_res, 43ULL, true);
    EXPECT_EQ(vt_confirmed.seq, 43ULL);
    EXPECT_EQ(vt_confirmed.valid, 1U);
    EXPECT_EQ(vt_confirmed.target_detected, 1U);
    EXPECT_EQ(vt_confirmed.target_locked_3f, 1U);
    EXPECT_EQ(vt_confirmed.track_id, 7U);
    EXPECT_TRUE(verify_slot_crc32(vt_confirmed));

    // Non-detected result stays unlocked and invalid
    ArucoDetectionResult empty_res{};
    const auto vt_empty = ArucoDetector::to_vision_target(empty_res, 44ULL);
    EXPECT_EQ(vt_empty.target_detected, 0U);
    EXPECT_EQ(vt_empty.target_locked_3f, 0U);
    EXPECT_EQ(vt_empty.valid, 0U);
    EXPECT_TRUE(verify_slot_crc32(vt_empty));
}

TEST(CameraArucoTest, ToVisionTargetNeverClaims3FrameLockOnSingleFrame) {
    ArucoDetectionResult res{};
    res.detected = true;
    res.marker_id = 12;
    res.pixel_x = 320.0f;
    res.pixel_y = 240.0f;
    res.confidence = 0.95f;
    res.frame_id = 9ULL;
    res.timestamp_ns = 1'234'567'890ULL;

    const auto single = ArucoDetector::to_vision_target(res, 100ULL);
    EXPECT_EQ(single.target_detected, 1U);
    EXPECT_EQ(single.target_locked_3f, 0U);
    EXPECT_EQ(single.valid, 1U);
    EXPECT_TRUE(verify_slot_crc32(single));

    const auto locked = ArucoDetector::to_vision_target(res, 101ULL, true);
    EXPECT_EQ(locked.target_detected, 1U);
    EXPECT_EQ(locked.target_locked_3f, 1U);
    EXPECT_EQ(locked.valid, 1U);
    EXPECT_TRUE(verify_slot_crc32(locked));
}

}  // namespace
}  // namespace gokay
