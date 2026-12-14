#include "gokay/aruco_detector.hpp"
#include "gokay/camera_capture.hpp"

#include <gtest/gtest.h>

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

    // 3. VisionTarget SHM (0x09) conversion + CRC32
    const auto vt = ArucoDetector::to_vision_target(s_res, 42ULL);
    EXPECT_EQ(vt.seq, 42ULL);
    EXPECT_EQ(vt.valid, 1U);
    EXPECT_EQ(vt.target_detected, 1U);
    EXPECT_EQ(vt.track_id, 7U);
    EXPECT_TRUE(verify_slot_crc32(vt));
}

}  // namespace
}  // namespace gokay
