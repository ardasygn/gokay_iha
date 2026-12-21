#include "gokay/kalman_iou_tracker.hpp"
#include "gokay/ncnn_yolo.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/target_verifier.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <unistd.h>
#include <vector>

namespace gokay {
namespace {

TEST(VisionTrackerNcnnTest, YoloHeadDecodeAndNmsAndShmsrcString) {
    const std::string shmsrc_str =
        NcnnYoloEngine::build_shmsrc_pipeline_string("/run/gokay/cam_shm.sock", 640, 640);
    EXPECT_NE(shmsrc_str.find("shmsrc socket-path=/run/gokay/cam_shm.sock"), std::string::npos);
    EXPECT_NE(shmsrc_str.find("appsink max-buffers=1 drop=true sync=false"), std::string::npos);

    // Transposed [4 + num_classes=8, num_boxes=3] tensor in 320x320 input space
    constexpr int kBoxes = 3;
    constexpr int kClasses = 8;
    std::vector<float> tensor((4 + kClasses) * kBoxes, 0.0f);

    // Box 0: class 2 (car/vehicle), center (160, 160), size 80x40, conf 0.85
    tensor[0 * kBoxes + 0] = 160.0f;
    tensor[1 * kBoxes + 0] = 160.0f;
    tensor[2 * kBoxes + 0] = 80.0f;
    tensor[3 * kBoxes + 0] = 40.0f;
    tensor[(4 + 2) * kBoxes + 0] = 0.85f;

    // Box 1: heavily overlapping duplicate class 2, lower conf 0.62 -> suppressed by NMS
    tensor[0 * kBoxes + 1] = 162.0f;
    tensor[1 * kBoxes + 1] = 158.0f;
    tensor[2 * kBoxes + 1] = 78.0f;
    tensor[3 * kBoxes + 1] = 42.0f;
    tensor[(4 + 2) * kBoxes + 1] = 0.62f;

    // Box 2: low conf 0.25 -> filtered out
    tensor[0 * kBoxes + 2] = 50.0f;
    tensor[1 * kBoxes + 2] = 50.0f;
    tensor[2 * kBoxes + 2] = 30.0f;
    tensor[3 * kBoxes + 2] = 30.0f;
    tensor[(4 + 2) * kBoxes + 2] = 0.25f;

    const auto dets = NcnnYoloEngine::decode_yolo_head(
        tensor.data(), kBoxes, kClasses, 0.40f, 0.45f, 640, 480, 320, 320);

    ASSERT_EQ(dets.size(), 1U);
    EXPECT_EQ(dets[0].class_id, 2);
    EXPECT_EQ(dets[0].target_class, GOKAY_TARGET_CLASS_VEHICLE);
    EXPECT_NEAR(dets[0].confidence, 0.85f, 1e-4f);
    EXPECT_NEAR(dets[0].w, 160.0f, 1e-3f);
    EXPECT_NEAR(dets[0].h, 60.0f, 1e-3f);
}

TEST(VisionTrackerNcnnTest, KeyframeNcnnAndKalmanIouPreservesTrackIdOver30FramesAndLocksShm) {
    NcnnYoloConfig ycfg;
    ycfg.keyframe_interval = 5U;
    ycfg.num_threads = 2;
    ycfg.input_width = 320;
    ycfg.input_height = 320;

    TrackerConfig tcfg;
    tcfg.iou_match_threshold = 0.25f;
    tcfg.max_missed_frames = 15U;

    TargetVerifierConfig vcfg;
    vcfg.min_consecutive_frames = 3U;
    vcfg.max_jump_m = 1.2f;

    VisionPipelineRunner runner(ycfg, tcfg, vcfg);

    const std::string shm_name =
        "/gokay_test_vision_" + std::to_string(static_cast<long>(::getpid()));
    ShmTripleReader<VisionTarget> reader;
    ASSERT_TRUE(runner.open_shm_writer(shm_name));
    ASSERT_TRUE(reader.open(shm_name, ChannelId::VisionTarget));

    // Moving vehicle bounding box across 45 frames at 30 FPS (dt = 33.3 ms)
    runner.detector().set_detector_hook([](const CameraFrame& frame) -> std::vector<YoloDetection> {
        const float idx = static_cast<float>(frame.frame_id - 1ULL);
        YoloDetection det{};
        det.x = 200.0f + idx * 2.0f;
        det.y = 180.0f + idx * 0.5f;
        det.w = 90.0f;
        det.h = 60.0f;
        det.confidence = 0.88f;
        det.class_id = 2;
        det.target_class = GOKAY_TARGET_CLASS_VEHICLE;
        return {det};
    });

    uint32_t initial_track_id = 0U;
    uint32_t stable_frames = 0U;
    bool locked_seen = false;
    uint64_t now_ns = 1'000'000'000ULL;

    for (uint64_t f = 1ULL; f <= 45ULL; ++f) {
        now_ns += 33'333'333ULL;
        CameraFrame frame{};
        frame.frame_id = f;
        frame.capture_ts_ns = now_ns;
        frame.width = 640;
        frame.height = 480;
        frame.channels = 3;

        const auto step = runner.process_frame(frame, 10.0f, 1.0f / 30.0f, now_ns);
        EXPECT_TRUE(step.published_shm);
        EXPECT_TRUE(step.primary_target.has_value());
        ASSERT_TRUE(step.primary_target.has_value());

        if (initial_track_id == 0U) {
            initial_track_id = step.primary_target->track_id;
        }
        if (step.primary_target->track_id == initial_track_id) {
            ++stable_frames;
        }
        if (f >= 3ULL) {
            EXPECT_TRUE(step.verification.is_locked);
            locked_seen = true;
        }
    }

    EXPECT_EQ(runner.detector().keyframe_inference_count(), 9ULL);  // 45 / 5 keyframes
    EXPECT_EQ(stable_frames, 45U);
    EXPECT_TRUE(locked_seen);

    VisionTarget slot{};
    ASSERT_EQ(reader.read(slot, 1'000'000'000ULL, now_ns, true), ShmReadStatus::Ok);
    EXPECT_TRUE(verify_slot_crc32(slot));
    EXPECT_EQ(slot.track_id, initial_track_id);
    EXPECT_EQ(slot.target_detected, 1U);
    EXPECT_EQ(slot.target_locked_3f, 1U);

    reader.close();
    runner.close_shm(true);
}

TEST(VisionTrackerNcnnTest, TargetVerifierRejectsJumpLowConfBoundsAndCoasts) {
    TargetVerifierConfig cfg;
    cfg.min_confidence = 0.45f;
    cfg.max_engagement_alt_m = 20.0f;
    cfg.min_consecutive_frames = 3U;
    cfg.max_jump_m = 1.2f;
    cfg.max_coast_frames = 2U;
    cfg.target_lost_timeout_ns = 500'000'000ULL;
    TargetVerifier verifier(cfg);

    TargetCandidate base{};
    base.detected = true;
    base.width_px = 640U;
    base.height_px = 480U;
    base.u_px = 320.0f;
    base.v_px = 240.0f;
    base.confidence = 0.85f;

    // 1. High altitude rejected
    const auto high_alt = verifier.evaluate(base, 25.0f, 1'000'000'000ULL);
    EXPECT_TRUE(high_alt.rejected);
    EXPECT_EQ(high_alt.reject_reason, TargetRejectReason::HighAltitude);
    EXPECT_FALSE(high_alt.is_locked);

    // 2. Out-of-bounds pixel rejected
    auto bad_px = base;
    bad_px.u_px = 700.0f;
    const auto inv_res = verifier.evaluate(bad_px, 10.0f, 1'050'000'000ULL);
    EXPECT_TRUE(inv_res.rejected);
    EXPECT_EQ(inv_res.reject_reason, TargetRejectReason::InvalidPixel);

    // 3. Low confidence rejected
    auto low_conf = base;
    low_conf.confidence = 0.20f;
    const auto low_res = verifier.evaluate(low_conf, 10.0f, 1'100'000'000ULL);
    EXPECT_TRUE(low_res.rejected);
    EXPECT_EQ(low_res.reject_reason, TargetRejectReason::LowConfidence);

    // 4. Three consistent frames achieve lock
    uint64_t t = 2'000'000'000ULL;
    for (int i = 0; i < 3; ++i) {
        t += 40'000'000ULL;
        const auto res = verifier.evaluate(base, 10.0f, t);
        EXPECT_FALSE(res.rejected);
        EXPECT_EQ(res.is_locked, (i == 2));
    }
    EXPECT_TRUE(verifier.is_locked());

    // 5. Sudden > 1.2 m spatial jump rejected while locking coasts cleanly
    auto jump = base;
    jump.u_px = 500.0f;  // ((500-320)/600)*10 = 3.0 m > 1.2 m
    t += 40'000'000ULL;
    const auto jump_res = verifier.evaluate(jump, 10.0f, t);
    EXPECT_TRUE(jump_res.rejected);
    EXPECT_EQ(jump_res.reject_reason, TargetRejectReason::SpatialJump);
    EXPECT_TRUE(jump_res.is_locked);
    EXPECT_TRUE(jump_res.coasting);

    // 6. Timeout expires lock when target disappears beyond target_lost_timeout_ns
    TargetCandidate empty{};
    empty.detected = false;
    const auto lost_res = verifier.evaluate(empty, 10.0f, t + 800'000'000ULL);
    EXPECT_FALSE(lost_res.is_locked);
    EXPECT_EQ(lost_res.reject_reason, TargetRejectReason::TargetLostTimeout);
}

TEST(VisionTrackerNcnnTest, SparsePlateRoiDefaultOffAndRateLimited) {
    NcnnYoloEngine default_eng;
    EXPECT_FALSE(default_eng.config().enable_plate_roi);

    YoloDetection veh{};
    veh.x = 100.0f;
    veh.y = 100.0f;
    veh.w = 80.0f;
    veh.h = 40.0f;
    veh.confidence = 0.85f;
    veh.class_id = 2;
    veh.target_class = GOKAY_TARGET_CLASS_VEHICLE;

    EXPECT_FALSE(default_eng.should_run_plate_roi(veh, true, 1'000'000'000ULL));

    // When explicitly enabled: rate-limited to <= 1.5 Hz on verified vehicle ROI only
    NcnnYoloConfig cfg;
    cfg.enable_plate_roi = true;
    cfg.plate_max_hz = 1.0f;
    NcnnYoloEngine plate_eng(cfg);

    EXPECT_FALSE(plate_eng.should_run_plate_roi(veh, false, 1'000'000'000ULL));
    EXPECT_TRUE(plate_eng.should_run_plate_roi(veh, true, 1'000'000'000ULL));
    EXPECT_FALSE(plate_eng.should_run_plate_roi(veh, true, 1'500'000'000ULL));  // < 1.0 s
    EXPECT_TRUE(plate_eng.should_run_plate_roi(veh, true, 2'100'000'000ULL));   // >= 1.0 s

    CameraFrame frame{};
    frame.width = 640;
    frame.height = 480;
    frame.channels = 3;
    frame.data.assign(640U * 480U * 3U, 0x42U);

    CameraFrame roi{};
    EXPECT_TRUE(NcnnYoloEngine::extract_vehicle_roi(frame, veh, roi));
    EXPECT_EQ(roi.width, 80);
    EXPECT_EQ(roi.height, 40);
}

TEST(VisionTrackerNcnnTest, ModelLoadingValidationErrorsAndSyntheticHookFlagging) {
    NcnnYoloEngine eng;
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::NotLoaded);
    EXPECT_FALSE(eng.is_model_loaded());
    EXPECT_FALSE(eng.has_synthetic_hook());

    CameraFrame frame{};
    frame.frame_id = 1ULL;
    frame.capture_ts_ns = 1'000'000'000ULL;
    frame.width = 640;
    frame.height = 480;
    frame.channels = 3;
    frame.data.assign(640U * 480U * 3U, 0x20U);

    // 1. Unloaded detect must return empty and NOT claim Loaded
    const auto unloaded_dets = eng.detect(frame);
    EXPECT_TRUE(unloaded_dets.empty());
    EXPECT_EQ(eng.last_inference_status(), NcnnModelStatus::NotLoaded);

    // 2. Empty paths -> LoadErrorMissingFile
    EXPECT_FALSE(eng.load_model("", ""));
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::LoadErrorMissingFile);
    EXPECT_FALSE(eng.last_error().empty());

    // 3. .onnx rejection -> LoadErrorUnsupportedFormat
    EXPECT_FALSE(eng.load_model("/tmp/yolov8n.onnx", "/tmp/yolov8n.bin"));
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::LoadErrorUnsupportedFormat);
    EXPECT_FALSE(eng.last_error().empty());

    EXPECT_FALSE(eng.load_model("/tmp/yolov8n.param", "/tmp/yolov8n.ONNX"));
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::LoadErrorUnsupportedFormat);

    // 4. Missing .param / .bin files on disk -> LoadErrorMissingFile
    EXPECT_FALSE(eng.load_model("/tmp/gokay_missing_model_xyz.param",
                                "/tmp/gokay_missing_model_xyz.bin"));
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::LoadErrorMissingFile);
    EXPECT_FALSE(eng.last_error().empty());

    // 5. Existing .param / .bin files when NCNN engine is unavailable -> LoadErrorEngineUnavailable
    const std::string base =
        "/tmp/gokay_ncnn_test_" + std::to_string(static_cast<long>(::getpid()));
    const std::string param_file = base + ".param";
    const std::string bin_file = base + ".bin";
    {
        std::ofstream pf(param_file, std::ios::binary);
        pf << "7767517\n0 0\n";
        std::ofstream bf(bin_file, std::ios::binary);
        bf << "dummy";
    }
    if (!NcnnYoloEngine::is_ncnn_compiled()) {
        EXPECT_FALSE(eng.load_model(param_file, bin_file));
        EXPECT_EQ(eng.model_status(), NcnnModelStatus::LoadErrorEngineUnavailable);
        EXPECT_FALSE(eng.is_model_loaded());
        EXPECT_FALSE(eng.last_error().empty());
        const auto no_engine_dets = eng.detect(frame);
        EXPECT_TRUE(no_engine_dets.empty());
        EXPECT_EQ(eng.last_inference_status(), NcnnModelStatus::LoadErrorEngineUnavailable);
    }
    std::filesystem::remove(param_file);
    std::filesystem::remove(bin_file);

    // 6. Synthetic hook MUST be explicitly flagged as SyntheticHookOnly + is_synthetic == true
    eng.set_detector_hook([](const CameraFrame&) -> std::vector<YoloDetection> {
        YoloDetection d{};
        d.x = 100.0f;
        d.y = 120.0f;
        d.w = 80.0f;
        d.h = 50.0f;
        d.confidence = 0.91f;
        d.class_id = 2;
        d.target_class = GOKAY_TARGET_CLASS_VEHICLE;
        d.is_synthetic = false;  // Intentionally false to verify engine forces is_synthetic = true
        return {d};
    });
    EXPECT_EQ(eng.model_status(), NcnnModelStatus::SyntheticHookOnly);
    EXPECT_FALSE(eng.is_model_loaded());
    EXPECT_TRUE(eng.has_synthetic_hook());

    const auto syn_dets = eng.detect(frame);
    ASSERT_EQ(syn_dets.size(), 1U);
    EXPECT_TRUE(syn_dets[0].is_synthetic);
    EXPECT_EQ(eng.last_inference_status(), NcnnModelStatus::SyntheticHookOnly);
}

}  // namespace
}  // namespace gokay
