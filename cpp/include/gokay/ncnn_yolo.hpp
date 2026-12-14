#pragma once

#include "gokay/camera_capture.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#ifndef GOKAY_HAS_NCNN
#define GOKAY_HAS_NCNN 0
#endif

namespace gokay {

enum class YoloModelVariant : uint8_t {
    Yolov8n = 0,
    Yolo11n = 1,
};

enum class YoloPrecision : uint8_t {
    Fp32 = 0,
    Int8 = 1,
};

enum class NcnnModelStatus : uint8_t {
    NotLoaded = 0,
    Loaded = 1,
    LoadErrorMissingFile = 2,
    LoadErrorUnsupportedFormat = 3,
    LoadErrorEngineUnavailable = 4,
    SyntheticHookOnly = 5,
};

struct YoloDetection {
    float x{0.0f};
    float y{0.0f};
    float w{0.0f};
    float h{0.0f};
    float confidence{0.0f};
    int class_id{0};
    uint8_t target_class{GOKAY_TARGET_CLASS_VEHICLE};
    bool is_synthetic{false};
};

struct NcnnYoloConfig {
    std::string param_path{};
    std::string bin_path{};
    std::string shm_socket_path{"/run/gokay/cam_shm.sock"};
    int input_width{320};
    int input_height{320};
    int num_threads{2};
    uint32_t keyframe_interval{5U};
    float conf_threshold{0.40f};
    float nms_iou_threshold{0.45f};
    YoloModelVariant variant{YoloModelVariant::Yolov8n};
    YoloPrecision precision{YoloPrecision::Fp32};

    // Sparse ROI plate gating: OFF by default on RPi 4; <= 1.5 Hz only on verified vehicle ROI
    bool enable_plate_roi{false};
    float plate_max_hz{1.5f};
    float plate_min_vehicle_conf{0.60f};
    float plate_min_roi_px{48.0f};
};

/**
 * Core 1-2 C++20 NCNN Asynchronous Keyframe Object Detector (Issue #12).
 * Targets YOLOv8n / YOLO11n at 320x320 or 416x416 on BCM2711 Cortex-A72
 * (num_threads=2, FP16 disabled on A72) reading Branch 2 frames from shmsink/shmsrc.
 */
class NcnnYoloEngine {
public:
    using DetectorHook = std::function<std::vector<YoloDetection>(const CameraFrame&)>;

    explicit NcnnYoloEngine(NcnnYoloConfig cfg = {});
    ~NcnnYoloEngine();

    NcnnYoloEngine(const NcnnYoloEngine&) = delete;
    NcnnYoloEngine& operator=(const NcnnYoloEngine&) = delete;

    [[nodiscard]] static constexpr bool is_ncnn_compiled() noexcept {
        return (GOKAY_HAS_NCNN != 0);
    }

    [[nodiscard]] static std::string build_shmsrc_pipeline_string(
        const std::string& socket_path,
        int width,
        int height);

    [[nodiscard]] static uint8_t map_coco_class(int class_id) noexcept;

    [[nodiscard]] static std::vector<YoloDetection> apply_nms(
        std::vector<YoloDetection> raw,
        float iou_threshold);

    /** Decodes [4 + num_classes, num_boxes] transposed YOLOv8/YOLO11 output tensor + NMS. */
    [[nodiscard]] static std::vector<YoloDetection> decode_yolo_head(
        const float* data,
        int num_boxes,
        int num_classes,
        float conf_thresh,
        float nms_iou_thresh,
        int img_w,
        int img_h,
        int input_w,
        int input_h);

    bool load_model(const std::string& param_path, const std::string& bin_path);
    void unload() noexcept;
    void set_detector_hook(DetectorHook hook);

    [[nodiscard]] std::vector<YoloDetection> detect(const CameraFrame& frame);

    /** Evaluates sparse ROI plate detection gate (rate-limited <= plate_max_hz). */
    [[nodiscard]] bool should_run_plate_roi(const YoloDetection& box,
                                            bool target_verified,
                                            uint64_t now_ns) noexcept;

    [[nodiscard]] static bool extract_vehicle_roi(const CameraFrame& frame,
                                                  const YoloDetection& box,
                                                  CameraFrame& out_roi);

    [[nodiscard]] bool is_ready() const noexcept { return model_loaded_ || static_cast<bool>(hook_); }
    [[nodiscard]] bool is_model_loaded() const noexcept { return model_loaded_; }
    [[nodiscard]] bool has_synthetic_hook() const noexcept { return static_cast<bool>(hook_); }
    [[nodiscard]] NcnnModelStatus model_status() const noexcept { return model_status_; }
    [[nodiscard]] NcnnModelStatus last_inference_status() const noexcept {
        return last_inference_status_;
    }
    [[nodiscard]] const std::string& last_error() const noexcept { return last_error_; }
    [[nodiscard]] uint64_t last_inference_us() const noexcept { return last_inference_us_; }
    [[nodiscard]] uint64_t keyframe_inference_count() const noexcept { return keyframe_count_; }
    [[nodiscard]] const NcnnYoloConfig& config() const noexcept { return cfg_; }

private:
    struct Impl;

    NcnnYoloConfig cfg_{};
    Impl* impl_{nullptr};
    bool model_loaded_{false};
    NcnnModelStatus model_status_{NcnnModelStatus::NotLoaded};
    NcnnModelStatus last_inference_status_{NcnnModelStatus::NotLoaded};
    std::string last_error_{};
    DetectorHook hook_{};
    uint64_t last_inference_us_{0ULL};
    uint64_t keyframe_count_{0ULL};
    uint64_t last_plate_roi_ns_{0ULL};
};

}  // namespace gokay
