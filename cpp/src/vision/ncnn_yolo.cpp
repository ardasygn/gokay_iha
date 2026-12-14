#include "gokay/ncnn_yolo.hpp"

#include "gokay/clock.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <string_view>

#if GOKAY_HAS_NCNN
#include <ncnn/net.h>
#endif

namespace gokay {

namespace {

bool has_extension_ci(std::string_view path, std::string_view ext) noexcept {
    if (path.size() < ext.size()) {
        return false;
    }
    const std::size_t off = path.size() - ext.size();
    for (std::size_t i = 0U; i < ext.size(); ++i) {
        const auto a = static_cast<unsigned char>(path[off + i]);
        const auto b = static_cast<unsigned char>(ext[i]);
        if (std::tolower(a) != std::tolower(b)) {
            return false;
        }
    }
    return true;
}

}  // namespace

struct NcnnYoloEngine::Impl {
#if GOKAY_HAS_NCNN
    ncnn::Net net{};
#endif
};

NcnnYoloEngine::NcnnYoloEngine(NcnnYoloConfig cfg)
    : cfg_(std::move(cfg)), impl_(new Impl{}) {}

NcnnYoloEngine::~NcnnYoloEngine() {
    unload();
    delete impl_;
    impl_ = nullptr;
}

std::string NcnnYoloEngine::build_shmsrc_pipeline_string(const std::string& socket_path,
                                                         int width,
                                                         int height) {
    std::ostringstream oss;
    oss << "shmsrc socket-path=" << socket_path
        << " is-live=true do-timestamp=true ! "
        << "video/x-raw,width=" << width << ",height=" << height << ",format=BGR ! "
        << "appsink max-buffers=1 drop=true sync=false";
    return oss.str();
}

uint8_t NcnnYoloEngine::map_coco_class(int class_id) noexcept {
    if (class_id == 0) {
        return GOKAY_TARGET_CLASS_PERSON;
    }
    if (class_id == 2 || class_id == 3 || class_id == 5 || class_id == 7) {
        return GOKAY_TARGET_CLASS_VEHICLE;
    }
    return GOKAY_TARGET_CLASS_DRONE;
}

std::vector<YoloDetection> NcnnYoloEngine::apply_nms(std::vector<YoloDetection> raw,
                                                     float iou_threshold) {
    std::sort(raw.begin(), raw.end(), [](const YoloDetection& a, const YoloDetection& b) {
        return a.confidence > b.confidence;
    });

    std::vector<YoloDetection> kept;
    std::vector<bool> suppressed(raw.size(), false);

    auto iou_fn = [](const YoloDetection& a, const YoloDetection& b) noexcept -> float {
        const float ax2 = a.x + a.w;
        const float ay2 = a.y + a.h;
        const float bx2 = b.x + b.w;
        const float by2 = b.y + b.h;
        const float ix1 = std::max(a.x, b.x);
        const float iy1 = std::max(a.y, b.y);
        const float ix2 = std::min(ax2, bx2);
        const float iy2 = std::min(ay2, by2);
        const float iw = std::max(0.0f, ix2 - ix1);
        const float ih = std::max(0.0f, iy2 - iy1);
        const float inter = iw * ih;
        const float union_a = std::max(1e-6f, a.w * a.h + b.w * b.h - inter);
        return inter / union_a;
    };

    for (std::size_t i = 0U; i < raw.size(); ++i) {
        if (suppressed[i]) {
            continue;
        }
        kept.push_back(raw[i]);
        for (std::size_t j = i + 1U; j < raw.size(); ++j) {
            if (suppressed[j] || raw[i].class_id != raw[j].class_id) {
                continue;
            }
            if (iou_fn(raw[i], raw[j]) > iou_threshold) {
                suppressed[j] = true;
            }
        }
    }
    return kept;
}

std::vector<YoloDetection> NcnnYoloEngine::decode_yolo_head(const float* data,
                                                            int num_boxes,
                                                            int num_classes,
                                                            float conf_thresh,
                                                            float nms_iou_thresh,
                                                            int img_w,
                                                            int img_h,
                                                            int input_w,
                                                            int input_h) {
    if (data == nullptr || num_boxes <= 0 || num_classes <= 0 ||
        img_w <= 0 || img_h <= 0 || input_w <= 0 || input_h <= 0) {
        return {};
    }

    const float sx = static_cast<float>(img_w) / static_cast<float>(input_w);
    const float sy = static_cast<float>(img_h) / static_cast<float>(input_h);

    std::vector<YoloDetection> candidates;
    for (int i = 0; i < num_boxes; ++i) {
        int best_cls = -1;
        float best_score = conf_thresh;
        for (int c = 0; c < num_classes; ++c) {
            const float score = data[(4 + c) * num_boxes + i];
            if (score >= best_score) {
                best_score = score;
                best_cls = c;
            }
        }
        if (best_cls < 0) {
            continue;
        }

        const float cx = data[0 * num_boxes + i] * sx;
        const float cy = data[1 * num_boxes + i] * sy;
        const float bw = data[2 * num_boxes + i] * sx;
        const float bh = data[3 * num_boxes + i] * sy;
        if (bw <= 1.0f || bh <= 1.0f) {
            continue;
        }

        YoloDetection det{};
        det.x = std::max(0.0f, cx - 0.5f * bw);
        det.y = std::max(0.0f, cy - 0.5f * bh);
        det.w = std::min(static_cast<float>(img_w) - det.x, bw);
        det.h = std::min(static_cast<float>(img_h) - det.y, bh);
        det.confidence = best_score;
        det.class_id = best_cls;
        det.target_class = map_coco_class(best_cls);
        candidates.push_back(det);
    }

    return apply_nms(std::move(candidates), nms_iou_thresh);
}

bool NcnnYoloEngine::load_model(const std::string& param_path, const std::string& bin_path) {
    unload();
    cfg_.param_path = param_path;
    cfg_.bin_path = bin_path;
    last_error_.clear();

    if (param_path.empty() || bin_path.empty()) {
        model_status_ = NcnnModelStatus::LoadErrorMissingFile;
        last_error_ = "NCNN model param_path and bin_path must be non-empty";
        return false;
    }

    if (has_extension_ci(param_path, ".onnx") || has_extension_ci(bin_path, ".onnx")) {
        model_status_ = NcnnModelStatus::LoadErrorUnsupportedFormat;
        last_error_ = "Unsupported .onnx model format: convert to NCNN .param and .bin first";
        return false;
    }

    if (!has_extension_ci(param_path, ".param") || !has_extension_ci(bin_path, ".bin")) {
        model_status_ = NcnnModelStatus::LoadErrorUnsupportedFormat;
        last_error_ = "Unsupported model extension: NCNN requires .param and .bin files";
        return false;
    }

    std::error_code ec_param;
    std::error_code ec_bin;
    const bool param_exists = std::filesystem::is_regular_file(param_path, ec_param) && !ec_param;
    const bool bin_exists = std::filesystem::is_regular_file(bin_path, ec_bin) && !ec_bin;
    if (!param_exists || !bin_exists) {
        model_status_ = NcnnModelStatus::LoadErrorMissingFile;
        last_error_ = !param_exists ? ("NCNN param file not found: " + param_path)
                                    : ("NCNN bin file not found: " + bin_path);
        return false;
    }

#if GOKAY_HAS_NCNN
    if (impl_ == nullptr) {
        model_status_ = NcnnModelStatus::LoadErrorEngineUnavailable;
        last_error_ = "NCNN internal engine context is null";
        return false;
    }
    impl_->net.clear();
    impl_->net.opt.num_threads = std::max(1, cfg_.num_threads);
    // BCM2711 Cortex-A72 lacks native FP16 arithmetic: enforce FP32 stability
    impl_->net.opt.use_fp16_packed = false;
    impl_->net.opt.use_fp16_storage = false;
    impl_->net.opt.use_fp16_arithmetic = false;
    impl_->net.opt.use_vulkan_compute = false;
    impl_->net.opt.use_int8_inference = (cfg_.precision == YoloPrecision::Int8);
    if (impl_->net.load_param(param_path.c_str()) != 0) {
        model_loaded_ = false;
        model_status_ = NcnnModelStatus::LoadErrorUnsupportedFormat;
        last_error_ = "NCNN failed to parse param file: " + param_path;
        return false;
    }
    if (impl_->net.load_model(bin_path.c_str()) != 0) {
        impl_->net.clear();
        model_loaded_ = false;
        model_status_ = NcnnModelStatus::LoadErrorUnsupportedFormat;
        last_error_ = "NCNN failed to load model weights: " + bin_path;
        return false;
    }
    model_loaded_ = true;
    model_status_ = NcnnModelStatus::Loaded;
    return true;
#else
    model_loaded_ = false;
    model_status_ = NcnnModelStatus::LoadErrorEngineUnavailable;
    last_error_ = "NCNN inference engine is not compiled in (GOKAY_HAS_NCNN == 0)";
    return false;
#endif
}

void NcnnYoloEngine::unload() noexcept {
#if GOKAY_HAS_NCNN
    if (impl_ != nullptr) {
        impl_->net.clear();
    }
#endif
    model_loaded_ = false;
    model_status_ = hook_ ? NcnnModelStatus::SyntheticHookOnly : NcnnModelStatus::NotLoaded;
}

void NcnnYoloEngine::set_detector_hook(DetectorHook hook) {
    hook_ = std::move(hook);
    if (!model_loaded_) {
        if (hook_) {
            model_status_ = NcnnModelStatus::SyntheticHookOnly;
        } else if (model_status_ == NcnnModelStatus::SyntheticHookOnly) {
            model_status_ = NcnnModelStatus::NotLoaded;
        }
    }
}

std::vector<YoloDetection> NcnnYoloEngine::detect(const CameraFrame& frame) {
    const uint64_t t0_ns = monotonic_now_ns();
    ++keyframe_count_;

    std::vector<YoloDetection> results;
    if (hook_) {
        results = hook_(frame);
        // Never allow synthetic test hooks to masquerade as real NCNN detections.
        for (auto& det : results) {
            det.is_synthetic = true;
        }
        last_inference_status_ = NcnnModelStatus::SyntheticHookOnly;
    }
#if GOKAY_HAS_NCNN
    else if (model_loaded_ && impl_ != nullptr && frame.width > 0 && frame.height > 0 &&
             frame.channels == 3 && !frame.data.empty()) {
        ncnn::Mat in = ncnn::Mat::from_pixels_resize(
            frame.data.data(), ncnn::Mat::PIXEL_BGR2RGB,
            frame.width, frame.height, cfg_.input_width, cfg_.input_height);
        const float norm_vals[3] = {1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
        in.substract_mean_normalize(nullptr, norm_vals);

        ncnn::Extractor ex = impl_->net.create_extractor();
        ex.input("images", in);
        ncnn::Mat out;
        if (ex.extract("output0", out) == 0 && out.w > 0 && out.h > 4) {
            results = decode_yolo_head(
                static_cast<const float*>(out.data),
                out.w,
                out.h - 4,
                cfg_.conf_threshold,
                cfg_.nms_iou_threshold,
                frame.width,
                frame.height,
                cfg_.input_width,
                cfg_.input_height);
            for (auto& det : results) {
                det.is_synthetic = false;
            }
        }
        last_inference_status_ = NcnnModelStatus::Loaded;
    }
#endif
    else {
        // No loaded model and no hook: explicitly expose non-loaded status, never fake success.
        last_inference_status_ = model_status_;
    }

    const uint64_t t1_ns = monotonic_now_ns();
    last_inference_us_ = (t1_ns >= t0_ns) ? ((t1_ns - t0_ns) / 1000ULL) : 0ULL;
    return results;
}

bool NcnnYoloEngine::should_run_plate_roi(const YoloDetection& box,
                                          bool target_verified,
                                          uint64_t now_ns) noexcept {
    if (!cfg_.enable_plate_roi || !target_verified) {
        return false;
    }
    if (box.target_class != GOKAY_TARGET_CLASS_VEHICLE) {
        return false;
    }
    if (box.confidence < cfg_.plate_min_vehicle_conf || box.w < cfg_.plate_min_roi_px) {
        return false;
    }
    const float max_hz = std::max(0.1f, cfg_.plate_max_hz);
    const uint64_t min_interval_ns = static_cast<uint64_t>(1e9 / static_cast<double>(max_hz));
    if (last_plate_roi_ns_ != 0ULL && now_ns >= last_plate_roi_ns_ &&
        (now_ns - last_plate_roi_ns_) < min_interval_ns) {
        return false;
    }
    last_plate_roi_ns_ = now_ns;
    return true;
}

bool NcnnYoloEngine::extract_vehicle_roi(const CameraFrame& frame,
                                         const YoloDetection& box,
                                         CameraFrame& out_roi) {
    if (frame.width <= 0 || frame.height <= 0 ||
        (frame.channels != 1 && frame.channels != 3)) {
        return false;
    }
    const std::size_t expected =
        static_cast<std::size_t>(frame.width) *
        static_cast<std::size_t>(frame.height) *
        static_cast<std::size_t>(frame.channels);
    if (frame.data.size() < expected) {
        return false;
    }

    const int x0 = std::max(0, static_cast<int>(std::floor(box.x)));
    const int y0 = std::max(0, static_cast<int>(std::floor(box.y)));
    const int x1 = std::min(frame.width, static_cast<int>(std::ceil(box.x + box.w)));
    const int y1 = std::min(frame.height, static_cast<int>(std::ceil(box.y + box.h)));
    if (x1 <= x0 || y1 <= y0) {
        return false;
    }

    const int rw = x1 - x0;
    const int rh = y1 - y0;
    out_roi.frame_id = frame.frame_id;
    out_roi.capture_ts_ns = frame.capture_ts_ns;
    out_roi.width = rw;
    out_roi.height = rh;
    out_roi.channels = frame.channels;
    out_roi.data.resize(static_cast<std::size_t>(rw) * static_cast<std::size_t>(rh) *
                        static_cast<std::size_t>(frame.channels));

    const std::size_t src_stride = static_cast<std::size_t>(frame.width) * frame.channels;
    const std::size_t dst_stride = static_cast<std::size_t>(rw) * frame.channels;
    for (int row = 0; row < rh; ++row) {
        const uint8_t* src_ptr =
            frame.data.data() + static_cast<std::size_t>(y0 + row) * src_stride +
            static_cast<std::size_t>(x0) * frame.channels;
        uint8_t* dst_ptr = out_roi.data.data() + static_cast<std::size_t>(row) * dst_stride;
        std::memcpy(dst_ptr, src_ptr, dst_stride);
    }
    return true;
}

}  // namespace gokay
