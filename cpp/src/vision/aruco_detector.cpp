#include "gokay/aruco_detector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#if GOKAY_HAS_OPENCV_ARUCO
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/version.hpp>
#include <opencv2/imgproc.hpp>
#endif

namespace gokay {

ArucoDetector::ArucoDetector(CameraIntrinsics intrinsics) noexcept
    : intrinsics_(intrinsics) {}

ArucoDetectionResult ArucoDetector::detect(const CameraFrame& frame,
                                           int target_marker_id) const {
    ArucoDetectionResult res{};
    res.frame_id = frame.frame_id;
    res.timestamp_ns = frame.capture_ts_ns;

#if GOKAY_HAS_OPENCV_ARUCO
    cv::setNumThreads(0);
    if (frame.width <= 0 || frame.height <= 0 ||
        (frame.channels != 1 && frame.channels != 3) ||
        intrinsics_.marker_size_m <= 0.0f) {
        return res;
    }
    const std::size_t expected_bytes =
        static_cast<std::size_t>(frame.width) *
        static_cast<std::size_t>(frame.height) *
        static_cast<std::size_t>(frame.channels);
    if (frame.data.size() < expected_bytes) {
        return res;
    }

    const int mat_type = (frame.channels == 3) ? CV_8UC3 : CV_8UC1;
    cv::Mat img(frame.height, frame.width, mat_type,
                const_cast<uint8_t*>(frame.data.data()));
    cv::Mat gray;
    if (frame.channels == 3) {
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = img;
    }

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    const cv::aruco::Dictionary dictionary =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    const cv::aruco::DetectorParameters params{};
    const cv::aruco::ArucoDetector detector(dictionary, params);
    detector.detectMarkers(gray, corners, ids);
#else
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    auto params = cv::aruco::DetectorParameters::create();
    cv::aruco::detectMarkers(gray, dictionary, corners, ids, params);
#endif

    if (ids.empty()) {
        return res;
    }

    int chosen_idx = -1;
    for (std::size_t i = 0U; i < ids.size(); ++i) {
        if (target_marker_id < 0 || ids[i] == target_marker_id) {
            chosen_idx = static_cast<int>(i);
            break;
        }
    }
    if (chosen_idx < 0) {
        return res;
    }

    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
        intrinsics_.fx, 0.0, intrinsics_.cx,
        0.0, intrinsics_.fy, intrinsics_.cy,
        0.0, 0.0, 1.0);
    cv::Mat dist_coeffs(1, 5, CV_64F);
    for (int i = 0; i < 5; ++i) {
        dist_coeffs.at<double>(0, i) = intrinsics_.dist_coeffs[static_cast<std::size_t>(i)];
    }

    const auto& chosen_corners = corners[static_cast<std::size_t>(chosen_idx)];
    if (chosen_corners.size() != 4U) {
        return res;
    }

    const float half = 0.5f * intrinsics_.marker_size_m;
    const std::vector<cv::Point3f> obj_points{
        cv::Point3f(-half, half, 0.0f),
        cv::Point3f(half, half, 0.0f),
        cv::Point3f(half, -half, 0.0f),
        cv::Point3f(-half, -half, 0.0f),
    };
    cv::Vec3d rvec{};
    cv::Vec3d tvec{};
    if (!cv::solvePnP(obj_points,
                      chosen_corners,
                      camera_matrix,
                      dist_coeffs,
                      rvec,
                      tvec,
                      false,
                      cv::SOLVEPNP_IPPE_SQUARE)) {
        return res;
    }

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    for (const auto& pt : chosen_corners) {
        sum_x += pt.x;
        sum_y += pt.y;
    }

    res.detected = true;
    res.marker_id = ids[static_cast<std::size_t>(chosen_idx)];
    res.tx_m = static_cast<float>(tvec[0]);
    res.ty_m = static_cast<float>(tvec[1]);
    res.tz_m = static_cast<float>(tvec[2]);
    res.rx_rad = static_cast<float>(rvec[0]);
    res.ry_rad = static_cast<float>(rvec[1]);
    res.rz_rad = static_cast<float>(rvec[2]);
    res.pixel_x = sum_x * 0.25f;
    res.pixel_y = sum_y * 0.25f;
    res.confidence = 1.0f;
#else
    (void)target_marker_id;
#endif
    return res;
}

VisionTarget ArucoDetector::to_vision_target(const ArucoDetectionResult& res,
                                             uint64_t seq,
                                             bool confirmed_3f) noexcept {
    VisionTarget vt{};
    vt.seq = seq;
    vt.capture_ts_ns = res.timestamp_ns;
    vt.publish_ts_ns = res.timestamp_ns;
    vt.frame_id = static_cast<uint32_t>(res.frame_id & 0xFFFFFFFFULL);
    vt.track_id = (res.marker_id >= 0) ? static_cast<uint32_t>(res.marker_id) : 0U;
    vt.u_px_q16 = static_cast<int32_t>(res.pixel_x * 65536.0f);
    vt.v_px_q16 = static_cast<int32_t>(res.pixel_y * 65536.0f);
    vt.conf_q16 = static_cast<uint32_t>(
        std::max(0.0f, std::min(1.0f, res.confidence)) * 65536.0f);
    vt.target_detected = res.detected ? 1U : 0U;
    // Single-frame detection must never assert 3-frame lock; lock must come from TargetVerifier.
    vt.target_locked_3f = confirmed_3f ? 1U : 0U;
    vt.target_class = GOKAY_TARGET_CLASS_DRONE;
    vt.valid = (res.detected || confirmed_3f) ? 1U : 0U;
    stamp_slot_crc32(vt);
    return vt;
}

CameraFrame ArucoDetector::render_synthetic_marker_frame(int marker_id,
                                                         int width,
                                                         int height,
                                                         int marker_px,
                                                         int offset_x_px,
                                                         int offset_y_px) {
    CameraFrame frame{};
    frame.frame_id = 1ULL;
    frame.capture_ts_ns = 1'000'000'000ULL;
    frame.width = width;
    frame.height = height;
    frame.channels = 3;

#if GOKAY_HAS_OPENCV_ARUCO
    if (width <= 0 || height <= 0 || marker_px <= 16) {
        return frame;
    }
    cv::Mat canvas(height, width, CV_8UC3, cv::Scalar(245, 245, 245));
    cv::Mat marker_gray;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    const cv::aruco::Dictionary dictionary =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::generateImageMarker(dictionary, marker_id, marker_px, marker_gray, 1);
#else
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::drawMarker(dictionary, marker_id, marker_px, marker_gray, 1);
#endif

    cv::Mat marker_bgr;
    cv::cvtColor(marker_gray, marker_bgr, cv::COLOR_GRAY2BGR);

    const int cx = width / 2 + offset_x_px;
    const int cy = height / 2 + offset_y_px;
    const int x0 = std::max(0, std::min(width - marker_px, cx - marker_px / 2));
    const int y0 = std::max(0, std::min(height - marker_px, cy - marker_px / 2));
    marker_bgr.copyTo(canvas(cv::Rect(x0, y0, marker_px, marker_px)));

    const std::size_t nbytes =
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U;
    frame.data.assign(canvas.data, canvas.data + nbytes);
#else
    (void)marker_id;
    (void)marker_px;
    (void)offset_x_px;
    (void)offset_y_px;
    if (width > 0 && height > 0) {
        frame.data.assign(
            static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U, 0xF0U);
    }
#endif
    return frame;
}

}  // namespace gokay
