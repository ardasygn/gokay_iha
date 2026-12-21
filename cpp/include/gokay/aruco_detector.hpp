#pragma once

#include "gokay/camera_capture.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstdint>

#ifndef GOKAY_HAS_OPENCV_ARUCO
#define GOKAY_HAS_OPENCV_ARUCO 0
#endif

namespace gokay {

struct CameraIntrinsics {
    double fx{600.0};
    double fy{600.0};
    double cx{320.0};
    double cy{240.0};
    std::array<double, 5> dist_coeffs{0.0, 0.0, 0.0, 0.0, 0.0};
    float marker_size_m{0.20f};
};

struct ArucoDetectionResult {
    bool detected{false};
    int marker_id{-1};
    float tx_m{0.0f};
    float ty_m{0.0f};
    float tz_m{0.0f};
    float rx_rad{0.0f};
    float ry_rad{0.0f};
    float rz_rad{0.0f};
    float pixel_x{0.0f};
    float pixel_y{0.0f};
    float confidence{0.0f};
    uint64_t frame_id{0ULL};
    uint64_t timestamp_ns{0ULL};
};

/**
 * Core 1-2 C++20 OpenCV ArUco Detector & 3D Pose Estimator (Issue #11).
 * Uses OpenCV aruco DICT_4X4_50 + IPPE_SQUARE solvePnP when GOKAY_HAS_OPENCV_ARUCO == 1,
 * and translates detections into CRC32-verified VisionTarget SHM (0x09) slots.
 */
class ArucoDetector {
public:
    explicit ArucoDetector(CameraIntrinsics intrinsics = {}) noexcept;

    [[nodiscard]] static constexpr bool is_opencv_aruco_enabled() noexcept {
        return (GOKAY_HAS_OPENCV_ARUCO != 0);
    }

    [[nodiscard]] ArucoDetectionResult detect(const CameraFrame& frame,
                                              int target_marker_id = -1) const;

    /**
     * Translates a single-frame ArUco detection into a VisionTarget SHM (0x09) slot.
     * `confirmed_3f` MUST remain false for raw single-frame detections and only be set true
     * when a multi-frame TargetVerifier has confirmed lock.
     */
    [[nodiscard]] static VisionTarget to_vision_target(const ArucoDetectionResult& res,
                                                       uint64_t seq,
                                                       bool confirmed_3f = false) noexcept;

    /** Generates a clean BGR synthetic frame containing a DICT_4X4_50 ArUco marker for tests. */
    [[nodiscard]] static CameraFrame render_synthetic_marker_frame(int marker_id,
                                                                   int width,
                                                                   int height,
                                                                   int marker_px,
                                                                   int offset_x_px = 0,
                                                                   int offset_y_px = 0);

private:
    CameraIntrinsics intrinsics_{};
};

}  // namespace gokay
