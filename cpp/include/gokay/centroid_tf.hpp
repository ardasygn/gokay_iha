#pragma once

#include "gokay/config.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace gokay {

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct SensorMountPose {
    std::string name;
    Vec3d pos_xyz_m{};
    Vec3d rot_rpy_deg{};
};

struct SensorCalibrationBiases {
    double radar_range_bias_m = 0.0;
    double imu_roll_bias_deg = 0.0;
    double imu_pitch_bias_deg = 0.0;
    double camera_u_bias_px = 0.0;
    double camera_v_bias_px = 0.0;
};

struct CameraIntrinsics {
    uint32_t width_px = config::kCameraWidthPx;
    uint32_t height_px = config::kCameraHeightPx;
    // If fx <= 0 or fy <= 0, effective focal lengths are derived from hfov_deg/vfov_deg.
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    // Brown-Conrady distortion coefficients
    double k1 = 0.0;
    double k2 = 0.0;
    double p1 = 0.0;
    double p2 = 0.0;
    double k3 = 0.0;
    // Sony IMX708 nominal FOV (66.0 x 41.0 deg)
    double hfov_deg = static_cast<double>(config::kCameraHfovDeg);
    double vfov_deg = static_cast<double>(config::kCameraVfovDeg);
};

struct ObstacleEstimate {
    Vec3d vector_frd_m{};
    double distance_m = 99.0;
};

enum class SensorMountId : uint8_t {
    PixhawkImu = 0,
    Here4RtkGps = 1,
    DownwardCamera = 2,
    MmwaveRadar24Ghz = 3,
    Lidar3d = 4,
    Count = 5,
};

/** Returns the default volumetric sensor mount poses (matching config/settings.py). */
std::unordered_map<std::string, SensorMountPose> default_sensor_mounts();

class CentroidTransformEngine {
public:
    static constexpr int kMaxUndistortIterations = 8;

    explicit CentroidTransformEngine(
        std::unordered_map<std::string, SensorMountPose> sensor_mounts = default_sensor_mounts(),
        std::optional<Vec3d> manual_cog_xyz = std::nullopt,
        SensorCalibrationBiases biases = {},
        CameraIntrinsics camera_intrinsics = {});

    [[nodiscard]] const Vec3d& centroid_xyz() const noexcept { return centroid_xyz_; }
    [[nodiscard]] Vec3d offset_from_centroid(SensorMountId sensor) const noexcept;
    [[nodiscard]] Vec3d offset_from_centroid(std::string_view sensor_name) const noexcept;

    /**
     * Rotates a body-frame (FRD) vector to NED using ZYX Euler angles (deg).
     * Returns std::nullopt if any input or output component is NaN/Inf.
     */
    [[nodiscard]] static std::optional<Vec3d> rotate_body_to_ned(const Vec3d& vec_xyz,
                                                                 double roll_deg,
                                                                 double pitch_deg,
                                                                 double yaw_deg) noexcept;

    /**
     * Brown-Conrady iterative lens undistortion (bounded to max 8 iterations).
     * Returns normalized undistorted camera coordinates (x_cam, y_cam), or
     * std::nullopt on non-finite / singular inputs.
     */
    [[nodiscard]] static std::optional<std::pair<double, double>> undistort_pixel(
        double u_px,
        double v_px,
        const CameraIntrinsics& intr) noexcept;

    /** Computes centroid AGL altitude (m) from radar/rangefinder + IMU tilt + lever arm. */
    [[nodiscard]] std::optional<double> compute_centroid_altitude_agl(
        const RadarAlt& radar,
        const MotorImu& motors) const noexcept;

    /** Computes centroid local NED position (m) from GPS + IMU attitude + lever arm. */
    [[nodiscard]] std::optional<Vec3d> compute_centroid_ned_from_gps(
        const GpsRtk& gps,
        const MotorImu& motors) const noexcept;

    /**
     * Converts pixel target detection `(u_px, v_px)` into centroid-relative
     * target offset (forward +X, right +Y, down +Z in meters) using Brown-Conrady
     * undistortion, 3D `rot_rpy_deg` camera mount rotation, and body roll/pitch.
     */
    [[nodiscard]] std::optional<Vec3d> compute_target_offset_px(
        double u_px,
        double v_px,
        uint32_t image_width_px,
        uint32_t image_height_px,
        double centroid_alt_m,
        double body_roll_deg,
        double body_pitch_deg) const noexcept;

    /** Convenience overload consuming SHM VisionTarget + MotorImu. */
    [[nodiscard]] std::optional<Vec3d> compute_target_offset_from_centroid(
        const VisionTarget& vision,
        double centroid_alt_m,
        const MotorImu& motors) const noexcept;

    /** Transforms valid LiDAR obstacle vector to centroid frame; rejects NaN/Inf. */
    [[nodiscard]] std::optional<ObstacleEstimate> compute_obstacle_from_centroid(
        const LidarScan& lidar) const noexcept;

private:
    static Vec3d compute_volumetric_centroid(
        const std::unordered_map<std::string, SensorMountPose>& mounts) noexcept;

    std::unordered_map<std::string, SensorMountPose> sensor_mounts_;
    std::unordered_map<std::string, Vec3d> offsets_from_centroid_;
    std::array<Vec3d, static_cast<std::size_t>(SensorMountId::Count)> known_offsets_{};
    Vec3d camera_rot_rpy_deg_{0.0, -90.0, 0.0};
    Vec3d centroid_xyz_{};
    SensorCalibrationBiases biases_{};
    CameraIntrinsics camera_intrinsics_{};
};

}  // namespace gokay
