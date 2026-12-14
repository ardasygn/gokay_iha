#include "gokay/centroid_tf.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline double deg_to_rad(double deg) noexcept {
    return deg * (kPi / 180.0);
}

inline bool is_finite_vec(const Vec3d& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool is_finite_intrinsics(const CameraIntrinsics& intr) noexcept {
    return std::isfinite(intr.fx) && std::isfinite(intr.fy) &&
           std::isfinite(intr.cx) && std::isfinite(intr.cy) &&
           std::isfinite(intr.k1) && std::isfinite(intr.k2) &&
           std::isfinite(intr.p1) && std::isfinite(intr.p2) &&
           std::isfinite(intr.k3) &&
           std::isfinite(intr.hfov_deg) && std::isfinite(intr.vfov_deg);
}

}  // namespace

std::unordered_map<std::string, SensorMountPose> default_sensor_mounts() {
    return {
        {"pixhawk_imu", {"Holybro Pixhawk 6C IMU", {0.00, 0.00, 0.00}, {0.0, 0.0, 0.0}}},
        {"here4_rtk_gps", {"Here3+/Here4 RTK GPS Antenna", {0.05, 0.00, -0.18}, {0.0, 0.0, 0.0}}},
        {"downward_camera", {"Downward Camera (IMX708)", {0.12, 0.00, 0.08}, {0.0, -90.0, 0.0}}},
        {"mmwave_radar_24ghz", {"Rangefinder / Altimeter", {-0.08, 0.00, 0.10}, {0.0, 0.0, 0.0}}},
        {"lidar_3d", {"Optional LiDAR Sensor", {0.18, 0.00, -0.04}, {0.0, 0.0, 0.0}}},
    };
}

Vec3d CentroidTransformEngine::compute_volumetric_centroid(
    const std::unordered_map<std::string, SensorMountPose>& mounts) noexcept {
    if (mounts.empty()) {
        return {};
    }
    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    std::size_t count = 0U;
    for (const auto& [key, pose] : mounts) {
        (void)key;
        if (is_finite_vec(pose.pos_xyz_m)) {
            sx += pose.pos_xyz_m.x;
            sy += pose.pos_xyz_m.y;
            sz += pose.pos_xyz_m.z;
            ++count;
        }
    }
    if (count == 0U) {
        return {};
    }
    const double n = static_cast<double>(count);
    return {sx / n, sy / n, sz / n};
}

CentroidTransformEngine::CentroidTransformEngine(
    std::unordered_map<std::string, SensorMountPose> sensor_mounts,
    std::optional<Vec3d> manual_cog_xyz,
    SensorCalibrationBiases biases,
    CameraIntrinsics camera_intrinsics)
    : sensor_mounts_(std::move(sensor_mounts)),
      biases_(biases),
      camera_intrinsics_(camera_intrinsics) {
    if (manual_cog_xyz.has_value() && is_finite_vec(*manual_cog_xyz)) {
        centroid_xyz_ = *manual_cog_xyz;
    } else {
        centroid_xyz_ = compute_volumetric_centroid(sensor_mounts_);
    }

    for (const auto& [key, mount] : sensor_mounts_) {
        const Vec3d off{
            mount.pos_xyz_m.x - centroid_xyz_.x,
            mount.pos_xyz_m.y - centroid_xyz_.y,
            mount.pos_xyz_m.z - centroid_xyz_.z,
        };
        offsets_from_centroid_[key] = off;
        if (key == "pixhawk_imu") {
            known_offsets_[static_cast<std::size_t>(SensorMountId::PixhawkImu)] = off;
        } else if (key == "here4_rtk_gps") {
            known_offsets_[static_cast<std::size_t>(SensorMountId::Here4RtkGps)] = off;
        } else if (key == "downward_camera") {
            known_offsets_[static_cast<std::size_t>(SensorMountId::DownwardCamera)] = off;
        } else if (key == "mmwave_radar_24ghz") {
            known_offsets_[static_cast<std::size_t>(SensorMountId::MmwaveRadar24Ghz)] = off;
        } else if (key == "lidar_3d") {
            known_offsets_[static_cast<std::size_t>(SensorMountId::Lidar3d)] = off;
        }
    }

    const auto cam_it = sensor_mounts_.find("downward_camera");
    if (cam_it != sensor_mounts_.end() && is_finite_vec(cam_it->second.rot_rpy_deg)) {
        camera_rot_rpy_deg_ = cam_it->second.rot_rpy_deg;
    }
}

Vec3d CentroidTransformEngine::offset_from_centroid(SensorMountId sensor) const noexcept {
    const auto idx = static_cast<std::size_t>(sensor);
    if (idx >= known_offsets_.size()) {
        return {};
    }
    return known_offsets_[idx];
}

Vec3d CentroidTransformEngine::offset_from_centroid(std::string_view sensor_name) const noexcept {
    // Fast zero-allocation lookup for all standard flight sensors
    if (sensor_name == "mmwave_radar_24ghz") {
        return known_offsets_[static_cast<std::size_t>(SensorMountId::MmwaveRadar24Ghz)];
    }
    if (sensor_name == "here4_rtk_gps") {
        return known_offsets_[static_cast<std::size_t>(SensorMountId::Here4RtkGps)];
    }
    if (sensor_name == "downward_camera") {
        return known_offsets_[static_cast<std::size_t>(SensorMountId::DownwardCamera)];
    }
    if (sensor_name == "lidar_3d") {
        return known_offsets_[static_cast<std::size_t>(SensorMountId::Lidar3d)];
    }
    if (sensor_name == "pixhawk_imu") {
        return known_offsets_[static_cast<std::size_t>(SensorMountId::PixhawkImu)];
    }
    // Zero-allocation linear fallback for custom user-supplied mounts
    for (const auto& [key, val] : offsets_from_centroid_) {
        if (key == sensor_name) {
            return val;
        }
    }
    return {};
}

std::optional<Vec3d> CentroidTransformEngine::rotate_body_to_ned(const Vec3d& vec_xyz,
                                                                  double roll_deg,
                                                                  double pitch_deg,
                                                                  double yaw_deg) noexcept {
    if (!is_finite_vec(vec_xyz) ||
        !std::isfinite(roll_deg) ||
        !std::isfinite(pitch_deg) ||
        !std::isfinite(yaw_deg)) {
        return std::nullopt;
    }

    const double r = deg_to_rad(roll_deg);
    const double p = deg_to_rad(pitch_deg);
    const double y = deg_to_rad(yaw_deg);

    const double cr = std::cos(r);
    const double sr = std::sin(r);
    const double cp = std::cos(p);
    const double sp = std::sin(p);
    const double cy = std::cos(y);
    const double sy = std::sin(y);

    const Vec3d out{
        (cp * cy) * vec_xyz.x + (sr * sp * cy - cr * sy) * vec_xyz.y +
            (cr * sp * cy + sr * sy) * vec_xyz.z,
        (cp * sy) * vec_xyz.x + (sr * sp * sy + cr * cy) * vec_xyz.y +
            (cr * sp * sy - sr * cy) * vec_xyz.z,
        (-sp) * vec_xyz.x + (sr * cp) * vec_xyz.y + (cr * cp) * vec_xyz.z,
    };
    if (!is_finite_vec(out)) {
        return std::nullopt;
    }
    return out;
}

std::optional<std::pair<double, double>> CentroidTransformEngine::undistort_pixel(
    double u_px,
    double v_px,
    const CameraIntrinsics& intr) noexcept {
    if (!std::isfinite(u_px) || !std::isfinite(v_px) || !is_finite_intrinsics(intr)) {
        return std::nullopt;
    }

    double fx = intr.fx;
    double fy = intr.fy;
    double cx = intr.cx;
    double cy = intr.cy;

    if (fx <= 0.0 || fy <= 0.0) {
        if (intr.width_px == 0U || intr.height_px == 0U ||
            intr.hfov_deg <= 0.0 || intr.hfov_deg >= 179.0 ||
            intr.vfov_deg <= 0.0 || intr.vfov_deg >= 179.0) {
            return std::nullopt;
        }
        const double half_w = static_cast<double>(intr.width_px) * 0.5;
        const double half_h = static_cast<double>(intr.height_px) * 0.5;
        fx = half_w / std::tan(deg_to_rad(intr.hfov_deg * 0.5));
        fy = half_h / std::tan(deg_to_rad(intr.vfov_deg * 0.5));
        cx = half_w;
        cy = half_h;
    }

    if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 1e-6 || fy <= 1e-6) {
        return std::nullopt;
    }

    const double xd = (u_px - cx) / fx;
    const double yd = (v_px - cy) / fy;
    if (!std::isfinite(xd) || !std::isfinite(yd)) {
        return std::nullopt;
    }

    if (intr.k1 == 0.0 && intr.k2 == 0.0 && intr.p1 == 0.0 &&
        intr.p2 == 0.0 && intr.k3 == 0.0) {
        return std::make_pair(xd, yd);
    }

    double x = xd;
    double y = yd;
    for (int iter = 0; iter < kMaxUndistortIterations; ++iter) {
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;
        const double radial = 1.0 + intr.k1 * r2 + intr.k2 * r4 + intr.k3 * r6;
        if (!std::isfinite(radial) || std::abs(radial) < 1e-6) {
            return std::nullopt;
        }
        const double dx_tangential = 2.0 * intr.p1 * x * y + intr.p2 * (r2 + 2.0 * x * x);
        const double dy_tangential = intr.p1 * (r2 + 2.0 * y * y) + 2.0 * intr.p2 * x * y;
        const double x_next = (xd - dx_tangential) / radial;
        const double y_next = (yd - dy_tangential) / radial;
        if (!std::isfinite(x_next) || !std::isfinite(y_next)) {
            return std::nullopt;
        }
        const bool converged =
            (std::abs(x_next - x) < 1e-9) && (std::abs(y_next - y) < 1e-9);
        x = x_next;
        y = y_next;
        if (converged) {
            break;
        }
    }

    if (!std::isfinite(x) || !std::isfinite(y)) {
        return std::nullopt;
    }
    return std::make_pair(x, y);
}

std::optional<double> CentroidTransformEngine::compute_centroid_altitude_agl(
    const RadarAlt& radar,
    const MotorImu& motors) const noexcept {
    if (!std::isfinite(biases_.imu_roll_bias_deg) ||
        !std::isfinite(biases_.imu_pitch_bias_deg) ||
        !std::isfinite(biases_.radar_range_bias_m)) {
        return std::nullopt;
    }

    const double raw_roll_deg = static_cast<double>(motors.roll_cdeg) * 0.01;
    const double raw_pitch_deg = static_cast<double>(motors.pitch_cdeg) * 0.01;
    const double raw_dist_m = static_cast<double>(radar.surface_dist_mm) * 0.001;

    const double eff_roll_deg = raw_roll_deg - biases_.imu_roll_bias_deg;
    const double eff_pitch_deg = raw_pitch_deg - biases_.imu_pitch_bias_deg;
    const double eff_range_m = std::max(0.0, raw_dist_m - biases_.radar_range_bias_m);

    const double tilt_cos = std::max(
        0.1, std::cos(deg_to_rad(eff_roll_deg)) * std::cos(deg_to_rad(eff_pitch_deg)));
    const Vec3d radar_offset = offset_from_centroid(SensorMountId::MmwaveRadar24Ghz);
    const auto rotated = rotate_body_to_ned(radar_offset, eff_roll_deg, eff_pitch_deg, 0.0);
    if (!rotated.has_value()) {
        return std::nullopt;
    }

    const double agl_m = std::max(0.0, eff_range_m * tilt_cos + rotated->z);
    if (!std::isfinite(agl_m)) {
        return std::nullopt;
    }
    return agl_m;
}

std::optional<Vec3d> CentroidTransformEngine::compute_centroid_ned_from_gps(
    const GpsRtk& gps,
    const MotorImu& motors) const noexcept {
    if (!std::isfinite(biases_.imu_roll_bias_deg) ||
        !std::isfinite(biases_.imu_pitch_bias_deg)) {
        return std::nullopt;
    }

    const double eff_roll_deg =
        static_cast<double>(motors.roll_cdeg) * 0.01 - biases_.imu_roll_bias_deg;
    const double eff_pitch_deg =
        static_cast<double>(motors.pitch_cdeg) * 0.01 - biases_.imu_pitch_bias_deg;
    const double yaw_deg = static_cast<double>(motors.yaw_cdeg) * 0.01;

    const Vec3d gps_offset = offset_from_centroid(SensorMountId::Here4RtkGps);
    const auto offset_ned = rotate_body_to_ned(gps_offset, eff_roll_deg, eff_pitch_deg, yaw_deg);
    if (!offset_ned.has_value()) {
        return std::nullopt;
    }

    const Vec3d out{
        static_cast<double>(gps.north_mm) * 0.001 - offset_ned->x,
        static_cast<double>(gps.east_mm) * 0.001 - offset_ned->y,
        static_cast<double>(gps.down_mm) * 0.001 - offset_ned->z,
    };
    if (!is_finite_vec(out)) {
        return std::nullopt;
    }
    return out;
}

std::optional<Vec3d> CentroidTransformEngine::compute_target_offset_px(
    double u_px,
    double v_px,
    uint32_t image_width_px,
    uint32_t image_height_px,
    double centroid_alt_m,
    double body_roll_deg,
    double body_pitch_deg) const noexcept {
    if (!std::isfinite(u_px) || !std::isfinite(v_px) ||
        !std::isfinite(centroid_alt_m) ||
        !std::isfinite(body_roll_deg) || !std::isfinite(body_pitch_deg) ||
        !std::isfinite(biases_.camera_u_bias_px) ||
        !std::isfinite(biases_.camera_v_bias_px) ||
        !std::isfinite(biases_.imu_roll_bias_deg) ||
        !std::isfinite(biases_.imu_pitch_bias_deg)) {
        return std::nullopt;
    }

    CameraIntrinsics intr = camera_intrinsics_;
    if (image_width_px > 0U && image_height_px > 0U &&
        (intr.fx <= 0.0 || intr.fy <= 0.0)) {
        intr.width_px = image_width_px;
        intr.height_px = image_height_px;
    }

    const double eff_u = u_px - biases_.camera_u_bias_px;
    const double eff_v = v_px - biases_.camera_v_bias_px;
    const auto ray_cam = undistort_pixel(eff_u, eff_v, intr);
    if (!ray_cam.has_value()) {
        return std::nullopt;
    }

    // Optical camera frame (+x right, +y down, +z optical axis) ->
    // Nominal forward body frame (+x optical, +y right, +z down),
    // then rotated by camera mount `rot_rpy_deg` (e.g. {0, -90, 0} for downward).
    const Vec3d ray_mount_in{1.0, ray_cam->first, ray_cam->second};
    const auto ray_body = rotate_body_to_ned(ray_mount_in,
                                             camera_rot_rpy_deg_.x,
                                             camera_rot_rpy_deg_.y,
                                             camera_rot_rpy_deg_.z);
    if (!ray_body.has_value()) {
        return std::nullopt;
    }

    const double eff_roll_deg = body_roll_deg - biases_.imu_roll_bias_deg;
    const double eff_pitch_deg = body_pitch_deg - biases_.imu_pitch_bias_deg;
    const auto ray_level = rotate_body_to_ned(*ray_body, eff_roll_deg, eff_pitch_deg, 0.0);
    if (!ray_level.has_value()) {
        return std::nullopt;
    }

    // Require downward-pointing component (cos(75 deg) ~= 0.2588) to bound ground projection
    constexpr double kMinDownComponent = 0.25881904510252074;
    const double norm = std::sqrt(ray_level->x * ray_level->x +
                                  ray_level->y * ray_level->y +
                                  ray_level->z * ray_level->z);
    if (!std::isfinite(norm) || norm <= 1e-9) {
        return std::nullopt;
    }
    const double rx = ray_level->x / norm;
    const double ry = ray_level->y / norm;
    const double rz = ray_level->z / norm;
    if (rz < kMinDownComponent) {
        return std::nullopt;
    }

    const Vec3d cam_offset = offset_from_centroid(SensorMountId::DownwardCamera);
    const double effective_height = std::max(0.10, centroid_alt_m - cam_offset.z);
    const double scale = effective_height / rz;

    const Vec3d out{
        cam_offset.x + scale * rx,
        cam_offset.y + scale * ry,
        centroid_alt_m,
    };
    if (!is_finite_vec(out)) {
        return std::nullopt;
    }
    return out;
}

std::optional<Vec3d> CentroidTransformEngine::compute_target_offset_from_centroid(
    const VisionTarget& vision,
    double centroid_alt_m,
    const MotorImu& motors) const noexcept {
    if (vision.valid == 0U || vision.target_detected == 0U) {
        return std::nullopt;
    }
    const double u_px = static_cast<double>(vision.u_px_q16) / 65536.0;
    const double v_px = static_cast<double>(vision.v_px_q16) / 65536.0;
    const double roll_deg = static_cast<double>(motors.roll_cdeg) * 0.01;
    const double pitch_deg = static_cast<double>(motors.pitch_cdeg) * 0.01;
    return compute_target_offset_px(u_px,
                                    v_px,
                                    vision.width_px,
                                    vision.height_px,
                                    centroid_alt_m,
                                    roll_deg,
                                    pitch_deg);
}

std::optional<ObstacleEstimate> CentroidTransformEngine::compute_obstacle_from_centroid(
    const LidarScan& lidar) const noexcept {
    if (lidar.valid == 0U || lidar.points_count == 0U || lidar.min_dist_mm < 0) {
        return std::nullopt;
    }
    const Vec3d lidar_offset = offset_from_centroid(SensorMountId::Lidar3d);
    const Vec3d obs{
        static_cast<double>(lidar.obs_x_mm) * 0.001 + lidar_offset.x,
        static_cast<double>(lidar.obs_y_mm) * 0.001 + lidar_offset.y,
        static_cast<double>(lidar.obs_z_mm) * 0.001 + lidar_offset.z,
    };
    if (!is_finite_vec(obs)) {
        return std::nullopt;
    }
    const double dist = std::sqrt(obs.x * obs.x + obs.y * obs.y + obs.z * obs.z);
    if (!std::isfinite(dist)) {
        return std::nullopt;
    }
    return ObstacleEstimate{obs, dist};
}

}  // namespace gokay
