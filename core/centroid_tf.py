"""
GÖKAY İHA TAKIMI - Hacimsel Merkez (Centroid) ve Koordinat Dönüşüm Motoru (TF)
Tüm sensörlerin hacimsel konumlarının ortalamasını (veya belirlenen ağırlık merkezini)
tek bir referans noktası kabul eder ve tüm görüntü, GPS, Radar, LiDAR verilerini
drone eğimini (Roll/Pitch/Yaw) hesaba katarak bu tek noktaya indirger.
"""

from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple

from config.settings import (
    SENSOR_MOUNTS,
    MANUAL_CENTER_OF_GRAVITY_XYZ,
    CAMERA_WIDTH_PX,
    CAMERA_HEIGHT_PX,
    CAMERA_HFOV_DEG,
    CAMERA_VFOV_DEG,
    SensorMountPose,
)
from core.messages import (
    CameraFrameMsg,
    GpsRtkMsg,
    RadarAltimeterMsg,
    MotorPowerStateMsg,
    LidarScanMsg,
)


@dataclass(frozen=True)
class SensorCalibrationBiases:
    """Statik sensör kalibrasyon ofsetleri (ham ölçüm = gerçek değer + bias)."""

    radar_range_bias_m: float = 0.0
    imu_roll_bias_deg: float = 0.0
    imu_pitch_bias_deg: float = 0.0
    camera_u_bias_px: float = 0.0
    camera_v_bias_px: float = 0.0


class CentroidTransformEngine:
    """
    Tüm sensör ölçümlerini drone üzerindeki TEK BİR NOKTAYA (Centroid / Ağırlık Merkezi)
    dönüştüren geometrik motor.
    """

    def __init__(
        self,
        sensor_mounts: Dict[str, SensorMountPose] = SENSOR_MOUNTS,
        manual_cog_xyz: Optional[Tuple[float, float, float]] = MANUAL_CENTER_OF_GRAVITY_XYZ,
        calibration_biases: Optional[SensorCalibrationBiases] = None,
    ) -> None:
        self.sensor_mounts = sensor_mounts
        self.calibration_biases = calibration_biases or SensorCalibrationBiases()
        if manual_cog_xyz is not None:
            self.centroid_xyz = manual_cog_xyz
        else:
            self.centroid_xyz = self._compute_volumetric_centroid(sensor_mounts)

        # Her sensörün bu tek referans noktasına (Centroid) göre kol vektörü (dx, dy, dz)
        self.offsets_from_centroid: Dict[str, Tuple[float, float, float]] = {}
        for key, mount in self.sensor_mounts.items():
            self.offsets_from_centroid[key] = (
                mount.pos_xyz_m[0] - self.centroid_xyz[0],
                mount.pos_xyz_m[1] - self.centroid_xyz[1],
                mount.pos_xyz_m[2] - self.centroid_xyz[2],
            )

    @staticmethod
    def _compute_volumetric_centroid(
        mounts: Dict[str, SensorMountPose]
    ) -> Tuple[float, float, float]:
        """Tüm sensörlerin 3 boyutlu hacimsel yerlerinin aritmetik ortalamasını alır."""
        if not mounts:
            return (0.0, 0.0, 0.0)
        n = float(len(mounts))
        sx = sum(m.pos_xyz_m[0] for m in mounts.values()) / n
        sy = sum(m.pos_xyz_m[1] for m in mounts.values()) / n
        sz = sum(m.pos_xyz_m[2] for m in mounts.values()) / n
        return (round(sx, 4), round(sy, 4), round(sz, 4))

    @staticmethod
    def rotate_body_to_ned(
        vec_xyz: Tuple[float, float, float],
        roll_deg: float,
        pitch_deg: float,
        yaw_deg: float,
    ) -> Tuple[float, float, float]:
        """Gövde (FRD) vektörünü Roll, Pitch, Yaw açılarıyla Dünya (NED) eksenine döndürür."""
        r = math.radians(roll_deg)
        p = math.radians(pitch_deg)
        y = math.radians(yaw_deg)

        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)

        x, y_val, z = vec_xyz

        # 3B ZYX Euler dönüşüm matrisi
        nx = (cp * cy) * x + (sr * sp * cy - cr * sy) * y_val + (cr * sp * cy + sr * sy) * z
        ny = (cp * sy) * x + (sr * sp * sy + cr * cy) * y_val + (cr * sp * sy - sr * cy) * z
        nz = (-sp) * x + (sr * cp) * y_val + (cr * cp) * z
        return (nx, ny, nz)

    def compute_centroid_altitude_agl(
        self, radar: RadarAltimeterMsg, motors: MotorPowerStateMsg
    ) -> float:
        """
        24GHz Radarın ölçtüğü eğik mesafeyi, statik kalibrasyon sapmalarını
        ve radarın merkeze olan 3B kol vektörünü kullanarak drone merkezinin
        (Centroid) yerden dikey yüksekliğini (AGL) hesaplar.
        """
        eff_roll_deg = motors.roll_deg - self.calibration_biases.imu_roll_bias_deg
        eff_pitch_deg = motors.pitch_deg - self.calibration_biases.imu_pitch_bias_deg
        eff_range_m = max(0.0, radar.surface_distance_m - self.calibration_biases.radar_range_bias_m)

        roll_rad = math.radians(eff_roll_deg)
        pitch_rad = math.radians(eff_pitch_deg)
        tilt_cos = max(0.1, math.cos(roll_rad) * math.cos(pitch_rad))

        dx, dy, dz = self.offsets_from_centroid.get("mmwave_radar_24ghz", (0.0, 0.0, 0.0))
        vertical_radar_dist = eff_range_m * tilt_cos
        lever_arm_z = self.rotate_body_to_ned((dx, dy, dz), eff_roll_deg, eff_pitch_deg, 0.0)[2]
        return max(0.0, vertical_radar_dist + lever_arm_z)

    def compute_centroid_ned_from_gps(
        self, gps: GpsRtkMsg, motors: MotorPowerStateMsg
    ) -> Tuple[float, float, float]:
        """
        Here4 RTK GPS anteninin koordinatından, antenin Centroid'e olan kol mesafesini
        (eğim ve IMU bias düzeltmesini hesaba katarak) çıkarır ve tek noktanın tam NED koordinatını verir.
        """
        eff_roll_deg = motors.roll_deg - self.calibration_biases.imu_roll_bias_deg
        eff_pitch_deg = motors.pitch_deg - self.calibration_biases.imu_pitch_bias_deg
        gps_offset_body = self.offsets_from_centroid.get("here4_rtk_gps", (0.0, 0.0, 0.0))
        offset_ned = self.rotate_body_to_ned(
            gps_offset_body, eff_roll_deg, eff_pitch_deg, motors.yaw_deg
        )
        return (
            gps.north_m - offset_ned[0],
            gps.east_m - offset_ned[1],
            gps.down_m - offset_ned[2],
        )

    def compute_target_offset_from_centroid(
        self,
        camera: CameraFrameMsg,
        centroid_alt_m: float,
        motors: MotorPowerStateMsg,
    ) -> Optional[Tuple[float, float, float]]:
        """
        Kamerada tespit edilen hedefin (u, v) pikselini; kamera montaj kayıklığını,
        statik piksel/IMU bias ofsetlerini ve drone'un anlık Roll/Pitch eğimini düzelterek
        drone'un TEK MERKEZİNE (Centroid) göre (İleri_X, Sağ_Y, Aşağı_Z) metre farkına çevirir.
        """
        if not camera.target_detected:
            return None

        eff_roll_deg = motors.roll_deg - self.calibration_biases.imu_roll_bias_deg
        eff_pitch_deg = motors.pitch_deg - self.calibration_biases.imu_pitch_bias_deg
        eff_u = camera.target_pixel_u - self.calibration_biases.camera_u_bias_px
        eff_v = camera.target_pixel_v - self.calibration_biases.camera_v_bias_px

        # Piksel merkezden normalize sapma [-0.5, +0.5]
        norm_u = (eff_u - (camera.width / 2.0)) / float(camera.width)
        norm_v = (eff_v - (camera.height / 2.0)) / float(camera.height)

        # Aşağı bakan kamerada:
        # Görüntünün üstü (-v) drone'un ileri (+X) yönüdür
        # Görüntünün sağı (+u) drone'un sağ (+Y) yönüdür
        # Aşırı eğimde tan(90°) patlamasını önlemek için açıyı ±75° (±1.309 rad) ile sınırla
        max_angle_rad = 1.309
        raw_fwd_rad = math.radians(-norm_v * CAMERA_VFOV_DEG - eff_pitch_deg)
        raw_right_rad = math.radians(norm_u * CAMERA_HFOV_DEG + eff_roll_deg)
        angle_forward_rad = max(-max_angle_rad, min(max_angle_rad, raw_fwd_rad))
        angle_right_rad = max(-max_angle_rad, min(max_angle_rad, raw_right_rad))

        cam_dx, cam_dy, cam_dz = self.offsets_from_centroid.get(
            "downward_camera", (0.0, 0.0, 0.0)
        )
        effective_height = max(0.10, centroid_alt_m - cam_dz)

        # Drone merkezine (Centroid) göre yatay ve dikey metre uzaklığı
        target_x_m = cam_dx + effective_height * math.tan(angle_forward_rad)
        target_y_m = cam_dy + effective_height * math.tan(angle_right_rad)
        target_z_m = centroid_alt_m

        return (round(target_x_m, 4), round(target_y_m, 4), round(target_z_m, 4))

    def compute_obstacle_from_centroid(
        self, lidar: Optional[LidarScanMsg]
    ) -> Tuple[Optional[Tuple[float, float, float]], float]:
        """
        LiDAR sensöründen gelen engel vektörünü drone'un hacimsel merkezine (Centroid) taşır.
        """
        if lidar is None:
            return None, 99.0

        vx, vy, vz = lidar.obstacle_Vector_frd_m
        if (
            lidar.points_count <= 0
            or not math.isfinite(lidar.min_distance_m)
            or lidar.min_distance_m < 0.0
            or not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz))
        ):
            return None, 99.0

        ldx, ldy, ldz = self.offsets_from_centroid.get("lidar_3d", (0.0, 0.0, 0.0))
        ox = vx + ldx
        oy = vy + ldy
        oz = vz + ldz
        dist = math.sqrt(ox * ox + oy * oy + oz * oz)
        return (round(ox, 4), round(oy, 4), round(oz, 4)), round(dist, 4)
