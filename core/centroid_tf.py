"""
GÖKAY İHA TAKIMI - Hacimsel Merkez (Centroid) ve Koordinat Dönüşüm Motoru (TF)
Tüm sensörlerin hacimsel konumlarının ortalamasını (veya belirlenen ağırlık merkezini)
tek bir referans noktası kabul eder ve tüm görüntü, GPS, Radar, LiDAR verilerini
drone eğimini (Roll/Pitch/Yaw) hesaba katarak bu tek noktaya indirger.
"""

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


class CentroidTransformEngine:
    """
    Tüm sensör ölçümlerini drone üzerindeki TEK BİR NOKTAYA (Centroid / Ağırlık Merkezi)
    dönüştüren geometrik motor.
    """

    def __init__(
        self,
        sensor_mounts: Dict[str, SensorMountPose] = SENSOR_MOUNTS,
        manual_cog_xyz: Optional[Tuple[float, float, float]] = MANUAL_CENTER_OF_GRAVITY_XYZ,
    ) -> None:
        self.sensor_mounts = sensor_mounts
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
        24GHz Radarın ölçtüğü eğik mesafeyi ve radarın merkeze olan uzaklığını kullanarak
        drone merkezinin (Centroid) yerden dikey yüksekliğini (AGL) hesaplar.
        """
        roll_rad = math.radians(motors.roll_deg)
        pitch_rad = math.radians(motors.pitch_deg)
        tilt_cos = max(0.1, math.cos(roll_rad) * math.cos(pitch_rad))

        dx, dy, dz = self.offsets_from_centroid.get("mmwave_radar_24ghz", (0.0, 0.0, 0.0))
        vertical_radar_dist = radar.surface_distance_m * tilt_cos
        lever_arm_z = dz * tilt_cos - dx * math.sin(pitch_rad) + dy * math.sin(roll_rad)
        return max(0.0, vertical_radar_dist + lever_arm_z)

    def compute_centroid_ned_from_gps(
        self, gps: GpsRtkMsg, motors: MotorPowerStateMsg
    ) -> Tuple[float, float, float]:
        """
        Here4 RTK GPS anteninin koordinatından, antenin Centroid'e olan kol mesafesini
        (eğimi de hesaba katarak) çıkarır ve tek noktanın tam NED koordinatını verir.
        """
        gps_offset_body = self.offsets_from_centroid.get("here4_rtk_gps", (0.0, 0.0, 0.0))
        offset_ned = self.rotate_body_to_ned(
            gps_offset_body, motors.roll_deg, motors.pitch_deg, motors.yaw_deg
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
        Kamerada tespit edilen hedefin (u, v) pikselini; kamera montaj kayıklığını
        ve drone'un anlık Roll/Pitch eğimini düzelterek drone'un TEK MERKEZİNE (Centroid)
        göre (İleri_X, Sağ_Y, Aşağı_Z) metre farkına çevirir.
        """
        if not camera.target_detected:
            return None

        # Piksel merkezden normalize sapma [-0.5, +0.5]
        norm_u = (camera.target_pixel_u - (camera.width / 2.0)) / float(camera.width)
        norm_v = (camera.target_pixel_v - (camera.height / 2.0)) / float(camera.height)

        # Aşağı bakan kamerada:
        # Görüntünün üstü (-v) drone'un ileri (+X) yönüdür
        # Görüntünün sağı (+u) drone'un sağ (+Y) yönüdür
        # Aşırı eğimde tan(90°) patlamasını önlemek için açıyı ±75° (±1.309 rad) ile sınırla
        max_angle_rad = 1.309
        raw_fwd_rad = math.radians(-norm_v * CAMERA_VFOV_DEG - motors.pitch_deg)
        raw_right_rad = math.radians(norm_u * CAMERA_HFOV_DEG + motors.roll_deg)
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

        ldx, ldy, ldz = self.offsets_from_centroid.get("lidar_3d", (0.0, 0.0, 0.0))
        ox = lidar.obstacle_Vector_frd_m[0] + ldx
        oy = lidar.obstacle_Vector_frd_m[1] + ldy
        oz = lidar.obstacle_Vector_frd_m[2] + ldz
        dist = math.sqrt(ox * ox + oy * oy + oz * oz)
        return (round(ox, 4), round(oy, 4), round(oz, 4)), round(dist, 4)
