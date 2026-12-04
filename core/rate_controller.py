"""
GÖKAY İHA TAKIMI - Adaptif Frekans Yöneticisi (5Hz Pasif Nöbet ⇄ 30Hz Aktif Mod)
Sensörleri ve algoritmaları normal/bekleme durumunda 5 Hz'de çalıştırarak
Raspberry Pi 4 işlemcisini korur; uygun bir tetikleyici girdi (hedef görülmesi,
engele yaklaşma, alçalma vb.) geldiği anda sistemi tam hıza (30-50 Hz) çıkarır.
"""

import math
from typing import List, Tuple

from config.settings import (
    PASSIVE_STANDBY_HZ,
    ACTIVE_CONTROL_HZ,
    STANDBY_COOLDOWN_SEC,
    TRIGGER_WAYPOINT_DIST_M,
    TRIGGER_RADAR_ALT_M,
    TRIGGER_LIDAR_OBSTACLE_M,
)
from core.clock import now_ms
from core.messages import SyncedSensorBundle


class AdaptiveRateController:
    """
    Sensörlerin ve algoritmaların çalışma frekansını (5 Hz ⇄ 30 Hz) dinamik yönetir.
    """

    def __init__(
        self,
        target_waypoint_ned_m: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.current_rate_hz: float = PASSIVE_STANDBY_HZ
        self.is_active_mode: bool = False
        self.last_trigger_time_ms: float = -99999.0
        self.active_reasons: List[str] = []
        self.target_waypoint_ned_m = target_waypoint_ned_m

    def set_target_waypoint(self, north_m: float, east_m: float, down_m: float = 0.0) -> None:
        self.target_waypoint_ned_m = (north_m, east_m, down_m)

    def evaluate_bundle(self, bundle: SyncedSensorBundle) -> float:
        """
        Gelen eşzamanlı sensör paketini inceler; uygun bir tetikleyici varsa
        anında 30 Hz Aktif Moda geçer, yoksa soğuma süresi sonunda 5 Hz'e düşer.
        """
        reasons: List[str] = []

        # 1. Kamerada hedef (ArUco / İniş Pist / Termal) görüldü mü?
        if bundle.camera.target_detected or bundle.camera.thermal_max_temp_c >= 36.0:
            reasons.append("KAMERA_HEDEF_TESPITI")

        # 2. 24GHz Radar irtifası alçalma/bırakma sınırına girdi mi?
        if bundle.centroid_altitude_agl_m <= TRIGGER_RADAR_ALT_M:
            reasons.append(f"ALCAK_IRTIFA({bundle.centroid_altitude_agl_m:.2f}m)")

        # 3. LiDAR yakın engel tespit etti mi?
        if bundle.obstacle_distance_from_centroid_m <= TRIGGER_LIDAR_OBSTACLE_M:
            reasons.append(f"YAKIN_ENGEL({bundle.obstacle_distance_from_centroid_m:.2f}m)")

        # 4. Here4 RTK GPS ile hedef noktaya yaklaşıldı mı?
        dn = bundle.centroid_ned_m[0] - self.target_waypoint_ned_m[0]
        de = bundle.centroid_ned_m[1] - self.target_waypoint_ned_m[1]
        horiz_dist = math.hypot(dn, de)
        if horiz_dist <= TRIGGER_WAYPOINT_DIST_M:
            reasons.append(f"HEDEF_BOLGE_ICINDE({horiz_dist:.1f}m)")

        current_ms = now_ms()
        if reasons:
            self.is_active_mode = True
            self.current_rate_hz = ACTIVE_CONTROL_HZ
            self.last_trigger_time_ms = current_ms
            self.active_reasons = reasons
        else:
            elapsed_sec = (current_ms - self.last_trigger_time_ms) / 1000.0
            if elapsed_sec >= STANDBY_COOLDOWN_SEC:
                self.is_active_mode = False
                self.current_rate_hz = PASSIVE_STANDBY_HZ
                self.active_reasons = ["PASIF_5HZ_NOBET_MODU"]

        return self.current_rate_hz

    @property
    def loop_period_sec(self) -> float:
        """Güncel frekansa karşılık gelen bekleme süresi (saniye)."""
        return 1.0 / max(1.0, self.current_rate_hz)
