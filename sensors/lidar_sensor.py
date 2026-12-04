"""
GÖKAY İHA TAKIMI - Opsiyonel 3B/2B LiDAR Sensör Yayıncısı
Gelecekte sisteme eklenecek LiDAR sensörünü temsil eder; enabled=True yapıldığında
Topics.SENSOR_LIDAR üzerinden zaman eşleyiciye (TimeSynchronizer) otomatik dahil olur.
"""

import math
from typing import Optional, Tuple

from config.settings import PASSIVE_STANDBY_HZ, Topics
from core.clock import now_ms
from core.messages import LidarScanMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor


class LidarPublisher(ISensor):
    """
    Opsiyonel LiDAR engel tarama yayıncısı.
    Topics.SENSOR_LIDAR topiğine LidarScanMsg yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
        enabled: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            name="Lidar3D_ObstacleScanner",
            topic=Topics.SENSOR_LIDAR,
            rate_hz=rate_hz,
            simulation_mode=simulation_mode,
            enabled=enabled,
        )
        self._sim_obstacle_vec_frd_m: Tuple[float, float, float] = (99.0, 0.0, 0.0)
        self._sim_min_dist_m: float = 99.0
        self._sim_points_count: int = 360

    def set_simulated_obstacle(
        self,
        obstacle_vec_frd_m: Tuple[float, float, float],
        points_count: int = 360,
    ) -> None:
        """Simülasyon senaryolarında sensöre göre (x, y, z) engel konumunu günceller."""
        ox, oy, oz = (
            float(obstacle_vec_frd_m[0]),
            float(obstacle_vec_frd_m[1]),
            float(obstacle_vec_frd_m[2]),
        )
        self._sim_obstacle_vec_frd_m = (ox, oy, oz)
        if math.isfinite(ox) and math.isfinite(oy) and math.isfinite(oz):
            self._sim_min_dist_m = math.sqrt(ox * ox + oy * oy + oz * oz)
        else:
            self._sim_min_dist_m = float("nan")
        self._sim_points_count = int(points_count)

    def set_simulated_blinded(self, blinded: bool = True, nan_fault: bool = False) -> None:
        """Testlerde LiDAR körleşmesini (points_count=0 / NaN) enjekte eder veya kaldırır."""
        if blinded:
            self._sim_points_count = 0
            if nan_fault:
                self._sim_obstacle_vec_frd_m = (float("nan"), 0.0, 0.0)
                self._sim_min_dist_m = float("nan")
            else:
                self._sim_obstacle_vec_frd_m = (99.0, 0.0, 0.0)
                self._sim_min_dist_m = -1.0
        else:
            self._sim_obstacle_vec_frd_m = (99.0, 0.0, 0.0)
            self._sim_min_dist_m = 99.0
            self._sim_points_count = 360

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[LidarScanMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        min_dist = (
            round(self._sim_min_dist_m, 4)
            if math.isfinite(self._sim_min_dist_m)
            else self._sim_min_dist_m
        )
        return LidarScanMsg(
            timestamp_ms=ts,
            min_distance_m=min_dist,
            obstacle_Vector_frd_m=self._sim_obstacle_vec_frd_m,
            points_count=self._sim_points_count,
        )


class FakeLidarPublisher(LidarPublisher):
    """Gerçek donanım olmadan test için simülasyon LiDAR yayıncısı."""

    def __init__(
        self,
        bus: PubSubBus,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        enabled: bool = True,
    ) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True, enabled=enabled)
