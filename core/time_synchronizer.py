"""
GÖKAY İHA TAKIMI - Zaman Eşlemeli Veri Doğrulama ve Paketleme Motoru (TimeSynchronizer)
Kamera, Here4 RTK GPS, 24GHz Radar, Hobbywing X8 Motor Güç Durumu ve (gelecekte) LiDAR
verilerini zaman damgalarına göre doğrular, eşleştirir, tek merkeze (Centroid) dönüştürür
ve otonom algoritmalara tek bir atomik paket (SyncedSensorBundle) olarak publish eder.
"""

import dataclasses
import math
import threading
from collections import deque
from typing import Deque, Dict, Optional, List

from config.settings import (
    SYNC_TOLERANCE_MS,
    STALE_DATA_TIMEOUT_MS,
    LIDAR_REQUIRED_FOR_SYNC,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine
from core.messages import (
    CameraFrameMsg,
    GpsRtkMsg,
    RadarAltimeterMsg,
    MotorPowerStateMsg,
    LidarScanMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus


class TimeSynchronizer:
    """
    Zaman damgaları aynı pencereye (|Δt| <= SYNC_TOLERANCE_MS) düşen sensör verilerini
    eşleştirir. Eski veya uyumsuz zaman damgalı verilerin birbirine karışmasını engeller.
    """

    def __init__(
        self,
        bus: PubSubBus,
        tf_engine: Optional[CentroidTransformEngine] = None,
        tolerance_ms: float = SYNC_TOLERANCE_MS,
        stale_timeout_ms: float = STALE_DATA_TIMEOUT_MS,
        lidar_required: bool = LIDAR_REQUIRED_FOR_SYNC,
        clock_offsets_ms: Optional[Dict[str, float]] = None,
        auto_subscribe: bool = True,
    ) -> None:
        """
        Zaman eşleyici ve Centroid TF bağdaştırıcısını başlatır.

        clock_offsets_ms: Sensör başına referans saate hizalama ofseti (ms),
            düzeltilmiş_ts = ham_ts + clock_offsets_ms[sensör].
        """
        self.bus = bus
        self.tf_engine = tf_engine or CentroidTransformEngine()
        self.tolerance_ms = tolerance_ms
        self.stale_timeout_ms = stale_timeout_ms
        self.lidar_required = lidar_required
        self._clock_offsets_ms: Dict[str, float] = {
            str(k): float(v) for k, v in (clock_offsets_ms or {}).items()
        }

        self._cam_buf: Deque[CameraFrameMsg] = deque(maxlen=30)
        self._gps_buf: Deque[GpsRtkMsg] = deque(maxlen=50)
        self._radar_buf: Deque[RadarAltimeterMsg] = deque(maxlen=50)
        self._motor_buf: Deque[MotorPowerStateMsg] = deque(maxlen=80)
        self._lidar_buf: Deque[LidarScanMsg] = deque(maxlen=30)

        self._last_synced_cam_ts: float = -1.0
        self._last_skew_counted_cam_ts: float = -1.0
        self._bundle_counter: int = 0
        self._dropped_skew_count: int = 0
        self._partial_no_lidar_count: int = 0
        self._skew_samples_ms: Deque[float] = deque(maxlen=10000)
        self._rx_counts: Dict[str, int] = {
            "camera": 0,
            "gps": 0,
            "radar": 0,
            "motors": 0,
            "lidar": 0,
        }
        self._lock = threading.RLock()

        # Sensör topic'lerine abone ol (FlightCore sabit döngüsü auto_subscribe=False kullanabilir)
        self.auto_subscribe = bool(auto_subscribe)
        if self.auto_subscribe:
            self.bus.subscribe(Topics.SENSOR_CAMERA, self._on_camera)
            self.bus.subscribe(Topics.SENSOR_GPS, self._on_gps)
            self.bus.subscribe(Topics.SENSOR_RADAR, self._on_radar)
            self.bus.subscribe(Topics.SENSOR_MOTORS, self._on_motors)
            self.bus.subscribe(Topics.SENSOR_LIDAR, self._on_lidar)

    def set_sensor_clock_offset_ms(self, sensor: str, offset_ms: float) -> None:
        """Çalışma zamanında belirli bir sensörün saat kayması ofsetini günceller."""
        with self._lock:
            self._clock_offsets_ms[str(sensor)] = float(offset_ms)

    def _apply_clock_offset(self, sensor: str, msg):
        offset_ms = self._clock_offsets_ms.get(sensor, 0.0)
        if offset_ms == 0.0:
            return msg
        if dataclasses.is_dataclass(msg):
            return dataclasses.replace(msg, timestamp_ms=msg.timestamp_ms + offset_ms)
        return msg

    def _on_camera(self, msg: CameraFrameMsg) -> None:
        with self._lock:
            self._rx_counts["camera"] += 1
            adj_msg = self._apply_clock_offset("camera", msg)
            # Önceki kamera karesi hiç eşleşemediyse skew sayacını yalnızca 1 kez artır
            if (
                self._cam_buf
                and self._cam_buf[-1].timestamp_ms > self._last_synced_cam_ts
                and self._cam_buf[-1].timestamp_ms > self._last_skew_counted_cam_ts
            ):
                self._dropped_skew_count += 1
                self._last_skew_counted_cam_ts = self._cam_buf[-1].timestamp_ms
            self._cam_buf.append(adj_msg)
            bundle = self._try_synchronize()
        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

    def _on_gps(self, msg: GpsRtkMsg) -> None:
        with self._lock:
            self._rx_counts["gps"] += 1
            self._gps_buf.append(self._apply_clock_offset("gps", msg))
            bundle = self._try_synchronize()
        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

    def _on_radar(self, msg: RadarAltimeterMsg) -> None:
        with self._lock:
            self._rx_counts["radar"] += 1
            self._radar_buf.append(self._apply_clock_offset("radar", msg))
            bundle = self._try_synchronize()
        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

    def _on_motors(self, msg: MotorPowerStateMsg) -> None:
        with self._lock:
            self._rx_counts["motors"] += 1
            self._motor_buf.append(self._apply_clock_offset("motors", msg))
            bundle = self._try_synchronize()
        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

    def _on_lidar(self, msg: LidarScanMsg) -> None:
        with self._lock:
            self._rx_counts["lidar"] += 1
            self._lidar_buf.append(self._apply_clock_offset("lidar", msg))
            bundle = self._try_synchronize()
        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

    @staticmethod
    def _find_closest(buffer: Deque, ref_ts: float):
        """Bellekteki mesajlar arasından ref_ts zaman damgasına en yakın olanı bulur."""
        if not buffer:
            return None
        return min(buffer, key=lambda item: abs(item.timestamp_ms - ref_ts))

    def _purge_stale(self, current_ts: float) -> None:
        """Zaman aşımına uğramış bayat verileri bellekten temizler."""
        cutoff = current_ts - self.stale_timeout_ms
        while self._cam_buf and self._cam_buf[0].timestamp_ms < cutoff:
            dropped_cam = self._cam_buf.popleft()
            if (
                dropped_cam.timestamp_ms > self._last_synced_cam_ts
                and dropped_cam.timestamp_ms > self._last_skew_counted_cam_ts
            ):
                self._dropped_skew_count += 1
                self._last_skew_counted_cam_ts = dropped_cam.timestamp_ms
        for buf in (self._gps_buf, self._radar_buf, self._motor_buf, self._lidar_buf):
            while buf and buf[0].timestamp_ms < cutoff:
                buf.popleft()

    def _try_synchronize(self) -> Optional[SyncedSensorBundle]:
        """
        En son gelen kamera karesinin zaman damgasını referans alarak
        diğer tüm sensörlerde aynı zaman dilimine ait veri olup olmadığını doğrular.
        Deadlock ve bloke oluşmaması için kilit dışına çıkarılmak üzere bundle döndürür.
        """
        if not (self._cam_buf and self._gps_buf and self._radar_buf and self._motor_buf):
            return None

        # Akış içi en güncel zaman damgasına göre bayat veri temizliği yap;
        # böylece gecikmeli veya geçmiş SQLite kayıt tekrarları (replay) yanlışlıkla silinmez.
        latest_stream_ts = max(
            buf[-1].timestamp_ms
            for buf in (self._cam_buf, self._gps_buf, self._radar_buf, self._motor_buf, self._lidar_buf)
            if buf
        )
        self._purge_stale(latest_stream_ts)
        if not (self._cam_buf and self._gps_buf and self._radar_buf and self._motor_buf):
            return None

        cam_msg = self._cam_buf[-1]
        if cam_msg.timestamp_ms <= self._last_synced_cam_ts:
            return None

        ref_ts = cam_msg.timestamp_ms

        gps_msg = self._find_closest(self._gps_buf, ref_ts)
        radar_msg = self._find_closest(self._radar_buf, ref_ts)
        motor_msg = self._find_closest(self._motor_buf, ref_ts)
        lidar_msg = self._find_closest(self._lidar_buf, ref_ts)

        if gps_msg is None or radar_msg is None or motor_msg is None:
            return None

        # Zorunlu sensörlerin zaman damgalarını kontrol et
        timestamps: List[float] = [
            cam_msg.timestamp_ms,
            gps_msg.timestamp_ms,
            radar_msg.timestamp_ms,
            motor_msg.timestamp_ms,
        ]

        # LiDAR verisi varsa ve zaman penceresindeyse dahil et
        valid_lidar: Optional[LidarScanMsg] = None
        if lidar_msg is not None:
            if abs(lidar_msg.timestamp_ms - ref_ts) <= self.tolerance_ms:
                valid_lidar = lidar_msg
                timestamps.append(lidar_msg.timestamp_ms)
            elif self.lidar_required:
                return None
        elif self.lidar_required:
            return None

        max_skew = max(timestamps) - min(timestamps)
        if max_skew > self.tolerance_ms:
            # Zaman damgaları henüz uyuşmadı, verilerin karışmaması için bekle/reddet
            return None

        # Zaman eşlemesi başarılı! Bu kamera karesini işlendi olarak işaretle
        self._last_synced_cam_ts = cam_msg.timestamp_ms
        self._bundle_counter += 1
        self._skew_samples_ms.append(float(max_skew))
        if valid_lidar is None:
            self._partial_no_lidar_count += 1

        # --- Tek Noktaya (Centroid) Geometrik Dönüşüm ---
        centroid_alt_m = self.tf_engine.compute_centroid_altitude_agl(radar_msg, motor_msg)
        centroid_ned_m = self.tf_engine.compute_centroid_ned_from_gps(gps_msg, motor_msg)
        target_offset_m = self.tf_engine.compute_target_offset_from_centroid(
            cam_msg, centroid_alt_m, motor_msg
        )
        obs_vec_m, obs_dist_m = self.tf_engine.compute_obstacle_from_centroid(valid_lidar)

        return SyncedSensorBundle(
            bundle_id=self._bundle_counter,
            sync_timestamp_ms=ref_ts,
            max_time_skew_ms=round(max_skew, 3),
            camera=cam_msg,
            gps=gps_msg,
            radar=radar_msg,
            motors=motor_msg,
            lidar=valid_lidar,
            centroid_ned_m=centroid_ned_m,
            centroid_altitude_agl_m=round(centroid_alt_m, 4),
            target_offset_from_centroid_m=target_offset_m,
            obstacle_from_centroid_m=obs_vec_m,
            obstacle_distance_from_centroid_m=obs_dist_m,
        )

    def synchronize_from_latest(
        self,
        *,
        sync_ts_ms: float,
        camera: Optional[CameraFrameMsg],
        gps: Optional[GpsRtkMsg],
        radar: Optional[RadarAltimeterMsg],
        motors: Optional[MotorPowerStateMsg],
        lidar: Optional[LidarScanMsg] = None,
        enforce_tolerance: bool = False,
    ) -> Optional[SyncedSensorBundle]:
        """
        LatestStore'dan okunan taze sensör anlık görüntülerini tek bir SyncedSensorBundle
        paketinde birleştirir. Kamera bayatsa (None) hedef tespit edilmemiş güvenli boş
        kare ile uçuş kontrolü (GPS/Radar/LiDAR/Motor) kesintisiz devam eder.
        """
        if gps is None or radar is None or motors is None:
            return None
        if self.lidar_required and lidar is None:
            return None

        adj_gps = self._apply_clock_offset("gps", gps)
        adj_radar = self._apply_clock_offset("radar", radar)
        adj_motors = self._apply_clock_offset("motors", motors)
        adj_lidar = self._apply_clock_offset("lidar", lidar) if lidar is not None else None

        timestamps: List[float] = [
            adj_gps.timestamp_ms,
            adj_radar.timestamp_ms,
            adj_motors.timestamp_ms,
        ]
        if camera is not None:
            adj_cam = self._apply_clock_offset("camera", camera)
            timestamps.append(adj_cam.timestamp_ms)
        else:
            adj_cam = CameraFrameMsg(
                timestamp_ms=float(sync_ts_ms),
                frame_id=0,
                target_detected=False,
                target_confidence=0.0,
                thermal_max_temp_c=25.0,
            )

        if adj_lidar is not None:
            timestamps.append(adj_lidar.timestamp_ms)

        max_skew = max(timestamps) - min(timestamps)
        if enforce_tolerance and max_skew > self.tolerance_ms:
            with self._lock:
                self._dropped_skew_count += 1
            return None

        with self._lock:
            self._bundle_counter += 1
            bundle_id = self._bundle_counter
            self._skew_samples_ms.append(float(max_skew))
            if adj_lidar is None:
                self._partial_no_lidar_count += 1

        centroid_alt_m = self.tf_engine.compute_centroid_altitude_agl(adj_radar, adj_motors)
        centroid_ned_m = self.tf_engine.compute_centroid_ned_from_gps(adj_gps, adj_motors)
        target_offset_m = self.tf_engine.compute_target_offset_from_centroid(
            adj_cam, centroid_alt_m, adj_motors
        )
        obs_vec_m, obs_dist_m = self.tf_engine.compute_obstacle_from_centroid(adj_lidar)

        return SyncedSensorBundle(
            bundle_id=bundle_id,
            sync_timestamp_ms=float(sync_ts_ms),
            max_time_skew_ms=round(max_skew, 3),
            camera=adj_cam,
            gps=adj_gps,
            radar=adj_radar,
            motors=adj_motors,
            lidar=adj_lidar,
            centroid_ned_m=centroid_ned_m,
            centroid_altitude_agl_m=round(centroid_alt_m, 4),
            target_offset_from_centroid_m=target_offset_m,
            obstacle_from_centroid_m=obs_vec_m,
            obstacle_distance_from_centroid_m=obs_dist_m,
        )

    @property
    def stats(self) -> dict:
        with self._lock:
            skews = sorted(self._skew_samples_ms)
            n = len(skews)
            if n > 0:
                avg_skew = round(sum(skews) / n, 3)
                p95_idx = min(n - 1, max(0, int(math.ceil(0.95 * n)) - 1))
                p95_skew = round(skews[p95_idx], 3)
                max_skew = round(skews[-1], 3)
            else:
                avg_skew = 0.0
                p95_skew = 0.0
                max_skew = 0.0
            return {
                "synced_bundles_published": self._bundle_counter,
                "dropped_due_to_time_skew": self._dropped_skew_count,
                "partial_bundles_without_lidar": self._partial_no_lidar_count,
                "per_sensor_rx_counts": dict(self._rx_counts),
                "skew_avg_ms": avg_skew,
                "skew_p95_ms": p95_skew,
                "skew_max_ms": max_skew,
                "centroid_reference_xyz_m": self.tf_engine.centroid_xyz,
            }
