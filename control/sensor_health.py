"""
GÖKAY İHA TAKIMI - Sensör Sağlık Puanlama ve Kontrollü Degradasyon Değerlendiricisi

GPS, LiDAR, 24 GHz Radar ve Aşağı Bakan Kamera için ayrı [0.0, 1.0] güven skorları
hesaplar ve bir sensör bozulduğunda görevi kontrollü biçimde degradasyon moduna
(`DEGRADED_VISION_ONLY`, `DEGRADED_CAUTIOUS`, `RTL_REQUIRED`, `EMERGENCY_HOLD`) geçirir.
"""

from dataclasses import dataclass
import math
import threading
from typing import Any, List, Optional, Tuple

from config.settings import (
    CAMERA_MIN_TARGET_CONFIDENCE,
    MAX_GPS_HDOP,
    MIN_GPS_FIX_TYPE,
    MIN_LIDAR_POINTS,
    PRECISION_LANDING_MAX_ALT_M,
    Topics,
)
from core.messages import SafetyEventMsg, SyncedSensorBundle
from core.pubsub import PubSubBus


@dataclass(frozen=True)
class SensorHealthSnapshot:
    """Tüm sensörler için anlık [0.0, 1.0] güven puanı ve degradasyon modu özeti."""

    timestamp_ms: float
    gps_score: float
    lidar_score: float
    radar_score: float
    camera_score: float
    overall_score: float
    degradation_mode: str  # NOMINAL | DEGRADED_VISION_ONLY | DEGRADED_CAUTIOUS | RTL_REQUIRED | EMERGENCY_HOLD
    reasons: Tuple[str, ...] = ()

    @property
    def summary_text(self) -> str:
        return (
            f"{self.degradation_mode}"
            f"(G={self.gps_score:.2f},L={self.lidar_score:.2f},R={self.radar_score:.2f},C={self.camera_score:.2f})"
        )


class SensorHealthEvaluator:
    """
    Her senkronize pakette sensör sağlık skorlarını ve kontrollü degradasyon durumunu günceller.
    """

    def __init__(
        self,
        bus: Optional[PubSubBus] = None,
        *,
        target_verifier: Optional[Any] = None,
        auto_subscribe: bool = True,
    ) -> None:
        self.bus = bus
        self.target_verifier = target_verifier
        self._lock = threading.RLock()
        self._lidar_ever_healthy: bool = False
        self._prev_mode: str = "NOMINAL"
        self._last_snapshot: Optional[SensorHealthSnapshot] = None

        if bus is not None and auto_subscribe:
            bus.subscribe(Topics.SYNCED_BUNDLE, self._on_bundle)

    def set_target_verifier(self, target_verifier: Any) -> None:
        with self._lock:
            self.target_verifier = target_verifier

    def _on_bundle(self, bundle: SyncedSensorBundle) -> None:
        self.evaluate(bundle)

    def evaluate(
        self,
        bundle: SyncedSensorBundle,
        *,
        gps_spoof_active: bool = False,
        camera_target_verified: Optional[bool] = None,
    ) -> SensorHealthSnapshot:
        reasons: List[str] = []
        ts = bundle.sync_timestamp_ms
        alt_m = bundle.centroid_altitude_agl_m

        with self._lock:
            # 1) GPS Güven Skoru [0.0, 1.0]
            gps = bundle.gps
            gps_finite = (
                math.isfinite(gps.north_m)
                and math.isfinite(gps.east_m)
                and math.isfinite(gps.down_m)
            )
            if gps_spoof_active:
                gps_score = 0.0
                reasons.append("GPS_SPOOF")
            elif (not gps_finite) or gps.rtk_fix_type < MIN_GPS_FIX_TYPE or gps.hdop > MAX_GPS_HDOP:
                gps_score = 0.0
                reasons.append("GPS_FIX_LOST")
            elif gps.rtk_fix_type >= 6 and gps.hdop <= 1.0:
                gps_score = 1.0
            else:
                fix_factor = min(1.0, max(0.45, gps.rtk_fix_type / 6.0))
                hdop_factor = max(0.5, 1.0 - max(0.0, gps.hdop - 0.8) * 0.25)
                gps_score = round(max(0.35, min(0.85, fix_factor * hdop_factor)), 3)
                reasons.append("GPS_DEGRADED")

            # 2) 3B LiDAR Güven Skoru [0.0, 1.0]
            lidar = bundle.lidar
            if lidar is None:
                if self._lidar_ever_healthy and alt_m >= 0.50:
                    lidar_score = 0.0
                    reasons.append("LIDAR_STREAM_LOST")
                else:
                    lidar_score = 0.85
            else:
                vx, vy, vz = lidar.obstacle_Vector_frd_m
                lidar_finite = (
                    math.isfinite(lidar.min_distance_m)
                    and lidar.min_distance_m >= 0.0
                    and math.isfinite(vx)
                    and math.isfinite(vy)
                    and math.isfinite(vz)
                )
                if (not lidar_finite) or lidar.points_count < MIN_LIDAR_POINTS:
                    lidar_score = 0.0
                    reasons.append("LIDAR_BLINDED")
                else:
                    self._lidar_ever_healthy = True
                    if lidar.points_count >= 50:
                        lidar_score = 1.0
                    else:
                        lidar_score = round(0.35 + 0.30 * (lidar.points_count / 50.0), 3)
                        reasons.append("LIDAR_SPARSE")

            # 3) 24 GHz Radar Güven Skoru [0.0, 1.0]
            radar = bundle.radar
            radar_ok = (
                math.isfinite(radar.surface_distance_m)
                and radar.surface_distance_m >= 0.0
                and math.isfinite(radar.signal_quality)
            )
            if (not radar_ok) or radar.signal_quality < 0.25:
                radar_score = 0.0
                reasons.append("RADAR_UNRELIABLE")
            else:
                radar_score = round(max(0.0, min(1.0, float(radar.signal_quality))), 3)
                if radar_score < 0.70:
                    reasons.append("RADAR_DEGRADED")

            # 4) Aşağı Bakan Kamera Güven Skoru [0.0, 1.0]
            if camera_target_verified is not None:
                is_verified = bool(camera_target_verified)
            elif self.target_verifier is not None:
                is_verified = bool(self.target_verifier.is_verified)
            else:
                is_verified = False

            cam = bundle.camera
            if not cam.target_detected:
                if self.target_verifier is not None and self.target_verifier.last_result.coasting:
                    camera_score = 0.55
                    reasons.append("CAMERA_COASTING")
                else:
                    camera_score = 1.0
            elif (
                math.isfinite(cam.target_pixel_u)
                and math.isfinite(cam.target_pixel_v)
                and 0.0 <= cam.target_pixel_u <= cam.width
                and 0.0 <= cam.target_pixel_v <= cam.height
                and cam.target_confidence >= CAMERA_MIN_TARGET_CONFIDENCE
            ):
                camera_score = round(max(0.70, min(1.0, float(cam.target_confidence))), 3)
            else:
                camera_score = 0.35
                reasons.append("CAMERA_FALSE_POSITIVE")

            # 5) Kontrollü Degradasyon Modu Kararı
            vision_fallback_eligible = (
                gps_score == 0.0
                and is_verified
                and alt_m <= PRECISION_LANDING_MAX_ALT_M
                and radar_score >= 0.70
            )
            if (
                (gps_score == 0.0 and not vision_fallback_eligible)
                or (lidar_score == 0.0 and alt_m >= 0.50)
                or (radar_score == 0.0 and alt_m >= 0.50)
            ):
                mode = "EMERGENCY_HOLD"
            elif radar_score < 0.40 and alt_m >= 0.50:
                mode = "RTL_REQUIRED"
            elif vision_fallback_eligible:
                mode = "DEGRADED_VISION_ONLY"
            elif min(gps_score, lidar_score, radar_score) < 0.70:
                mode = "DEGRADED_CAUTIOUS"
            else:
                mode = "NOMINAL"

            overall = round(
                (0.30 * gps_score) + (0.25 * lidar_score) + (0.25 * radar_score) + (0.20 * camera_score),
                3,
            )
            snapshot = SensorHealthSnapshot(
                timestamp_ms=ts,
                gps_score=gps_score,
                lidar_score=lidar_score,
                radar_score=radar_score,
                camera_score=camera_score,
                overall_score=overall,
                degradation_mode=mode,
                reasons=tuple(reasons),
            )
            mode_changed = mode != self._prev_mode
            self._prev_mode = mode
            self._last_snapshot = snapshot

        if mode_changed and self.bus is not None:
            sev = "INFO" if mode == "NOMINAL" else ("CRITICAL" if mode == "EMERGENCY_HOLD" else "WARNING")
            code = "SENSOR_HEALTH_NOMINAL" if mode == "NOMINAL" else "SENSOR_HEALTH_DEGRADED"
            self.bus.publish(
                Topics.SAFETY_EVENTS,
                SafetyEventMsg(
                    timestamp_ms=ts,
                    severity=sev,
                    event_code=code,
                    description=f"Sensor saglik durumu guncellendi: {snapshot.summary_text} | Neden={list(snapshot.reasons)}",
                ),
            )

        return snapshot

    @property
    def last_snapshot(self) -> Optional[SensorHealthSnapshot]:
        with self._lock:
            return self._last_snapshot


__all__ = [
    "SensorHealthSnapshot",
    "SensorHealthEvaluator",
]
