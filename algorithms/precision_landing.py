"""
GÖKAY İHA TAKIMI - Hassas Geri İniş ve İKA Bırakma Algoritması (PrecisionLandingSubscriber)
Taban Önceliği: 60.0 (BASE_PRIORITIES["PRECISION_LANDING"])
Kamera görüntüsü tek kareye bağlanmadan `TargetVerifier` ile ardışık kare + güven skoru +
mekansal tutarlılık doğrulamasından geçirilir; drone merkezine göre (Centroid) hizalama ve
kontrollü alçalma yapar, bırakma şartları oluştuğunda kepçe açma talep eder.
"""

import math
from typing import Optional

from config.settings import (
    BASE_PRIORITIES,
    CAMERA_MIN_TARGET_CONFIDENCE,
    IKA_RELEASE_MAX_RADAR_ALT_M,
    IKA_RELEASE_MAX_VERTICAL_SPEED_MPS,
    PRECISION_LANDING_MAX_ALT_M,
    TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES,
)
from core.messages import AlgorithmOutputMsg, SyncedSensorBundle
from core.pubsub import PubSubBus
from algorithms.base import ISubscriber
from vision.target_verifier import TargetVerificationResult, TargetVerifier


class PrecisionLandingSubscriber(ISubscriber):
    """
    Kamera (`TargetVerifier`) + 24GHz Radar tabanlı hassas iniş ve 8 kg İKA bırakma hizalama abonesi.
    """

    def __init__(
        self,
        bus: PubSubBus,
        kp_align: float = 0.85,
        max_align_speed_mps: float = 1.5,
        descent_speed_mps: float = 0.45,
        slow_descent_speed_mps: float = 0.12,
        alignment_radius_m: float = 0.18,
        release_ika_enabled: bool = True,
        min_confidence: float = CAMERA_MIN_TARGET_CONFIDENCE,
        max_engagement_alt_m: float = PRECISION_LANDING_MAX_ALT_M,
        min_consecutive_frames: int = TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES,
        verifier: Optional[TargetVerifier] = None,
        enabled: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            source_name="PRECISION_LANDING",
            base_score=BASE_PRIORITIES["PRECISION_LANDING"],
            enabled=enabled,
        )
        self.kp_align = float(kp_align)
        self.max_align_speed_mps = float(max_align_speed_mps)
        self.descent_speed_mps = float(descent_speed_mps)
        self.slow_descent_speed_mps = float(slow_descent_speed_mps)
        self.alignment_radius_m = float(alignment_radius_m)
        self.release_ika_enabled = release_ika_enabled
        self.min_confidence = float(min_confidence)
        self.max_engagement_alt_m = float(max_engagement_alt_m)
        self.verifier = verifier or TargetVerifier(
            bus=bus,
            min_confidence=self.min_confidence,
            max_engagement_alt_m=self.max_engagement_alt_m,
            min_consecutive_frames=min_consecutive_frames,
        )

    @property
    def rejected_false_positive_count(self) -> int:
        return self.verifier.rejected_false_positive_count

    @property
    def is_target_verified(self) -> bool:
        return self.verifier.is_verified

    @property
    def last_verification_result(self) -> TargetVerificationResult:
        return self.verifier.last_result

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        verification = self.verifier.evaluate(bundle)
        if not verification.is_verified:
            return None

        # Kısa süreli (1-2 kare) hedef kaybında alçalmayı ve yatay sürüklenmeyi durdur (güvenli hover)
        if verification.coasting or bundle.target_offset_from_centroid_m is None:
            return AlgorithmOutputMsg(
                timestamp_ms=bundle.sync_timestamp_ms,
                source_name=self.source_name,
                base_score=self.base_score,
                dynamic_multiplier=1.0,
                braking_damping_factor=1.0,
                vx_mps=0.0,
                vy_mps=0.0,
                vz_mps=0.0,
                yaw_rate_dps=0.0,
                request_ika_release=False,
            )

        tx, ty, _ = bundle.target_offset_from_centroid_m
        horiz_err_m = math.hypot(tx, ty)
        alt_m = bundle.centroid_altitude_agl_m

        # Yatay (İleri X, Sağ Y) hizalama hızları
        vx = self._clamp(self.kp_align * tx, self.max_align_speed_mps)
        vy = self._clamp(self.kp_align * ty, self.max_align_speed_mps)

        # Dikey alçalma hızı (+Z aşağı yönlüdür)
        if horiz_err_m > (self.alignment_radius_m * 3.0):
            vz = 0.0
        elif alt_m <= 1.2:
            vz = self.slow_descent_speed_mps
        else:
            vz = self.descent_speed_mps

        # WGM46-A kepçe bırakma talebi kontrolü
        request_release = (
            self.release_ika_enabled
            and horiz_err_m <= self.alignment_radius_m
            and alt_m <= IKA_RELEASE_MAX_RADAR_ALT_M
            and abs(bundle.radar.vertical_velocity_mps) <= IKA_RELEASE_MAX_VERTICAL_SPEED_MPS
        )
        if request_release:
            vz = 0.0

        return AlgorithmOutputMsg(
            timestamp_ms=bundle.sync_timestamp_ms,
            source_name=self.source_name,
            base_score=self.base_score,
            dynamic_multiplier=1.0,
            braking_damping_factor=1.0,
            vx_mps=round(vx, 4),
            vy_mps=round(vy, 4),
            vz_mps=round(vz, 4),
            yaw_rate_dps=0.0,
            request_ika_release=request_release,
        )
