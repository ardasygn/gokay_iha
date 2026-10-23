"""
GÖKAY İHA TAKIMI - Hassas Geri İniş ve İKA Bırakma Algoritması (PrecisionLandingSubscriber)
Taban Puanı: 60.0 (BASE_SCORES["PRECISION_LANDING"])
Kameradan tespit edilen ve drone'un hacimsel merkezine (Centroid) dönüştürülen hedef
ofsetini (target_offset_from_centroid_m) ve 24GHz Radar irtifasını kullanarak
yatay hizalama + kontrollü alçalma yapar; bıraktırma şartları oluştuğunda kepçe açma talep eder.
"""

import math
from typing import Optional

from config.settings import (
    BASE_SCORES,
    IKA_RELEASE_MAX_RADAR_ALT_M,
    IKA_RELEASE_MAX_VERTICAL_SPEED_MPS,
)
from core.messages import AlgorithmOutputMsg, SyncedSensorBundle
from core.pubsub import PubSubBus
from algorithms.base import ISubscriber


class PrecisionLandingSubscriber(ISubscriber):
    """
    Kamera + 24GHz Radar tabanlı hassas iniş ve 8 kg İKA bırakma hizalama abonesi.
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
        enabled: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            source_name="PRECISION_LANDING",
            base_score=BASE_SCORES["PRECISION_LANDING"],
            enabled=enabled,
        )
        self.kp_align = float(kp_align)
        self.max_align_speed_mps = float(max_align_speed_mps)
        self.descent_speed_mps = float(descent_speed_mps)
        self.slow_descent_speed_mps = float(slow_descent_speed_mps)
        self.alignment_radius_m = float(alignment_radius_m)
        self.release_ika_enabled = release_ika_enabled

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        # Dron yerdeyken veya henüz kalkış aşamasındayken (İrtifa < 1.0m) iniş tetiklenemez
        if bundle.centroid_altitude_agl_m < 1.0:
            return None

        # Kamerada hedef görünmüyorsa bu algoritma pasif kalır (None döndürür)
        if bundle.target_offset_from_centroid_m is None:
            return None

        tx, ty, _ = bundle.target_offset_from_centroid_m
        horiz_err_m = math.hypot(tx, ty)
        alt_m = bundle.centroid_altitude_agl_m

        # Yatay (İleri X, Sağ Y) hizalama hızları
        vx = self._clamp(self.kp_align * tx, self.max_align_speed_mps)
        vy = self._clamp(self.kp_align * ty, self.max_align_speed_mps)

        # Dikey alçalma hızı (+Z aşağı yönlüdür)
        if horiz_err_m > (self.alignment_radius_m * 3.0):
            # Hedef merkezden çok uzaksa önce yatayda hizalan, alçalmayı durdur
            vz = 0.0
        elif alt_m <= 1.2:
            # Son 1.2 metrede yumuşak alçalma (0.12 m/s < 0.20 m/s interlock limiti)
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
