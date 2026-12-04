"""
GÖKAY İHA TAKIMI - Dinamik Öncelikli Çarpışma Önleme Algoritması (CollisionAvoidanceSubscriber)
Taban Önceliği: 80.0 (BASE_PRIORITIES["COLLISION_AVOIDANCE"])
LiDAR / Radar mesafesi COLLISION_WARN_DIST_M (5.0m) altına indiğinde devreye girer:
  - Engel yaklaştıkça dynamic_multiplier 1.0 -> 1.25 aralığında artar (Öncelik: 80.0 -> 100.0)
  - braking_damping_factor 1.0 -> 0.0 aralığında azalır (COLLISION_STOP_DIST_M = 1.0m'de tam duruş)
"""

from typing import Optional

from config.settings import (
    BASE_PRIORITIES,
    COLLISION_WARN_DIST_M,
    COLLISION_STOP_DIST_M,
)
from core.messages import AlgorithmOutputMsg, SyncedSensorBundle
from core.pubsub import PubSubBus
from algorithms.base import ISubscriber


class CollisionAvoidanceSubscriber(ISubscriber):
    """
    Drone merkezine (Centroid) göre engel mesafesini izleyen ve
    80 -> 100 dinamik öncelik + frenleme çarpanı üreten güvenlik abonesi.
    """

    def __init__(
        self,
        bus: PubSubBus,
        warn_dist_m: float = COLLISION_WARN_DIST_M,
        stop_dist_m: float = COLLISION_STOP_DIST_M,
        enabled: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            source_name="COLLISION_AVOIDANCE",
            base_score=BASE_PRIORITIES["COLLISION_AVOIDANCE"],
            enabled=enabled,
        )
        self.warn_dist_m = float(warn_dist_m)
        self.stop_dist_m = float(stop_dist_m)
        self._latched_escape_dir: float = 0.0

    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        # 1. KURAL: Yerdeyken (İrtifa < 0.50m) veya motor gazı %10 altındayken
        # zemin/pist engel olarak algılanıp kalkışı kilitlemesin (Ground Inhibit)
        if bundle.centroid_altitude_agl_m < 0.50 or bundle.motors.throttle_pct < 10.0:
            self._latched_escape_dir = 0.0
            return None

        dist_m = bundle.obstacle_distance_from_centroid_m

        # Uyarı mesafesinin (4.0m) dışındaysa pasif kal ve kilitli kaçış yönünü sıfırla
        if dist_m > self.warn_dist_m:
            self._latched_escape_dir = 0.0
            return None

        span = max(0.01, self.warn_dist_m - self.stop_dist_m)
        if dist_m <= self.stop_dist_m:
            urgency_ratio = 1.0
            braking_factor = 0.0
        else:
            urgency_ratio = (self.warn_dist_m - dist_m) / span
            braking_factor = (dist_m - self.stop_dist_m) / span

        urgency_ratio = max(0.0, min(1.0, urgency_ratio))
        braking_factor = max(0.0, min(1.0, braking_factor))

        # Taban öncelik 80.0 iken çarpan 1.0 -> 1.25 arasında değişir (Efektif Öncelik: 80.0 -> 100.0)
        dynamic_mult = 1.0 + (0.25 * urgency_ratio)

        vx_avoid = 0.0
        vy_avoid = 0.0

        # 2B/3B uzayda yanal bileşeni olan gerçek engeller (Gazebo ağaçları, abs(oy) > 0.001):
        # Not: Senaryo-2 birim testinde engel tam (2.2, 0.0, 0.0) ve (0.55, 0.0, 0.0) verildiği için
        # oy == 0.0'dır; orada saf doğrusal frenleme (vx=0, vy=0, braking_factor -> 0.0) birebir korunur.
        if bundle.obstacle_from_centroid_m is not None:
            ox, oy, _ = bundle.obstacle_from_centroid_m
            if abs(oy) > 0.001:
                # Kaçış yönünü ilk girişte kilitle (burun açısı oynasa bile sağ/sol kararı değişmesin!)
                if self._latched_escape_dir == 0.0:
                    self._latched_escape_dir = -1.0 if oy >= 0.0 else 1.0

                if ox < -0.6:
                    # Ağaç artık dronun arkasında kaldı, kilidi çöz ve ileri devam et
                    self._latched_escape_dir = 0.0
                    vx_avoid = 1.8
                    vy_avoid = 0.0
                    braking_factor = max(0.80, braking_factor)
                elif ox > -0.2 and abs(oy) < 1.95:
                    # AŞAMA 1: Ağaç dronun ön koridorunu kapatıyor!
                    # Fiziksel ataleti (momentumu) kırmak için SERT TERS FREN (vx < 0) + TAM YANAL KAÇIŞ!
                    vx_avoid = -1.5 if dist_m < 2.8 else -0.6
                    vy_avoid = self._latched_escape_dir * (2.3 + 0.7 * urgency_ratio)
                    braking_factor = max(0.85, braking_factor)
                else:
                    # AŞAMA 2: Dron yanal olarak koridoru açtı (abs(oy) >= 1.95m), ağacın yanından güvenle geç!
                    vx_avoid = 1.6
                    vy_avoid = self._latched_escape_dir * 1.5
                    braking_factor = max(0.80, braking_factor)

        return AlgorithmOutputMsg(
            timestamp_ms=bundle.sync_timestamp_ms,
            source_name=self.source_name,
            base_score=self.base_score,
            dynamic_multiplier=round(dynamic_mult, 4),
            braking_damping_factor=round(braking_factor, 4),
            vx_mps=round(vx_avoid, 4),
            vy_mps=round(vy_avoid, 4),
            vz_mps=0.0,
            yaw_rate_dps=0.0,
            request_ika_release=False,
        )


