"""
GÖKAY İHA TAKIMI - Herelink Pilot Kumanda Abonesi (PilotCommandSubscriber)
Taban Önceliği: 100.0 (BASE_PRIORITIES["PILOT"])
Pilot kumandaya dokunduğunda (manual_active=True) 100 öncelikli komut üretir.
Ancak CommandArbiter içinde Çarpışma Önleme'nin braking_damping_factor çarpanı
uygulandığı için pilot ileri tam gaz verse bile engel sınırında drone yavaşlar ve durur.
"""

from typing import Optional

from config.settings import BASE_PRIORITIES
from core.messages import AlgorithmOutputMsg, SyncedSensorBundle
from core.pubsub import PubSubBus
from algorithms.base import ISubscriber


class PilotCommandSubscriber(ISubscriber):
    """
    Herelink 2.4GHz/5.8GHz kumanda setinden gelen manuel pilot komutlarını
    Pub/Sub hattına (100 öncelikle) dahil eden abone.
    """

    def __init__(self, bus: PubSubBus, enabled: bool = True) -> None:
        super().__init__(
            bus=bus,
            source_name="PILOT",
            base_score=BASE_PRIORITIES["PILOT"],
            enabled=enabled,
        )
        self._manual_active: bool = False
        self._vx_mps: float = 0.0
        self._vy_mps: float = 0.0
        self._vz_mps: float = 0.0
        self._yaw_rate_dps: float = 0.0
        self._request_ika_release: bool = False

    def set_pilot_input(
        self,
        active: bool,
        vx_mps: float = 0.0,
        vy_mps: float = 0.0,
        vz_mps: float = 0.0,
        yaw_rate_dps: float = 0.0,
        request_ika_release: bool = False,
    ) -> None:
        """Herelink kumanda çubuk (stick) ve buton girdilerini günceller."""
        self._manual_active = bool(active)
        self._vx_mps = float(vx_mps)
        self._vy_mps = float(vy_mps)
        self._vz_mps = float(vz_mps)
        self._yaw_rate_dps = float(yaw_rate_dps)
        self._request_ika_release = bool(request_ika_release)

    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        if not self._manual_active:
            return None

        return AlgorithmOutputMsg(
            timestamp_ms=bundle.sync_timestamp_ms,
            source_name=self.source_name,
            base_score=self.base_score,
            dynamic_multiplier=1.0,
            braking_damping_factor=1.0,
            vx_mps=round(self._vx_mps, 4),
            vy_mps=round(self._vy_mps, 4),
            vz_mps=round(self._vz_mps, 4),
            yaw_rate_dps=round(self._yaw_rate_dps, 4),
            request_ika_release=self._request_ika_release,
        )
