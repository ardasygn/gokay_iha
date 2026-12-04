"""
GÖKAY İHA TAKIMI - Abone Algoritma Taban Sınıfı (ISubscriber)
Tüm kontrol algoritmaları yalnızca zaman eşlemeli ve tek merkeze (Centroid)
dönüştürülmüş SyncedSensorBundle paketine (Topics.SYNCED_BUNDLE) abone olur
ve çıktılarını Topics.ALGO_RAW_OUTPUT topiğine yayınlar.
"""

from abc import ABC, abstractmethod
import dataclasses
from typing import Optional

from config.settings import Topics
from core.messages import AlgorithmOutputMsg, SyncedSensorBundle
from core.pubsub import PubSubBus


class ISubscriber(ABC):
    """Zaman eşlemeli sensör paketine abone olan algoritmalar için soyut taban sınıf."""

    def __init__(
        self,
        bus: PubSubBus,
        source_name: str,
        base_score: float,
        enabled: bool = True,
    ) -> None:
        self.bus = bus
        self.source_name = source_name
        self.base_score = float(base_score)
        self.enabled = enabled
        self._processed_count: int = 0

        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle)

    def _on_synced_bundle(self, bundle: SyncedSensorBundle) -> None:
        """Eşzamanlı sensör paketi geldiğinde algoritmayı çalıştırır."""
        if not self.enabled:
            return
        output = self.compute_output(bundle)
        if output is not None:
            if output.source_capture_ns is None:
                output = dataclasses.replace(
                    output, source_capture_ns=bundle.camera.capture_perf_ns
                )
            self._processed_count += 1
            self.bus.publish(Topics.ALGO_RAW_OUTPUT, output)

    @abstractmethod
    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        """
        SyncedSensorBundle verisini işleyerek hız ve aksiyon çıktısı (AlgorithmOutputMsg)
        üretir. Algoritmanın o an müdahale etmesi gerekmiyorsa None döndürür.
        """
        raise NotImplementedError

    @property
    def processed_count(self) -> int:
        return self._processed_count
