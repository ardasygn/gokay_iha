"""
GÖKAY İHA TAKIMI - Sensör Taban Sınıfı (ISensor)
Tüm gerçek ve simülasyon (fake) sensör yayıncıları (Publisher) bu soyut sınıftan türetilir.
Raspberry Pi 4 CPU bütçesini korumak için hem tek-döngü (step_if_due) hem de doğrudan
(publish_once) tetiklemeyi destekler; zaman tabanı olarak yalnızca core.clock.now_ms() kullanır.
"""

from abc import ABC, abstractmethod
from typing import Any, Optional

from config.settings import PASSIVE_STANDBY_HZ
from core.clock import now_ms
from core.pubsub import PubSubBus


class ISensor(ABC):
    """Tüm sensör yayıncıları için ortak arayüz."""

    def __init__(
        self,
        bus: PubSubBus,
        name: str,
        topic: str,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
        enabled: bool = True,
    ) -> None:
        self.bus = bus
        self.name = name
        self.topic = topic
        self._rate_hz: float = max(0.5, float(rate_hz))
        self._period_ms: float = 1000.0 / self._rate_hz
        self.simulation_mode: bool = simulation_mode
        self.enabled: bool = enabled
        self._running: bool = False
        self._last_publish_ms: float = -1e9
        self._published_count: int = 0

    @property
    def rate_hz(self) -> float:
        """Sensörün anlık yayın frekansı (Hz)."""
        return self._rate_hz

    def set_rate_hz(self, rate_hz: float) -> None:
        """Adaptif frekans kontrolcüsü (5Hz ⇄ 30/50Hz) tarafından dinamik güncellenir."""
        clamped = max(0.5, float(rate_hz))
        if abs(clamped - self._rate_hz) > 1e-3:
            self._rate_hz = clamped
            self._period_ms = 1000.0 / clamped

    def start(self) -> None:
        """Sensör kaynağını başlatır."""
        self._running = True

    def stop(self) -> None:
        """Sensör kaynağını durdurur."""
        self._running = False

    @abstractmethod
    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[Any]:
        """
        Donanımdan veya simülasyon durumundan zaman damgalı mesaj nesnesi üretir.
        Zaman damgası verilmezse core.clock.now_ms() kullanılır.
        """
        raise NotImplementedError

    def publish_once(self, timestamp_ms: Optional[float] = None) -> Optional[Any]:
        """
        Sensörden tek bir örnek okur ve ilgili Pub/Sub topiğine yayınlar.
        """
        if not self.enabled:
            return None
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        msg = self.read_message(timestamp_ms=ts)
        if msg is not None:
            self._last_publish_ms = ts
            self._published_count += 1
            self.bus.publish(self.topic, msg)
        return msg

    def step_if_due(self, current_ms: Optional[float] = None) -> Optional[Any]:
        """
        Belirlenen frekans periyodu (1000 / rate_hz ms) dolduysa yayın yapar.
        Thread oluşturmadan tek ana döngüde çoklu frekans (5Hz/30Hz/50Hz) yürütmeyi sağlar.
        """
        if not self.enabled or not self._running:
            return None
        now = now_ms() if current_ms is None else current_ms
        if (now - self._last_publish_ms) >= self._period_ms:
            return self.publish_once(timestamp_ms=now)
        return None

    @property
    def published_count(self) -> int:
        return self._published_count
