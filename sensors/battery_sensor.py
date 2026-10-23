"""
GÖKAY İHA TAKIMI - Endüstriyel 150A/350A Hall Effect PDB / BMS Batarya Yayıncısı
Kontrol algoritması döngüsünden (TimeSynchronizer) tamamen bağımsızdır.
Zaman damgalı olarak Topics.TELEMETRY_BATTERY topiğine yayın yapar.
"""

from typing import Optional

from config.settings import Topics
from core.clock import now_ms
from core.messages import BatteryStatusMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor


class BatteryPdbPublisher(ISensor):
    """
    150A Sürekli / 350A+ Peak Hall Effect PDB Batarya Telemetri Yayıncısı.
    Kontrol döngüsüne girmez; yer istasyonu ve kara kutu tarafından dinlenir.
    """

    def __init__(
        self,
        bus: PubSubBus,
        rate_hz: float = 2.0,
        simulation_mode: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            name="Industrial_150A_PDB_BMS",
            topic=Topics.TELEMETRY_BATTERY,
            rate_hz=rate_hz,
            simulation_mode=simulation_mode,
        )
        self._voltage_v: float = 48.8       # 12S tam dolu başlangıç voltajı
        self._total_current_a: float = 72.0 # 4x Hobbywing X8 (4 x 18A = 72A)
        self._remaining_pct: float = 95.0
        self._pdb_temp_c: float = 34.0

    def set_simulated_battery(
        self,
        voltage_v: float = 48.8,
        total_current_a: float = 72.0,
        remaining_pct: float = 95.0,
        pdb_temp_c: float = 34.0,
    ) -> None:
        """Simülasyon veya MAVLink SYS_STATUS/BATTERY_STATUS verisini günceller."""
        self._voltage_v = float(voltage_v)
        self._total_current_a = float(total_current_a)
        self._remaining_pct = max(0.0, min(100.0, float(remaining_pct)))
        self._pdb_temp_c = float(pdb_temp_c)

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[BatteryStatusMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        return BatteryStatusMsg(
            timestamp_ms=ts,
            voltage_v=round(self._voltage_v, 2),
            total_current_a=round(self._total_current_a, 2),
            remaining_pct=round(self._remaining_pct, 1),
            pdb_temp_c=round(self._pdb_temp_c, 1),
        )


class FakeBatteryPdbPublisher(BatteryPdbPublisher):
    """Gerçek donanım olmadan test için simülasyon 150A PDB batarya yayıncısı."""

    def __init__(self, bus: PubSubBus, rate_hz: float = 2.0) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True)
