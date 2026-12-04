"""
GÖKAY İHA TAKIMI - Here3+ / Here4 RTK GPS Yayıncısı
Santimetre hassasiyetli RTK konum verisini (GpsRtkMsg) zaman damgalı yayınlar.
"""

from typing import Optional

from config.settings import PASSIVE_STANDBY_HZ, Topics
from core.clock import now_ms
from core.messages import GpsRtkMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor


class GpsRtkPublisher(ISensor):
    """
    Here3+ / Here4 RTK GPS sensör yayıncısı.
    Topics.SENSOR_GPS topiğine GpsRtkMsg yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            name="Here4_RTK_GPS",
            topic=Topics.SENSOR_GPS,
            rate_hz=rate_hz,
            simulation_mode=simulation_mode,
        )
        # Ankara / Afet Görev Alanı referans başlangıç koordinatları
        self._base_lat_deg: float = 39.9334
        self._base_lon_deg: float = 32.8597
        self._base_alt_msl_m: float = 850.0

        # Yerel NED (Kuzey, Doğu, Aşağı) metre konumları
        self._north_m: float = 0.0
        self._east_m: float = 0.0
        self._down_m: float = -10.0  # Varsayılan 10m irtifa (-Down)
        self._rtk_fix_type: int = 6  # 6 = RTK Fixed
        self._hdop: float = 0.45

    def set_simulated_position_ned(
        self,
        north_m: float,
        east_m: float,
        down_m: float,
        rtk_fix_type: int = 6,
        hdop: float = 0.45,
    ) -> None:
        """Simülasyon veya MAVLink geri beslemesinden yerel NED konumunu günceller."""
        self._north_m = float(north_m)
        self._east_m = float(east_m)
        self._down_m = float(down_m)
        self._rtk_fix_type = int(rtk_fix_type)
        self._hdop = float(hdop)

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[GpsRtkMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        # 1 derece enlem ~ 111,111 metre yaklaşıklığıyla küresel koordinat hesabı
        lat = self._base_lat_deg + (self._north_m / 111111.0)
        lon = self._base_lon_deg + (self._east_m / 85000.0)
        alt_msl = self._base_alt_msl_m - self._down_m

        return GpsRtkMsg(
            timestamp_ms=ts,
            latitude_deg=round(lat, 7),
            longitude_deg=round(lon, 7),
            altitude_msl_m=round(alt_msl, 3),
            north_m=round(self._north_m, 4),
            east_m=round(self._east_m, 4),
            down_m=round(self._down_m, 4),
            rtk_fix_type=self._rtk_fix_type,
            hdop=self._hdop,
        )


class FakeGpsRtkPublisher(GpsRtkPublisher):
    """Gerçek donanım olmadan test için simülasyon RTK GPS yayıncısı."""

    def __init__(self, bus: PubSubBus, rate_hz: float = PASSIVE_STANDBY_HZ) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True)
