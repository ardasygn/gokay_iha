"""
GÖKAY İHA TAKIMI - 24GHz mmWave Radar Altimetre Yayıncısı
Toz, duman ve pervane rüzgarından etkilenmeden yüzey mesafesini (surface_distance_m)
ve dikey hızı (vertical_velocity_mps) zaman damgalı yayınlar.
"""

from typing import Any, Optional

from config.settings import PASSIVE_STANDBY_HZ, Topics
from core.clock import now_ms
from core.messages import RadarAltimeterMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor

# Seri port kütüphanesini opsiyonel import et
try:
    import serial  # type: ignore
    HAS_PYSERIAL = True
except ImportError:
    serial = None  # type: ignore
    HAS_PYSERIAL = False


class RadarAltimeterPublisher(ISensor):
    """
    24GHz mmWave Radar Altimetre sensör yayıncısı.
    Topics.SENSOR_RADAR topiğine RadarAltimeterMsg yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        serial_port: str = "/dev/ttyAMA1",
        baudrate: int = 115200,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
    ) -> None:
        effective_sim = simulation_mode or (not HAS_PYSERIAL)
        super().__init__(
            bus=bus,
            name="mmWaveRadar_24GHz",
            topic=Topics.SENSOR_RADAR,
            rate_hz=rate_hz,
            simulation_mode=effective_sim,
        )
        self.serial_port = serial_port
        self.baudrate = baudrate
        self._ser: Optional[Any] = None

        # Simülasyon durum değişkenleri
        self._sim_distance_m: float = 10.0
        self._sim_vertical_vel_mps: float = 0.0
        self._sim_signal_quality: float = 0.98

    def start(self) -> None:
        super().start()
        if not self.simulation_mode and HAS_PYSERIAL and serial is not None:
            try:
                self._ser = serial.Serial(self.serial_port, self.baudrate, timeout=0.005)
            except Exception:
                self.simulation_mode = True
                self._ser = None

    def stop(self) -> None:
        super().stop()
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def set_simulated_radar(
        self,
        surface_distance_m: float,
        vertical_velocity_mps: float = 0.0,
        signal_quality: float = 0.98,
    ) -> None:
        """Simülasyon senaryolarında yer mesafesini ve dikey hızı günceller."""
        self._sim_distance_m = max(0.0, float(surface_distance_m))
        self._sim_vertical_vel_mps = float(vertical_velocity_mps)
        self._sim_signal_quality = float(signal_quality)

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[RadarAltimeterMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms

        if not self.simulation_mode and self._ser is not None:
            try:
                if self._ser.in_waiting >= 8:
                    raw = self._ser.read(8)
                    # Örnek standart mmWave UART çerçevesi: [0x59, 0x59, Dist_L, Dist_H, Vel_L, Vel_H, Qual, Checksum]
                    if raw[0] == 0x59 and raw[1] == 0x59:
                        dist_cm = raw[2] | (raw[3] << 8)
                        vel_cms = int.from_bytes(raw[4:6], byteorder="little", signed=True)
                        qual = min(1.0, raw[6] / 100.0)
                        self._sim_distance_m = dist_cm / 100.0
                        self._sim_vertical_vel_mps = vel_cms / 100.0
                        self._sim_signal_quality = qual
            except Exception:
                pass

        return RadarAltimeterMsg(
            timestamp_ms=ts,
            surface_distance_m=round(self._sim_distance_m, 4),
            vertical_velocity_mps=round(self._sim_vertical_vel_mps, 4),
            signal_quality=round(self._sim_signal_quality, 3),
        )


class FakeRadarAltimeterPublisher(RadarAltimeterPublisher):
    """Gerçek donanım olmadan test için simülasyon 24GHz Radar yayıncısı."""

    def __init__(self, bus: PubSubBus, rate_hz: float = PASSIVE_STANDBY_HZ) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True)
