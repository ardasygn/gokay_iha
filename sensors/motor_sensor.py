"""
GÖKAY İHA TAKIMI - 4x Hobbywing X8 Motor Güç ve Pixhawk 6C IMU Yayıncısı
Motor devirleri (RPM), çekilen akımlar (~18A/motor @ %66 gaz) ve gövde açılarını
(roll_deg, pitch_deg, yaw_deg) zaman damgalı olarak yayınlar.
Aktif modda 50 Hz (ACTIVE_MOTOR_TELEMETRY_HZ), nöbet modunda 5 Hz çalışır.
"""

from typing import Optional, Tuple

from config.settings import PASSIVE_STANDBY_HZ, Topics
from core.clock import now_ms
from core.messages import MotorPowerStateMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor


class MotorPowerPublisher(ISensor):
    """
    4x Hobbywing X8 + Pixhawk 6C IMU durumu yayıncısı.
    Topics.SENSOR_MOTORS topiğine MotorPowerStateMsg yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            name="HobbywingX8_4x_IMU",
            topic=Topics.SENSOR_MOTORS,
            rate_hz=rate_hz,
            simulation_mode=simulation_mode,
        )
        # 28 kg kalkış ağırlığında %66 gazda ~18A/motor (toplam ~72A) referans değerleri
        self._motor_rpms: Tuple[float, float, float, float] = (3450.0, 3450.0, 3450.0, 3450.0)
        self._motor_currents_a: Tuple[float, float, float, float] = (18.0, 18.0, 18.0, 18.0)
        self._throttle_pct: float = 66.0
        self._roll_deg: float = 0.0
        self._pitch_deg: float = 0.0
        self._yaw_deg: float = 0.0

    def set_simulated_motor_and_imu(
        self,
        motor_rpms: Tuple[float, float, float, float] = (3450.0, 3450.0, 3450.0, 3450.0),
        motor_currents_a: Tuple[float, float, float, float] = (18.0, 18.0, 18.0, 18.0),
        throttle_pct: float = 66.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
    ) -> None:
        """Simülasyon veya MAVLink ESC/ATTITUDE mesajlarından gelen verileri günceller."""
        self._motor_rpms = (
            float(motor_rpms[0]),
            float(motor_rpms[1]),
            float(motor_rpms[2]),
            float(motor_rpms[3]),
        )
        self._motor_currents_a = (
            float(motor_currents_a[0]),
            float(motor_currents_a[1]),
            float(motor_currents_a[2]),
            float(motor_currents_a[3]),
        )
        self._throttle_pct = float(throttle_pct)
        self._roll_deg = float(roll_deg)
        self._pitch_deg = float(pitch_deg)
        self._yaw_deg = float(yaw_deg)

    def set_simulated_telemetry(
        self,
        throttle_pct: float = 66.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
        motor_rpms: Tuple[float, float, float, float] = (3450.0, 3450.0, 3450.0, 3450.0),
        motor_currents_a: Tuple[float, float, float, float] = (18.0, 18.0, 18.0, 18.0),
    ) -> None:
        """MAVLink ATTITUDE/ESC mesajlarından gelen verileri günceller."""
        self.set_simulated_motor_and_imu(
            motor_rpms=motor_rpms,
            motor_currents_a=motor_currents_a,
            throttle_pct=throttle_pct,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
        )

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[MotorPowerStateMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        return MotorPowerStateMsg(
            timestamp_ms=ts,
            motor_rpms=self._motor_rpms,
            motor_currents_a=self._motor_currents_a,
            throttle_pct=round(self._throttle_pct, 2),
            roll_deg=round(self._roll_deg, 3),
            pitch_deg=round(self._pitch_deg, 3),
            yaw_deg=round(self._yaw_deg, 3),
        )


class FakeMotorPowerPublisher(MotorPowerPublisher):
    """Gerçek donanım olmadan test için simülasyon Hobbywing X8 + IMU yayıncısı."""

    def __init__(self, bus: PubSubBus, rate_hz: float = PASSIVE_STANDBY_HZ) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True)
