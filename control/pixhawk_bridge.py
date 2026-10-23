"""
GÖKAY İHA TAKIMI - Holybro Pixhawk 6C MAVLink Köprüsü (PixhawkBridge)
Topics.FINAL_PIXHAWK_CMD üzerinden gelen nihai doğrulanmış komutu (FinalFlightCommandMsg)
MAVLink protokolüne (SET_POSITION_TARGET_LOCAL_NED ve WGM46-A kepçe için MAV_CMD_DO_SET_SERVO)
dönüştürür. pymavlink kurulu değilse veya donanım bağlı değilse simülasyon modunda çalışır.
Bağlantı koptuğunda kepçeyi kilitli tutar, hızları sıfırlar ve SafetyEventMsg yayınlar.
"""

import math
import threading
from typing import Any, Dict, Optional

from config.settings import Topics
from core.clock import now_ms
from core.messages import FinalFlightCommandMsg, SafetyEventMsg, MissionPhase
from core.pubsub import PubSubBus

# pymavlink donanım bağımlılığını opsiyonel import et
try:
    from pymavlink import mavutil  # type: ignore
    HAS_PYMAVLINK = True
except ImportError:
    mavutil = None  # type: ignore
    HAS_PYMAVLINK = False


class PixhawkBridge:
    """
    Pixhawk 6C (FMUv6C) ile Raspberry Pi 4 arasındaki MAVLink haberleşme katmanı.
    """

    # MAVLink sabitleri (pymavlink olmasa bile simülasyon doğrulamasında kullanılır)
    MAV_FRAME_BODY_NED: int = 8
    # Sadece vx, vy, vz ve yaw_rate aktif maskesi (pozisyon, ivme ve yaw açısı yoksayılır)
    POSITION_TARGET_TYPEMASK_VEL_YAW_RATE: int = 0b0000011111000111  # 1991 (0x07C7)
    MAV_CMD_DO_SET_SERVO: int = 183
    MAV_CMD_NAV_LOITER_UNLIM: int = 17

    # WGM46-A opto-izolatörlü röle / AUX kanal güvenli PWM değerleri
    CLAW_SERVO_CHANNEL: int = 9
    CLAW_PWM_LOCKED: int = 1100   # Güvenli taraf: Kepçe kilitli (Self-lock)
    CLAW_PWM_OPEN: int = 1900     # Kepçe açık (İKA bırakma)

    def __init__(
        self,
        bus: PubSubBus,
        connection_string: str = "/dev/ttyAMA0",
        baudrate: int = 921600,
        heartbeat_timeout_ms: float = 1000.0,
        simulation_mode: bool = True,
    ) -> None:
        self.bus = bus
        self.connection_string = connection_string
        self.baudrate = baudrate
        self.heartbeat_timeout_ms = max(100.0, float(heartbeat_timeout_ms))
        self.simulation_mode = simulation_mode or (not HAS_PYMAVLINK)

        self._mav_conn: Optional[Any] = None
        self._is_connected: bool = False
        self._link_lost_alerted: bool = False
        self._last_pixhawk_hb_ms: float = now_ms()
        self._sent_packet_count: int = 0
        self._last_mavlink_payload: Optional[Dict[str, Any]] = None
        self._manual_disarmed: bool = False
        self._lock = threading.RLock()

        self.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, self._on_final_command)

    def connect(self) -> bool:
        """Pixhawk 6C bağlantısını başlatır."""
        with self._lock:
            if self.simulation_mode:
                self._is_connected = True
                self._link_lost_alerted = False
                self._last_pixhawk_hb_ms = now_ms()
                return True

            if HAS_PYMAVLINK and mavutil is not None:
                try:
                    self._mav_conn = mavutil.mavlink_connection(
                        self.connection_string, baud=self.baudrate
                    )
                    self._is_connected = True
                    self._link_lost_alerted = False
                    self._last_pixhawk_hb_ms = now_ms()
                    return True
                except Exception as exc:
                    self._is_connected = False
                    err_msg = str(exc)
            else:
                err_msg = "pymavlink kurulu degil"

        self.bus.publish(
            Topics.SAFETY_EVENTS,
            SafetyEventMsg(
                timestamp_ms=now_ms(),
                severity="CRITICAL",
                event_code="PIXHAWK_CONNECT_FAILED",
                description=f"Pixhawk 6C baglantisi kurulamadi ({self.connection_string}): {err_msg}",
            ),
        )
        return False

    def wait_for_heartbeat(self, timeout_sec: float = 5.0) -> bool:
        """SITL veya donanımdan ilk HEARTBEAT paketini bekler."""
        if self.simulation_mode:
            self.simulate_heartbeat_received()
            return True
        if self._mav_conn is not None:
            msg = self._mav_conn.wait_heartbeat(timeout=timeout_sec)
            if msg:
                self.simulate_heartbeat_received()
                return True
        return False

    def set_mode(self, mode: str = "GUIDED") -> bool:
        """Uçuş modunu değiştirir (GUIDED, LOITER, LAND, RTL)."""
        if self.simulation_mode:
            return True
        if self._mav_conn is not None and HAS_PYMAVLINK:
            mode_mapping = self._mav_conn.mode_mapping()
            if mode_mapping and mode in mode_mapping:
                self._mav_conn.set_mode(mode_mapping[mode])
                return True
        return False

    def arm(self, force: bool = True) -> bool:
        """Motorları kurar (ARM). force=True ise SITL'de pre-arm kontrollerini bypass eder (magic: 21196)."""
        with self._lock:
            self._manual_disarmed = False
        if self.simulation_mode:
            return True
        if self._mav_conn is not None and HAS_PYMAVLINK:
            if force:
                self._mav_conn.mav.command_long_send(
                    self._mav_conn.target_system,
                    self._mav_conn.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1,      # 1 = Arm
                    21196,  # 21196 = Force arm magic number
                    0, 0, 0, 0, 0,
                )
            else:
                self._mav_conn.arducopter_arm()
            return True
        return False

    def disarm(self, force: bool = True) -> bool:
        """Motorları durdurur (DISARM). force=True ise uçuşta/GUIDED modda da motorları anında keser (21196)."""
        with self._lock:
            self._manual_disarmed = True
        if self.simulation_mode:
            return True
        if self._mav_conn is not None and HAS_PYMAVLINK:
            if force:
                self._mav_conn.mav.command_long_send(
                    self._mav_conn.target_system,
                    self._mav_conn.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    0,      # 0 = Disarm
                    21196,  # 21196 = Force disarm magic number
                    0, 0, 0, 0, 0,
                )
            else:
                self._mav_conn.arducopter_disarm()
            return True
        return False

    def takeoff(self, altitude_m: float = 10.0) -> bool:
        """GUIDED modunda otonom kalkış komutu gönderir."""
        with self._lock:
            self._manual_disarmed = False
        if self.simulation_mode:
            return True
        if self._mav_conn is not None and HAS_PYMAVLINK:
            self._mav_conn.mav.command_long_send(
                self._mav_conn.target_system,
                self._mav_conn.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0, 0, 0, 0, 0, 0, 0, float(altitude_m)
            )
            return True
        return False

    def recv_match(self, type: Optional[str] = None, blocking: bool = False, timeout: Optional[float] = None) -> Any:
        """Gelen MAVLink telemetri paketini okur."""
        if self._mav_conn is not None:
            return self._mav_conn.recv_match(type=type, blocking=blocking, timeout=timeout)
        return None

    def simulate_heartbeat_received(self, timestamp_ms: Optional[float] = None) -> None:
        """Pixhawk 6C'den HEARTBEAT mesajı alındığında zaman damgasını günceller."""
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        recovered_event: Optional[SafetyEventMsg] = None
        with self._lock:
            self._last_pixhawk_hb_ms = ts
            if not self._is_connected or self._link_lost_alerted:
                self._is_connected = True
                self._link_lost_alerted = False
                recovered_event = SafetyEventMsg(
                    timestamp_ms=ts,
                    severity="INFO",
                    event_code="PIXHAWK_LINK_RESTORED",
                    description="Pixhawk 6C MAVLink baglantisi yeniden kuruldu.",
                )

        if recovered_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, recovered_event)

    def simulate_link_loss(self) -> None:
        """Test senaryolarında Pixhawk bağlantı kopmasını simüle eder."""
        with self._lock:
            self._last_pixhawk_hb_ms = now_ms() - (self.heartbeat_timeout_ms + 500.0)
        self.check_link_health()

    def check_link_health(self, current_ts_ms: Optional[float] = None) -> bool:
        """
        Pixhawk 6C HEARTBEAT zaman aşımını kontrol eder.
        Bağlantı koptuysa güvenli duruma geçer ve PIXHAWK_LINK_LOST yayınlar.
        """
        check_ts = now_ms() if current_ts_ms is None else current_ts_ms
        lost_event: Optional[SafetyEventMsg] = None

        with self._lock:
            # Gerçek bağlantıda HEARTBEAT durumunu kontrol et
            if not self.simulation_mode and self._mav_conn is not None:
                try:
                    hb = self._mav_conn.messages.get("HEARTBEAT")
                    if hb is not None:
                        self._last_pixhawk_hb_ms = check_ts
                except Exception:
                    self._is_connected = False

            elapsed_ms = check_ts - self._last_pixhawk_hb_ms
            if elapsed_ms > self.heartbeat_timeout_ms:
                self._is_connected = False
                if not self._link_lost_alerted:
                    self._link_lost_alerted = True
                    lost_event = SafetyEventMsg(
                        timestamp_ms=check_ts,
                        severity="CRITICAL",
                        event_code="PIXHAWK_LINK_LOST",
                        description=(
                            f"Pixhawk 6C HEARTBEAT {elapsed_ms:.0f}ms boyunca alinmadi! "
                            f"Kepce kilitli ve hizlar 0.0 olarak zorlandi."
                        ),
                    )
            is_ok = self._is_connected

        if lost_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, lost_event)

        return is_ok

    def _on_final_command(self, cmd: FinalFlightCommandMsg) -> None:
        """
        FinalFlightCommandMsg mesajını MAVLink SET_POSITION_TARGET_LOCAL_NED
        ve MAV_CMD_DO_SET_SERVO çerçevelerine dönüştürüp iletir.
        """
        link_ok = self.check_link_health(cmd.timestamp_ms)
        send_error_event: Optional[SafetyEventMsg] = None

        with self._lock:
            # Bağlantı koptuysa veya Watchdog tetiklendiyse güvenli değerleri zorla
            if not link_ok or cmd.watchdog_tripped:
                vx, vy, vz, yaw_rad_s = 0.0, 0.0, 0.0, 0.0
                claw_pwm = self.CLAW_PWM_LOCKED
            else:
                vx = float(cmd.vx_mps)
                vy = float(cmd.vy_mps)
                vz = float(cmd.vz_mps)
                yaw_rad_s = math.radians(float(cmd.yaw_rate_dps))
                claw_pwm = (
                    self.CLAW_PWM_OPEN if cmd.ika_claw_open_approved else self.CLAW_PWM_LOCKED
                )

            time_boot_ms = int(max(0.0, cmd.timestamp_ms)) & 0xFFFFFFFF

            payload = {
                "mavlink_msg": "SET_POSITION_TARGET_LOCAL_NED",
                "time_boot_ms": time_boot_ms,
                "coordinate_frame": self.MAV_FRAME_BODY_NED,
                "type_mask": self.POSITION_TARGET_TYPEMASK_VEL_YAW_RATE,
                "vx_mps": round(vx, 4),
                "vy_mps": round(vy, 4),
                "vz_mps": round(vz, 4),
                "yaw_rate_rad_s": round(yaw_rad_s, 4),
                "claw_servo_channel": self.CLAW_SERVO_CHANNEL,
                "claw_pwm": claw_pwm,
                "link_healthy": link_ok,
                "watchdog_tripped": cmd.watchdog_tripped,
            }

            if not self.simulation_mode and self._mav_conn is not None and link_ok:
                try:
                    # Kalkış (TAKEOFF) ve İniş (PRECISION_LANDING / LAND) fazlarında otopilotun
                    # kendi manevrasını ezmemek için harici hız komutu gönderme!
                    should_send_vel = (
                        not self._manual_disarmed
                        and cmd.mission_phase
                        not in (
                            MissionPhase.TAKEOFF.value,
                            MissionPhase.PRECISION_LANDING.value,
                        )
                    )
                    if should_send_vel:
                        self._mav_conn.mav.set_position_target_local_ned_send(
                            time_boot_ms,
                            self._mav_conn.target_system,
                            self._mav_conn.target_component,
                            self.MAV_FRAME_BODY_NED,
                            self.POSITION_TARGET_TYPEMASK_VEL_YAW_RATE,
                            0.0, 0.0, 0.0,      # x, y, z yoksayılır
                            vx, vy, vz,         # Gövde FRD hızları (m/s)
                            0.0, 0.0, 0.0,      # ax, ay, az yoksayılır
                            0.0, yaw_rad_s,     # yaw yoksayılır, yaw_rate (rad/s) kullanılır
                        )
                    self._mav_conn.mav.command_long_send(
                        self._mav_conn.target_system,
                        self._mav_conn.target_component,
                        self.MAV_CMD_DO_SET_SERVO,
                        0,
                        float(self.CLAW_SERVO_CHANNEL),
                        float(claw_pwm),
                        0.0, 0.0, 0.0, 0.0, 0.0,
                    )
                except Exception as exc:
                    self._is_connected = False
                    payload["claw_pwm"] = self.CLAW_PWM_LOCKED
                    payload["vx_mps"] = 0.0
                    payload["vy_mps"] = 0.0
                    payload["vz_mps"] = 0.0
                    send_error_event = SafetyEventMsg(
                        timestamp_ms=now_ms(),
                        severity="CRITICAL",
                        event_code="PIXHAWK_TX_ERROR",
                        description=f"MAVLink paket gonderim hatasi: {exc}",
                    )

            self._last_mavlink_payload = payload
            self._sent_packet_count += 1

        if send_error_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, send_error_event)

    @property
    def last_mavlink_payload(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._last_mavlink_payload) if self._last_mavlink_payload else None

    @property
    def sent_packet_count(self) -> int:
        with self._lock:
            return self._sent_packet_count

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._is_connected

    def close(self) -> None:
        """MAVLink soketini güvenli şekilde kapatır (sonraki çalıştırmalarda portun asılı kalmasını önler)."""
        with self._lock:
            if self._mav_conn is not None:
                try:
                    self._mav_conn.close()
                except Exception:
                    pass
                self._mav_conn = None
            self._is_connected = False

