"""
GÖKAY İHA TAKIMI - Holybro Pixhawk 6C MAVLink Köprüsü (PixhawkBridge)
Topics.FINAL_PIXHAWK_CMD üzerinden gelen nihai doğrulanmış komutu (FinalFlightCommandMsg)
MAVLink protokolüne (SET_POSITION_TARGET_LOCAL_NED ve WGM46-A kepçe için MAV_CMD_DO_SET_SERVO)
dönüştürür. pymavlink kurulu değilse veya donanım bağlı değilse simülasyon modunda çalışır.
Bağlantı koptuğunda kepçeyi kilitli tutar, hızları sıfırlar ve SafetyEventMsg yayınlar.
"""

from collections import deque
import math
import os
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

from config.settings import Topics
from core.clock import now_ms
from core.messages import FinalFlightCommandMsg, SafetyEventMsg, MissionPhase
from core.pubsub import PubSubBus

# pymavlink donanım bağımlılığını opsiyonel ve MAVLink 2.0 (ardupilotmega) olarak import et
os.environ.setdefault("MAVLINK20", "1")
try:
    from pymavlink import mavutil  # type: ignore
    mavutil.set_dialect("ardupilotmega")
    HAS_PYMAVLINK = True
except ImportError:
    mavutil = None  # type: ignore
    HAS_PYMAVLINK = False

try:
    import serial.tools.list_ports as _serial_list_ports  # type: ignore
    HAS_SERIAL_TOOLS = True
except ImportError:
    _serial_list_ports = None  # type: ignore
    HAS_SERIAL_TOOLS = False


def discover_pixhawk_ports() -> List[Dict[str, Any]]:
    """
    Bilgisayara veya Raspberry Pi'ye bağlı seri portları tarar ve Pixhawk /
    otopilot / USB-UART adaylarını listeler.
    """
    keywords = (
        "pixhawk",
        "holybro",
        "cube",
        "ardupilot",
        "fmu",
        "stm32",
        "px4",
        "ftdi",
        "cp210",
        "usb serial",
        "ttyacm",
        "ttyama",
    )
    ports: List[Dict[str, Any]] = []
    seen_devices = set()

    if HAS_SERIAL_TOOLS and _serial_list_ports is not None:
        try:
            for p in _serial_list_ports.comports():
                dev = str(getattr(p, "device", "") or "")
                if not dev or dev in seen_devices:
                    continue
                seen_devices.add(dev)
                desc = str(getattr(p, "description", "") or "")
                hwid = str(getattr(p, "hwid", "") or "")
                manuf = str(getattr(p, "manufacturer", "") or "")
                combined = f"{dev} {desc} {hwid} {manuf}".lower()
                ports.append(
                    {
                        "device": dev,
                        "description": desc,
                        "hwid": hwid,
                        "manufacturer": manuf,
                        "is_likely_pixhawk": any(kw in combined for kw in keywords),
                    }
                )
        except Exception:
            pass

    if os.name != "nt":
        for linux_dev, linux_desc in (
            ("/dev/ttyAMA0", "Raspberry Pi UART0 (TELEM)"),
            ("/dev/ttyACM0", "USB CDC Autopilot Port"),
        ):
            if os.path.exists(linux_dev) and linux_dev not in seen_devices:
                seen_devices.add(linux_dev)
                ports.append(
                    {
                        "device": linux_dev,
                        "description": linux_desc,
                        "hwid": "LINUX_DEV",
                        "manufacturer": "Linux",
                        "is_likely_pixhawk": True,
                    }
                )

    return ports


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
        auto_poll_telemetry: bool = True,
    ) -> None:
        self.bus = bus
        self.connection_string = connection_string
        self.baudrate = baudrate
        self.heartbeat_timeout_ms = max(100.0, float(heartbeat_timeout_ms))
        self.simulation_mode = simulation_mode or (not HAS_PYMAVLINK)
        self.auto_poll_telemetry = bool(auto_poll_telemetry)

        self._mav_conn: Optional[Any] = None
        self._is_connected: bool = False
        self._link_lost_alerted: bool = False
        self._last_pixhawk_hb_ms: float = now_ms()
        self._last_seen_hb_wire_ts: float = -1.0
        self._sent_packet_count: int = 0
        self._last_mavlink_payload: Optional[Dict[str, Any]] = None
        self._manual_disarmed: bool = False
        self._rtt_samples_ms: Deque[float] = deque(maxlen=256)
        self._last_rtt_ms: Optional[float] = None
        self._safe_mode_latched: bool = False
        self._safe_mode_count: int = 0
        self._attached_publishers: Dict[str, Any] = {}
        self._hw_rx_counts: Dict[str, int] = {
            "heartbeat": 0,
            "timesync": 0,
            "gps": 0,
            "radar": 0,
            "lidar": 0,
            "motors": 0,
            "battery": 0,
        }
        self._last_claw_servo_readback_pwm: Optional[int] = self.CLAW_PWM_LOCKED if self.simulation_mode else None
        self._simulated_servo_jammed: bool = False
        self._simulated_payload_stuck: bool = False
        self._payload_separated: bool = False
        self._link_lost_since_ms: Optional[float] = None
        self._autopilot_armed: bool = False
        self._autopilot_custom_mode: int = 0
        self._home_ref_latlon: Optional[Tuple[float, float, float]] = None
        self._last_gps_fix_type: int = 6
        self._last_gps_hdop: float = 0.45
        self._last_motor_rpms: Tuple[float, float, float, float] = (3450.0, 3450.0, 3450.0, 3450.0)
        self._last_motor_currents_a: Tuple[float, float, float, float] = (18.0, 18.0, 18.0, 18.0)
        self._last_attitude_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_throttle_pct: float = 0.0
        self._lock = threading.RLock()
        self._mav_tx_lock = threading.RLock()

        self.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, self._on_final_command)

    def attach_hardware_publishers(
        self,
        *,
        gps: Optional[Any] = None,
        radar: Optional[Any] = None,
        lidar: Optional[Any] = None,
        motors: Optional[Any] = None,
        battery: Optional[Any] = None,
    ) -> None:
        """Gerçek MAVLink telemetrisinden beslenecek sensör yayıncılarını bağlar."""
        with self._lock:
            if gps is not None:
                self._attached_publishers["gps"] = gps
            if radar is not None:
                self._attached_publishers["radar"] = radar
            if lidar is not None:
                self._attached_publishers["lidar"] = lidar
            if motors is not None:
                self._attached_publishers["motors"] = motors
            if battery is not None:
                self._attached_publishers["battery"] = battery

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
                        self.connection_string,
                        baud=self.baudrate,
                        dialect="ardupilotmega",
                    )
                    self._is_connected = True
                    self._link_lost_alerted = False
                    self._last_pixhawk_hb_ms = now_ms()
                    self._last_seen_hb_wire_ts = -1.0
                    self._safe_mode_latched = False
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
            with self._mav_tx_lock:
                mode_mapping_fn = getattr(self._mav_conn, "mode_mapping", None)
                if callable(mode_mapping_fn):
                    mode_mapping = mode_mapping_fn()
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
            with self._mav_tx_lock:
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
            with self._mav_tx_lock:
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
            with self._mav_tx_lock:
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

    def send_timesync_ping(self) -> bool:
        """MAVLink TIMESYNC mesajı ile gerçek gidiş-dönüş (RTT) gecikme ölçüm pinger'ı gönderir."""
        with self._lock:
            if self.simulation_mode or self._mav_conn is None or not HAS_PYMAVLINK:
                return False
            try:
                with self._mav_tx_lock:
                    self._mav_conn.mav.timesync_send(0, time.perf_counter_ns())
                return True
            except Exception:
                return False

    def poll_telemetry(self, current_ts_ms: Optional[float] = None, max_packets: int = 64) -> int:
        """
        Gerçek MAVLink soketinden/seri portundan gelen paketleri (HEARTBEAT, TIMESYNC,
        GPS_RAW_INT, LOCAL_POSITION_NED, DISTANCE_SENSOR, OBSTACLE_DISTANCE, ATTITUDE,
        ESC_TELEMETRY_1_TO_4, SERVO_OUTPUT_RAW, SYS_STATUS) okur ve bağlı sensörleri besler.
        """
        if self.simulation_mode or self._mav_conn is None or not HAS_PYMAVLINK or mavutil is None:
            return 0

        ts = now_ms() if current_ts_ms is None else float(current_ts_ms)
        processed = 0
        hb_ts_to_restore: Optional[float] = None

        for _ in range(max(1, int(max_packets))):
            try:
                msg = self._mav_conn.recv_match(blocking=False)
            except Exception:
                break
            if msg is None:
                break

            processed += 1
            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                continue

            with self._lock:
                if mtype == "HEARTBEAT":
                    if getattr(msg, "type", 0) != mavutil.mavlink.MAV_TYPE_GCS:
                        wire_ts = float(getattr(msg, "_timestamp", 0.0) or time.time())
                        if wire_ts >= self._last_seen_hb_wire_ts:
                            self._last_seen_hb_wire_ts = wire_ts
                            self._hw_rx_counts["heartbeat"] += 1
                            base_mode = int(getattr(msg, "base_mode", 0))
                            self._autopilot_armed = bool(
                                base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                            )
                            self._autopilot_custom_mode = int(getattr(msg, "custom_mode", 0))
                            hb_ts_to_restore = ts

                elif mtype == "TIMESYNC":
                    tc1 = int(getattr(msg, "tc1", 0))
                    ts1 = int(getattr(msg, "ts1", 0))
                    if tc1 != 0 and ts1 > 0:
                        rtt_ms = max(0.0, (time.perf_counter_ns() - ts1) / 1e6)
                        self._last_rtt_ms = round(rtt_ms, 4)
                        self._rtt_samples_ms.append(rtt_ms)
                        self._hw_rx_counts["timesync"] += 1
                    elif tc1 == 0 and ts1 > 0:
                        try:
                            with self._mav_tx_lock:
                                self._mav_conn.mav.timesync_send(time.perf_counter_ns(), ts1)
                        except Exception:
                            pass

                elif mtype == "GPS_RAW_INT":
                    self._hw_rx_counts["gps"] += 1
                    fix_type = int(getattr(msg, "fix_type", 0))
                    eph = getattr(msg, "eph", 9999)
                    hdop = round(float(eph) / 100.0, 2) if eph not in (None, 65535) else 9.99
                    lat_deg = float(getattr(msg, "lat", 0)) / 1e7
                    lon_deg = float(getattr(msg, "lon", 0)) / 1e7
                    alt_m = float(getattr(msg, "alt", 0)) / 1000.0
                    if self._home_ref_latlon is None and fix_type >= 3 and (lat_deg != 0.0 or lon_deg != 0.0):
                        self._home_ref_latlon = (lat_deg, lon_deg, alt_m)
                    if self._home_ref_latlon is not None:
                        h_lat, h_lon, h_alt = self._home_ref_latlon
                        north_m = (lat_deg - h_lat) * 111111.0
                        east_m = (lon_deg - h_lon) * 111111.0 * max(0.1, math.cos(math.radians(h_lat)))
                        down_m = -(alt_m - h_alt)
                    else:
                        north_m, east_m, down_m = 0.0, 0.0, 0.0
                    self._last_gps_fix_type = fix_type
                    self._last_gps_hdop = hdop
                    gps_pub = self._attached_publishers.get("gps")
                    if gps_pub is not None:
                        gps_pub.set_simulated_position_ned(
                            north_m=north_m,
                            east_m=east_m,
                            down_m=down_m,
                            rtk_fix_type=fix_type,
                            hdop=hdop,
                        )

                elif mtype == "LOCAL_POSITION_NED":
                    self._hw_rx_counts["gps"] += 1
                    gps_pub = self._attached_publishers.get("gps")
                    if gps_pub is not None:
                        gps_pub.set_simulated_position_ned(
                            north_m=float(getattr(msg, "x", 0.0)),
                            east_m=float(getattr(msg, "y", 0.0)),
                            down_m=float(getattr(msg, "z", 0.0)),
                            rtk_fix_type=self._last_gps_fix_type,
                            hdop=self._last_gps_hdop,
                        )

                elif mtype == "DISTANCE_SENSOR":
                    dist_m = max(0.0, float(getattr(msg, "current_distance", 0)) / 100.0)
                    orient = int(getattr(msg, "orientation", 0))
                    if orient == 25:
                        self._hw_rx_counts["radar"] += 1
                        radar_pub = self._attached_publishers.get("radar")
                        if radar_pub is not None:
                            radar_pub.set_simulated_radar(surface_distance_m=dist_m)
                    else:
                        self._hw_rx_counts["lidar"] += 1
                        lidar_pub = self._attached_publishers.get("lidar")
                        if lidar_pub is not None:
                            lidar_pub.set_simulated_obstacle((dist_m, 0.0, 0.0), points_count=64)

                elif mtype == "OBSTACLE_DISTANCE":
                    dists = [int(d) for d in getattr(msg, "distances", ()) if 0 < int(d) < 65535]
                    if dists:
                        min_d = min(dists) / 100.0
                        self._hw_rx_counts["lidar"] += 1
                        lidar_pub = self._attached_publishers.get("lidar")
                        if lidar_pub is not None:
                            lidar_pub.set_simulated_obstacle((min_d, 0.0, 0.0), points_count=len(dists))

                elif mtype == "ATTITUDE":
                    self._hw_rx_counts["motors"] += 1
                    self._last_attitude_deg = (
                        math.degrees(float(getattr(msg, "roll", 0.0))),
                        math.degrees(float(getattr(msg, "pitch", 0.0))),
                        math.degrees(float(getattr(msg, "yaw", 0.0))),
                    )
                    motors_pub = self._attached_publishers.get("motors")
                    if motors_pub is not None:
                        motors_pub.set_simulated_motor_and_imu(
                            motor_rpms=self._last_motor_rpms,
                            motor_currents_a=self._last_motor_currents_a,
                            throttle_pct=self._last_throttle_pct,
                            roll_deg=self._last_attitude_deg[0],
                            pitch_deg=self._last_attitude_deg[1],
                            yaw_deg=self._last_attitude_deg[2],
                        )

                elif mtype == "VFR_HUD":
                    self._hw_rx_counts["motors"] += 1
                    self._last_throttle_pct = float(getattr(msg, "throttle", 0.0))
                    motors_pub = self._attached_publishers.get("motors")
                    if motors_pub is not None:
                        motors_pub.set_simulated_motor_and_imu(
                            motor_rpms=self._last_motor_rpms,
                            motor_currents_a=self._last_motor_currents_a,
                            throttle_pct=self._last_throttle_pct,
                            roll_deg=self._last_attitude_deg[0],
                            pitch_deg=self._last_attitude_deg[1],
                            yaw_deg=self._last_attitude_deg[2],
                        )

                elif mtype == "ESC_TELEMETRY_1_TO_4":
                    self._hw_rx_counts["motors"] += 1
                    rpms_raw = getattr(msg, "rpm", (0, 0, 0, 0))[:4]
                    currs_raw = getattr(msg, "current", (0, 0, 0, 0))[:4]
                    if len(rpms_raw) == 4:
                        self._last_motor_rpms = tuple(float(r) for r in rpms_raw)  # type: ignore
                    if len(currs_raw) == 4:
                        self._last_motor_currents_a = tuple(float(c) / 100.0 for c in currs_raw)  # type: ignore
                    motors_pub = self._attached_publishers.get("motors")
                    if motors_pub is not None:
                        motors_pub.set_simulated_motor_and_imu(
                            motor_rpms=self._last_motor_rpms,
                            motor_currents_a=self._last_motor_currents_a,
                            throttle_pct=self._last_throttle_pct,
                            roll_deg=self._last_attitude_deg[0],
                            pitch_deg=self._last_attitude_deg[1],
                            yaw_deg=self._last_attitude_deg[2],
                        )

                elif mtype == "SERVO_OUTPUT_RAW":
                    self._hw_rx_counts["motors"] += 1
                    servo9 = int(getattr(msg, "servo9_raw", 0))
                    if servo9 > 0:
                        self._last_claw_servo_readback_pwm = servo9

                elif mtype == "SYS_STATUS":
                    self._hw_rx_counts["battery"] += 1
                    volt_v = float(getattr(msg, "voltage_battery", 0)) / 1000.0
                    curr_raw = int(getattr(msg, "current_battery", -1))
                    curr_a = max(0.0, curr_raw / 100.0) if curr_raw >= 0 else 0.0
                    rem_pct = float(max(0, int(getattr(msg, "battery_remaining", 100))))
                    battery_pub = self._attached_publishers.get("battery")
                    if battery_pub is not None:
                        battery_pub.set_simulated_battery(
                            voltage_v=volt_v,
                            total_current_a=curr_a,
                            remaining_pct=rem_pct,
                        )

        if hb_ts_to_restore is not None:
            self.simulate_heartbeat_received(hb_ts_to_restore)

        return processed

    def simulate_heartbeat_received(self, timestamp_ms: Optional[float] = None) -> None:
        """Pixhawk 6C'den HEARTBEAT mesajı alındığında zaman damgasını günceller."""
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        recovered_event: Optional[SafetyEventMsg] = None
        with self._lock:
            self._last_pixhawk_hb_ms = ts
            self._link_lost_since_ms = None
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

    def simulate_link_loss(self, current_ts_ms: Optional[float] = None) -> None:
        """Test senaryolarında Pixhawk bağlantı kopmasını simüle eder."""
        ref_ts = now_ms() if current_ts_ms is None else float(current_ts_ms)
        with self._lock:
            self._last_pixhawk_hb_ms = ref_ts - (self.heartbeat_timeout_ms + 500.0)
        self.check_link_health(ref_ts)

    def check_link_health(self, current_ts_ms: Optional[float] = None) -> bool:
        """
        Pixhawk 6C HEARTBEAT zaman aşımını kontrol eder.
        Bağlantı koptuysa güvenli duruma geçer ve PIXHAWK_LINK_LOST yayınlar.
        """
        check_ts = now_ms() if current_ts_ms is None else current_ts_ms
        if not self.simulation_mode and self.auto_poll_telemetry and self._mav_conn is not None:
            self.poll_telemetry(current_ts_ms=check_ts, max_packets=32)

        lost_event: Optional[SafetyEventMsg] = None
        with self._lock:
            elapsed_ms = check_ts - self._last_pixhawk_hb_ms
            if elapsed_ms > self.heartbeat_timeout_ms:
                self._is_connected = False
                if self._link_lost_since_ms is None:
                    self._link_lost_since_ms = float(check_ts)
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

    def set_simulated_servo_jam(self, jammed: bool) -> None:
        """Simülasyon testlerinde WGM46-A kepçe servosunun mekanik sıkışmasını simüle eder."""
        with self._lock:
            self._simulated_servo_jammed = bool(jammed)

    def set_simulated_payload_stuck(self, stuck: bool) -> None:
        """Simülasyon testlerinde 8 kg İKA'nın kepçeden ayrılmamasını simüle eder."""
        with self._lock:
            self._simulated_payload_stuck = bool(stuck)

    def confirm_payload_separated(self) -> None:
        """Harici yük ayrılma switch / gerilim sensöründen ayrılma doğrulandığını işaretler."""
        with self._lock:
            self._payload_separated = True

    def reset_payload_state(self) -> None:
        """Yeni görev için kepçe ve yük ayrılma durumunu sıfırlar."""
        with self._lock:
            self._payload_separated = False
            self._simulated_servo_jammed = False
            self._simulated_payload_stuck = False
            if self.simulation_mode:
                self._last_claw_servo_readback_pwm = self.CLAW_PWM_LOCKED

    def _on_final_command(self, cmd: FinalFlightCommandMsg) -> None:
        """
        FinalFlightCommandMsg mesajını MAVLink SET_POSITION_TARGET_LOCAL_NED
        ve MAV_CMD_DO_SET_SERVO çerçevelerine dönüştürüp iletir.
        """
        link_ok = self.check_link_health(cmd.timestamp_ms)
        send_error_event: Optional[SafetyEventMsg] = None
        safe_mode_event: Optional[SafetyEventMsg] = None
        is_emergency = bool(
            cmd.watchdog_tripped or cmd.mission_phase == MissionPhase.EMERGENCY_HOLD.value
        )

        with self._lock:
            # Bağlantı koptuysa veya acil durum/Watchdog tetiklendiyse güvenli değerleri zorla
            if not link_ok or is_emergency:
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

            if self.simulation_mode:
                sim_readback = (
                    self.CLAW_PWM_LOCKED if self._simulated_servo_jammed else claw_pwm
                )
                self._last_claw_servo_readback_pwm = sim_readback
                if (
                    claw_pwm == self.CLAW_PWM_OPEN
                    and not self._simulated_servo_jammed
                    and not self._simulated_payload_stuck
                ):
                    self._payload_separated = True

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
                "servo_readback_pwm": self._last_claw_servo_readback_pwm,
                "payload_separated": self._payload_separated,
                "link_healthy": link_ok,
                "watchdog_tripped": cmd.watchdog_tripped,
            }

            if not self.simulation_mode and self._mav_conn is not None and link_ok:
                try:
                    # Yerde bekleme (IDLE/COMPLETED), Kalkış (TAKEOFF) ve İniş (PRECISION_LANDING)
                    # fazlarında otopilotun kendi manevrasını/kalkışını ezmemek için harici hız komutu gönderme!
                    should_send_vel = (
                        not self._manual_disarmed
                        and cmd.mission_phase
                        not in (
                            MissionPhase.IDLE.value,
                            MissionPhase.TAKEOFF.value,
                            MissionPhase.PRECISION_LANDING.value,
                            MissionPhase.COMPLETED.value,
                        )
                    )
                    with self._mav_tx_lock:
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
                        if is_emergency:
                            if not self._safe_mode_latched:
                                self._safe_mode_latched = True
                                self._safe_mode_count += 1
                                self._mav_conn.mav.command_long_send(
                                    self._mav_conn.target_system,
                                    self._mav_conn.target_component,
                                    self.MAV_CMD_NAV_LOITER_UNLIM,
                                    0,
                                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                )
                                safe_mode_event = SafetyEventMsg(
                                    timestamp_ms=now_ms(),
                                    severity="WARNING",
                                    event_code="PIXHAWK_SAFE_MODE_ENGAGED",
                                    description=(
                                        "Pixhawk 6C donanim guvenli mod "
                                        "(MAV_CMD_NAV_LOITER_UNLIM + Hiz=0 + Kepce=1100 PWM) aktif edildi."
                                    ),
                                )
                        else:
                            self._safe_mode_latched = False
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

            payload["tx_timestamp_ms"] = round(now_ms(), 4)
            self._last_mavlink_payload = payload
            self._sent_packet_count += 1

        if safe_mode_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, safe_mode_event)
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

    @property
    def last_rtt_ms(self) -> Optional[float]:
        with self._lock:
            return self._last_rtt_ms

    @property
    def rtt_stats(self) -> Dict[str, float]:
        with self._lock:
            if not self._rtt_samples_ms:
                return {"avg_ms": 0.0, "p95_ms": 0.0, "max_ms": 0.0, "count": 0}
            vals = sorted(self._rtt_samples_ms)
            n = len(vals)
            p95_idx = min(n - 1, max(0, math.ceil(0.95 * n) - 1))
            return {
                "avg_ms": round(sum(vals) / n, 4),
                "p95_ms": round(vals[p95_idx], 4),
                "max_ms": round(vals[-1], 4),
                "count": n,
            }

    @property
    def safe_mode_count(self) -> int:
        with self._lock:
            return self._safe_mode_count

    @property
    def last_claw_servo_readback_pwm(self) -> Optional[int]:
        with self._lock:
            return self._last_claw_servo_readback_pwm

    @property
    def payload_separated(self) -> bool:
        with self._lock:
            return self._payload_separated

    @property
    def link_lost_since_ms(self) -> Optional[float]:
        with self._lock:
            return self._link_lost_since_ms

    @property
    def hardware_telemetry_summary(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "rx_counts": dict(self._hw_rx_counts),
                "autopilot_armed": self._autopilot_armed,
                "autopilot_custom_mode": self._autopilot_custom_mode,
                "last_claw_servo_readback_pwm": self._last_claw_servo_readback_pwm,
                "payload_separated": self._payload_separated,
                "safe_mode_count": self._safe_mode_count,
                "rtt_stats": self.rtt_stats,
            }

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

