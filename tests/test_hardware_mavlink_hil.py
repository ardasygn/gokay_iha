"""
GÖKAY İHA TAKIMI - Gerçek MAVLink 2.0 Soket HIL (Hardware-in-the-Loop) Doğrulama Testleri
PixhawkBridge'i simulation_mode=False (gerçek pymavlink ikili MAVLink 2.0 protokolü) altında:
  1. TIMESYNC gidiş-dönüş (RTT ms) ölçümü
  2. Tüm alt sistem telemetri akışlarının (HEARTBEAT, GPS_RAW_INT, LOCAL_POSITION_NED,
     DISTANCE_SENSOR [Radar/LiDAR], ATTITUDE, ESC_TELEMETRY_1_TO_4, SERVO_OUTPUT_RAW [WGM46-A],
     SYS_STATUS [Batarya]) sensör yayıncılarına aktarımı
  3. Acil durum / EMERGENCY_HOLD anında gerçek MAV_CMD_NAV_LOITER_UNLIM + 1100 PWM güvenli mod geçişi
  4. Fiziksel heartbeat kesintisi -> PIXHAWK_LINK_LOST ve tekrar bağlantı -> PIXHAWK_LINK_RESTORED
senaryolarını çift yönlü UDP MAVLink 2.0 soket çifti üzerinden doğrular.
"""

import os
import socket
import threading
import time
import unittest
from typing import Any, Dict, List, Tuple

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # type: ignore

mavutil.set_dialect("ardupilotmega")

from config.settings import Topics
from control.pixhawk_bridge import PixhawkBridge
from core.messages import FinalFlightCommandMsg, MissionPhase, SafetyEventMsg
from core.pubsub import PubSubBus
from sensors import (
    BatteryPdbPublisher,
    GpsRtkPublisher,
    LidarPublisher,
    MotorPowerPublisher,
    RadarAltimeterPublisher,
)


def _alloc_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class LoopbackPixhawk6CFirmware:
    """
    Gerçek pymavlink MAVLink 2.0 ikili soket protokolü konuşan yerel HIL otopilot ucu.
    """

    def __init__(self) -> None:
        self.fc_port = _alloc_udp_port()
        self.bridge_port = _alloc_udp_port()
        self.fc_conn = mavutil.mavlink_connection(
            f"udpin:127.0.0.1:{self.fc_port}",
            source_system=1,
            source_component=1,
            dialect="ardupilotmega",
        )
        self.fc_conn.clients.add(("127.0.0.1", self.bridge_port))
        self.bridge_conn_str = f"udpin:127.0.0.1:{self.bridge_port}"

        self.heartbeat_enabled: bool = True
        self.servo9_raw: int = PixhawkBridge.CLAW_PWM_LOCKED
        self.received_vel_targets: List[Dict[str, float]] = []
        self.received_servo_cmds: List[Tuple[int, int]] = []
        self.received_loiter_cmds: List[float] = []

        self._running = False
        self._thread: threading.Thread | None = None
        self._lock = threading.RLock()

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(
            target=self._worker_loop, name="GokayHilFirmwareThread", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        try:
            self.fc_conn.close()
        except Exception:
            pass

    def _drain_incoming(self) -> None:
        for _ in range(32):
            try:
                msg = self.fc_conn.recv_match(blocking=False)
            except (ConnectionResetError, OSError):
                break
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "TIMESYNC" and int(getattr(msg, "tc1", 0)) == 0:
                self.fc_conn.mav.timesync_send(
                    time.perf_counter_ns(), int(getattr(msg, "ts1", 0))
                )
            elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
                with self._lock:
                    self.received_vel_targets.append(
                        {
                            "vx": float(msg.vx),
                            "vy": float(msg.vy),
                            "vz": float(msg.vz),
                            "yaw_rate": float(msg.yaw_rate),
                        }
                    )
            elif mtype == "COMMAND_LONG":
                cmd_id = int(msg.command)
                if cmd_id == PixhawkBridge.MAV_CMD_DO_SET_SERVO:
                    ch = int(round(msg.param1))
                    pwm = int(round(msg.param2))
                    with self._lock:
                        self.received_servo_cmds.append((ch, pwm))
                        if ch == PixhawkBridge.CLAW_SERVO_CHANNEL:
                            self.servo9_raw = pwm
                elif cmd_id == PixhawkBridge.MAV_CMD_NAV_LOITER_UNLIM:
                    with self._lock:
                        self.received_loiter_cmds.append(time.monotonic())

    def _send_telemetry_frame(self) -> None:
        boot_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
        usec = int(time.monotonic() * 1e6)
        usec32 = usec & 0xFFFFFFFF
        if self.heartbeat_enabled:
            self.fc_conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                | mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED,
                4,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )

        self.fc_conn.mav.gps_raw_int_send(
            usec, 6, 399334000, 328597000, 853250, 45, 50, 120, 0, 18
        )
        self.fc_conn.mav.local_position_ned_send(boot_ms, 12.5, -3.2, -3.25, 0.5, 0.0, 0.0)
        self.fc_conn.mav.attitude_send(boot_ms, 0.02, -0.03, 0.10, 0.0, 0.0, 0.0)
        # Aşağı bakan 24 GHz Radar (orientation=25 -> 3.25 m)
        self.fc_conn.mav.distance_sensor_send(boot_ms, 10, 5000, 325, 1, 0, 25, 0)
        # İleri bakan 3B LiDAR (orientation=0 -> 2.40 m)
        self.fc_conn.mav.distance_sensor_send(boot_ms, 20, 4000, 240, 0, 1, 0, 0)
        self.fc_conn.mav.esc_telemetry_1_to_4_send(
            [42, 43, 41, 42],
            [4840, 4840, 4840, 4840],
            [1820, 1810, 1830, 1820],
            [120, 120, 120, 120],
            [3480, 3490, 3475, 3485],
            [1, 1, 1, 1],
        )
        with self._lock:
            s9 = self.servo9_raw
        self.fc_conn.mav.servo_output_raw_send(
            usec32, 0, 1500, 1500, 1500, 1500, 0, 0, 0, 0, servo9_raw=s9
        )
        self.fc_conn.mav.sys_status_send(0, 0, 0, 250, 48400, 7150, 92, 0, 0, 0, 0, 0, 0)

    def _worker_loop(self) -> None:
        last_tx = 0.0
        while self._running:
            self._drain_incoming()
            now_s = time.monotonic()
            if (now_s - last_tx) >= 0.025:
                last_tx = now_s
                self._send_telemetry_frame()
            time.sleep(0.004)


class TestHardwareMavlinkHilSuite(unittest.TestCase):
    """Gerçek pymavlink MAVLink 2.0 UDP HIL testleri."""

    def test_01_wire_mavlink_rtt_and_subsystem_telemetry(self) -> None:
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        bus = PubSubBus()
        gps = GpsRtkPublisher(bus, simulation_mode=True)
        radar = RadarAltimeterPublisher(bus, simulation_mode=True)
        lidar = LidarPublisher(bus, simulation_mode=True)
        motors = MotorPowerPublisher(bus, simulation_mode=True)
        battery = BatteryPdbPublisher(bus, simulation_mode=True)

        bridge = PixhawkBridge(
            bus,
            connection_string=fw.bridge_conn_str,
            heartbeat_timeout_ms=500.0,
            simulation_mode=False,
        )
        bridge.attach_hardware_publishers(
            gps=gps, radar=radar, lidar=lidar, motors=motors, battery=battery
        )

        try:
            assert bridge.simulation_mode is False
            assert bridge.connect() is True
            assert bridge.wait_for_heartbeat(timeout_sec=1.5) is True

            # Gerçek TIMESYNC ping -> RTT ölçümü ve alt sistem telemetrisi toplama
            for _ in range(5):
                assert bridge.send_timesync_ping() is True
                deadline = time.monotonic() + 0.2
                while time.monotonic() < deadline:
                    bridge.poll_telemetry()
                    if bridge.rtt_stats["count"] >= 1:
                        break
                    time.sleep(0.005)
                time.sleep(0.025)

            bridge.poll_telemetry()
            assert bridge.last_rtt_ms is not None
            assert 0.0 < bridge.rtt_stats["avg_ms"] < 150.0
            assert bridge.rtt_stats["count"] >= 3

            summary = bridge.hardware_telemetry_summary
            rx = summary["rx_counts"]
            for key in ("heartbeat", "timesync", "gps", "radar", "lidar", "motors", "battery"):
                assert rx[key] >= 1, f"{key} telemetrisi alinamadi: {rx}"
            assert bridge.last_claw_servo_readback_pwm == PixhawkBridge.CLAW_PWM_LOCKED

            # Sensör yayıncılarının gerçek telemetriyle güncellendiğini doğrula
            gps_msg = gps.read_message()
            rad_msg = radar.read_message()
            lid_msg = lidar.read_message()
            mot_msg = motors.read_message()
            bat_msg = battery.read_message()
            assert gps_msg is not None and gps_msg.rtk_fix_type == 6
            assert rad_msg is not None and abs(rad_msg.surface_distance_m - 3.25) < 0.05
            assert lid_msg is not None and abs(lid_msg.min_distance_m - 2.40) < 0.05
            assert mot_msg is not None and mot_msg.motor_rpms[0] > 3000.0
            assert bat_msg is not None and abs(bat_msg.voltage_v - 48.4) < 0.2

            # İleri uçuş komutu + kepçe açık gönder -> karşı firmware uçta ikili paket olarak doğrula
            bus.publish(
                Topics.FINAL_PIXHAWK_CMD,
                FinalFlightCommandMsg(
                    dominant_source="AUTONOMOUS_NAV",
                    vx_mps=1.8,
                    vy_mps=-0.4,
                    vz_mps=0.0,
                    ika_claw_open_approved=False,
                    mission_phase=MissionPhase.CRUISE_TO_TARGET.value,
                ),
            )
            time.sleep(0.05)
            with fw._lock:
                assert len(fw.received_vel_targets) >= 1
                assert abs(fw.received_vel_targets[-1]["vx"] - 1.8) < 0.01
                assert (PixhawkBridge.CLAW_SERVO_CHANNEL, PixhawkBridge.CLAW_PWM_LOCKED) in fw.received_servo_cmds
        finally:
            bridge.close()
            fw.stop()

    def test_02_wire_link_loss_reconnection_and_safe_mode_transition(self) -> None:
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        bus = PubSubBus()
        safety_events: List[SafetyEventMsg] = []
        bus.subscribe(Topics.SAFETY_EVENTS, safety_events.append)

        bridge = PixhawkBridge(
            bus,
            connection_string=fw.bridge_conn_str,
            heartbeat_timeout_ms=180.0,
            simulation_mode=False,
        )

        try:
            assert bridge.connect() is True
            assert bridge.wait_for_heartbeat(timeout_sec=1.5) is True

            # 1. Acil durum / EMERGENCY_HOLD -> MAV_CMD_NAV_LOITER_UNLIM + 0 hız + 1100 PWM kilit
            bus.publish(
                Topics.FINAL_PIXHAWK_CMD,
                FinalFlightCommandMsg(
                    dominant_source="WATCHDOG_FAILSAFE",
                    vx_mps=2.5,
                    vy_mps=1.0,
                    vz_mps=0.5,
                    ika_claw_open_approved=True,
                    watchdog_tripped=True,
                    mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                ),
            )
            time.sleep(0.06)
            assert bridge.safe_mode_count == 1
            assert any(e.event_code == "PIXHAWK_SAFE_MODE_ENGAGED" for e in safety_events)
            with fw._lock:
                assert len(fw.received_loiter_cmds) >= 1
                assert fw.received_vel_targets[-1]["vx"] == 0.0
                assert fw.received_servo_cmds[-1] == (
                    PixhawkBridge.CLAW_SERVO_CHANNEL,
                    PixhawkBridge.CLAW_PWM_LOCKED,
                )

            # 2. Fiziksel kablo / HEARTBEAT kesintisi (> 180 ms) -> PIXHAWK_LINK_LOST
            fw.heartbeat_enabled = False
            # Kuyrukta kalmış eski heartbeat'leri tüket
            time.sleep(0.05)
            bridge.poll_telemetry()
            time.sleep(0.22)
            assert bridge.check_link_health() is False
            assert bridge.is_connected is False
            assert any(e.event_code == "PIXHAWK_LINK_LOST" for e in safety_events)

            # 3. Yeniden bağlantı -> PIXHAWK_LINK_RESTORED
            fw.heartbeat_enabled = True
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                bridge.poll_telemetry()
                if bridge.is_connected:
                    break
                time.sleep(0.01)

            assert bridge.is_connected is True
            assert any(e.event_code == "PIXHAWK_LINK_RESTORED" for e in safety_events)
        finally:
            bridge.close()
            fw.stop()


if __name__ == "__main__":
    unittest.main()
