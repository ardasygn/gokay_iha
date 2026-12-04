"""
GÖKAY İHA TAKIMI - Gazebo-SITL Simülasyon Özel Modu Doğrulama Testleri
Gerçek uçuş kodları ve eşikleri değiştirilmeden SITL batarya montajı,
tek yetkili soket okuması, MissionStateMachine senkronizasyonu ve
SISTEMI_BASLAT.bat UTF-8/özel mod başlatıcısını doğrular.
"""

import math
from pathlib import Path
import random
import sqlite3
import struct
import tempfile
import time
from types import SimpleNamespace
import unittest

from pymavlink import mavutil

from algorithms import AutonomousNavSubscriber
from config.settings import (
    BATTERY_CRITICAL_VOLTAGE_V,
    BATTERY_WARN_VOLTAGE_V,
    WATCHDOG_TIMEOUT_MS,
    Topics,
)
from core.clock import now_ms
from core.messages import (
    CameraFrameMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MissionPhase,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus
from core.zmq_bus import ZmqBus
from runtime.main import GokayAutonomySystem
from runtime.run_multiprocess import MultiprocessOrchestrator
from simulation.gazebo_multiprocess import _find_free_port_block
from simulation.gokay_random_item import generate_random_items, step_dynamic_items
from simulation.sitl_profile import (
    SitlBatteryMountAdapter,
    SitlFsmSynchronizer,
    SitlTelemetrySnapshot,
)
from tests.test_hardware_mavlink_hil import LoopbackPixhawk6CFirmware


class _CountingFakeConn:
    """recv_match çağrı sayısını ve sahte MAVLink paket kuyruğunu izleyen soket."""

    def __init__(self, packets=None):
        self.target_system = 1
        self.target_component = 1
        self.recv_calls = 0
        self._packets = list(packets or [])
        self.messages = {}
        self.mav = SimpleNamespace(
            set_position_target_local_ned_send=lambda *a, **k: None,
            command_long_send=lambda *a, **k: None,
            param_set_send=lambda *a, **k: None,
            request_data_stream_send=lambda *a, **k: None,
        )

    def recv_match(self, type=None, blocking=False, timeout=None):
        self.recv_calls += 1
        if self._packets:
            pkt = self._packets.pop(0)
            self.messages[pkt.get_type()] = pkt
            return pkt
        return None


def _make_pkt(mtype: str, **fields):
    ns = SimpleNamespace(**fields)
    ns.get_type = lambda: mtype
    return ns


class GazeboSitlSpecialModeTests(unittest.TestCase):
    def test_01_real_flight_defaults_untouched(self) -> None:
        sys_real = GokayAutonomySystem(
            simulation_mode=False,
            enable_sql_logger=False,
            verbose_terminal=False,
        )
        try:
            self.assertFalse(sys_real.gazebo_sitl_mode)
            self.assertTrue(sys_real.pixhawk.auto_poll_telemetry)
            self.assertEqual(sys_real.mission_fsm.current_phase, MissionPhase.TAKEOFF)
            self.assertEqual(sys_real.arbiter.mission_phase, MissionPhase.TAKEOFF)
            self.assertAlmostEqual(sys_real.fault_monitor.battery_warn_voltage_v, BATTERY_WARN_VOLTAGE_V)
            self.assertAlmostEqual(
                sys_real.fault_monitor.battery_critical_voltage_v,
                BATTERY_CRITICAL_VOLTAGE_V,
            )
            self.assertAlmostEqual(sys_real.watchdog.timeout_ms, WATCHDOG_TIMEOUT_MS)
        finally:
            sys_real.stop()

    def test_02_single_socket_read_eliminates_double_poll_and_keeps_link_guard(self) -> None:
        system = GokayAutonomySystem(
            simulation_mode=False,
            enable_sql_logger=False,
            verbose_terminal=False,
            gazebo_sitl_mode=True,
        )
        sync = SitlFsmSynchronizer()
        sync.configure_system(system, target_alt_m=10.0)
        try:
            fake_conn = _CountingFakeConn(
                packets=[
                    _make_pkt(
                        "HEARTBEAT",
                        type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
                        base_mode=mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                    ),
                    _make_pkt("LOCAL_POSITION_NED", x=3.0, y=-2.0, z=-5.0, vx=0.5, vy=0.0, vz=0.0),
                    _make_pkt("ATTITUDE", roll=0.02, pitch=-0.01, yaw=0.1),
                    _make_pkt("SYS_STATUS", voltage_battery=12600, current_battery=-1, battery_remaining=-1),
                ]
            )
            system.pixhawk._mav_conn = fake_conn
            system.pixhawk._is_connected = True
            t0 = now_ms()
            system.watchdog.feed(t0)
            system.pixhawk.simulate_heartbeat_received(t0)

            self.assertFalse(system.pixhawk.auto_poll_telemetry)
            # step_once ve check_link_health tek basina soketten okuma yapmamali
            system.step_once(t0 + 40.0)
            system.pixhawk.check_link_health(t0 + 50.0)
            self.assertEqual(fake_conn.recv_calls, 0)

            # Yalnizca SitlFsmSynchronizer soketi okumali
            snap = sync.ingest_sitl_telemetry(
                system,
                fake_conn,
                t0 + 60.0,
                home_lat=-35.363261,
                home_lon=149.165230,
                prev=SitlTelemetrySnapshot(),
            )
            self.assertGreater(fake_conn.recv_calls, 0)
            self.assertEqual(snap.packets_read, 4)
            self.assertTrue(snap.drone_is_armed)
            self.assertAlmostEqual(snap.current_alt, 5.0, places=2)
            self.assertAlmostEqual(snap.battery_v, 50.4, places=1)
            self.assertAlmostEqual(system.pixhawk.heartbeat_timeout_ms, 4000.0, places=1)

            # 0.7x Gazebo gercek zamanli yukte 1400ms gecikmeli HEARTBEAT baglantiyi koparmamali
            t_jitter = t0 + 1400.0
            system.watchdog.feed(t_jitter)
            system.publish_sync_snapshot(t_jitter)
            cmd_ok = system.arbiter.evaluate_now(t_jitter + 20.0)
            self.assertTrue(system.pixhawk.is_connected)
            self.assertNotEqual(cmd_ok.dominant_source, "SUPERVISOR_MAVLINK_GUARD")

            # Gercek MAVLink baglanti kopmasi (>4000ms heartbeat timeout + >=1500ms RTL) korunmali
            t_lost = t0 + 4600.0
            system.publish_sync_snapshot(t_lost)
            t_rtl = t_lost + 1700.0
            system.watchdog.feed(t_rtl)
            cmd = system.arbiter.evaluate_now(t_rtl)
            self.assertEqual(cmd.dominant_source, "SUPERVISOR_MAVLINK_GUARD")
            self.assertEqual(cmd.mission_phase, MissionPhase.RTL.value)
        finally:
            system.stop()

    def test_03_sitl_battery_mount_adapter_and_real_fault_monitor(self) -> None:
        adapter = SitlBatteryMountAdapter()
        v_3s, _, pct_3s, _ = adapter.translate_sys_status(12600, -1, -1, throttle_pct=50.0, is_armed=True)
        self.assertAlmostEqual(v_3s, 50.4, places=1)
        self.assertEqual(pct_3s, 100.0)

        v_12s, _, pct_12s, _ = adapter.translate_sys_status(48800, 7200, 92)
        self.assertAlmostEqual(v_12s, 48.8, places=1)
        self.assertEqual(pct_12s, 92.0)

        system = GokayAutonomySystem(
            simulation_mode=True,
            enable_sql_logger=False,
            verbose_terminal=False,
            gazebo_sitl_mode=True,
        )
        sync = SitlFsmSynchronizer()
        sync.configure_system(system, target_alt_m=10.0)
        try:
            t0 = now_ms()
            # 1) Standart SITL 12.6V (3S) -> 50.4V (12S montaj): FaultMonitor NOMINAL kalmali
            conn_ok = _CountingFakeConn(
                packets=[
                    _make_pkt("HEARTBEAT", type=mavutil.mavlink.MAV_TYPE_QUADROTOR, base_mode=mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
                    _make_pkt("SYS_STATUS", voltage_battery=12600, current_battery=7200, battery_remaining=-1),
                ]
            )
            system.pixhawk._mav_conn = conn_ok
            system.pixhawk._is_connected = True
            snap = sync.ingest_sitl_telemetry(
                system, conn_ok, t0, home_lat=-35.363261, home_lon=149.165230, prev=SitlTelemetrySnapshot()
            )
            system.battery.publish_once(t0)
            self.assertAlmostEqual(snap.battery_v, 50.4, places=1)
            self.assertEqual(system.fault_monitor.battery_state, "NOMINAL")

            # 2) 3S dusuk voltaj 10.7V -> 42.8V (<= 43.2V): gercek FaultMonitor WARNING / RTL vermeli
            conn_warn = _CountingFakeConn(
                packets=[_make_pkt("SYS_STATUS", voltage_battery=10700, current_battery=7200, battery_remaining=25)]
            )
            system.pixhawk._mav_conn = conn_warn
            snap = sync.ingest_sitl_telemetry(
                system, conn_warn, t0 + 100.0, home_lat=-35.363261, home_lon=149.165230, prev=snap
            )
            system.battery.publish_once(t0 + 100.0)
            self.assertAlmostEqual(snap.battery_v, 42.8, places=1)
            self.assertEqual(system.fault_monitor.battery_state, "WARNING")

            # 3) 3S kritik voltaj 10.2V -> 40.8V (<= 41.4V): gercek FaultMonitor CRITICAL vermeli
            conn_crit = _CountingFakeConn(
                packets=[_make_pkt("SYS_STATUS", voltage_battery=10200, current_battery=7200, battery_remaining=12)]
            )
            system.pixhawk._mav_conn = conn_crit
            snap = sync.ingest_sitl_telemetry(
                system, conn_crit, t0 + 200.0, home_lat=-35.363261, home_lon=149.165230, prev=snap
            )
            system.battery.publish_once(t0 + 200.0)
            self.assertAlmostEqual(snap.battery_v, 40.8, places=1)
            self.assertEqual(system.fault_monitor.battery_state, "CRITICAL")
        finally:
            system.stop()

    def test_04_sitl_fsm_sync_menu_idle_takeoff_alt_and_second_mission(self) -> None:
        system = GokayAutonomySystem(
            simulation_mode=True,
            enable_sql_logger=False,
            verbose_terminal=False,
            gazebo_sitl_mode=True,
        )
        sync = SitlFsmSynchronizer()
        sync.configure_system(system, target_alt_m=10.0)
        try:
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)
            self.assertAlmostEqual(system.mission_fsm.takeoff_min_alt_m, 8.5, places=2)

            t0 = now_ms()
            system.gps.set_simulated_position_ned(0.0, 0.0, 0.0)
            system.radar.set_simulated_radar(0.0, 0.0)
            system.motors.set_simulated_telemetry(throttle_pct=0.0)

            # 40 saniye menude bekleme sirasinda EMERGENCY_HOLD olmamali (IDLE kalmali)
            for dt_ms in (5000.0, 20000.0, 35000.0, 40000.0):
                ts = t0 + dt_ms
                system.watchdog.feed(ts)
                system.pixhawk.simulate_heartbeat_received(ts)
                system.publish_sync_snapshot(ts)
                sync.keep_manual_session_alive(
                    system,
                    is_manual_mode=True,
                    current_alt_m=0.0,
                    waiting_for_menu=True,
                    ts_ms=ts,
                )
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)

            # Takeoff 10m -> 3.0m'de erken CRUISE gecisi olmamali, 8.6m'de olmali
            ts = t0 + 41000.0
            sync.sync_phase(system, MissionPhase.TAKEOFF, "TEST_TAKEOFF", ts)
            system.gps.set_simulated_position_ned(0.0, 0.0, -3.0)
            system.radar.set_simulated_radar(3.0, 1.0)
            system.watchdog.feed(ts + 50.0)
            system.pixhawk.simulate_heartbeat_received(ts + 50.0)
            system.publish_sync_snapshot(ts + 50.0)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)

            system.gps.set_simulated_position_ned(0.0, 0.0, -8.6)
            system.radar.set_simulated_radar(8.6, 0.5)
            system.watchdog.feed(ts + 150.0)
            system.pixhawk.simulate_heartbeat_received(ts + 150.0)
            system.publish_sync_snapshot(ts + 150.0)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.CRUISE_TO_TARGET)

            # 1. gorev tamamlanir -> COMPLETED -> menuye IDLE donusu -> 2. gorev TAKEOFF
            sync.sync_phase(system, MissionPhase.COMPLETED, "TEST_DONE", ts + 300.0)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.COMPLETED)
            sync.sync_phase(system, MissionPhase.IDLE, "SITL_MISSION_COMPLETE_MENU", ts + 350.0)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)
            sync.sync_phase(system, MissionPhase.TAKEOFF, "SITL_MISSION_2_TAKEOFF", ts + 400.0)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)

            # Gercek EMERGENCY_HOLD force_from_emergency=False iken ezilmemeli
            sync.sync_phase(system, MissionPhase.EMERGENCY_HOLD, "REAL_FAULT", ts + 450.0)
            changed = sync.sync_phase(system, MissionPhase.CRUISE_TO_TARGET, "TRY_OVERRIDE", ts + 500.0)
            self.assertFalse(changed)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.EMERGENCY_HOLD)
        finally:
            system.stop()

    def test_05_sistemi_baslat_bat_has_utf8_and_gazebo_sitl_mode(self) -> None:
        bat_path = Path(__file__).resolve().parent.parent / "scripts" / "SISTEMI_BASLAT.bat"
        text = bat_path.read_text(encoding="utf-8")
        self.assertIn("chcp 65001", text)
        self.assertIn("PYTHONUTF8=1", text)
        self.assertIn("--mode gazebo-sitl", text)

    def test_06_sitl_boot_gps_warmup_manual_liftoff_and_emergency_recovery(self) -> None:
        system = GokayAutonomySystem(
            simulation_mode=False,
            enable_sql_logger=False,
            verbose_terminal=False,
            gazebo_sitl_mode=True,
        )
        sync = SitlFsmSynchronizer()
        sync.configure_system(system, target_alt_m=10.0)
        try:
            t0 = now_ms()
            system.watchdog.feed(t0)
            system.pixhawk.simulate_heartbeat_received(t0)

            # 1) Pistte ilk acilista GPS_RAW_INT(fix_type=0) isinma sinyali EMERGENCY_HOLD vermemeli
            conn_boot = _CountingFakeConn(
                packets=[
                    _make_pkt("HEARTBEAT", type=mavutil.mavlink.MAV_TYPE_QUADROTOR, base_mode=0),
                    _make_pkt("GPS_RAW_INT", fix_type=0, eph=9999),
                    _make_pkt("LOCAL_POSITION_NED", x=0.0, y=0.0, z=-0.19, vx=0.0, vy=0.0, vz=0.0),
                ]
            )
            system.pixhawk._mav_conn = conn_boot
            system.pixhawk._is_connected = True
            snap = sync.ingest_sitl_telemetry(
                system, conn_boot, t0 + 100.0, home_lat=-35.363261, home_lon=149.165230, prev=SitlTelemetrySnapshot()
            )
            system.publish_sync_snapshot(t0 + 100.0)
            self.assertFalse(system.fault_monitor.gps_fault_active)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)

            # 2) GPS 3D Fix kilitlendikten SONRA fix=0 gelirse gercek GPS_FIX_LOST -> EMERGENCY_HOLD olmali
            conn_lock = _CountingFakeConn(
                packets=[
                    _make_pkt("GPS_RAW_INT", fix_type=3, eph=95),
                    _make_pkt("LOCAL_POSITION_NED", x=0.0, y=0.0, z=-0.19, vx=0.0, vy=0.0, vz=0.0),
                ]
            )
            system.pixhawk._mav_conn = conn_lock
            snap = sync.ingest_sitl_telemetry(
                system, conn_lock, t0 + 200.0, home_lat=-35.363261, home_lon=149.165230, prev=snap
            )
            conn_drop = _CountingFakeConn(
                packets=[
                    _make_pkt("GPS_RAW_INT", fix_type=0, eph=9999),
                    _make_pkt("LOCAL_POSITION_NED", x=0.0, y=0.0, z=-0.19, vx=0.0, vy=0.0, vz=0.0),
                ]
            )
            system.pixhawk._mav_conn = conn_drop
            snap = sync.ingest_sitl_telemetry(
                system, conn_drop, t0 + 300.0, home_lat=-35.363261, home_lon=149.165230, prev=snap
            )
            system.watchdog.feed(t0 + 300.0)
            system.publish_sync_snapshot(t0 + 300.0)
            self.assertTrue(system.fault_monitor.gps_fault_active)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.EMERGENCY_HOLD)

            # 3) GPS sinyali geri donunce keep_manual_session_alive IDLE kurtarmasi yapmali
            #    ve sonraki paketlerde EMERGENCY_HOLD ping-pong dongusu OLMAMALI
            conn_rec = _CountingFakeConn(
                packets=[
                    _make_pkt("GPS_RAW_INT", fix_type=3, eph=90),
                    _make_pkt("LOCAL_POSITION_NED", x=0.0, y=0.0, z=-0.19, vx=0.0, vy=0.0, vz=0.0),
                ]
            )
            system.pixhawk._mav_conn = conn_rec
            snap = sync.ingest_sitl_telemetry(
                system, conn_rec, t0 + 400.0, home_lat=-35.363261, home_lon=149.165230, prev=snap
            )
            system.watchdog.feed(t0 + 400.0)
            system.pixhawk.simulate_heartbeat_received(t0 + 400.0)
            system.publish_sync_snapshot(t0 + 400.0)
            sync.keep_manual_session_alive(
                system, is_manual_mode=True, current_alt_m=0.19, waiting_for_menu=False, ts_ms=t0 + 400.0
            )
            self.assertFalse(system.fault_monitor.gps_fault_active)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)
            self.assertEqual(system.arbiter.last_command.mission_phase, "IDLE")

            for step in range(1, 4):
                ts_step = t0 + 400.0 + step * 30.0
                system.watchdog.feed(ts_step)
                system.pixhawk.simulate_heartbeat_received(ts_step)
                system.publish_sync_snapshot(ts_step)
                sync.keep_manual_session_alive(
                    system, is_manual_mode=True, current_alt_m=0.19, waiting_for_menu=False, ts_ms=ts_step
                )
                self.assertEqual(system.mission_fsm.current_phase, MissionPhase.IDLE)
                self.assertEqual(system.arbiter.last_command.mission_phase, "IDLE")

            # 4) Manuel gazla kalkis (TAKEOFF) basladiginda yerde alt<0.45m iken IDLE'a ezilmemeli
            #    ve ardisik paketlerde TAKEOFF olarak kalmali
            sync.sync_phase(system, MissionPhase.TAKEOFF, "AIK_MANUAL_LIFTOFF", t0 + 500.0)
            for step in range(1, 4):
                ts_step = t0 + 500.0 + step * 30.0
                system.watchdog.feed(ts_step)
                system.pixhawk.simulate_heartbeat_received(ts_step)
                system.publish_sync_snapshot(ts_step)
                sync.keep_manual_session_alive(
                    system, is_manual_mode=True, current_alt_m=0.19, waiting_for_menu=False, ts_ms=ts_step
                )
                self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)
                self.assertEqual(system.arbiter.last_command.mission_phase, "TAKEOFF")

            # 5) AiKameraMavlinkUdpBridge._set_mission_phase dogrudan acil durumdan temiz kalkis kurtarmasi yapmali
            from mavlink.gcs_gateway import AiKameraMavlinkUdpBridge

            bridge = AiKameraMavlinkUdpBridge(system=system)
            ts_real = now_ms()
            system.watchdog.feed(ts_real)
            system.pixhawk.simulate_heartbeat_received(ts_real)
            sync.sync_phase(system, MissionPhase.EMERGENCY_HOLD, "TRANSIENT_HOLD", ts_real)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.EMERGENCY_HOLD)
            bridge._set_mission_phase(MissionPhase.TAKEOFF, "AIK_MANUAL_LIFTOFF")
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)
            self.assertEqual(system.arbiter.last_command.mission_phase, "TAKEOFF")
            ts_after = now_ms() + 20.0
            system.watchdog.feed(ts_after)
            system.pixhawk.simulate_heartbeat_received(ts_after)
            system.publish_sync_snapshot(ts_after)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)
        finally:
            system.stop()

    def test_07_mavp2p_manual_control_takeoff_and_guided_recovery(self) -> None:
        from mavlink.gcs_gateway import AiKameraMavlinkUdpBridge

        def _compute_mav2_crc(buf: bytes, start: int, length: int, crc_extra: int) -> int:
            crc = 0xFFFF
            for idx in range(start, start + length):
                tmp = (buf[idx] ^ (crc & 0xFF)) & 0xFF
                tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
                crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
            tmp_e = (crc_extra ^ (crc & 0xFF)) & 0xFF
            tmp_e = (tmp_e ^ ((tmp_e << 4) & 0xFF)) & 0xFF
            return ((crc >> 8) ^ (tmp_e << 8) ^ (tmp_e << 3) ^ (tmp_e >> 4)) & 0xFFFF

        def _wrap_mav2(msg_id: int, payload: bytes, crc_extra: int, *, truncate: bool = False, seq: int = 0) -> bytes:
            p = payload.rstrip(b"\x00") if truncate else payload
            if not p:
                p = b"\x00"
            plen = len(p)
            pkt = bytearray(10 + plen + 2)
            pkt[0] = 0xFD
            pkt[1] = plen
            pkt[4] = seq & 0xFF
            pkt[5] = 255
            pkt[6] = 190
            pkt[7] = msg_id & 0xFF
            pkt[8] = (msg_id >> 8) & 0xFF
            pkt[9] = (msg_id >> 16) & 0xFF
            pkt[10 : 10 + plen] = p
            crc = _compute_mav2_crc(pkt, 1, 9 + plen, crc_extra)
            pkt[10 + plen] = crc & 0xFF
            pkt[10 + plen + 1] = (crc >> 8) & 0xFF
            return bytes(pkt)

        def _parse_wire(parser, raw: bytes):
            out = None
            for b in raw:
                m = parser.parse_char(bytes([b]))
                if m is not None:
                    out = m
            return out

        system = GokayAutonomySystem(
            simulation_mode=False,
            enable_sql_logger=False,
            verbose_terminal=False,
            gazebo_sitl_mode=True,
        )
        sync = SitlFsmSynchronizer()
        sync.configure_system(system, target_alt_m=10.0)

        sent_vel = []
        sent_cmds = []
        sent_modes = []
        fake_conn = SimpleNamespace(
            target_system=1,
            target_component=1,
            messages={},
            mode_mapping=lambda: {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9},
            set_mode=lambda m: sent_modes.append(m),
            recv_match=lambda type=None, blocking=False, timeout=None: None,
            mav=SimpleNamespace(
                set_position_target_local_ned_send=lambda *a, **k: sent_vel.append((a[8], a[9], a[10], a[15])),
                command_long_send=lambda *a, **k: sent_cmds.append((a[2], a[4], a[5], a[10])),
                param_set_send=lambda *a, **k: None,
                request_data_stream_send=lambda *a, **k: None,
            ),
        )
        system.pixhawk._mav_conn = fake_conn
        system.pixhawk._is_connected = True

        bridge = AiKameraMavlinkUdpBridge(system=system)
        bridge.set_operating_mode("MANUAL")

        try:
            t0 = now_ms()
            system.watchdog.feed(t0)
            system.pixhawk.simulate_heartbeat_received(t0)
            system.gps.set_simulated_position_ned(0.0, 0.0, 0.0)
            system.radar.set_simulated_radar(0.0, 0.0)
            system.motors.set_simulated_telemetry(throttle_pct=15.0)

            # 1) IDLE ve COMPLETED fazlarinda PixhawkBridge SET_POSITION_TARGET_LOCAL_NED basmamali
            sent_vel.clear()
            system.publish_sync_snapshot(t0 + 20.0)
            self.assertEqual(sent_vel, [])

            sync.sync_phase(system, MissionPhase.COMPLETED, "TEST_DONE", t0 + 30.0)
            system.publish_sync_snapshot(t0 + 40.0)
            self.assertEqual(sent_vel, [])
            sync.sync_phase(system, MissionPhase.IDLE, "TEST_RESET_IDLE", t0 + 50.0)

            # 2) GokayNavControl / mavp2p sifir-kirpmali wire paketleri: DO_SET_MODE(4) + NAV_TAKEOFF(10)
            parser = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
            parser.robust_parsing = True

            pkt_guided = _wrap_mav2(
                76, struct.pack("<fffffffHBBB", 1.0, 4.0, 0, 0, 0, 0, 0, 176, 1, 1, 0), 152, truncate=True, seq=1
            )
            pkt_takeoff = _wrap_mav2(
                76, struct.pack("<fffffffHBBB", 0, 0, 0, 0, 0, 0, 10.0, 22, 1, 1, 0), 152, truncate=True, seq=2
            )
            msg_guided = _parse_wire(parser, pkt_guided)
            msg_takeoff = _parse_wire(parser, pkt_takeoff)
            self.assertIsNotNone(msg_guided)
            self.assertIsNotNone(msg_takeoff)

            sent_modes.clear()
            sent_cmds.clear()
            bridge._handle_incoming_mavlink(msg_guided)
            self.assertFalse(bridge.pilot_hover_locked)
            self.assertIn(4, sent_modes)

            bridge._handle_incoming_mavlink(msg_takeoff)
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)
            self.assertGreater(bridge.last_gcs_command_time, 0.0)
            self.assertTrue(any(c[0] == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF and c[3] == 10.0 for c in sent_cmds))

            # waiting_for_menu=True olsa bile TAKEOFF fazi IDLE'a ezilmemeli
            sync.keep_manual_session_alive(
                system, is_manual_mode=True, current_alt_m=0.0, waiting_for_menu=True, ts_ms=t0 + 60.0
            )
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)

            # 3) Kalkis sirasinda gelen MANUAL_CONTROL cruise_alt_agl_m'yi 5.0'a ezmemeli
            pkt_mc_idle = _wrap_mav2(69, struct.pack("<hhhhHB", 600, 0, 500, 0, 1, 1), 243, seq=3)
            bridge._handle_incoming_mavlink(_parse_wire(parser, pkt_mc_idle))
            self.assertAlmostEqual(system.nav_algo.cruise_alt_agl_m, 10.0, places=2)

            # 4) Havadayken CRUISE_TO_TARGET fazinda MANUAL_CONTROL hiz komutlari iletilmeli
            bridge.alt_m = 2.0
            system.gps.set_simulated_position_ned(0.0, 0.0, -2.0)
            system.radar.set_simulated_radar(2.0, 0.0)
            system.motors.set_simulated_telemetry(throttle_pct=70.0)
            sent_vel.clear()
            bridge._handle_incoming_mavlink(_parse_wire(parser, pkt_mc_idle))
            self.assertEqual(system.mission_fsm.current_phase, MissionPhase.CRUISE_TO_TARGET)
            system.publish_sync_snapshot(t0 + 250.0)
            self.assertTrue(any(abs(v[0] - 4.5) < 0.01 for v in sent_vel))

            # DO_SET_MODE(1, 5) LOITER kilidini acmali
            pkt_loiter = _wrap_mav2(
                76, struct.pack("<fffffffHBBB", 1.0, 5.0, 0, 0, 0, 0, 0, 176, 1, 1, 0), 152, truncate=True, seq=4
            )
            bridge._handle_incoming_mavlink(_parse_wire(parser, pkt_loiter))
            self.assertTrue(bridge.pilot_hover_locked)

            # 5) Yerdeyken MANUAL_CONTROL(z=580, buttons=16) ve (z=750, buttons=16) TAKEOFF tetiklemeli
            for thr_val, seq_no in ((580, 5), (750, 6)):
                sync.sync_phase(system, MissionPhase.IDLE, f"TEST_GROUND_{thr_val}", t0 + 150.0 + seq_no)
                bridge.alt_m = 0.0
                bridge._last_ground_liftoff_time = 0.0
                sent_cmds.clear()
                pkt_thr = _wrap_mav2(69, struct.pack("<hhhhHB", 0, 0, thr_val, 0, 16, 1), 243, seq=seq_no)
                bridge._handle_incoming_mavlink(_parse_wire(parser, pkt_thr))
                self.assertEqual(system.mission_fsm.current_phase, MissionPhase.TAKEOFF)
                self.assertTrue(any(c[0] == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF for c in sent_cmds))

            # 6) EMERGENCY_HOLD kurtarmasi ardindan GUIDED moda geri donmeli
            sent_modes.clear()
            sync.sync_phase(system, MissionPhase.EMERGENCY_HOLD, "TEST_HOLD", t0 + 200.0)
            sync.sync_phase(
                system, MissionPhase.IDLE, "TEST_RECOVER", t0 + 220.0, force_from_emergency=True
            )
            self.assertIn(4, sent_modes)

            sent_modes.clear()
            sync.sync_phase(system, MissionPhase.EMERGENCY_HOLD, "TEST_HOLD_2", t0 + 240.0)
            bridge._set_mission_phase(MissionPhase.TAKEOFF, "BRIDGE_RECOVER")
            self.assertIn(4, sent_modes)

            # 7) _broadcast_telemetry() MAVLink 2.0 GLOBAL_POSITION_INT ve VFR_HUD paketlerini uretmeli
            sent_pkts = []
            bridge.sock = SimpleNamespace(sendto=lambda pkt, addr: sent_pkts.append(pkt))
            bridge.remote_clients = [("127.0.0.1", 14550)]
            bridge.yaw_deg = 5.0
            bridge.climb_mps = 0.0
            bridge.throttle_pct = 45
            bridge._broadcast_telemetry(parser)
            gpi_pkts = [p for p in sent_pkts if (p[7] | (p[8] << 8) | (p[9] << 16)) == 33]
            hud_pkts = [p for p in sent_pkts if (p[7] | (p[8] << 8) | (p[9] << 16)) == 74]
            self.assertEqual(len(gpi_pkts), 1)
            self.assertGreaterEqual(gpi_pkts[0][1], 28)
            self.assertEqual(len(hud_pkts), 1)
            self.assertGreaterEqual(hud_pkts[0][1], 19)
            hud_parsed = _parse_wire(parser, hud_pkts[0])
            self.assertIsNotNone(hud_parsed)
            self.assertEqual(hud_parsed.heading, 5)
            self.assertEqual(hud_parsed.throttle, 45)

            sent_pkts.clear()
            bridge.yaw_deg = 0.0
            bridge.climb_mps = 0.0
            bridge.throttle_pct = 0
            bridge._broadcast_telemetry(parser)
            gpi_pkts = [p for p in sent_pkts if (p[7] | (p[8] << 8) | (p[9] << 16)) == 33]
            self.assertEqual(len(gpi_pkts), 1)
            gpi_parsed = _parse_wire(parser, gpi_pkts[0])
            self.assertIsNotNone(gpi_parsed)
            self.assertEqual(gpi_parsed.hdg, 0)
        finally:
            bridge.sock = None
            system.stop()

    def test_08_gazebo_multiprocess_zeromq_e2e(self) -> None:
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        base_port = _find_free_port_block(start=6100, width=25)
        parent_zbus = ZmqBus(base_port=base_port, namespace="test_gz_mp", deliver_local=False)
        parent_zbus.ensure_publisher(Topics.MISSION_CONTROL)
        sitl_msgs = []
        fc_msgs = []
        parent_zbus.subscribe(Topics.SITL_TELEMETRY, lambda m: isinstance(m, dict) and sitl_msgs.append(m))
        parent_zbus.subscribe(Topics.FLIGHT_CORE_STATUS, lambda m: isinstance(m, dict) and fc_msgs.append(m))

        with tempfile.TemporaryDirectory() as tmpdir:
            orch = MultiprocessOrchestrator(
                simulation_mode=False,
                gazebo_sitl_mode=True,
                connection_string=fw.bridge_conn_str,
                db_filename="test_gz_mp.db",
                log_dir=Path(tmpdir),
                base_port=base_port,
                namespace="test_gz_mp",
                enable_rtsp=False,
                enable_gcs_udp=False,
                watchdog_timeout_ms=200.0,
                mavlink_cmd_timeout_ms=350.0,
                startup_grace_ms=1500.0,
                pixhawk_hb_timeout_ms=4000.0,
            )
            orch.start(ready_timeout_sec=12.0)
            try:
                ready_ok = False
                dl = time.monotonic() + 10.0
                while time.monotonic() < dl:
                    parent_zbus.poll(timeout_ms=0)
                    if any(m.get("stage") == "READY" for m in sitl_msgs):
                        ready_ok = True
                        break
                    time.sleep(0.05)
                self.assertTrue(ready_ok, f"SITL READY alinamadi: {sitl_msgs[-3:]}")
                time.sleep(0.15)

                wps = [(12.0, 0.0, -10.0), (0.0, 0.0, -10.0)]
                items = generate_random_items(wps, home_ned_m=(0.0, 0.0))
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {
                        "type": "START_AUTONOMOUS",
                        "home_ned_m": [0.0, 0.0],
                        "waypoints": [list(w) for w in wps],
                        "target_alt_m": 10.0,
                        "items": [it.to_dict() for it in items],
                    },
                )
                end_t = time.monotonic() + 1.8
                while time.monotonic() < end_t:
                    parent_zbus.poll(timeout_ms=0)
                    orch.poll_health_and_resources()
                    time.sleep(0.04)
            finally:
                reports = orch.stop(timeout_sec=4.0)
                parent_zbus.close()
                fw.stop()

        self.assertEqual(orch.crashed_processes, [])
        fc = reports.get("flight_core_proc", {})
        mv = reports.get("mavlink_proc", {})
        wd = reports.get("watchdog_proc", {})
        gl = reports.get("gcs_logger_proc", {})
        self.assertGreaterEqual(fc.get("tick_count", 0), 5)
        self.assertGreaterEqual(mv.get("cmd_rx_count", 0), 1)
        self.assertEqual(wd.get("trip_count", -1), 0)
        self.assertGreaterEqual(gl.get("logged_count", 0), 5)
        self.assertTrue(len(fc_msgs) >= 1)

    def test_09_multiprocess_autonomous_no_pilot_hijack_and_nav_no_boundary_stall(self) -> None:
        # 1) Cok surecli ZeroMQ + GCS UDP koprusu etkinken menu -> otonom -> menu gecislerinde
        #    PILOT ele gecirmesi ve sahte TAKEOFF sicramasi olmamali.
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        base_port = _find_free_port_block(start=6180, width=25)
        parent_zbus = ZmqBus(base_port=base_port, namespace="test_gz_mp9", deliver_local=False)
        parent_zbus.ensure_publisher(Topics.MISSION_CONTROL)
        sitl_msgs = []
        fc_msgs = []
        parent_zbus.subscribe(Topics.SITL_TELEMETRY, lambda m: isinstance(m, dict) and sitl_msgs.append(m))
        parent_zbus.subscribe(Topics.FLIGHT_CORE_STATUS, lambda m: isinstance(m, dict) and fc_msgs.append(m))

        with tempfile.TemporaryDirectory() as tmpdir:
            db_path = Path(tmpdir) / "test_gz_mp9.db"
            orch = MultiprocessOrchestrator(
                simulation_mode=False,
                gazebo_sitl_mode=True,
                connection_string=fw.bridge_conn_str,
                db_filename="test_gz_mp9.db",
                log_dir=Path(tmpdir),
                base_port=base_port,
                namespace="test_gz_mp9",
                enable_rtsp=False,
                enable_gcs_udp=True,
                watchdog_timeout_ms=200.0,
                mavlink_cmd_timeout_ms=350.0,
                startup_grace_ms=1500.0,
                pixhawk_hb_timeout_ms=4000.0,
            )
            orch.start(ready_timeout_sec=12.0)
            try:
                ready_ok = False
                dl = time.monotonic() + 10.0
                while time.monotonic() < dl:
                    parent_zbus.poll(timeout_ms=0)
                    if any(m.get("stage") == "READY" for m in sitl_msgs):
                        ready_ok = True
                        break
                    time.sleep(0.04)
                self.assertTrue(ready_ok, f"SITL READY alinamadi: {sitl_msgs[-3:]}")

                # Menude MANUAL modda telemetry update'lerinin gcs_gw -> GCS_PILOT_CMD uzerinden akmasini bekle
                standby_end = time.monotonic() + 0.45
                while time.monotonic() < standby_end:
                    parent_zbus.poll(timeout_ms=0)
                    time.sleep(0.03)

                wps = [(25.0, 0.0, -10.0), (0.0, 0.0, -10.0)]
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {
                        "type": "START_AUTONOMOUS",
                        "home_ned_m": [0.0, 0.0],
                        "waypoints": [list(w) for w in wps],
                        "target_alt_m": 10.0,
                        "items": [],
                    },
                )
                auto_end = time.monotonic() + 1.5
                while time.monotonic() < auto_end:
                    parent_zbus.poll(timeout_ms=0)
                    orch.poll_health_and_resources()
                    time.sleep(0.04)

                # Otonom tamamlanip menuye donus simule edildiginde IDLE -> TAKEOFF sicramasi olmamali
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {"type": "MAVLINK_ACTION", "action": "DISARM", "force": True, "manual_disarmed": True},
                )
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {
                        "type": "SET_PHASE",
                        "phase": MissionPhase.IDLE.value,
                        "reason": "SITL_MISSION_COMPLETE_MENU",
                        "waiting_for_menu": True,
                        "manual_disarmed": True,
                        "force": True,
                    },
                )
                menu_end = time.monotonic() + 0.40
                while time.monotonic() < menu_end:
                    parent_zbus.poll(timeout_ms=0)
                    time.sleep(0.03)
            finally:
                orch.stop(timeout_sec=4.0)
                parent_zbus.close()
                fw.stop()

            self.assertEqual(orch.crashed_processes, [])
            self.assertTrue(len(fc_msgs) >= 1)
            self.assertEqual(fc_msgs[-1].get("mission_phase"), "IDLE")

            conn = sqlite3.connect(str(db_path))
            try:
                cur = conn.cursor()
                start_row = cur.execute(
                    "SELECT timestamp_ms FROM safety_events WHERE event_code='HOME_GPS_LATCHED' ORDER BY id LIMIT 1"
                ).fetchone()
                self.assertIsNotNone(start_row, "HOME_GPS_LATCHED baslangic olayi loglanmadi.")
                start_auto_ts = float(start_row[0])

                pre_auto_pilot_cnt = cur.execute(
                    "SELECT COUNT(*) FROM final_commands WHERE timestamp_ms < ? AND dominant_source='PILOT'",
                    (start_auto_ts,),
                ).fetchone()[0]
                auto_nav_rows = cur.execute(
                    "SELECT vx_mps FROM final_commands WHERE timestamp_ms > ? AND mission_phase IN ('TAKEOFF', 'CRUISE_TO_TARGET') AND dominant_source='AUTONOMOUS_NAV'",
                    (start_auto_ts + 25.0,),
                ).fetchall()
                auto_pilot_cnt = cur.execute(
                    "SELECT COUNT(*) FROM final_commands WHERE timestamp_ms > ? AND mission_phase IN ('TAKEOFF', 'CRUISE_TO_TARGET') AND dominant_source='PILOT'",
                    (start_auto_ts + 25.0,),
                ).fetchone()[0]
            finally:
                conn.close()

            self.assertGreaterEqual(pre_auto_pilot_cnt, 1, "Menu standby sirasinda gcs_gw PILOT yayini test edilemedi.")
            self.assertGreaterEqual(len(auto_nav_rows), 5)
            self.assertEqual(auto_pilot_cnt, 0, f"Otonom ucus sirasinda {auto_pilot_cnt} adet sahte PILOT komutu olustu!")
            avg_vx = sum(float(r[0]) for r in auto_nav_rows) / len(auto_nav_rows)
            self.assertGreaterEqual(avg_vx, 2.0)

        # 2) AutonomousNavSubscriber 5.0m-5.3m engel sinirinda kilitlenip +/-0.5 salinimi yapmamali
        bus = PubSubBus()
        nav = AutonomousNavSubscriber(bus, target_ned_m=(20.0, 0.0, -10.0), enabled=True)

        def _make_bundle(ts_ms: float, obs_vec: tuple, obs_dist: float) -> SyncedSensorBundle:
            return SyncedSensorBundle(
                bundle_id=1,
                sync_timestamp_ms=ts_ms,
                max_time_skew_ms=2.0,
                camera=CameraFrameMsg(timestamp_ms=ts_ms, target_detected=False),
                gps=GpsRtkMsg(timestamp_ms=ts_ms, north_m=0.0, east_m=0.0, down_m=-10.0),
                radar=RadarAltimeterMsg(timestamp_ms=ts_ms, surface_distance_m=10.0),
                motors=MotorPowerStateMsg(timestamp_ms=ts_ms, throttle_pct=55.0, yaw_deg=0.0),
                lidar=LidarScanMsg(timestamp_ms=ts_ms, min_distance_m=obs_dist, obstacle_Vector_frd_m=obs_vec),
                centroid_ned_m=(0.0, 0.0, -10.0),
                centroid_altitude_agl_m=10.0,
                target_offset_from_centroid_m=None,
                obstacle_from_centroid_m=obs_vec,
                obstacle_distance_from_centroid_m=obs_dist,
            )

        out1 = nav.compute_output(_make_bundle(1000.0, (5.12, 0.40, 0.0), math.hypot(5.12, 0.40)))
        out2 = nav.compute_output(_make_bundle(1050.0, (5.24, 0.40, 0.0), math.hypot(5.24, 0.40)))
        self.assertIsNotNone(out1)
        self.assertIsNotNone(out2)
        self.assertLessEqual(out1.vy_mps, -1.5)
        self.assertLessEqual(out2.vy_mps, -1.5)
        self.assertGreaterEqual(out1.vx_mps, 0.0)
        self.assertGreaterEqual(out2.vx_mps, 0.0)

        out_clear = nav.compute_output(_make_bundle(1100.0, (15.0, 15.0, 0.0), math.hypot(15.0, 15.0)))
        self.assertIsNotNone(out_clear)
        self.assertGreaterEqual(out_clear.vx_mps, 2.8)
        self.assertEqual(nav._nav_escape_dir, 0.0)

    def test_10_obstacle_waypoint_keepout_and_merged_module(self) -> None:
        # 1) 20 rastgele rota denemesinde ne statik agaclar ne de hareketli nesneler
        #    hedef waypoint'lerin veya HOME noktasinin engel/kacinma yaricapi icine girmemeli.
        rng_state = random.getstate()
        random.seed(20261204)
        try:
            for trial in range(20):
                wps = []
                for _ in range(3):
                    ang = random.uniform(0.0, 2.0 * math.pi)
                    dist = random.uniform(12.0, 24.0)
                    alt = random.uniform(9.0, 12.0)
                    wps.append((round(dist * math.cos(ang), 2), round(dist * math.sin(ang), 2), -round(alt, 2)))
                wps.append((0.0, 0.0, -10.0))

                items = generate_random_items(wps, home_ned_m=(0.0, 0.0))
                self.assertTrue(len(items) >= 5, f"Trial {trial}: beklenmedik dusuk oge sayisi: {len(items)}")
                self.assertTrue(any(it.category == "TREE" for it in items))
                self.assertTrue(any(it.is_dynamic for it in items))

                check_pts = [(0.0, 0.0)] + [(w[0], w[1]) for w in wps]
                for it in items:
                    for pn, pe in check_pts:
                        cd = math.hypot(it.north_m - pn, it.east_m - pe)
                        sd = cd - it.canopy_radius_m
                        self.assertGreaterEqual(
                            cd, 7.5 - 1e-6, f"Baslangic merkez ihlali ({it.name}): {cd:.2f}m"
                        )
                        self.assertGreaterEqual(
                            sd, 6.0 - 1e-6, f"Baslangic yuzey ihlali ({it.name}): {sd:.2f}m"
                        )

                for _tick in range(120):
                    step_dynamic_items(
                        items,
                        dt_sec=0.05,
                        home_ned_m=(0.0, 0.0),
                        waypoints=wps,
                        allow_disk_sync=False,
                    )
                    for it in items:
                        for pn, pe in check_pts:
                            sd = math.hypot(it.north_m - pn, it.east_m - pe) - it.canopy_radius_m
                            self.assertGreaterEqual(
                                sd, 5.5 - 1e-6, f"Hareketli oge ({it.name}) waypoint korumasini deldi: {sd:.2f}m"
                            )
        finally:
            random.setstate(rng_state)

        # 2) gazebo_forest artik gokay_random_item ile birlestirilmis olmali
        root = Path(__file__).resolve().parent.parent
        self.assertFalse((root / "simulation" / "gazebo_forest.py").exists())
        self.assertFalse((root / "gazebo_forest.py").exists())

        import simulation
        import simulation.gokay_random_item as gri

        for sym in (
            "GokayRandomItem",
            "TreeObstacle",
            "generate_random_items",
            "generate_random_trees",
            "build_forest_sdf_xml",
            "spawn_forest_in_gazebo",
            "compute_nearest_tree_lidar_frd",
        ):
            self.assertTrue(hasattr(gri, sym), f"simulation.gokay_random_item icinde {sym} eksik")
            self.assertTrue(hasattr(simulation, sym), f"simulation paketi icinde {sym} eksik")


if __name__ == "__main__":
    unittest.main(verbosity=2)
