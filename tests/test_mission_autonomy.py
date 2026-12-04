"""
GÖKAY İHA TAKIMI - Görev Seviyesi Otonomi ve Kritik Arıza Testleri (Mission Autonomy Suite)
pytest ve unittest discover ile çalıştırılır.

Kapsanan senaryolar:
  1. Tam FSM yaşam döngüsü (IDLE -> TAKEOFF -> CRUISE -> TARGET_VERIFY -> DESCEND -> RELEASE_IKA -> RTH -> COMPLETED),
     5 ölçülebilir yük bırakma kriteri ve faz zaman aşımı geri dönüşü
  2. GPS kaybı + doğrulanmış kamera hedefinde kontrollü degradasyon (DEGRADED_VISION_ONLY) ve hedef kaybında duruş
  3. LiDAR zayıflamasında hız sınırı ve körleşmede pilot müdahalesi altında acil duruş
  4. Düşük bataryada bırakma izninin engellenmesi ve zorunlu RTL
  5. MAVLink kopmasında güvenli bekleme ve >1.5s kesintide RTL yükseltmesi + yeniden bağlanma
  6. Yük ayrılmadı / servo sıkıştı senaryosunda kilitleme (ikinci deneme kesin yasak)
  7. Pilot komutları dahil Geofence, irtifa tavanı, hız ve eğim sınırları (SafetySupervisor)
  8. Bölünmüş AIKamera alt modülleri ve Windows CP1254 altında `main.py` çökmesiz yürütme
  9. Uçuş sonu "Bu karar neden verildi?" SQLite denetim ve replay doğrulaması
"""

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from config.settings import Topics
from core.clock import now_ms
from core.messages import DecisionAuditMsg, MissionPhase, SafetyEventMsg
from core.pubsub import PubSubBus
from core.time_synchronizer import TimeSynchronizer
from algorithms import (
    AutonomousNavSubscriber,
    CollisionAvoidanceSubscriber,
    PilotCommandSubscriber,
    PrecisionLandingSubscriber,
)
from control import (
    CommandArbiter,
    ControlWatchdog,
    DensityConsensusFilter,
    MissionStateMachine,
    PixhawkBridge,
    SafetyInterlock,
    SafetySupervisor,
    SensorHealthEvaluator,
    SystemFaultMonitor,
)
from sensors import (
    FakeBatteryPdbPublisher,
    FakeCameraPublisher,
    FakeGpsRtkPublisher,
    FakeLidarPublisher,
    FakeMotorPowerPublisher,
    FakeRadarAltimeterPublisher,
)


def _build_mission_stack(*, initial_phase: MissionPhase = MissionPhase.IDLE):
    bus = PubSubBus()
    sync = TimeSynchronizer(bus)
    density_filter = DensityConsensusFilter(bus)
    interlock = SafetyInterlock(bus)
    fault_monitor = SystemFaultMonitor(bus)
    watchdog = ControlWatchdog(bus)
    arbiter = CommandArbiter(bus, mission_phase=initial_phase)
    pixhawk = PixhawkBridge(bus, simulation_mode=True)
    pixhawk.connect()

    sensor_health = SensorHealthEvaluator(bus, auto_subscribe=False)
    mission_fsm = MissionStateMachine(
        bus,
        arbiter,
        pixhawk=pixhawk,
        initial_phase=initial_phase,
    )
    supervisor = SafetySupervisor(
        bus,
        interlock=interlock,
        fault_monitor=fault_monitor,
        watchdog=watchdog,
        sensor_health=sensor_health,
        mission_fsm=mission_fsm,
        pixhawk=pixhawk,
    )

    nav_algo = AutonomousNavSubscriber(bus, target_ned_m=(20.0, 0.0, -5.0))
    landing_algo = PrecisionLandingSubscriber(bus)
    collision_algo = CollisionAvoidanceSubscriber(bus)
    pilot_algo = PilotCommandSubscriber(bus)

    fault_monitor.set_target_verifier(landing_algo.verifier, allow_vision_gps_fallback=True)
    sensor_health.set_target_verifier(landing_algo.verifier)
    mission_fsm.target_verifier = landing_algo.verifier
    mission_fsm.nav_algo = nav_algo
    mission_fsm.landing_algo = landing_algo
    supervisor.nav_algo = nav_algo

    def _on_rtl(ts_ms: float) -> None:
        nav_algo.trigger_rtl_to_home(timestamp_ms=ts_ms)
        mission_fsm.transition_to(MissionPhase.RETURN_TO_HOME, "FAULT_RTL", ts_ms)

    fault_monitor.set_callbacks(on_rtl_request=_on_rtl, on_evaluate_now=arbiter.evaluate_now)
    arbiter.set_safety_filter(supervisor.enforce)
    bus.subscribe(Topics.FINAL_PIXHAWK_CMD, mission_fsm.on_final_command)

    cam = FakeCameraPublisher(bus)
    gps = FakeGpsRtkPublisher(bus)
    rad = FakeRadarAltimeterPublisher(bus)
    mot = FakeMotorPowerPublisher(bus)
    lid = FakeLidarPublisher(bus, enabled=True)
    bat = FakeBatteryPdbPublisher(bus)

    events = []
    audits = []
    bus.subscribe(Topics.SAFETY_EVENTS, events.append)
    bus.subscribe(Topics.DECISION_AUDIT, lambda m: audits.append(m) if isinstance(m, DecisionAuditMsg) else None)

    return {
        "bus": bus,
        "sync": sync,
        "density_filter": density_filter,
        "interlock": interlock,
        "fault_monitor": fault_monitor,
        "watchdog": watchdog,
        "arbiter": arbiter,
        "pixhawk": pixhawk,
        "nav_algo": nav_algo,
        "landing_algo": landing_algo,
        "collision_algo": collision_algo,
        "pilot_algo": pilot_algo,
        "sensor_health": sensor_health,
        "mission_fsm": mission_fsm,
        "supervisor": supervisor,
        "cam": cam,
        "gps": gps,
        "rad": rad,
        "mot": mot,
        "lid": lid,
        "bat": bat,
        "events": events,
        "audits": audits,
    }


def _tick_sensors(st: dict, ts_ms: float, *, with_lidar: bool = True) -> None:
    st["pixhawk"].simulate_heartbeat_received(ts_ms)
    st["mot"].publish_once(timestamp_ms=ts_ms)
    st["gps"].publish_once(timestamp_ms=ts_ms)
    st["rad"].publish_once(timestamp_ms=ts_ms)
    if with_lidar:
        st["lid"].publish_once(timestamp_ms=ts_ms)
    st["cam"].publish_once(timestamp_ms=ts_ms)


class TestMissionAutonomySuite(unittest.TestCase):
    """Uçtan uca görev durum makinesi, degradasyon ve güvenlik amiri test paketi."""

    def test_01_nominal_fsm_lifecycle_and_measurable_release_criteria(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.IDLE)
        fsm: MissionStateMachine = st["mission_fsm"]
        t0 = now_ms()

        # 1) IDLE -> TAKEOFF
        st["gps"].set_simulated_position_ned(0.0, 0.0, -0.5, rtk_fix_type=6, hdop=0.45)
        st["rad"].set_simulated_radar(surface_distance_m=0.5, vertical_velocity_mps=-1.0)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=68.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        _tick_sensors(st, t0)
        assert fsm.current_phase == MissionPhase.TAKEOFF

        # 2) TAKEOFF -> CRUISE_TO_TARGET (alt >= 2.0 m)
        st["gps"].set_simulated_position_ned(0.0, 0.0, -5.0, rtk_fix_type=6, hdop=0.45)
        st["rad"].set_simulated_radar(surface_distance_m=5.0, vertical_velocity_mps=0.0)
        _tick_sensors(st, t0 + 30.0)
        assert fsm.current_phase == MissionPhase.CRUISE_TO_TARGET

        # 3) CRUISE_TO_TARGET -> TARGET_VERIFY -> DESCEND_AND_ALIGN (3 ardışık kare)
        st["gps"].set_simulated_position_ned(19.9, 0.0, -3.5)
        st["rad"].set_simulated_radar(surface_distance_m=3.5, vertical_velocity_mps=0.2)
        st["cam"].set_simulated_target(detected=True, pixel_u=322.0, pixel_v=238.0, confidence=0.95)
        _tick_sensors(st, t0 + 60.0)
        assert fsm.current_phase == MissionPhase.TARGET_VERIFY
        _tick_sensors(st, t0 + 90.0)
        assert fsm.current_phase == MissionPhase.TARGET_VERIFY
        _tick_sensors(st, t0 + 120.0)
        assert fsm.current_phase == MissionPhase.DESCEND_AND_ALIGN

        # 4) DESCEND_AND_ALIGN -> RELEASE_IKA -> 5 ölçülebilir kriter -> RETURN_TO_HOME
        st["gps"].set_simulated_position_ned(20.0, 0.0, -0.20)
        st["rad"].set_simulated_radar(surface_distance_m=0.20, vertical_velocity_mps=0.04)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=62.0, roll_deg=0.8, pitch_deg=-0.5)
        st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.96)
        for k in range(5):
            _tick_sensors(st, t0 + 150.0 + k * 25.0)
            if fsm.release_confirmed:
                break

        assert fsm.release_confirmed is True
        rep = fsm.last_release_report
        assert rep is not None and rep.all_passed is True
        assert rep.altitude_ok and rep.tilt_ok and rep.vertical_speed_ok
        assert rep.servo_readback_ok and rep.payload_separated_ok
        assert fsm.current_phase == MissionPhase.RETURN_TO_HOME

        # 5) RETURN_TO_HOME -> PRECISION_LANDING -> COMPLETED
        st["cam"].set_simulated_target(detected=False)
        st["gps"].set_simulated_position_ned(0.2, 0.1, -0.9)
        st["rad"].set_simulated_radar(surface_distance_m=0.9, vertical_velocity_mps=0.3)
        _tick_sensors(st, t0 + 320.0)
        assert fsm.current_phase == MissionPhase.PRECISION_LANDING

        st["gps"].set_simulated_position_ned(0.0, 0.0, -0.08)
        st["rad"].set_simulated_radar(surface_distance_m=0.08, vertical_velocity_mps=0.04)
        _tick_sensors(st, t0 + 350.0)
        assert fsm.current_phase == MissionPhase.COMPLETED

        # Faz zaman aşımı kontrolü: TARGET_VERIFY 2500ms aşımında CRUISE_TO_TARGET'a düşer
        st2 = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        st2["gps"].set_simulated_position_ned(19.0, 0.0, -4.0)
        st2["rad"].set_simulated_radar(surface_distance_m=4.0, vertical_velocity_mps=0.0)
        st2["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.90)
        t_start = now_ms()
        _tick_sensors(st2, t_start)
        assert st2["mission_fsm"].current_phase == MissionPhase.TARGET_VERIFY
        st2["cam"].set_simulated_target(detected=False)
        _tick_sensors(st2, t_start + 2600.0)
        assert st2["mission_fsm"].current_phase == MissionPhase.CRUISE_TO_TARGET

    def test_02_gps_loss_with_verified_camera_target_degradation(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        t0 = now_ms()

        st["gps"].set_simulated_position_ned(19.2, 0.0, -3.0, rtk_fix_type=6, hdop=0.45)
        st["rad"].set_simulated_radar(surface_distance_m=3.0, vertical_velocity_mps=0.2)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=62.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        st["cam"].set_simulated_target(detected=True, pixel_u=335.0, pixel_v=225.0, confidence=0.95)
        for k in range(3):
            _tick_sensors(st, t0 + k * 25.0)
        assert st["landing_algo"].is_target_verified is True

        # GPS fix kaybı ama doğrulanmış kamera hedefi ve radar sağlıklı (DEGRADED_VISION_ONLY)
        t1 = t0 + 90.0
        st["gps"].set_simulated_position_ned(19.2, 0.0, -3.0, rtk_fix_type=0, hdop=8.5)
        _tick_sensors(st, t1)

        snap = st["sensor_health"].last_snapshot
        assert snap is not None and snap.degradation_mode == "DEGRADED_VISION_ONLY"
        assert snap.gps_score == 0.0 and snap.camera_score >= 0.90
        assert st["fault_monitor"].vision_fallback_active is True
        cmd = st["arbiter"].last_command
        assert cmd.mission_phase != MissionPhase.EMERGENCY_HOLD.value
        assert (cmd.vx_mps ** 2 + cmd.vy_mps ** 2) ** 0.5 <= 0.81
        assert any(e.event_code == "GPS_DEGRADED_VISION_FALLBACK" for e in st["events"])

        # Şimdi hedef de kaybolursa coasting sonrasında EMERGENCY_HOLD devreye girmeli
        st["cam"].set_simulated_target(detected=False)
        for k in range(5):
            _tick_sensors(st, t1 + 120.0 + k * 120.0)
        assert st["arbiter"].last_command.mission_phase == MissionPhase.EMERGENCY_HOLD.value
        assert st["arbiter"].last_command.dominant_source == "FAULT_GUARD_GPS"
        assert st["arbiter"].last_command.vx_mps == 0.0

    def test_03_lidar_blinding_and_degradation_under_pilot_override(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        st["pilot_algo"].set_pilot_input(active=True, vx_mps=4.5, vy_mps=0.0)
        t0 = now_ms()

        st["gps"].set_simulated_position_ned(0.0, 0.0, -8.0)
        st["rad"].set_simulated_radar(surface_distance_m=8.0)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=66.0)
        # Kısmi LiDAR bozulması (12 nokta < 50) -> DEGRADED_CAUTIOUS, hız <= 1.2 m/s
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0), points_count=12)
        _tick_sensors(st, t0)

        snap = st["sensor_health"].last_snapshot
        assert snap is not None and snap.degradation_mode == "DEGRADED_CAUTIOUS"
        assert 0.0 < st["arbiter"].last_command.vx_mps <= 1.21

        # Tam LiDAR körleşmesi -> Pilot komutu dahi 0.0 m/s EMERGENCY_HOLD ve kilitli kepçe
        st["lid"].set_simulated_blinded(True, nan_fault=True)
        _tick_sensors(st, t0 + 40.0)
        cmd_blind = st["arbiter"].last_command
        assert cmd_blind.mission_phase == MissionPhase.EMERGENCY_HOLD.value
        assert cmd_blind.dominant_source == "FAULT_GUARD_LIDAR"
        assert cmd_blind.vx_mps == 0.0 and cmd_blind.vy_mps == 0.0
        assert st["pixhawk"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED

    def test_04_low_battery_blocks_release_and_forces_rtl(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        t0 = now_ms()

        # HOME kilitle (0, 0)
        st["gps"].set_simulated_position_ned(0.0, 0.0, -4.0)
        st["rad"].set_simulated_radar(surface_distance_m=4.0, vertical_velocity_mps=0.0)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        _tick_sensors(st, t0)

        # Hedefi doğrula ve bırakma irtifasına inmeden önce düşük batarya enjekte et
        st["gps"].set_simulated_position_ned(20.0, 0.0, -2.5)
        st["rad"].set_simulated_radar(surface_distance_m=2.5, vertical_velocity_mps=0.1)
        st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.96)
        for k in range(3):
            _tick_sensors(st, t0 + 30.0 + k * 25.0)

        st["bat"].set_simulated_battery(
            voltage_v=42.8, total_current_a=82.0, remaining_pct=18.0, pdb_temp_c=45.0
        )
        st["bat"].publish_once(timestamp_ms=t0 + 110.0)

        # İniş algoritması / pilot kepçe açma istese bile düşük bataryada kesinlikle reddedilmeli
        st["gps"].set_simulated_position_ned(20.0, 0.0, -0.22)
        st["rad"].set_simulated_radar(surface_distance_m=0.22, vertical_velocity_mps=0.04)
        for k in range(4):
            _tick_sensors(st, t0 + 130.0 + k * 25.0)

        assert st["fault_monitor"].battery_state == "WARNING"
        assert st["pixhawk"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
        assert st["pixhawk"].payload_separated is False
        assert st["arbiter"].last_command.ika_claw_open_approved is False
        assert st["arbiter"].last_command.mission_phase in (
            MissionPhase.RETURN_TO_HOME.value,
            MissionPhase.RTL.value,
        )
        assert st["nav_algo"].target_ned_m[:2] == (0.0, 0.0)

    def test_05_mavlink_disconnect_safe_hold_and_rtl_escalation(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        t0 = now_ms()

        st["gps"].set_simulated_position_ned(25.0, 10.0, -10.0)
        st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        _tick_sensors(st, t0)
        assert st["arbiter"].last_command.vx_mps != 0.0 or st["arbiter"].last_command.vy_mps != 0.0

        # MAVLink kopması (heartbeat gönderilmeden sensör değerlendirme)
        t_lost = t0 + 50.0
        st["pixhawk"].simulate_link_loss(t_lost)
        st["mot"].publish_once(t_lost + 40.0)
        st["gps"].publish_once(t_lost + 40.0)
        st["rad"].publish_once(t_lost + 40.0)
        st["lid"].publish_once(t_lost + 40.0)
        st["cam"].publish_once(t_lost + 40.0)

        cmd_lost = st["arbiter"].last_command
        assert cmd_lost.vx_mps == 0.0 and cmd_lost.vy_mps == 0.0 and cmd_lost.vz_mps == 0.0
        assert st["pixhawk"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED

        # 1500 ms üzerinde kalıcı kopma -> MAVLINK_LOSS_RTL_TRIGGERED & RTL fazı
        t_esc = t_lost + 1650.0
        st["watchdog"].feed(t_esc)
        st["mot"].publish_once(t_esc)
        st["gps"].publish_once(t_esc)
        st["rad"].publish_once(t_esc)
        st["lid"].publish_once(t_esc)
        st["cam"].publish_once(t_esc)

        assert st["mission_fsm"].current_phase == MissionPhase.RTL
        assert st["arbiter"].last_command.mission_phase == MissionPhase.RTL.value
        assert any(e.event_code == "MAVLINK_LOSS_RTL_TRIGGERED" for e in st["events"])

        # Bağlantı döndüğünde RTL güvenli devam etmeli
        st["pixhawk"].simulate_heartbeat_received(t_esc + 50.0)
        _tick_sensors(st, t_esc + 80.0)
        assert st["pixhawk"].is_connected is True
        assert st["mission_fsm"].current_phase == MissionPhase.RTL

    def test_06_payload_not_separated_lockout_forbids_second_attempt(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        st["pixhawk"].set_simulated_payload_stuck(True)
        fsm: MissionStateMachine = st["mission_fsm"]
        t0 = now_ms()

        st["gps"].set_simulated_position_ned(20.0, 0.0, -2.5)
        st["rad"].set_simulated_radar(surface_distance_m=2.5, vertical_velocity_mps=0.1)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.96)
        for k in range(3):
            _tick_sensors(st, t0 + k * 25.0)

        # Bırakma şartları oluşur -> kepçe 1900 PWM açılır ama yük ayrılmaz!
        st["gps"].set_simulated_position_ned(20.0, 0.0, -0.20)
        st["rad"].set_simulated_radar(surface_distance_m=0.20, vertical_velocity_mps=0.03)
        for k in range(12):
            _tick_sensors(st, t0 + 100.0 + k * 80.0)
            if fsm.release_lockout:
                break

        assert fsm.release_confirmed is False
        assert fsm.release_lockout is True
        assert fsm.current_phase == MissionPhase.RTL
        assert any(e.event_code == "PAYLOAD_RELEASE_ABORTED_LOCKOUT" for e in st["events"])
        assert st["pixhawk"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED

        # İkinci deneme talebi: hem FSM hem SafetySupervisor kepçeyi kilitli tutmalıdır
        entered = fsm.transition_to(MissionPhase.RELEASE_IKA, "SECOND_ATTEMPT", t0 + 1500.0)
        assert entered is False
        assert any(e.event_code == "RELEASE_SECOND_ATTEMPT_DENIED" for e in st["events"])

        st["pilot_algo"].set_pilot_input(active=True, vx_mps=0.0, request_ika_release=True)
        st["rad"].set_simulated_radar(surface_distance_m=0.18, vertical_velocity_mps=0.01)
        _tick_sensors(st, t0 + 1550.0)
        assert st["arbiter"].last_command.ika_claw_open_approved is False
        assert st["pixhawk"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED

    def test_07_safety_supervisor_envelope_geofence_speed_and_tilt(self) -> None:
        st = _build_mission_stack(initial_phase=MissionPhase.CRUISE_TO_TARGET)
        t0 = now_ms()

        # Pilot 100p aşırı hız/dönüş komutu -> SafetySupervisor zarf sınırında kırpar (HOME=(5.0, 0.0))
        st["gps"].set_simulated_position_ned(5.0, 0.0, -10.0)
        st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
        st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
        st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
        st["pilot_algo"].set_pilot_input(
            active=True, vx_mps=12.0, vy_mps=0.0, vz_mps=-5.0, yaw_rate_dps=120.0
        )
        _tick_sensors(st, t0)
        cmd = st["arbiter"].last_command
        assert cmd.vx_mps <= 6.0001
        assert cmd.vz_mps >= -2.5001
        assert abs(cmd.yaw_rate_dps) <= 60.0001

        # Geofence sınırı (HOME + 125m > 120m): spoofing eşiği (<75m/adım) altında sınır dışına çıkış
        st["gps"].set_simulated_position_ned(65.0, 0.0, -10.0)
        _tick_sensors(st, t0 + 130.0)
        st["gps"].set_simulated_position_ned(130.0, 0.0, -10.0)
        _tick_sensors(st, t0 + 260.0)
        assert st["arbiter"].last_command.vx_mps <= 0.0
        assert any(e.event_code == "SUPERVISOR_GEOFENCE_LIMIT" for e in st["events"])

        # İrtifa tavanı (> 45m): tırmanma komutu kesilmeli
        st["gps"].set_simulated_position_ned(70.0, 0.0, -46.0)
        st["rad"].set_simulated_radar(surface_distance_m=46.0, vertical_velocity_mps=-1.0)
        _tick_sensors(st, t0 + 390.0)
        assert st["arbiter"].last_command.vz_mps >= 0.0
        assert any(e.event_code == "SUPERVISOR_ALTITUDE_CEILING" for e in st["events"])

        # Aşırı eğim (> 35°): yatay hız sıfırlanmalı
        st["gps"].set_simulated_position_ned(15.0, 0.0, -10.0)
        st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
        st["mot"].set_simulated_motor_and_imu(roll_deg=38.0, pitch_deg=5.0)
        _tick_sensors(st, t0 + 520.0)
        assert st["arbiter"].last_command.vx_mps == 0.0
        assert st["arbiter"].last_command.vy_mps == 0.0
        assert any(e.event_code == "SUPERVISOR_TILT_LIMIT" for e in st["events"])

    def test_08_aikamera_split_modules_and_cp1254_subprocess(self) -> None:
        from drivers.aikamera_bridge import AiKameraIntegrationSuite
        from vision.yolo_engine import AiKameraVisionEngine, YoloVisionEngine
        from video.rtsp_publisher import MediaMtxRtspPublisher
        from mavlink.gcs_gateway import GcsMavlinkGateway
        from rf.spectrum_telemetry import RfSpectrumTelemetry
        from simulation.camera_renderer import GazeboCameraRenderer

        facade_lines = len(
            (Path(__file__).resolve().parent.parent / "drivers" / "aikamera_bridge.py")
            .read_text(encoding="utf-8")
            .splitlines()
        )
        assert facade_lines < 220
        assert YoloVisionEngine is AiKameraVisionEngine
        ve = AiKameraVisionEngine(enable_yolo_onnx=False)
        assert ve.validate_turkish_plate("34tek1923") == "34 TEK 1923"
        assert GazeboCameraRenderer(ve) is not None
        assert GcsMavlinkGateway is not None and RfSpectrumTelemetry is not None
        assert MediaMtxRtspPublisher is not None and AiKameraIntegrationSuite is not None

        # Varsayılan Windows CP1254 terminal ortamında main.py asla UnicodeEncodeError vermemeli;
        # üst süreç CP1254 olsa bile ensure_utf8_stdio() nedeniyle çocuk sürecin stdout akışı UTF-8'dir.
        env = dict(os.environ)
        env["PYTHONIOENCODING"] = "cp1254"
        env["PYTHONUTF8"] = "0"
        root = Path(__file__).resolve().parent.parent
        res = subprocess.run(
            [sys.executable, "runtime/main.py", "--sim-duration-sec", "1.0"],
            cwd=str(root),
            env=env,
            capture_output=True,
            encoding="utf-8",
            errors="replace",
            timeout=30.0,
            check=False,
        )
        assert res.returncode == 0, f"stderr={res.stderr}"
        assert res.stdout is not None
        assert "EMERGENCY_HOLD" in res.stdout
        assert "UnicodeEncodeError" not in (res.stderr or "")

    def test_09_flight_decision_explainability_cli_and_replay(self) -> None:
        from runtime.main import run_demo_simulation
        from scripts.explain_flight_decisions import (
            build_flight_explanation,
            format_explanation_markdown,
            verify_sqlite_replay,
        )

        with tempfile.TemporaryDirectory() as tmpdir:
            db_name = "mission_explain_test.db"
            run_demo_simulation(
                duration_sec=1.0,
                db_filename=db_name,
                log_dir=Path(tmpdir),
                verbose_terminal=False,
            )
            db_path = Path(tmpdir) / db_name
            summary = build_flight_explanation(db_path, max_rows=20)
            replay = verify_sqlite_replay(db_path)
            report_md = format_explanation_markdown(summary, replay)

            assert summary["synced_bundle_count"] > 0
            assert summary["decision_audit_count"] > 0
            assert summary["watchdog_trips"] >= 1
            assert replay["passed"] is True
            assert replay["replayed_synced_bundles"] == summary["synced_bundle_count"]
            assert "Bu Karar Neden Verildi?" in report_md


if __name__ == "__main__":
    unittest.main()
