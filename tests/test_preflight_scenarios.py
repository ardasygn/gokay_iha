"""
GÖKAY İHA TAKIMI - Uçuş Öncesi Senaryo Simülasyon Testleri (Pre-Flight Scenarios)
Sahte (Fake) sensörlerle tam kapalı çevrim uçuş öncesi senaryoları doğrular:
  1. Alçalma ve 5 Hz -> 30 Hz adaptif frekans geçişi
  2. Pilot (100 puan) kontrolündeyken engel yaklaşması (80 -> 100 puan ve tam duruş)
  3. WGM46-A kepçe Safety Interlock reddi (yüksek irtifa/eğim) ve uygun şartta onayı
  4. Watchdog zaman aşımı (200 ms) tetiklenmesi ve Pixhawk güvenli duruş
"""

import argparse
import contextlib
import io
import math
from pathlib import Path
import tempfile
from typing import Any, Callable, Dict, List

from config.settings import PASSIVE_STANDBY_HZ, ACTIVE_CONTROL_HZ, Topics
from runtime.main import run_demo_simulation
from core.clock import now_ms
from core.messages import (
    AlgorithmOutputMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
)
from core.pubsub import PubSubBus
from core.rate_controller import AdaptiveRateController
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
    PixhawkBridge,
    SafetyInterlock,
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


def _build_full_flight_stack():
    """Tüm sensör, eşleyici, algoritma, filtre, hata denetleyici, hakem, interlock ve köprü bileşenlerini kurar."""
    bus = PubSubBus()
    sync = TimeSynchronizer(bus)
    rate_ctrl = AdaptiveRateController(target_waypoint_ned_m=(20.0, 0.0, -10.0))
    density_filter = DensityConsensusFilter(bus)
    interlock = SafetyInterlock(bus)
    fault_monitor = SystemFaultMonitor(bus)
    watchdog = ControlWatchdog(bus)

    arbiter = CommandArbiter(
        bus,
        safety_filter_fn=lambda cmd: watchdog.enforce_command(
            fault_monitor.enforce_command(interlock.validate_command(cmd))
        ),
    )
    bridge = PixhawkBridge(bus, simulation_mode=True)
    bridge.connect()

    nav_sub = AutonomousNavSubscriber(bus, target_ned_m=(20.0, 0.0, -10.0))

    def _on_rtl_request(ts_ms: float) -> None:
        nav_sub.trigger_rtl_to_home(timestamp_ms=ts_ms)
        arbiter.set_mission_phase(MissionPhase.RETURN_TO_HOME)

    fault_monitor.set_callbacks(
        on_rtl_request=_on_rtl_request,
        on_evaluate_now=arbiter.evaluate_now,
    )

    land_sub = PrecisionLandingSubscriber(bus)
    col_sub = CollisionAvoidanceSubscriber(bus)
    pilot_sub = PilotCommandSubscriber(bus)

    cam = FakeCameraPublisher(bus)
    gps = FakeGpsRtkPublisher(bus)
    rad = FakeRadarAltimeterPublisher(bus)
    mot = FakeMotorPowerPublisher(bus)
    lid = FakeLidarPublisher(bus, enabled=True)
    bat = FakeBatteryPdbPublisher(bus)

    bus.subscribe(Topics.SYNCED_BUNDLE, rate_ctrl.evaluate_bundle)

    return {
        "bus": bus,
        "sync": sync,
        "rate_ctrl": rate_ctrl,
        "density_filter": density_filter,
        "interlock": interlock,
        "fault_monitor": fault_monitor,
        "watchdog": watchdog,
        "arbiter": arbiter,
        "bridge": bridge,
        "nav_sub": nav_sub,
        "land_sub": land_sub,
        "col_sub": col_sub,
        "pilot_sub": pilot_sub,
        "cam": cam,
        "gps": gps,
        "rad": rad,
        "mot": mot,
        "lid": lid,
        "bat": bat,
    }


def _publish_all_sync_sensors(stack: dict, ts_ms: float) -> None:
    """Tüm senkronize sensörleri aynı zaman damgasıyla yayınlar."""
    stack["gps"].publish_once(timestamp_ms=ts_ms)
    stack["rad"].publish_once(timestamp_ms=ts_ms)
    stack["mot"].publish_once(timestamp_ms=ts_ms)
    stack["lid"].publish_once(timestamp_ms=ts_ms)
    stack["cam"].publish_once(timestamp_ms=ts_ms)


def test_scenario_1_descent_and_adaptive_rate_switch() -> None:
    """
    Senaryo 1: Uzak mesafede 5 Hz nöbet modunda başlayan drone, hedef bölgeye girip
    alçalmaya başladığında otomatik olarak 30 Hz Aktif Moda geçmeli ve Hassas İniş
    algoritması (60 puan) Otonom Sürüş'ün (50 puan) önüne geçmelidir.
    """
    st = _build_full_flight_stack()

    # Başlangıç: Hedefe 50m uzakta, 12m irtifada, kamerada hedef yok -> 5 Hz Nöbet Modu
    t0 = now_ms()
    st["gps"].set_simulated_position_ned(north_m=-30.0, east_m=0.0, down_m=-12.0)
    st["rad"].set_simulated_radar(surface_distance_m=12.0, vertical_velocity_mps=0.0)
    st["cam"].set_simulated_target(detected=False)
    st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))

    _publish_all_sync_sensors(st, t0)
    assert st["rate_ctrl"].current_rate_hz == PASSIVE_STANDBY_HZ
    assert st["arbiter"].last_command.dominant_source == "AUTONOMOUS_NAV"

    # Alçalma & Hedef Görülmesi: İrtifa 3.2m'ye indi -> 30 Hz Aktif Mod.
    # İlk tekil karede görev devri yapılmamalı; 3 ardışık tutarlı kare sonrası PrecisionLanding devralmalı!
    t1 = t0 + 50.0
    st["gps"].set_simulated_position_ned(north_m=19.5, east_m=0.0, down_m=-3.2)
    st["rad"].set_simulated_radar(surface_distance_m=3.2, vertical_velocity_mps=0.35)
    st["cam"].set_simulated_target(detected=True, pixel_u=330.0, pixel_v=230.0, confidence=0.96)

    _publish_all_sync_sensors(st, t1)
    assert st["rate_ctrl"].current_rate_hz == ACTIVE_CONTROL_HZ
    assert st["arbiter"].last_command.dominant_source == "AUTONOMOUS_NAV"

    _publish_all_sync_sensors(st, t1 + 20.0)
    assert st["arbiter"].last_command.dominant_source == "AUTONOMOUS_NAV"

    _publish_all_sync_sensors(st, t1 + 40.0)
    cmd = st["arbiter"].last_command
    assert cmd.dominant_source == "PRECISION_LANDING"
    assert cmd.vz_mps > 0.0  # Kontrollü alçalma devam ediyor


def test_scenario_2_obstacle_approach_under_pilot_control() -> None:
    """
    Senaryo 2: Pilot Herelink ile 100 puanlık tam ileri (vx = 4.0 m/s) komutu verirken
    LiDAR sensörü engelin 3.5m -> 2.0m -> 0.60m yaklaştığını tespit eder.
    Çarpışma puanı 80 -> 100'e çıkmalı, hız kademeli yavaşlayıp en son 0.0 m/s'de durmalıdır.
    """
    st = _build_full_flight_stack()
    st["pilot_sub"].set_pilot_input(active=True, vx_mps=4.0)

    t0 = now_ms()
    # Adım A: Engel yok (99m) -> Pilot tam hız (4.0 m/s)
    st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
    _publish_all_sync_sensors(st, t0)
    v_free = st["arbiter"].last_command.vx_mps
    assert v_free > 3.0

    # Adım B: Engel 2.2m'de (Uyarı bölgesi içinde) -> Hız belirgin şekilde yavaşlamalı
    # 100 ms yoğunluk penceresinin yeni fren çarpanına oturması için birkaç örnek gönder
    for i in range(1, 5):
        st["lid"].set_simulated_obstacle((2.2, 0.0, 0.0))
        _publish_all_sync_sensors(st, t0 + i * 20.0)
    v_damped = st["arbiter"].last_command.vx_mps
    assert 0.0 < v_damped < v_free

    # Adım C: Engel 0.55m'de (COLLISION_STOP_DIST_M = 0.80m altında) -> Tam Duruş (vx == 0.0)
    t_stop_base = t0 + 250.0
    for i in range(5):
        st["lid"].set_simulated_obstacle((0.55, 0.0, 0.0))
        _publish_all_sync_sensors(st, t_stop_base + i * 20.0)

    cmd_stop = st["arbiter"].last_command
    assert cmd_stop.vx_mps == 0.0
    assert cmd_stop.applied_braking_factor == 0.0
    assert st["bridge"].last_mavlink_payload["vx_mps"] == 0.0


def test_scenario_3_interlock_rejection_and_approval() -> None:
    """
    Senaryo 3:
      - Bölüm A: Pilot/Algoritma 2.0m irtifada kepçe açma talep eder -> SafetyInterlock REDDETMELİ.
      - Bölüm B: Drone RELEASE_IKA fazında 0.22m irtifaya iner, dikey hız 0.05 m/s ve eğim 1° -> ONAYLAMALI.
    """
    st = _build_full_flight_stack()
    safety_events: list[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, lambda e: safety_events.append(e))

    t0 = now_ms()
    st["arbiter"].set_mission_phase(MissionPhase.RELEASE_IKA)
    st["pilot_sub"].set_pilot_input(active=True, vx_mps=0.0, request_ika_release=True)

    # Bölüm A: İrtifa 2.0m (> 0.35m limit) -> Kepçe kesinlikle açılmamalı!
    st["rad"].set_simulated_radar(surface_distance_m=2.0, vertical_velocity_mps=0.05)
    for i in range(4):
        _publish_all_sync_sensors(st, t0 + i * 20.0)

    denied_cmd = st["arbiter"].last_command
    assert denied_cmd.ika_claw_open_approved is False
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
    assert any(e.event_code == "INTERLOCK_CLAW_DENIED" for e in safety_events)

    # Bölüm B: İrtifa 0.20m (<= 0.35m), dikey hız 0.05 m/s (<= 0.20 m/s), eğim 0° -> Onaylanmalı!
    t1 = t0 + 200.0
    st["rad"].set_simulated_radar(surface_distance_m=0.20, vertical_velocity_mps=0.05)
    st["mot"].set_simulated_motor_and_imu(roll_deg=0.5, pitch_deg=0.5)
    for i in range(4):
        _publish_all_sync_sensors(st, t1 + i * 20.0)

    approved_cmd = st["arbiter"].last_command
    assert approved_cmd.ika_claw_open_approved is True
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_OPEN
    assert any(e.event_code == "INTERLOCK_CLAW_APPROVED" for e in safety_events)


def test_scenario_4_watchdog_timeout_triggers_emergency_hold() -> None:
    """
    Senaryo 4: Sensör/algoritma veri akışı 200 ms'den uzun süre kesildiğinde
    ControlWatchdog devreye girmeli, hızları sıfırlamalı ve EMERGENCY_HOLD'a geçmelidir.
    """
    st = _build_full_flight_stack()
    safety_events: list[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, lambda e: safety_events.append(e))

    t0 = now_ms()
    _publish_all_sync_sensors(st, t0)
    assert st["watchdog"].is_tripped is False

    # 250 ms (> 200 ms WATCHDOG_TIMEOUT_MS) boyunca hiç sensör paketi gelmediğini simüle et
    failsafe_cmd: FinalFlightCommandMsg = st["watchdog"].check_timeout(current_ts_ms=t0 + 250.0)
    assert failsafe_cmd is not None
    assert failsafe_cmd.watchdog_tripped is True
    assert failsafe_cmd.vx_mps == 0.0 and failsafe_cmd.vy_mps == 0.0 and failsafe_cmd.vz_mps == 0.0
    assert failsafe_cmd.ika_claw_open_approved is False
    assert failsafe_cmd.mission_phase == MissionPhase.EMERGENCY_HOLD.value
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
    assert any(e.event_code == "WATCHDOG_TIMEOUT" for e in safety_events)
    assert st["watchdog"].last_trip_timestamp_ms == t0 + 250.0
    assert st["watchdog"].last_trip_elapsed_ms == 250.0


def test_scenario_5_main_demo_short_run_watchdog_proof() -> None:
    """
    Senaryo 5: main.py kısa demo koşusunda bile (örn. 1.0 sn) sensör/komut kesintisi
    200 ms sınırını aşıp WATCHDOG_TIMEOUT ve EMERGENCY_HOLD kanıtını hem terminalde
    hem de SQLite kara kutu veritabanında üretmelidir.
    """
    buf = io.StringIO()
    with tempfile.TemporaryDirectory() as tmpdir:
        with contextlib.redirect_stdout(buf):
            system = run_demo_simulation(
                duration_sec=1.0,
                db_filename="test_short_demo.db",
                log_dir=Path(tmpdir),
                verbose_terminal=True,
            )

        output = buf.getvalue()
        assert system.watchdog.is_tripped is True
        assert system.watchdog.trip_count == 1
        assert (
            system.watchdog.last_trip_elapsed_ms is not None
            and system.watchdog.last_trip_elapsed_ms > system.watchdog.timeout_ms
        )

        cmd = system.last_final_command
        assert cmd is not None
        assert cmd.mission_phase == MissionPhase.EMERGENCY_HOLD.value
        assert cmd.dominant_source == "WATCHDOG_FAILSAFE"
        assert cmd.watchdog_tripped is True
        assert cmd.vx_mps == 0.0 and cmd.vy_mps == 0.0 and cmd.vz_mps == 0.0
        assert cmd.ika_claw_open_approved is False

        assert system.pixhawk.last_mavlink_payload is not None
        assert system.pixhawk.last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
        assert system.pixhawk.last_mavlink_payload["watchdog_tripped"] is True

        for expected_marker in (
            "KESINTI BASLADI",
            "WATCHDOG_TIMEOUT",
            "FAZ:EMERGENCY_HOLD",
            "WATCHDOG_FAILSAFE",
        ):
            assert expected_marker in output

        assert system.sql_logger is not None
        ev_rows = system.sql_logger.query_sql(
            "SELECT timestamp_ms, event_code FROM safety_events WHERE event_code = 'WATCHDOG_TIMEOUT'"
        )
        ev_list = ev_rows if isinstance(ev_rows, list) else ev_rows.to_dict("records")
        assert len(ev_list) == 1

        wd_rows = system.sql_logger.query_sql(
            "SELECT timestamp_ms, dominant_source, mission_phase, watchdog_tripped "
            "FROM final_commands WHERE watchdog_tripped = 1 AND mission_phase = 'EMERGENCY_HOLD'"
        )
        wd_list = wd_rows if isinstance(wd_rows, list) else wd_rows.to_dict("records")
        assert len(wd_list) >= 1


def _verify_gps_spoofing_protection() -> None:
    """GPS spoofing (ani fiziksel imkansız konum sıçraması) tespiti ve kurtarma."""
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    t0 = now_ms()
    st["gps"].set_simulated_position_ned(0.0, 0.0, -10.0, rtk_fix_type=6, hdop=0.45)
    st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
    st["lid"].set_simulated_obstacle((99.0, 0.0, 0.0))
    _publish_all_sync_sensors(st, t0)
    assert st["arbiter"].last_command.vx_mps > 0.0

    # 30 ms içinde 308m sahte konum sıçraması (Spoofing)
    t1 = t0 + 30.0
    st["gps"].set_simulated_position_ned(250.0, -180.0, -10.0, rtk_fix_type=6, hdop=0.45)
    _publish_all_sync_sensors(st, t1)

    assert st["fault_monitor"].gps_fault_active is True
    cmd_spoof = st["arbiter"].last_command
    assert cmd_spoof.dominant_source == "FAULT_GUARD_GPS"
    assert cmd_spoof.mission_phase == MissionPhase.EMERGENCY_HOLD.value
    assert cmd_spoof.vx_mps == 0.0 and cmd_spoof.vy_mps == 0.0 and cmd_spoof.vz_mps == 0.0
    assert cmd_spoof.ika_claw_open_approved is False
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
    assert any(e.event_code == "GPS_SPOOF_DETECTED" for e in safety_events)

    # Gerçek fiziksel konuma dönüşte otomatik kurtarma
    t2 = t1 + 40.0
    st["gps"].set_simulated_position_ned(0.4, 0.1, -10.0, rtk_fix_type=6, hdop=0.45)
    _publish_all_sync_sensors(st, t2)
    assert st["fault_monitor"].gps_fault_active is False
    assert any(e.event_code == "GPS_RECOVERED" for e in safety_events)
    assert st["arbiter"].last_command.vx_mps > 0.0


def _verify_gps_fix_loss_protection() -> None:
    """GPS fix/HDOP kaybında EMERGENCY_HOLD ve fix dönüşünde kurtarma."""
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    t0 = now_ms()
    st["gps"].set_simulated_position_ned(0.5, 0.1, -10.0, rtk_fix_type=6, hdop=0.45)
    st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
    _publish_all_sync_sensors(st, t0)
    assert st["fault_monitor"].gps_fault_active is False

    # RTK Fix kaybı ve yüksek HDOP enjeksiyonu
    t1 = t0 + 40.0
    st["gps"].set_simulated_position_ned(0.5, 0.1, -10.0, rtk_fix_type=0, hdop=6.8)
    _publish_all_sync_sensors(st, t1)

    assert st["fault_monitor"].gps_fault_active is True
    cmd_lost = st["arbiter"].last_command
    assert cmd_lost.dominant_source == "FAULT_GUARD_GPS"
    assert cmd_lost.mission_phase == MissionPhase.EMERGENCY_HOLD.value
    assert cmd_lost.vx_mps == 0.0 and cmd_lost.vy_mps == 0.0 and cmd_lost.vz_mps == 0.0
    assert cmd_lost.ika_claw_open_approved is False
    assert any(e.event_code == "GPS_FIX_LOST" for e in safety_events)

    # RTK Fix geri geldiğinde normal uçuşa dönüş
    t2 = t1 + 40.0
    st["gps"].set_simulated_position_ned(0.6, 0.1, -10.0, rtk_fix_type=6, hdop=0.45)
    _publish_all_sync_sensors(st, t2)
    assert st["fault_monitor"].gps_fault_active is False
    assert any(e.event_code == "GPS_RECOVERED" for e in safety_events)
    assert st["arbiter"].last_command.vx_mps > 0.0


def test_scenario_6_gps_spoofing_and_fix_loss() -> None:
    """
    Senaryo 6: GPS spoofing (ani konum sıçraması) ve GPS fix/HDOP kaybında
    sistem EMERGENCY_HOLD'a geçmeli, sinyal normale döndüğünde güvenli devam etmelidir.
    """
    _verify_gps_spoofing_protection()
    _verify_gps_fix_loss_protection()


def test_scenario_7_lidar_blinding_and_recovery() -> None:
    """
    Senaryo 7: Havada LiDAR körleşmesi (points_count=0, NaN) ve uçuş içi veri
    kesintisi algılanmalı; NaN sızıntısı olmadan EMERGENCY_HOLD uygulanmalıdır.
    """
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    t0 = now_ms()
    st["rad"].set_simulated_radar(surface_distance_m=6.0, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=66.0)
    st["pilot_sub"].set_pilot_input(active=True, vx_mps=3.0)
    _publish_all_sync_sensors(st, t0)
    assert st["arbiter"].last_command.vx_mps > 0.0

    # Bölüm A: points_count=0 ve NaN körleşme enjeksiyonu
    t1 = t0 + 30.0
    st["lid"].set_simulated_blinded(True, nan_fault=True)
    _publish_all_sync_sensors(st, t1)

    cmd_blind = st["arbiter"].last_command
    assert math.isfinite(cmd_blind.vx_mps) and math.isfinite(cmd_blind.vy_mps) and math.isfinite(cmd_blind.vz_mps)
    assert st["fault_monitor"].lidar_fault_active is True
    assert cmd_blind.dominant_source == "FAULT_GUARD_LIDAR"
    assert cmd_blind.mission_phase == MissionPhase.EMERGENCY_HOLD.value
    assert cmd_blind.vx_mps == 0.0 and cmd_blind.vy_mps == 0.0 and cmd_blind.vz_mps == 0.0
    assert cmd_blind.ika_claw_open_approved is False
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED
    assert any(e.event_code == "LIDAR_BLINDED" for e in safety_events)

    # Kurtarma: LiDAR nokta bulutu geri geldiğinde pilot kontrolü devam etmeli
    t2 = t1 + 30.0
    st["lid"].set_simulated_blinded(False)
    _publish_all_sync_sensors(st, t2)
    assert st["fault_monitor"].lidar_fault_active is False
    assert any(e.event_code == "LIDAR_RECOVERED" for e in safety_events)
    assert st["arbiter"].last_command.vx_mps > 0.0

    # Bölüm B: Uçuş ortasında LiDAR yayınının tamamen kesilmesi (> 40 ms toleransı sonrası bundle.lidar is None)
    t3 = t2 + 60.0
    st["lid"].enabled = False
    _publish_all_sync_sensors(st, t3)
    assert st["fault_monitor"].lidar_fault_active is True
    assert st["arbiter"].last_command.dominant_source == "FAULT_GUARD_LIDAR"
    assert st["arbiter"].last_command.mission_phase == MissionPhase.EMERGENCY_HOLD.value
    assert st["arbiter"].last_command.vx_mps == 0.0
    assert sum(1 for e in safety_events if e.event_code == "LIDAR_BLINDED") >= 2


def test_scenario_8_camera_false_positive_rejection() -> None:
    """
    Senaryo 8: Kamera düşük güven skoru, yüksek seyir irtifasında sahte hedef
    ve 100 ms pencerede tek karelik parlama/kepçe sıçraması reddedilmelidir.
    """
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    # Bölüm A: Düşük güven skorlu (confidence=0.28 < 0.65) sahte tespit
    t0 = now_ms()
    st["gps"].set_simulated_position_ned(0.0, 0.0, -3.2)
    st["rad"].set_simulated_radar(surface_distance_m=3.2, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=62.0)
    st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.28)
    _publish_all_sync_sensors(st, t0)

    assert st["arbiter"].last_command.dominant_source == "AUTONOMOUS_NAV"
    assert any(e.event_code == "CAMERA_FALSE_POSITIVE_REJECTED" for e in safety_events)

    # Bölüm B: Yüksek seyir irtifasında (12.0m > 8.0m) sahte hedef tespiti
    t1 = t0 + 40.0
    st["gps"].set_simulated_position_ned(0.0, 0.0, -12.0)
    st["rad"].set_simulated_radar(surface_distance_m=12.0, vertical_velocity_mps=0.0)
    st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.92)
    _publish_all_sync_sensors(st, t1)

    assert st["arbiter"].last_command.dominant_source == "AUTONOMOUS_NAV"
    assert st["land_sub"].rejected_false_positive_count >= 2
    assert sum(1 for e in safety_events if e.event_code == "CAMERA_FALSE_POSITIVE_REJECTED") >= 2

    # Bölüm C: 100 ms penceresinde tek karelik parlama/piksel sıçraması + sahte kepçe isteği
    t2 = t1 + 180.0
    st["arbiter"].set_mission_phase(MissionPhase.DESCEND_AND_ALIGN)
    st["gps"].set_simulated_position_ned(19.9, 0.0, -3.0)
    st["rad"].set_simulated_radar(surface_distance_m=3.0, vertical_velocity_mps=0.35)

    for offset in (0.0, 20.0):
        st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.95)
        _publish_all_sync_sensors(st, t2 + offset)

    # Tek karelik köşe parlama ve sahte kepçe açma enjeksiyonu
    st["cam"].set_simulated_target(detected=True, pixel_u=635.0, pixel_v=5.0, confidence=0.95)
    _publish_all_sync_sensors(st, t2 + 40.0)
    st["bus"].publish(
        Topics.ALGO_RAW_OUTPUT,
        AlgorithmOutputMsg(
            timestamp_ms=t2 + 40.0,
            source_name="PRECISION_LANDING",
            base_score=60.0,
            vx_mps=12.0,
            request_ika_release=True,
        ),
    )

    for offset in (60.0, 80.0):
        st["cam"].set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.95)
        _publish_all_sync_sensors(st, t2 + offset)

    cmd_c = st["arbiter"].last_command
    assert abs(cmd_c.vx_mps) < 0.25
    assert cmd_c.ika_claw_open_approved is False
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED


def test_scenario_9_mavlink_link_loss_and_reconnection() -> None:
    """
    Senaryo 9: MAVLink bağlantısı koptuğunda PixhawkBridge tüm hızları sıfırlamalı,
    kepçeyi 1100 PWM kilitlemeli; heartbeat dönünce bağlantıyı ve iletimi kurtarmalıdır.
    """
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    t0 = now_ms()
    st["gps"].set_simulated_position_ned(0.0, 0.0, -10.0)
    st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=65.0)
    _publish_all_sync_sensors(st, t0)

    assert st["bridge"].is_connected is True
    assert st["bridge"].last_mavlink_payload["link_healthy"] is True
    assert st["bridge"].last_mavlink_payload["vx_mps"] > 0.0

    # Bağlantı kopması enjeksiyonu
    t_loss = t0 + 20.0
    st["bridge"].simulate_link_loss(t_loss)
    assert st["bridge"].is_connected is False
    assert any(e.event_code == "PIXHAWK_LINK_LOST" for e in safety_events)

    # Kopuk hatta tehlikeli komut gelse bile güvenli sıfır/kilitli değer zorlanmalı
    t_cmd = t_loss + 10.0
    st["bus"].publish(
        Topics.FINAL_PIXHAWK_CMD,
        FinalFlightCommandMsg(
            timestamp_ms=t_cmd,
            dominant_source="PILOT",
            vx_mps=3.5,
            ika_claw_open_approved=True,
        ),
    )
    payload_lost = st["bridge"].last_mavlink_payload
    assert payload_lost["link_healthy"] is False
    assert payload_lost["vx_mps"] == 0.0 and payload_lost["vy_mps"] == 0.0 and payload_lost["vz_mps"] == 0.0
    assert payload_lost["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED

    # Heartbeat geri geldiğinde bağlantı ve komut iletimi devam etmeli
    t_reconnect = t_cmd + 20.0
    st["bridge"].simulate_heartbeat_received(t_reconnect)
    assert st["bridge"].is_connected is True
    assert any(e.event_code == "PIXHAWK_LINK_RESTORED" for e in safety_events)

    t_resume = t_reconnect + 20.0
    _publish_all_sync_sensors(st, t_resume)
    payload_resumed = st["bridge"].last_mavlink_payload
    assert payload_resumed["link_healthy"] is True
    assert payload_resumed["vx_mps"] > 0.0


def test_scenario_10_battery_warning_rtl_and_critical_emergency() -> None:
    """
    Senaryo 10: Düşük bataryada otomatik RTL + kepçe kilidi; kritik voltaj veya
    aşırı PDB sıcaklığında yatay duruş + kontrollü acil iniş zorlanmalıdır.
    """
    st = _build_full_flight_stack()
    safety_events: List[SafetyEventMsg] = []
    st["bus"].subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    t0 = now_ms()
    st["nav_sub"].set_target_waypoint(40.0, 40.0, cruise_alt_agl_m=10.0)
    st["gps"].set_simulated_position_ned(0.0, 0.0, -10.0)
    st["rad"].set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
    st["mot"].set_simulated_motor_and_imu(throttle_pct=66.0)
    _publish_all_sync_sensors(st, t0)  # HOME = (0.0, 0.0) kilitlendi

    t1 = t0 + 40.0
    st["gps"].set_simulated_position_ned(18.0, 12.0, -10.0)
    _publish_all_sync_sensors(st, t1)

    # Bölüm A: Düşük batarya uyarısı -> RTL tetiklenmesi
    t2 = t1 + 20.0
    st["bat"].set_simulated_battery(
        voltage_v=42.8, total_current_a=80.0, remaining_pct=18.0, pdb_temp_c=42.0
    )
    st["bat"].publish_once(timestamp_ms=t2)

    assert st["fault_monitor"].battery_state == "WARNING"
    assert any(e.event_code == "BATTERY_LOW_WARNING" for e in safety_events)
    assert any(e.event_code == "RTL_COMMAND_ACTIVATED" for e in safety_events)
    assert st["nav_sub"].target_ned_m[:2] == (0.0, 0.0)
    assert st["arbiter"].last_command.mission_phase == MissionPhase.RETURN_TO_HOME.value
    assert st["arbiter"].last_command.ika_claw_open_approved is False

    # Bölüm B: Kritik batarya ve yüksek PDB sıcaklığı -> Kontrollü acil iniş
    t3 = t2 + 20.0
    st["rad"].set_simulated_radar(surface_distance_m=4.0, vertical_velocity_mps=0.0)
    _publish_all_sync_sensors(st, t3)

    t4 = t3 + 20.0
    st["bat"].set_simulated_battery(
        voltage_v=40.6, total_current_a=95.0, remaining_pct=8.0, pdb_temp_c=84.0
    )
    st["bat"].publish_once(timestamp_ms=t4)

    assert st["fault_monitor"].battery_state == "CRITICAL"
    assert any(e.event_code == "BATTERY_CRITICAL_EMERGENCY" for e in safety_events)
    cmd_crit = st["arbiter"].last_command
    assert cmd_crit.dominant_source == "FAULT_GUARD_BATTERY"
    assert cmd_crit.vx_mps == 0.0 and cmd_crit.vy_mps == 0.0
    assert cmd_crit.vz_mps == 0.35
    assert cmd_crit.ika_claw_open_approved is False
    assert st["bridge"].last_mavlink_payload["claw_pwm"] == PixhawkBridge.CLAW_PWM_LOCKED


def run_fault_injection_matrix() -> List[Dict[str, Any]]:
    """Tüm hata enjeksiyonu senaryolarını (FI-01..FI-10) koşturur ve matris sonucu döndürür."""
    matrix_specs: List[tuple[str, str, str, str, str, Callable[[], None]]] = [
        (
            "FI-01",
            "Engel Kaçınma",
            "Pilot tam gaz verirken LiDAR engeli 2.2m -> 0.55m",
            "Fren Çarpanı -> 0.0",
            "Pilot komutu sönümlenir ve vx=0.0 m/s tam duruş sağlanır",
            test_scenario_2_obstacle_approach_under_pilot_control,
        ),
        (
            "FI-02",
            "Kepçe Interlock",
            "2.0m irtifada tehlikeli kepçe açma talebi vs 0.20m izin",
            "INTERLOCK_CLAW_DENIED / APPROVED",
            "Uygunsuz şartta kepçe 1100 PWM kilitli kalır; güvenli şartta 1900 PWM açılır",
            test_scenario_3_interlock_rejection_and_approval,
        ),
        (
            "FI-03",
            "Watchdog Zaman Aşımı",
            "Sensör/komut akışı 250 ms (> 200 ms) kesilir",
            "WATCHDOG_TIMEOUT",
            "EMERGENCY_HOLD fazına geçer, hızlar 0.0 olur ve kepçe kilitlenir",
            test_scenario_4_watchdog_timeout_triggers_emergency_hold,
        ),
        (
            "FI-04",
            "Ana Demo Watchdog",
            "main.py 1.0 sn kısa koşuda kesinti enjeksiyonu",
            "WATCHDOG_TIMEOUT + WATCHDOG_FAILSAFE",
            "Terminal ve SQLite kara kutuda zaman damgalı EMERGENCY_HOLD kanıtlanır",
            test_scenario_5_main_demo_short_run_watchdog_proof,
        ),
        (
            "FI-05",
            "GPS Spoofing",
            "30 ms içinde +308m sahte konum sıçraması ve kurtarma",
            "GPS_SPOOF_DETECTED -> GPS_RECOVERED",
            "Sahte konum reddedilir, EMERGENCY_HOLD aktif olur ve sonra normale döner",
            _verify_gps_spoofing_protection,
        ),
        (
            "FI-06",
            "GPS Fix / HDOP Kaybı",
            "rtk_fix_type=0, hdop=6.8 bozulması ve kurtarma",
            "GPS_FIX_LOST -> GPS_RECOVERED",
            "FAULT_GUARD_GPS ile EMERGENCY_HOLD zorlanır, fix gelince sürüş devam eder",
            _verify_gps_fix_loss_protection,
        ),
        (
            "FI-07",
            "LiDAR Körleşmesi",
            "points_count=0 / NaN ve uçuş içi veri kesilmesi + kurtarma",
            "LIDAR_BLINDED -> LIDAR_RECOVERED",
            "NaN sızıntısı önlenir, FAULT_GUARD_LIDAR EMERGENCY_HOLD ile duruş zorlar",
            test_scenario_7_lidar_blinding_and_recovery,
        ),
        (
            "FI-08",
            "Kamera False-Positive",
            "Düşük güven (0.28), yüksek irtifa (12m) ve tek kare parlama",
            "CAMERA_FALSE_POSITIVE_REJECTED",
            "Sahte iniş hedefleri ve 100 ms tek kare sıçraması/kepçe isteği elenir",
            test_scenario_8_camera_false_positive_rejection,
        ),
        (
            "FI-09",
            "MAVLink Kopma/Bağlanma",
            "Pixhawk heartbeat kaybı ve yeniden bağlantı",
            "PIXHAWK_LINK_LOST -> PIXHAWK_LINK_RESTORED",
            "Kopuk hatta hız=0 / kepçe=1100 PWM zorlanır; heartbeat ile iletim kurtarılır",
            test_scenario_9_mavlink_link_loss_and_reconnection,
        ),
        (
            "FI-10",
            "Batarya Uyarı & Kritik",
            "42.8V (%18) uyarı ve 40.6V (%8, 84°C) kritik durum",
            "BATTERY_LOW_WARNING -> BATTERY_CRITICAL_EMERGENCY",
            "Uyarıda RTL + kepçe kilidi; kritikte yatay duruş ve 0.35 m/s acil iniş",
            test_scenario_10_battery_warning_rtl_and_critical_emergency,
        ),
    ]

    results: List[Dict[str, Any]] = []
    for fid, category, injected, expected_event, behavior, fn in matrix_specs:
        passed = False
        error_msg = ""
        try:
            fn()
            passed = True
        except Exception as exc:
            error_msg = str(exc)

        results.append(
            {
                "id": fid,
                "category": category,
                "injected_fault": injected,
                "expected_event": expected_event,
                "verified_behavior": behavior,
                "passed": passed,
                "error": error_msg,
            }
        )
    return results


def format_fault_injection_matrix_markdown(results: List[Dict[str, Any]]) -> str:
    """Doğrulama matrisini Markdown tablosuna dönüştürür."""
    lines = [
        "| ID | Kategori | Enjekte Edilen Hata | Beklenen Olay | Doğrulanan Davranış | Durum |",
        "| :--- | :--- | :--- | :--- | :--- | :---: |",
    ]
    for row in results:
        status_str = "PASS" if row["passed"] else f"FAIL ({row['error']})"
        lines.append(
            f"| {row['id']} | {row['category']} | {row['injected_fault']} | "
            f"`{row['expected_event']}` | {row['verified_behavior']} | **{status_str}** |"
        )
    passed_cnt = sum(1 for r in results if r["passed"])
    lines.append(f"\nToplam Doğrulama: {passed_cnt}/{len(results)} Başarılı")
    return "\n".join(lines)


def test_scenario_11_fault_injection_verification_matrix() -> None:
    """Senaryo 11: FI-01..FI-10 hata enjeksiyonu doğrulama matrisinin tamamı geçmelidir."""
    results = run_fault_injection_matrix()
    assert len(results) == 10
    failed = [r for r in results if not r["passed"]]
    assert not failed, f"Basarisiz matris satirlari: {failed}"


import unittest


class TestPreflightScenariosSuite(unittest.TestCase):
    """Hem pytest hem de standart unittest ile çalıştırılabilen senaryo simülasyon sınıfı."""

    def test_01_descent_and_adaptive_rate(self) -> None:
        test_scenario_1_descent_and_adaptive_rate_switch()

    def test_02_obstacle_approach_under_pilot(self) -> None:
        test_scenario_2_obstacle_approach_under_pilot_control()

    def test_03_interlock_rejection_and_approval(self) -> None:
        test_scenario_3_interlock_rejection_and_approval()

    def test_04_watchdog_timeout_emergency_hold(self) -> None:
        test_scenario_4_watchdog_timeout_triggers_emergency_hold()

    def test_05_main_demo_short_run_watchdog_proof(self) -> None:
        test_scenario_5_main_demo_short_run_watchdog_proof()

    def test_06_gps_spoofing_and_fix_loss(self) -> None:
        test_scenario_6_gps_spoofing_and_fix_loss()

    def test_07_lidar_blinding_and_recovery(self) -> None:
        test_scenario_7_lidar_blinding_and_recovery()

    def test_08_camera_false_positive_rejection(self) -> None:
        test_scenario_8_camera_false_positive_rejection()

    def test_09_mavlink_link_loss_and_reconnection(self) -> None:
        test_scenario_9_mavlink_link_loss_and_reconnection()

    def test_10_battery_warning_rtl_and_critical_emergency(self) -> None:
        test_scenario_10_battery_warning_rtl_and_critical_emergency()

    def test_11_fault_injection_verification_matrix(self) -> None:
        test_scenario_11_fault_injection_verification_matrix()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Gökay İHA Uçuş Öncesi Hata Enjeksiyonu Testleri")
    parser.add_argument(
        "--matrix",
        action="store_true",
        help="FI-01..FI-10 hata enjeksiyonu doğrulama matrisini Markdown tablosu olarak yazdırır",
    )
    args, remaining = parser.parse_known_args()
    if args.matrix:
        matrix_results = run_fault_injection_matrix()
        print(format_fault_injection_matrix_markdown(matrix_results))
        if not all(r["passed"] for r in matrix_results):
            raise SystemExit(1)
    else:
        unittest.main(argv=[__file__, *remaining])

