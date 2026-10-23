"""
GÖKAY İHA TAKIMI - Uçuş Öncesi Senaryo Simülasyon Testleri (Pre-Flight Scenarios)
Sahte (Fake) sensörlerle tam kapalı çevrim uçuş öncesi senaryoları doğrular:
  1. Alçalma ve 5 Hz -> 30 Hz adaptif frekans geçişi
  2. Pilot (100 puan) kontrolündeyken engel yaklaşması (80 -> 100 puan ve tam duruş)
  3. WGM46-A kepçe Safety Interlock reddi (yüksek irtifa/eğim) ve uygun şartta onayı
  4. Watchdog zaman aşımı (200 ms) tetiklenmesi ve Pixhawk güvenli duruş
"""

from config.settings import PASSIVE_STANDBY_HZ, ACTIVE_CONTROL_HZ, Topics
from core.clock import now_ms
from core.messages import FinalFlightCommandMsg, MissionPhase, SafetyEventMsg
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
    """Tüm sensör, eşleyici, algoritma, filtre, hakem, interlock ve köprü bileşenlerini kurar."""
    bus = PubSubBus()
    sync = TimeSynchronizer(bus)
    rate_ctrl = AdaptiveRateController(target_waypoint_ned_m=(20.0, 0.0, -10.0))
    density_filter = DensityConsensusFilter(bus)
    interlock = SafetyInterlock(bus)
    watchdog = ControlWatchdog(bus)

    arbiter = CommandArbiter(
        bus,
        safety_filter_fn=lambda cmd: watchdog.enforce_command(interlock.validate_command(cmd)),
    )
    bridge = PixhawkBridge(bus, simulation_mode=True)
    bridge.connect()

    nav_sub = AutonomousNavSubscriber(bus, target_ned_m=(20.0, 0.0, -10.0))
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

    # Alçalma & Hedef Görülmesi: İrtifa 3.2m'ye indi, kamera iniş işaretini gördü -> 30 Hz Aktif Mod
    t1 = t0 + 50.0
    st["gps"].set_simulated_position_ned(north_m=19.5, east_m=0.0, down_m=-3.2)
    st["rad"].set_simulated_radar(surface_distance_m=3.2, vertical_velocity_mps=0.35)
    st["cam"].set_simulated_target(detected=True, pixel_u=330.0, pixel_v=230.0, confidence=0.96)

    _publish_all_sync_sensors(st, t1)
    assert st["rate_ctrl"].current_rate_hz == ACTIVE_CONTROL_HZ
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


if __name__ == "__main__":
    unittest.main()

