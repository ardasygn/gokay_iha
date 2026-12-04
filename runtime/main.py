"""
GÖKAY İHA TAKIMI - Ana Otonomi Giriş Noktası ve Canlı Terminal Simülasyonu (runtime/main.py)
28 kg MTOW Ana Taşıyıcı Drone (Mothership) + 8 kg 4x4 İKA

Tüm Pub/Sub bileşenlerini birbirine bağlar, AdaptiveRateController ile
5 Hz (Nöbet Modu) ⇄ 30 Hz (Aktif Kontrol) / 50 Hz (Motor & IMU) frekanslarını yönetir
ve terminalde adım adım tüm otonom kararları canlı olarak raporlar.
"""

import argparse
from collections import deque
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Deque, Dict, Optional

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import (
    ACTIVE_CONTROL_HZ,
    ACTIVE_MOTOR_TELEMETRY_HZ,
    PASSIVE_STANDBY_HZ,
    SENSOR_MAX_AGE_MS,
    STORAGE_LOGS_DIR,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine
from core.clock import now_ms
from core.latest_store import LatestStore
from core.messages import (
    AlgorithmOutputMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.profiler import SystemPerformanceMonitor
from core.pubsub import PubSubBus
from core.rate_controller import AdaptiveRateController
from core.terminal import ensure_utf8_stdio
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
    BatteryPdbPublisher,
    CameraPublisher,
    GpsRtkPublisher,
    LidarPublisher,
    MotorPowerPublisher,
    RadarAltimeterPublisher,
)
from storage import BlackBoxSqlLogger
from vision.vision_worker import VisionWorker


class FlightCore:
    """
    Sabit periyotlu deterministik uçuş kontrol çekirdeği.

    Sensör callback'lerinden tamamen bağımsızdır: her tick'te yalnızca `LatestStore`'dan
    tazelik (`max_age_ms`) denetimli son değerleri okur, `TimeSynchronizer` + algoritmalar
    + `DensityConsensusFilter` + `CommandArbiter` + `SafetySupervisor` hattını yürütür
    ve `ControlWatchdog` heartbeat değerini günceller.
    """

    def __init__(
        self,
        *,
        bus: PubSubBus,
        latest_store: LatestStore,
        synchronizer: TimeSynchronizer,
        rate_controller: AdaptiveRateController,
        watchdog: ControlWatchdog,
        target_verifier: Optional[Any] = None,
        sensor_max_age_ms: Optional[Dict[str, float]] = None,
        active_tick_hz: Optional[float] = None,
    ) -> None:
        self.bus = bus
        self.latest_store = latest_store
        self.synchronizer = synchronizer
        self.rate_controller = rate_controller
        self.watchdog = watchdog
        self.target_verifier = target_verifier
        self.max_age_ms = dict(sensor_max_age_ms or SENSOR_MAX_AGE_MS)
        self.active_tick_hz = active_tick_hz

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._tick_count: int = 0
        self._last_tick_ms: float = -1e9
        self._last_tick_perf_s: Optional[float] = None
        self._last_battery_seq: int = 0
        self._vision_stale: bool = False
        self._stale_counts: Dict[str, int] = {
            "vision": 0,
            "lidar": 0,
            "gps": 0,
            "radar": 0,
            "motors": 0,
            "battery": 0,
        }
        self._tick_dt_ms: Deque[float] = deque(maxlen=2048)
        self._tick_jitter_ms: Deque[float] = deque(maxlen=2048)
        self._tick_proc_ms: Deque[float] = deque(maxlen=2048)
        self._last_bundle: Optional[SyncedSensorBundle] = None

    def target_hz(self) -> float:
        if self.rate_controller.is_active_mode and self.active_tick_hz is not None:
            return max(1.0, float(self.active_tick_hz))
        return max(1.0, float(self.rate_controller.current_rate_hz))

    def tick(self, ts_ms: Optional[float] = None) -> Optional[SyncedSensorBundle]:
        """Tek bir deterministik FlightCore kontrol adımı yürütür."""
        ts = now_ms() if ts_ms is None else float(ts_ms)
        now_perf_s = time.perf_counter()

        cam = self.latest_store.get(
            Topics.SENSOR_CAMERA,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.SENSOR_CAMERA),
        )
        lidar = self.latest_store.get(
            Topics.SENSOR_LIDAR,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.SENSOR_LIDAR),
        )
        gps = self.latest_store.get(
            Topics.SENSOR_GPS,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.SENSOR_GPS),
        )
        radar = self.latest_store.get(
            Topics.SENSOR_RADAR,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.SENSOR_RADAR),
        )
        motors = self.latest_store.get(
            Topics.SENSOR_MOTORS,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.SENSOR_MOTORS),
        )
        battery = self.latest_store.get(
            Topics.TELEMETRY_BATTERY,
            now_ms=ts,
            max_age_ms=self.max_age_ms.get(Topics.TELEMETRY_BATTERY),
        )
        bat_seq = self.latest_store.get_seq(Topics.TELEMETRY_BATTERY)

        vision_stale = cam is None
        with self._lock:
            self._vision_stale = vision_stale
            if vision_stale:
                self._stale_counts["vision"] += 1
            if lidar is None:
                self._stale_counts["lidar"] += 1
            if gps is None:
                self._stale_counts["gps"] += 1
            if radar is None:
                self._stale_counts["radar"] += 1
            if motors is None:
                self._stale_counts["motors"] += 1
            if battery is None:
                self._stale_counts["battery"] += 1

        if vision_stale and self.target_verifier is not None:
            # Görüntü bayatsa doğrulanmış hedefi de sıfırla (eski hedefe kör dalış önlenir)
            if getattr(self.target_verifier, "is_verified", False):
                self.target_verifier.reset()

        if battery is not None and bat_seq != self._last_battery_seq:
            self._last_battery_seq = bat_seq
            self.bus.publish(Topics.TELEMETRY_BATTERY, battery)

        bundle = self.synchronizer.synchronize_from_latest(
            sync_ts_ms=ts,
            camera=cam,
            gps=gps,
            radar=radar,
            motors=motors,
            lidar=lidar,
        )
        # FlightCore kalp atışını kontrol zinciri çalışmadan önce güncelle
        # (vision donmuş olsa bile FlightCore döngüsü canlıdır)
        self.watchdog.heartbeat_flight_core(ts)

        if bundle is not None:
            self.bus.publish(Topics.SYNCED_BUNDLE, bundle)

        expected_period_ms = 1000.0 / self.target_hz()
        proc_ms = (time.perf_counter() - now_perf_s) * 1000.0
        with self._lock:
            self._tick_count += 1
            self._last_tick_ms = ts
            self._tick_proc_ms.append(proc_ms)
            if bundle is not None:
                self._last_bundle = bundle
            if self._last_tick_perf_s is not None:
                dt_ms = (now_perf_s - self._last_tick_perf_s) * 1000.0
                self._tick_dt_ms.append(dt_ms)
                self._tick_jitter_ms.append(abs(dt_ms - expected_period_ms))
            self._last_tick_perf_s = now_perf_s

        return bundle

    def tick_if_due(self, current_ms: Optional[float] = None) -> Optional[SyncedSensorBundle]:
        ts = now_ms() if current_ms is None else float(current_ms)
        period_ms = 1000.0 / self.target_hz()
        if (ts - self._last_tick_ms) >= period_ms:
            return self.tick(ts)
        return None

    def start(self) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._last_tick_perf_s = None
            self._thread = threading.Thread(
                target=self._run_loop,
                name="GokayFlightCoreThread",
                daemon=True,
            )
            self._thread.start()

    def stop(self, timeout_sec: float = 1.5) -> None:
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout_sec)
        self._thread = None

    def _run_loop(self) -> None:
        next_deadline = time.perf_counter()
        last_hb_perf = next_deadline
        while not self._stop_event.is_set():
            try:
                self.tick()
                last_hb_perf = time.perf_counter()
            except Exception:
                pass
            period = 1.0 / self.target_hz()
            next_deadline += period
            now_p = time.perf_counter()
            if next_deadline < now_p - period:
                next_deadline = now_p + period
            # 5 Hz (200 ms) Nöbet Modunda da 200 ms watchdog yanlış tetiklenmesin diye
            # uzun uyku aralarında 80 ms'de bir canlılık kalp atışı gönder.
            while not self._stop_event.is_set():
                now_p = time.perf_counter()
                remaining = next_deadline - now_p
                if remaining <= 0.0:
                    break
                if (now_p - last_hb_perf) >= 0.08:
                    self.watchdog.heartbeat_flight_core(now_ms())
                    last_hb_perf = now_p
                if remaining > 0.08:
                    self._stop_event.wait(timeout=0.06)
                elif remaining > 0.017:
                    self._stop_event.wait(timeout=remaining - 0.016)
                else:
                    while not self._stop_event.is_set() and time.perf_counter() < next_deadline:
                        pass
                    break

    @property
    def tick_count(self) -> int:
        with self._lock:
            return self._tick_count

    @property
    def vision_stale(self) -> bool:
        with self._lock:
            return self._vision_stale

    @property
    def last_bundle(self) -> Optional[SyncedSensorBundle]:
        with self._lock:
            return self._last_bundle

    @property
    def stale_counts(self) -> Dict[str, int]:
        with self._lock:
            return dict(self._stale_counts)

    def get_timing_stats(self) -> Dict[str, float]:
        with self._lock:
            dts = list(self._tick_dt_ms)
            jitters = sorted(self._tick_jitter_ms)
            procs = sorted(self._tick_proc_ms)
            if not dts:
                return {
                    "tick_count": float(self._tick_count),
                    "achieved_hz": 0.0,
                    "jitter_p50_ms": 0.0,
                    "jitter_p95_ms": 0.0,
                    "jitter_p99_ms": 0.0,
                    "jitter_max_ms": 0.0,
                    "tick_proc_p95_ms": 0.0,
                }
            avg_dt = sum(dts) / len(dts)
            n = len(jitters)
            p50 = jitters[min(n - 1, max(0, int(0.50 * (n - 1))))]
            p95 = jitters[min(n - 1, max(0, int(0.95 * (n - 1))))]
            p99 = jitters[min(n - 1, max(0, int(0.99 * (n - 1))))]
            pn = len(procs)
            proc_p95 = procs[min(pn - 1, max(0, int(0.95 * (pn - 1))))] if pn else 0.0
            return {
                "tick_count": float(self._tick_count),
                "achieved_hz": round(1000.0 / avg_dt, 2) if avg_dt > 0 else 0.0,
                "jitter_p50_ms": round(p50, 4),
                "jitter_p95_ms": round(p95, 4),
                "jitter_p99_ms": round(p99, 4),
                "jitter_max_ms": round(jitters[-1], 4),
                "tick_proc_p95_ms": round(proc_p95, 4),
            }


class GokayAutonomySystem:
    """
    Gökay İHA Takımı tüm uçuş, algılama, hakem, güvenlik kilidi ve kara kutu
    alt sistemlerini tek çatı altında yöneten orkestratör sınıf.
    """

    def __init__(
        self,
        simulation_mode: bool = True,
        enable_lidar: bool = True,
        enable_sql_logger: bool = True,
        db_filename: str = "gokay_flight_log.db",
        verbose_terminal: bool = True,
        log_dir: Optional[os.PathLike] = None,
        synthetic_cv_workload: bool = False,
        profiler_sample_interval_ms: float = 1000.0,
        gazebo_sitl_mode: bool = False,
        manual_tick: bool = True,
        enable_watchdog_thread: Optional[bool] = None,
        enable_vision_thread: Optional[bool] = None,
    ) -> None:
        self.simulation_mode = simulation_mode
        self.gazebo_sitl_mode = bool(gazebo_sitl_mode)
        self.verbose_terminal = verbose_terminal
        self.manual_tick = bool(manual_tick)
        self._use_watchdog_thread = (
            (not self.manual_tick)
            if enable_watchdog_thread is None
            else bool(enable_watchdog_thread)
        )
        self._use_vision_thread = (
            (not self.manual_tick)
            if enable_vision_thread is None
            else bool(enable_vision_thread)
        )
        self.bus = PubSubBus()
        self.latest_store = LatestStore()
        self._sensor_stop_event = threading.Event()
        self._sensor_thread: Optional[threading.Thread] = None

        # Durum izleme bayrakları (Terminalde sadece durum değişimlerini ve önemli anları basmak için)
        self._prev_active_mode: Optional[bool] = None
        self._prev_dominant_source: str = ""
        self._prev_claw_state: bool = False
        self._prev_watchdog_tripped: bool = False
        self._last_telemetry_print_ms: float = -1000.0
        self.last_final_command: Optional[FinalFlightCommandMsg] = None

        # 1. Kara Kutu (SQLite + Pandas/pandasql)
        self.sql_logger: Optional[BlackBoxSqlLogger] = (
            BlackBoxSqlLogger(self.bus, db_filename=db_filename, log_dir=log_dir)
            if enable_sql_logger
            else None
        )

        # 2. Çekirdek: Hacimsel Merkez (Centroid TF), Zaman Eşleyici ve Adaptif Frekans
        self.tf_engine = CentroidTransformEngine()
        # Sensörler yalnızca LatestStore'a yazar; TimeSynchronizer sadece FlightCore tick'inde çalışır
        self.synchronizer = TimeSynchronizer(
            self.bus, tf_engine=self.tf_engine, auto_subscribe=False
        )
        self.rate_controller = AdaptiveRateController(
            target_waypoint_ned_m=(20.0, 0.0, -10.0)
        )

        # 3. Kontrol Katmanı: 100ms Yoğunluk Filtresi, Güvenlik Amiri, Hata Denetleyicisi, Watchdog, Hakem, MAVLink
        initial_phase = MissionPhase.IDLE if self.gazebo_sitl_mode else MissionPhase.TAKEOFF
        self.density_filter = DensityConsensusFilter(self.bus)
        self.interlock = SafetyInterlock(self.bus)
        self.fault_monitor = SystemFaultMonitor(self.bus)
        self.watchdog = ControlWatchdog(self.bus, auto_subscribe=False)
        self.arbiter = CommandArbiter(
            self.bus,
            mission_phase=initial_phase,
        )
        self.pixhawk = PixhawkBridge(
            self.bus,
            simulation_mode=simulation_mode,
            auto_poll_telemetry=(not self.gazebo_sitl_mode),
        )
        self.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, self._on_final_flight_command)
        self.profiler = SystemPerformanceMonitor(
            self.bus,
            rate_controller=self.rate_controller,
            rate_hz=2.0,
            resource_sample_interval_ms=profiler_sample_interval_ms,
        )

        # 4. Sensör Sağlığı, Açık Görev FSM ve Bağımsız Güvenlik Amiri (algoritmalardan ÖNCE SYNCED_BUNDLE dinler)
        self.sensor_health = SensorHealthEvaluator(self.bus, auto_subscribe=False)
        self.mission_fsm = MissionStateMachine(
            self.bus,
            self.arbiter,
            pixhawk=self.pixhawk,
            initial_phase=initial_phase,
        )
        self.safety_supervisor = SafetySupervisor(
            self.bus,
            interlock=self.interlock,
            fault_monitor=self.fault_monitor,
            watchdog=self.watchdog,
            sensor_health=self.sensor_health,
            mission_fsm=self.mission_fsm,
            pixhawk=self.pixhawk,
        )
        self.arbiter.set_safety_filter(self.safety_supervisor.enforce)

        # 5. Abone Algoritmalar (50 Öncelik Otonom, 60 Hassas İniş, 80->100 Çarpışma, 100 Pilot)
        self.nav_algo = AutonomousNavSubscriber(
            self.bus, target_ned_m=(20.0, 0.0, -10.0)
        )
        self.landing_algo = PrecisionLandingSubscriber(self.bus)
        self.collision_algo = CollisionAvoidanceSubscriber(self.bus)
        self.pilot_algo = PilotCommandSubscriber(self.bus)

        self.fault_monitor.set_callbacks(
            on_rtl_request=self._on_fault_rtl_request,
            on_evaluate_now=self.arbiter.evaluate_now,
        )
        self.fault_monitor.set_target_verifier(
            self.landing_algo.verifier, allow_vision_gps_fallback=True
        )
        self.sensor_health.set_target_verifier(self.landing_algo.verifier)
        self.mission_fsm.target_verifier = self.landing_algo.verifier
        self.mission_fsm.nav_algo = self.nav_algo
        self.mission_fsm.landing_algo = self.landing_algo
        self.safety_supervisor.nav_algo = self.nav_algo
        self.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, self.mission_fsm.on_final_command)

        # 5. Sensör Yayıncıları (Başlangıçta 5 Hz Nöbet Modunda)
        self.camera = CameraPublisher(
            self.bus,
            rate_hz=PASSIVE_STANDBY_HZ,
            simulation_mode=simulation_mode,
            synthetic_cv_workload=synthetic_cv_workload,
        )
        self.gps = GpsRtkPublisher(
            self.bus, rate_hz=PASSIVE_STANDBY_HZ, simulation_mode=simulation_mode
        )
        self.radar = RadarAltimeterPublisher(
            self.bus, rate_hz=PASSIVE_STANDBY_HZ, simulation_mode=simulation_mode
        )
        self.motors = MotorPowerPublisher(
            self.bus, rate_hz=PASSIVE_STANDBY_HZ, simulation_mode=simulation_mode
        )
        self.lidar = LidarPublisher(
            self.bus,
            rate_hz=PASSIVE_STANDBY_HZ,
            simulation_mode=simulation_mode,
            enabled=enable_lidar,
        )
        # Bağımsız 150A PDB Batarya Yayıncısı (Sabit 2 Hz, kontrol döngüsü dışı)
        self.battery = BatteryPdbPublisher(
            self.bus, rate_hz=2.0, simulation_mode=simulation_mode
        )
        self.pixhawk.attach_hardware_publishers(
            gps=self.gps,
            radar=self.radar,
            lidar=self.lidar,
            motors=self.motors,
            battery=self.battery,
        )

        # Sensörler yayınlandığında kontrol zincirini tetikleme; yalnızca LatestStore'a yaz
        for sensor_topic in (
            Topics.SENSOR_CAMERA,
            Topics.SENSOR_GPS,
            Topics.SENSOR_RADAR,
            Topics.SENSOR_MOTORS,
            Topics.SENSOR_LIDAR,
        ):
            self.bus.subscribe(
                sensor_topic,
                lambda msg, t=sensor_topic: self.latest_store.put(t, msg),
            )
        # Battery: FlightCore doğrudan LatestStore'dan okur ve yalnızca yeni seq'te yayınlar;
        # manual publish_once için battery yayınları da LatestStore'da güncel tutulur.
        self._battery_store_cb = lambda msg: self.latest_store.put(Topics.TELEMETRY_BATTERY, msg)

        # Bağımsız VisionWorker (YOLO + TargetVerifier -> yalnızca LatestStore)
        self.vision_worker = VisionWorker(
            self.camera,
            self.latest_store,
            target_verifier=self.landing_algo.verifier,
            rate_hz=PASSIVE_STANDBY_HZ,
            enable_yolo_onnx=(not simulation_mode),
        )

        # Deterministik sabit periyotlu FlightCore kontrol döngüsü
        self.flight_core = FlightCore(
            bus=self.bus,
            latest_store=self.latest_store,
            synchronizer=self.synchronizer,
            rate_controller=self.rate_controller,
            watchdog=self.watchdog,
            target_verifier=self.landing_algo.verifier,
        )

        # Eşzamanlı paket ve güvenlik olaylarını dinle
        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle_rate_update)
        self.bus.subscribe(Topics.SAFETY_EVENTS, self._on_safety_event)

    def _log(self, tag: str, message: str, timestamp_ms: Optional[float] = None) -> None:
        if self.verbose_terminal:
            ts = now_ms() if timestamp_ms is None else float(timestamp_ms)
            print(f"[{ts:07.1f} ms] [{tag:<18}] {message}")

    def _on_safety_event(self, event: SafetyEventMsg) -> None:
        self._log(
            f"GUVENLIK:{event.severity}",
            f"{event.event_code} -> {event.description}",
            timestamp_ms=event.timestamp_ms,
        )

    def _on_fault_rtl_request(self, timestamp_ms: float) -> None:
        self.nav_algo.trigger_rtl_to_home(timestamp_ms=timestamp_ms)
        self.mission_fsm.transition_to(MissionPhase.RETURN_TO_HOME, "FAULT_RTL", timestamp_ms)

    def _on_final_flight_command(self, cmd: FinalFlightCommandMsg) -> None:
        self.last_final_command = cmd
        if cmd.watchdog_tripped and not self._prev_watchdog_tripped:
            self._prev_watchdog_tripped = True
            self._prev_dominant_source = cmd.dominant_source
            payload = self.pixhawk.last_mavlink_payload or {}
            claw_pwm = payload.get("claw_pwm", PixhawkBridge.CLAW_PWM_LOCKED)
            hb_ms = (
                self.watchdog.last_trip_heartbeat_ms
                if self.watchdog.last_trip_heartbeat_ms is not None
                else self.watchdog.last_heartbeat_ms
            )
            dt_ms = (
                self.watchdog.last_trip_elapsed_ms
                if self.watchdog.last_trip_elapsed_ms is not None
                else (cmd.timestamp_ms - hb_ms)
            )
            self._log(
                "FAZ:EMERGENCY_HOLD",
                f"WATCHDOG_FAILSAFE -> Pixhawk 6C Acil Durus Zorlandi: "
                f"Hiz(Vx={cmd.vx_mps:+.2f}, Vy={cmd.vy_mps:+.2f}, Vz={cmd.vz_mps:+.2f} m/s, "
                f"Yaw={cmd.yaw_rate_dps:+.1f} dps) | Kepce=KILITLI ({claw_pwm} PWM) | "
                f"SonVeri={hb_ms:.1f}ms, dt={dt_ms:.1f}ms",
                timestamp_ms=cmd.timestamp_ms,
            )
        elif not cmd.watchdog_tripped and self._prev_watchdog_tripped:
            self._prev_watchdog_tripped = False

    def _on_synced_bundle_rate_update(self, bundle: SyncedSensorBundle) -> None:
        """
        AdaptiveRateController kararına göre sensörleri 5 Hz (Nöbet) ile
        30 Hz (Kamera/GPS/Radar/LiDAR) ve 50 Hz (Motor/IMU) arasında geçirir.
        """
        target_ctrl_hz = self.rate_controller.evaluate_bundle(bundle)
        is_active = self.rate_controller.is_active_mode

        if is_active:
            self.camera.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.vision_worker.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.gps.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.radar.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.lidar.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.motors.set_rate_hz(ACTIVE_MOTOR_TELEMETRY_HZ)
        else:
            self.camera.set_rate_hz(target_ctrl_hz)
            self.vision_worker.set_rate_hz(target_ctrl_hz)
            self.gps.set_rate_hz(target_ctrl_hz)
            self.radar.set_rate_hz(target_ctrl_hz)
            self.lidar.set_rate_hz(target_ctrl_hz)
            self.motors.set_rate_hz(target_ctrl_hz)

        # Frekans modu değiştiğinde terminale bildir
        if self._prev_active_mode is None or self._prev_active_mode != is_active:
            self._prev_active_mode = is_active
            reasons = ", ".join(self.rate_controller.active_reasons)
            if is_active:
                self._log(
                    "FREKANS YUKSELDI",
                    f"Tetikleyici ({reasons}) algilandi! "
                    f"Kamera/GPS/Radar/LiDAR -> {self.camera.rate_hz:.0f} Hz, "
                    f"Hobbywing X8 Motor/IMU -> {self.motors.rate_hz:.0f} Hz yapildi.",
                    timestamp_ms=bundle.sync_timestamp_ms,
                )
            else:
                self._log(
                    "FREKANS DUSURULDU",
                    f"Tehdit/Hedef uzakta ({reasons}). Raspberry Pi 4 CPU tasarrufu icin "
                    f"Kamera, GPS, Radar, LiDAR ve Motor sensorleri -> {self.camera.rate_hz:.0f} Hz Nobet Moduna cekildi.",
                    timestamp_ms=bundle.sync_timestamp_ms,
                )

        # Periyodik veya baskın algoritma değiştiğinde uçuş durumunu terminale bas
        cmd: Optional[FinalFlightCommandMsg] = self.arbiter.last_command
        if cmd is not None:
            source_changed = cmd.dominant_source != self._prev_dominant_source
            claw_changed = cmd.ika_claw_open_approved != self._prev_claw_state
            periodic_due = (bundle.sync_timestamp_ms - self._last_telemetry_print_ms) >= 220.0

            if source_changed or claw_changed or periodic_due:
                self._prev_dominant_source = cmd.dominant_source
                self._prev_claw_state = cmd.ika_claw_open_approved
                self._last_telemetry_print_ms = bundle.sync_timestamp_ms

                claw_str = "ACIK (1900 PWM - IKA BIRAKILDI)" if cmd.ika_claw_open_approved else "KILITLI (1100 PWM)"
                self._log(
                    f"FAZ:{cmd.mission_phase[:13]}",
                    f"Konum(N={bundle.centroid_ned_m[0]:.1f}m, Irtifa={bundle.centroid_altitude_agl_m:.2f}m) | "
                    f"Motor(Gaz=%{bundle.motors.throttle_pct:.0f}, {bundle.motors.motor_rpms[0]:.0f} RPM) | "
                    f"Baskin={cmd.dominant_source}(Oncelik={cmd.combined_effective_score:.0f}, FrenCarpani={cmd.applied_braking_factor:.2f}) -> "
                    f"Hiz(Vx={cmd.vx_mps:+.2f}, Vy={cmd.vy_mps:+.2f}, Vz={cmd.vz_mps:+.2f} m/s) | Kepce={claw_str}",
                    timestamp_ms=bundle.sync_timestamp_ms,
                )

    def _sensor_producer_loop(self) -> None:
        """Arka plan sensör döngüsü: sensörleri yalnızca LatestStore'a yazar."""
        while not self._sensor_stop_event.is_set():
            ts = now_ms()
            try:
                if not self.pixhawk.simulation_mode and self.pixhawk.auto_poll_telemetry:
                    self.pixhawk.poll_telemetry(ts)
                elif self.pixhawk.simulation_mode:
                    self.pixhawk.simulate_heartbeat_received(ts)
                for sensor, topic in (
                    (self.motors, Topics.SENSOR_MOTORS),
                    (self.gps, Topics.SENSOR_GPS),
                    (self.radar, Topics.SENSOR_RADAR),
                    (self.lidar, Topics.SENSOR_LIDAR),
                    (self.battery, Topics.TELEMETRY_BATTERY),
                ):
                    if sensor.enabled and sensor._running:
                        if (ts - sensor._last_publish_ms) >= sensor._period_ms:
                            msg = sensor.read_message(timestamp_ms=ts)
                            if msg is not None:
                                sensor._last_publish_ms = ts
                                sensor._published_count += 1
                                self.latest_store.put(topic, msg, ts_ms=ts)
                                if topic == Topics.SENSOR_MOTORS:
                                    self.bus.publish(topic, msg)
                self.profiler.step_if_due(ts)
            except Exception:
                pass
            self._sensor_stop_event.wait(timeout=0.005)

    def start(self) -> None:
        """Tüm sensörleri, Pixhawk bağlantısını ve (otomatik moddaysa) worker/FlightCore/Watchdog thread'lerini başlatır."""
        self.pixhawk.connect()
        for sensor in (
            self.camera,
            self.gps,
            self.radar,
            self.motors,
            self.lidar,
            self.battery,
        ):
            sensor.start()
        t0 = now_ms()
        self.watchdog.feed(t0)

        if self._use_vision_thread:
            self.vision_worker.start()
        if not self.manual_tick:
            self._sensor_stop_event.clear()
            self._sensor_thread = threading.Thread(
                target=self._sensor_producer_loop,
                name="GokaySensorProducerThread",
                daemon=True,
            )
            self._sensor_thread.start()
            # İlk sensör örneğini LatestStore'a koy
            for sensor, topic in (
                (self.motors, Topics.SENSOR_MOTORS),
                (self.gps, Topics.SENSOR_GPS),
                (self.radar, Topics.SENSOR_RADAR),
                (self.lidar, Topics.SENSOR_LIDAR),
                (self.battery, Topics.TELEMETRY_BATTERY),
            ):
                if sensor.enabled:
                    msg = sensor.read_message(timestamp_ms=t0)
                    if msg is not None:
                        sensor._last_publish_ms = t0
                        self.latest_store.put(topic, msg, ts_ms=t0)
            self.flight_core.start()
        if self._use_watchdog_thread:
            self.watchdog.start_monitor(poll_interval_ms=10.0)

        self._log(
            "SISTEM BASLATILDI",
            f"Pixhawk 6C MAVLink baglandi. 4x Hobbywing X8 motorlar ARM edildi. "
            f"Tek Nokta (Centroid) Referansi: {self.tf_engine.centroid_xyz} m",
        )

    def stop(self) -> None:
        """Tüm worker thread'leri, sensörleri, Pixhawk soketini ve SQL Kara Kutu kaydediciyi güvenli şekilde kapatır."""
        self.flight_core.stop()
        self.vision_worker.stop()
        self.watchdog.stop_monitor()
        self._sensor_stop_event.set()
        if self._sensor_thread is not None and self._sensor_thread.is_alive():
            self._sensor_thread.join(timeout=1.5)
        self._sensor_thread = None

        for sensor in (
            self.camera,
            self.gps,
            self.radar,
            self.motors,
            self.lidar,
            self.battery,
        ):
            sensor.stop()
        self.pixhawk.close()
        if self.sql_logger is not None:
            self.sql_logger.stop()
        self._log("SISTEM KAPATILDI", "Tum sensorler durduruldu ve Kara Kutu SQLite veritabanina kaydedildi.")

    def publish_sync_snapshot(self, timestamp_ms: Optional[float] = None) -> float:
        """
        Tüm senkronize sensörleri aynı zaman damgasıyla LatestStore'a yazar ve
        FlightCore'un tek bir deterministik tick'ini çalıştırır.
        """
        ts = (
            max(now_ms(), self.watchdog.last_heartbeat_ms + 0.1)
            if timestamp_ms is None
            else float(timestamp_ms)
        )
        self.motors.publish_once(ts)
        self.gps.publish_once(ts)
        self.radar.publish_once(ts)
        self.lidar.publish_once(ts)
        self.camera.publish_once(ts)
        self.flight_core.tick(ts)
        return ts

    def step_once(self, current_ms: Optional[float] = None) -> None:
        """
        Deterministik test ve manual_tick adımı:
        Sensörler yalnızca LatestStore'a yazar; FlightCore sabit periyodunda (veya
        kamera karesi güncellendiğinde) LatestStore'dan okuyup kontrol zincirini yürütür.
        """
        ts = now_ms() if current_ms is None else float(current_ms)
        if not self.pixhawk.simulation_mode and self.pixhawk.auto_poll_telemetry:
            self.pixhawk.poll_telemetry(ts)
        self.motors.step_if_due(ts)
        self.gps.step_if_due(ts)
        self.radar.step_if_due(ts)
        self.lidar.step_if_due(ts)
        cam_msg = None
        if not self._use_vision_thread:
            cam_msg = self.camera.step_if_due(ts)
        bat_msg = self.battery.step_if_due(ts)
        if bat_msg is not None:
            self.latest_store.put(Topics.TELEMETRY_BATTERY, bat_msg, ts_ms=ts)

        if self.manual_tick:
            if cam_msg is not None:
                self.flight_core.tick(ts)
            else:
                self.flight_core.tick_if_due(ts)
            # 5 Hz (200 ms) Nöbet Modunda normal döngü çalışırken 200 ms Watchdog
            # erken tetiklenmesin; step_once çağrılmayınca (kesinti) heartbeat durur.
            if (ts - self.watchdog.last_heartbeat_ms) >= 80.0:
                self.watchdog.heartbeat_flight_core(ts)

        if not self._use_watchdog_thread:
            self.watchdog.check_timeout(ts)
        self.profiler.step_if_due(ts)


def run_demo_simulation(
    duration_sec: float = 2.4,
    *,
    db_filename: str = "gokay_demo_run.db",
    log_dir: Optional[os.PathLike] = None,
    verbose_terminal: bool = True,
) -> GokayAutonomySystem:
    """
    Tüm algoritmaların ve güvenlik katmanlarının çalıştığını kanıtlayan
    5 aşamalı canlı terminal simülasyonu (Watchdog 200ms EMERGENCY_HOLD dahil).
    """
    if verbose_terminal:
        ensure_utf8_stdio()
        print("=" * 115)
        print(" GÖKAY İHA TAKIMI - 28 KG ANA DRONE & 8 KG İKA OTONOM UÇUŞ SİMÜLASYONU BAŞLIYOR ")
        print("=" * 115)

    # Her demo koşusu kendi temiz SQLite kara kutu kanıtını üretsin
    target_dir = Path(log_dir) if log_dir is not None else STORAGE_LOGS_DIR
    for suffix in ("", "-wal", "-shm"):
        candidate = target_dir / f"{db_filename}{suffix}"
        if candidate.exists():
            try:
                candidate.unlink()
            except OSError:
                pass

    system = GokayAutonomySystem(
        simulation_mode=True,
        enable_lidar=True,
        enable_sql_logger=True,
        db_filename=db_filename,
        verbose_terminal=verbose_terminal,
        log_dir=log_dir,
    )
    system.start()

    start_ms = now_ms()
    wd_timeout_ms = system.watchdog.timeout_ms
    requested_ms = max(0.0, float(duration_sec) * 1000.0)
    min_wd_window_ms = wd_timeout_ms + 80.0
    effective_total_ms = max(requested_ms, wd_timeout_ms + 450.0)
    if requested_ms < effective_total_ms:
        system._log(
            "BILGI:SURE_LIMITI",
            f"200ms Watchdog kaniti icin minimum demo suresi {effective_total_ms / 1000.0:.2f} sn olarak uygulandi.",
        )

    watchdog_window_ms = max(min_wd_window_ms, min(550.0, effective_total_ms * 0.22))
    cutout_elapsed_ms = effective_total_ms - watchdog_window_ms
    s1_end = cutout_elapsed_ms * 0.25
    s2_end = cutout_elapsed_ms * 0.50
    s3_end = cutout_elapsed_ms * 0.72
    outlier_trigger_ms = s1_end + 0.30 * (s2_end - s1_end)

    phase_logged = set()
    cut_ts: Optional[float] = None
    post_trip_ticks = 0

    try:
        while True:
            curr_ms = now_ms()
            elapsed_ms = curr_ms - start_ms

            # ------------------------------------------------------------------
            # AŞAMA 1: Kalkış, 10m İrtifaya Çıkış ve 5 Hz Nöbet Modunda Hedefe İlerleme
            # ------------------------------------------------------------------
            if elapsed_ms < s1_end:
                if 1 not in phase_logged:
                    phase_logged.add(1)
                    if verbose_terminal:
                        print("\n--- [ASAMA 1] KALKIS, 10m IRTIFAYA CIKIS VE 5 Hz NOBET MODUNDA ROTA SURUSU ---")
                    system.mission_fsm.transition_to(MissionPhase.CRUISE_TO_TARGET, "DEMO_ASAMA_1_SEYIR", curr_ms)
                progress = elapsed_ms / max(1.0, s1_end)
                north_pos = -25.0 + (progress * 15.0)  # -25m'den -10m'ye ilerliyor
                system.motors.set_simulated_motor_and_imu(
                    motor_rpms=(3650.0, 3650.0, 3650.0, 3650.0),
                    motor_currents_a=(19.5, 19.5, 19.5, 19.5),
                    throttle_pct=68.0,
                    pitch_deg=-4.0,
                )
                system.gps.set_simulated_position_ned(north_m=north_pos, east_m=0.0, down_m=-10.0)
                system.radar.set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
                system.camera.set_simulated_target(detected=False)
                system.lidar.set_simulated_obstacle((99.0, 0.0, 0.0))

            # ------------------------------------------------------------------
            # AŞAMA 2: Hedef Bölgeye Giriş, 30/50 Hz Aktif Moda Geçiş ve 100ms Outlier Testi
            # ------------------------------------------------------------------
            elif elapsed_ms < s2_end:
                system.motors.set_simulated_motor_and_imu(
                    motor_rpms=(3300.0, 3300.0, 3300.0, 3300.0),
                    throttle_pct=61.0,
                    pitch_deg=-1.5,
                )
                system.gps.set_simulated_position_ned(north_m=19.6, east_m=0.1, down_m=-3.0)
                system.radar.set_simulated_radar(surface_distance_m=3.0, vertical_velocity_mps=0.35)
                system.camera.set_simulated_target(
                    detected=True, pixel_u=332.0, pixel_v=232.0, confidence=0.96, thermal_max_temp_c=39.2
                )
                if 2 not in phase_logged:
                    phase_logged.add(2)
                    if verbose_terminal:
                        print("\n--- [ASAMA 2] KAMERADA HEDEF GORULDU -> 30/50 Hz AKTIF MOD & HASSAS INIS (60 ONCELIK) ---")
                    system.mission_fsm.transition_to(MissionPhase.TARGET_VERIFY, "DEMO_ASAMA_2_HEDEF", curr_ms)

                # 100ms Yoğunluk Filtresini kanıtlamak için tekil gürültü + sahte kepçe açma bas
                if elapsed_ms >= outlier_trigger_ms and "outlier" not in phase_logged:
                    phase_logged.add("outlier")
                    system._log(
                        "TEST:100ms FILTRE",
                        "Algoritma hattina anlik hatali sicrama (Vx=+15.0 m/s ve Kepce=True) enjekte edildi!",
                    )
                    system.bus.publish(
                        Topics.ALGO_RAW_OUTPUT,
                        AlgorithmOutputMsg(
                            timestamp_ms=curr_ms,
                            source_name="PRECISION_LANDING",
                            base_score=60.0,
                            vx_mps=15.0,
                            request_ika_release=True,
                        ),
                    )
                    # Ayrıca 3.0m irtifada kepçe açma talebi geldiğinde SafetyInterlock'un reddettiğini göster
                    system.pilot_algo.set_pilot_input(active=True, vx_mps=0.5, request_ika_release=True)
                else:
                    system.pilot_algo.set_pilot_input(active=False)

            # ------------------------------------------------------------------
            # AŞAMA 3: 0.22m İrtifaya İniş ve WGM46-A Kepçe İle 8 kg İKA'nın Bırakılması
            # ------------------------------------------------------------------
            elif elapsed_ms < s3_end:
                system.motors.set_simulated_motor_and_imu(
                    motor_rpms=(3420.0, 3420.0, 3420.0, 3420.0),
                    throttle_pct=65.0,
                    roll_deg=0.4,
                    pitch_deg=-0.3,
                )
                system.gps.set_simulated_position_ned(north_m=20.0, east_m=0.0, down_m=-0.22)
                system.radar.set_simulated_radar(surface_distance_m=0.22, vertical_velocity_mps=0.04)
                system.camera.set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0, confidence=0.97)
                if 3 not in phase_logged:
                    phase_logged.add(3)
                    if verbose_terminal:
                        print("\n--- [ASAMA 3] 0.22m IRTIFADA HIZALANMA TAMAM -> WGM46-A KEPCE ACILISI (IKA BIRAKMA) ---")
                    system.mission_fsm.transition_to(MissionPhase.RELEASE_IKA, "DEMO_ASAMA_3_BIRAKMA", curr_ms)
                    # Kısa demolarda bile çok kareli hedef doğrulama + 5 kriterli bırakma onayını deterministik tamamla
                    for step_snap in range(6):
                        if system.mission_fsm.release_confirmed:
                            break
                        system.publish_sync_snapshot(curr_ms + 1.0 + step_snap * 2.0)

            # ------------------------------------------------------------------
            # AŞAMA 4: Eve Dönüşte Pilot (100 Öncelik) Tam Gaz Verirken LiDAR Engeli (3.2m -> 0.55m)
            # ------------------------------------------------------------------
            elif elapsed_ms < cutout_elapsed_ms:
                if 4 not in phase_logged:
                    phase_logged.add(4)
                    if verbose_terminal:
                        print("\n--- [ASAMA 4] PILOT (100 ONCELIK) ILERI KOMUT VERIRKEN LIDAR ENGELI YAKLASIYOR (80->100 ONCELIK) ---")
                    system.landing_algo.release_ika_enabled = False
                    system.mission_fsm.transition_to(MissionPhase.RETURN_TO_HOME, "DEMO_ASAMA_4_DONUS", curr_ms)
                system.camera.set_simulated_target(detected=False)
                system.radar.set_simulated_radar(surface_distance_m=8.0, vertical_velocity_mps=0.0)
                system.pilot_algo.set_pilot_input(active=True, vx_mps=4.0, request_ika_release=False)

                # Engel 3.2m'den 0.55m'ye doğru yaklaşsın
                sub_p = (elapsed_ms - s3_end) / max(1.0, cutout_elapsed_ms - s3_end)
                obs_x = max(0.55, 3.2 - sub_p * 3.0)
                system.lidar.set_simulated_obstacle((obs_x, 0.0, 0.0))

            # ------------------------------------------------------------------
            # AŞAMA 5: Sensör/Komut Kesintisi -> Watchdog (200ms) EMERGENCY_HOLD
            # ------------------------------------------------------------------
            else:
                if 5 not in phase_logged:
                    phase_logged.add(5)
                    cut_ts = system.publish_sync_snapshot()
                    system.pilot_algo.set_pilot_input(active=False)
                    if verbose_terminal:
                        print("\n--- [ASAMA 5] SENSOR / KOMUT KESINTISI SIMULASYONU -> WATCHDOG (200ms) EMERGENCY_HOLD ---")
                    system._log(
                        "KESINTI BASLADI",
                        f"Tum sensor ve komut akisi kesildi! Son gecerli besleme: t={cut_ts:.1f} ms | "
                        f"Watchdog esigi: {wd_timeout_ms:.1f} ms",
                        timestamp_ms=cut_ts,
                    )

                assert cut_ts is not None
                check_ts = now_ms()
                silence_ms = check_ts - cut_ts
                system.pixhawk.simulate_heartbeat_received(check_ts)

                if 100.0 <= silence_ms < wd_timeout_ms and "wd_precheck" not in phase_logged:
                    phase_logged.add("wd_precheck")
                    system._log(
                        "WATCHDOG IZLEME",
                        f"Kesinti suruyor: dt={silence_ms:.1f} ms < {wd_timeout_ms:.1f} ms "
                        f"(Henuz esik asilmadi, izleniyor...)",
                        timestamp_ms=check_ts,
                    )

                system.watchdog.check_timeout(check_ts)
                if system.watchdog.is_tripped:
                    post_trip_ticks += 1

                if (
                    system.watchdog.is_tripped
                    and post_trip_ticks >= 2
                    and (check_ts - start_ms) >= effective_total_ms
                ) or silence_ms >= (wd_timeout_ms + 300.0):
                    break

                time.sleep(0.02 if system.watchdog.is_tripped else 0.004)
                continue

            system.pixhawk.simulate_heartbeat_received(curr_ms)
            system.step_once(curr_ms)
            time.sleep(0.002)
    finally:
        system.profiler.publish_once()
        system.stop()

    if verbose_terminal:
        hb_ms = system.watchdog.last_trip_heartbeat_ms
        trip_ms = system.watchdog.last_trip_timestamp_ms
        dt_ms = system.watchdog.last_trip_elapsed_ms
        wd_detail = (
            f"Son Besleme t={hb_ms:.1f} ms -> Tetikleme t={trip_ms:.1f} ms "
            f"(dt={dt_ms:.1f} ms > {wd_timeout_ms:.1f} ms) -> EMERGENCY_HOLD"
            if hb_ms is not None and trip_ms is not None and dt_ms is not None
            else f"Son Durum Tripped={system.watchdog.is_tripped}"
        )

        print("\n" + "=" * 115)
        print(" KANIT VE DOĞRULAMA RAPORU (SQLite Kara Kutu & Alt Sistem İstatistikleri) ")
        print("=" * 115)
        print(f"  1. Hacimsel Merkez (Centroid) Noktası : {system.tf_engine.centroid_xyz} m")
        print(f"  2. Zaman Eşleyici (TimeSynchronizer)  : {system.synchronizer.stats['synced_bundles_published']} Eşzamanlı Paket, {system.synchronizer.stats['dropped_due_to_time_skew']} Reddedilen Skew")
        print(f"  3. 100ms Yoğunluk Filtresi            : {system.density_filter.filtered_count} Komut Filtrelendi")
        print(f"  4. Safety Interlock (WGM46-A Kepçe)   : {system.interlock.stats['denied_count']} Kez Tehlikeli Açılış Engellendi, {system.interlock.stats['approved_count']} Kez Güvenli Onay Verildi")
        print(f"  5. Watchdog (200ms Zaman Aşımı)       : {system.watchdog.trip_count} Kez Tetiklendi (Tripped={system.watchdog.is_tripped} | {wd_detail})")
        print(f"  6. Pixhawk 6C MAVLink Köprüsü         : {system.pixhawk.sent_packet_count} MAVLink Paketi Gönderildi")
        if system.sql_logger is not None:
            safety_rows = system.sql_logger.query_sql(
                "SELECT timestamp_ms, severity, event_code, description FROM safety_events ORDER BY id ASC"
            )
            wd_cmd_rows = system.sql_logger.query_sql(
                "SELECT timestamp_ms, dominant_source, vx_mps, vy_mps, vz_mps, "
                "ika_claw_open_approved, mission_phase "
                "FROM final_commands WHERE watchdog_tripped = 1 ORDER BY id ASC LIMIT 1"
            )
            safety_list = safety_rows if isinstance(safety_rows, list) else safety_rows.to_dict("records")
            wd_cmd_list = wd_cmd_rows if isinstance(wd_cmd_rows, list) else wd_cmd_rows.to_dict("records")

            print(f"  7. Kara Kutu SQLite Toplam Kayıt      : {system.sql_logger.logged_count} Satır ({system.sql_logger.db_path})")
            print("  8. SQLite 'safety_events' Tablosundan Çekilen Kanıt Kayıtları:")
            for r in safety_list:
                print(f"       -> [t={r['timestamp_ms']:07.1f} ms] [{r['severity']}] {r['event_code']}: {r['description']}")
            print("  9. SQLite 'final_commands' Tablosundan Watchdog EMERGENCY_HOLD Kanıtı:")
            if wd_cmd_list:
                wc = wd_cmd_list[0]
                claw_label = "ACIK" if wc["ika_claw_open_approved"] else "KILITLI"
                print(
                    f"       -> [t={wc['timestamp_ms']:07.1f} ms] Faz={wc['mission_phase']} | "
                    f"Kaynak={wc['dominant_source']} | Hiz=({wc['vx_mps']:+.2f}, {wc['vy_mps']:+.2f}, {wc['vz_mps']:+.2f} m/s) | "
                    f"Kepce={claw_label}"
                )
            else:
                print("       -> (Watchdog EMERGENCY_HOLD kaydi bulunamadi!)")

        perf = system.profiler.get_summary(sql_logger=system.sql_logger)
        st_5 = perf["standby_5hz"]
        ac_30 = perf["active_30_50hz"]
        gpu_str = (
            f"{perf['gpu_backend']} | Kullanim=%{perf['gpu_util_pct']:.1f} | VRAM={perf['gpu_mem_mb']:.0f} MB"
            if perf["gpu_util_pct"] is not None and perf["gpu_mem_mb"] is not None
            else (
                f"{perf['gpu_backend']} | GPU Bellek={perf['gpu_mem_mb']:.0f} MB"
                if perf["gpu_mem_mb"] is not None
                else perf["gpu_backend"]
            )
        )
        temp_str = f"{perf['cpu_temp_c']:.1f}°C" if perf["cpu_temp_c"] is not None else "N/A"
        print("  10. Performans, Frekans (5/30/50 Hz) ve Kaynak Kullanımı Raporu:")
        print(
            f"       -> Platform / Donanım   : {perf['platform_tag']} | "
            f"RPi={perf['is_raspberry_pi']} (Temp={temp_str}, Throttle={perf['rpi_throttled_hex']}) | GPU={gpu_str}"
        )
        print(
            f"       -> Gerçekleşen Frekans  : Nöbet(Hedef 5Hz)={st_5['achieved_sensor_hz']:.1f} Hz | "
            f"Aktif Sensör(Hedef 30Hz)={ac_30['achieved_sensor_hz']:.1f} Hz | "
            f"Aktif Motor(Hedef 50Hz)={ac_30['achieved_motor_hz']:.1f} Hz"
        )
        print(
            f"       -> CPU & Bellek (RAM)   : Süreç CPU=%{perf['cpu_process_pct']:.2f} (Sistem=%{perf['cpu_system_pct']:.1f}%) | "
            f"RAM RSS={perf['ram_rss_mb']:.1f} MB (Tepe={perf['peak_ram_rss_mb']:.1f} MB, Sistem=%{perf['ram_system_pct']:.1f}%)"
        )
        fp = perf["frame_proc"]
        e2e = perf["e2e_cmd"]
        tel = perf["telemetry"]
        print(
            f"       -> Kare+TF İşleme (ms) : Ort={fp['avg']:.3f} | P95={fp['p95']:.3f} | Max={fp['max']:.3f} ms"
        )
        print(
            f"       -> E2E Komut Gecikmesi  : Ort={e2e['avg']:.3f} | P95={e2e['p95']:.3f} | Max={e2e['max']:.3f} ms (Sensör -> Pixhawk MAVLink)"
        )
        print(
            f"       -> Telemetri Gecikmesi  : Pub/Sub Ort={tel['avg']:.3f} | P95={tel['p95']:.3f} ms | "
            f"SQLite Kuyruk={perf['sql_queue_latency_ms']:.3f} ms"
        )
        fsm_hist = system.mission_fsm.phase_history
        visited = [fsm_hist[0][1]] + [h[2] for h in fsm_hist] if fsm_hist else [system.mission_fsm.current_phase.value]
        health_snap = system.sensor_health.last_snapshot
        health_str = health_snap.summary_text if health_snap is not None else "NOMINAL"
        rel_rep = system.mission_fsm.last_release_report
        rel_details = rel_rep.details if rel_rep is not None else "HENUZ_TETIKLENMEDI"
        print("  11. Otonom Görev FSM, Sensör Sağlığı ve Karar Denetimi:")
        print(
            f"       -> Aktif / Gezilen Faz : {system.mission_fsm.current_phase.value} | "
            f"Gecis={' -> '.join(visited)}"
        )
        print(
            f"       -> Bırakma Kriterleri  : Onay={system.mission_fsm.release_confirmed} | "
            f"Kilit={system.mission_fsm.release_lockout} | Olcum={rel_details}"
        )
        print(
            f"       -> Sensör & Denetim    : {health_str} | "
            f"AmirMudahalesi={system.safety_supervisor.intervention_count} | "
            f"KararKaydi={system.safety_supervisor.audit_count}"
        )
        print("=" * 115)

    return system


def main() -> None:
    ensure_utf8_stdio()
    parser = argparse.ArgumentParser(description="Gökay İHA Takımı Otonomi Sistemi")
    parser.add_argument(
        "--sim-duration-sec",
        type=float,
        default=2.4,
        help="Simülasyon çalışma süresi (saniye)",
    )
    args = parser.parse_args()
    run_demo_simulation(duration_sec=args.sim_duration_sec)


if __name__ == "__main__":
    main()
