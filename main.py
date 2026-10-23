"""
GÖKAY İHA TAKIMI - Ana Otonomi Giriş Noktası ve Canlı Terminal Simülasyonu (main.py)
28 kg MTOW Ana Taşıyıcı Drone (Mothership) + 8 kg 4x4 İKA

Tüm Pub/Sub bileşenlerini birbirine bağlar, AdaptiveRateController ile
5 Hz (Nöbet Modu) ⇄ 30 Hz (Aktif Kontrol) / 50 Hz (Motor & IMU) frekanslarını yönetir
ve terminalde adım adım tüm otonom kararları canlı olarak raporlar.
"""

import argparse
import time
from typing import Optional

from config.settings import (
    ACTIVE_CONTROL_HZ,
    ACTIVE_MOTOR_TELEMETRY_HZ,
    PASSIVE_STANDBY_HZ,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine
from core.clock import now_ms
from core.messages import (
    AlgorithmOutputMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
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
    ) -> None:
        self.simulation_mode = simulation_mode
        self.verbose_terminal = verbose_terminal
        self.bus = PubSubBus()

        # Durum izleme bayrakları (Terminalde sadece durum değişimlerini ve önemli anları basmak için)
        self._prev_active_mode: Optional[bool] = None
        self._prev_dominant_source: str = ""
        self._prev_claw_state: bool = False
        self._last_telemetry_print_ms: float = -1000.0

        # 1. Kara Kutu (SQLite + Pandas/pandasql)
        self.sql_logger: Optional[BlackBoxSqlLogger] = (
            BlackBoxSqlLogger(self.bus, db_filename=db_filename)
            if enable_sql_logger
            else None
        )

        # 2. Çekirdek: Hacimsel Merkez (Centroid TF), Zaman Eşleyici ve Adaptif Frekans
        self.tf_engine = CentroidTransformEngine()
        self.synchronizer = TimeSynchronizer(self.bus, tf_engine=self.tf_engine)
        self.rate_controller = AdaptiveRateController(
            target_waypoint_ned_m=(20.0, 0.0, -10.0)
        )

        # 3. Kontrol Katmanı: 100ms Yoğunluk Filtresi, Safety Interlock, Watchdog, Hakem, MAVLink
        self.density_filter = DensityConsensusFilter(self.bus)
        self.interlock = SafetyInterlock(self.bus)
        self.watchdog = ControlWatchdog(self.bus)
        self.arbiter = CommandArbiter(
            self.bus,
            mission_phase=MissionPhase.TAKEOFF,
            safety_filter_fn=lambda cmd: self.watchdog.enforce_command(
                self.interlock.validate_command(cmd)
            ),
        )
        self.pixhawk = PixhawkBridge(self.bus, simulation_mode=simulation_mode)

        # 4. Abone Algoritmalar (50p Otonom, 60p Hassas İniş, 80->100p Çarpışma, 100p Pilot)
        self.nav_algo = AutonomousNavSubscriber(
            self.bus, target_ned_m=(20.0, 0.0, -10.0)
        )
        self.landing_algo = PrecisionLandingSubscriber(self.bus)
        self.collision_algo = CollisionAvoidanceSubscriber(self.bus)
        self.pilot_algo = PilotCommandSubscriber(self.bus)

        # 5. Sensör Yayıncıları (Başlangıçta 5 Hz Nöbet Modunda)
        self.camera = CameraPublisher(
            self.bus, rate_hz=PASSIVE_STANDBY_HZ, simulation_mode=simulation_mode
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

        # Eşzamanlı paket ve güvenlik olaylarını dinle
        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle_rate_update)
        self.bus.subscribe(Topics.SAFETY_EVENTS, self._on_safety_event)

    def _log(self, tag: str, message: str) -> None:
        if self.verbose_terminal:
            print(f"[{now_ms():07.1f} ms] [{tag:<18}] {message}")

    def _on_safety_event(self, event: SafetyEventMsg) -> None:
        self._log(f"GUVENLIK:{event.severity}", f"{event.event_code} -> {event.description}")

    def _on_synced_bundle_rate_update(self, bundle: SyncedSensorBundle) -> None:
        """
        AdaptiveRateController kararına göre sensörleri 5 Hz (Nöbet) ile
        30 Hz (Kamera/GPS/Radar/LiDAR) ve 50 Hz (Motor/IMU) arasında geçirir.
        """
        target_ctrl_hz = self.rate_controller.evaluate_bundle(bundle)
        is_active = self.rate_controller.is_active_mode

        if is_active:
            self.camera.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.gps.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.radar.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.lidar.set_rate_hz(ACTIVE_CONTROL_HZ)
            self.motors.set_rate_hz(ACTIVE_MOTOR_TELEMETRY_HZ)
        else:
            self.camera.set_rate_hz(target_ctrl_hz)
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
                )
            else:
                self._log(
                    "FREKANS DUSURULDU",
                    f"Tehdit/Hedef uzakta ({reasons}). Raspberry Pi 4 CPU tasarrufu icin "
                    f"Kamera, GPS, Radar, LiDAR ve Motor sensorleri -> {self.camera.rate_hz:.0f} Hz Nobet Moduna cekildi.",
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
                    f"Baskin={cmd.dominant_source}(Puan={cmd.combined_effective_score:.0f}, FrenCarpani={cmd.applied_braking_factor:.2f}) -> "
                    f"Hiz(Vx={cmd.vx_mps:+.2f}, Vy={cmd.vy_mps:+.2f}, Vz={cmd.vz_mps:+.2f} m/s) | Kepce={claw_str}",
                )

    def start(self) -> None:
        """Tüm sensörleri ve Pixhawk bağlantısını başlatır."""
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
        self._log(
            "SISTEM BASLATILDI",
            f"Pixhawk 6C MAVLink baglandi. 4x Hobbywing X8 motorlar ARM edildi. "
            f"Tek Nokta (Centroid) Referansi: {self.tf_engine.centroid_xyz} m",
        )

    def stop(self) -> None:
        """Tüm sensörleri, Pixhawk soketini ve SQL Kara Kutu kaydediciyi güvenli şekilde kapatır."""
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

    def step_once(self, current_ms: Optional[float] = None) -> None:
        """
        Ana gerçek zamanlı döngünün tek bir adımı (tick).
        Zamanı gelen sensörleri yayınlar ve Watchdog kontrolünü yürütür.
        """
        ts = now_ms() if current_ms is None else current_ms
        self.motors.step_if_due(ts)
        self.gps.step_if_due(ts)
        self.radar.step_if_due(ts)
        self.lidar.step_if_due(ts)
        self.camera.step_if_due(ts)
        self.battery.step_if_due(ts)
        self.watchdog.check_timeout(ts)


def run_demo_simulation(duration_sec: float = 2.4) -> None:
    """
    Tüm algoritmaların ve güvenlik katmanlarının çalıştığını kanıtlayan
    6 aşamalı canlı terminal simülasyonu.
    """
    print("=" * 115)
    print(" GÖKAY İHA TAKIMI - 28 KG ANA DRONE & 8 KG İKA OTONOM UÇUŞ SİMÜLASYONU BAŞLIYOR ")
    print("=" * 115)

    system = GokayAutonomySystem(
        simulation_mode=True,
        enable_lidar=True,
        enable_sql_logger=True,
        db_filename="gokay_demo_run.db",
        verbose_terminal=True,
    )
    system.start()

    start_ms = now_ms()
    duration_ms = duration_sec * 1000.0
    phase_logged = set()

    try:
        while True:
            curr_ms = now_ms()
            elapsed_ms = curr_ms - start_ms
            if elapsed_ms >= duration_ms:
                break

            # ------------------------------------------------------------------
            # AŞAMA 1 (0 - 450 ms): Kalkış, 10m İrtifaya Çıkış ve 5 Hz Nöbet Modunda Hedefe İlerleme
            # ------------------------------------------------------------------
            if elapsed_ms < 450.0:
                if 1 not in phase_logged:
                    phase_logged.add(1)
                    print("\n--- [ASAMA 1] KALKIS, 10m IRTIFAYA CIKIS VE 5 Hz NOBET MODUNDA ROTA SURUSU ---")
                system.arbiter.set_mission_phase(MissionPhase.CRUISE_TO_TARGET)
                progress = elapsed_ms / 450.0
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
            # AŞAMA 2 (450 - 900 ms): Hedef Bölgeye Giriş, 30/50 Hz Aktif Moda Geçiş ve 100ms Outlier Testi
            # ------------------------------------------------------------------
            elif 450.0 <= elapsed_ms < 900.0:
                if 2 not in phase_logged:
                    phase_logged.add(2)
                    print("\n--- [ASAMA 2] KAMERADA HEDEF GORULDU -> 30/50 Hz AKTIF MOD & HASSAS INIS (60 PUAN) ---")
                system.arbiter.set_mission_phase(MissionPhase.DESCEND_AND_ALIGN)
                system.motors.set_simulated_motor_and_imu(
                    motor_rpms=(3300.0, 3300.0, 3300.0, 3300.0),
                    throttle_pct=61.0,
                    pitch_deg=-1.5,
                )
                system.gps.set_simulated_position_ned(north_m=19.6, east_m=0.1, down_m=-3.0)
                system.radar.set_simulated_radar(surface_distance_m=3.0, vertical_velocity_mps=0.35)
                system.camera.set_simulated_target(detected=True, pixel_u=332.0, pixel_v=232.0, thermal_max_temp_c=39.2)

                # 600. ms civarında 100ms Yoğunluk Filtresini kanıtlamak için tekil gürültü + sahte kepçe açma bas!
                if 580.0 <= elapsed_ms <= 610.0 and "outlier" not in phase_logged:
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
            # AŞAMA 3 (900 - 1350 ms): 0.22m İrtifaya İniş ve WGM46-A Kepçe İle 8 kg İKA'nın Bırakılması
            # ------------------------------------------------------------------
            elif 900.0 <= elapsed_ms < 1350.0:
                if 3 not in phase_logged:
                    phase_logged.add(3)
                    print("\n--- [ASAMA 3] 0.22m IRTIFADA HIZALANMA TAMAM -> WGM46-A KEPCE ACILISI (IKA BIRAKMA) ---")
                system.arbiter.set_mission_phase(MissionPhase.RELEASE_IKA)
                system.motors.set_simulated_motor_and_imu(
                    motor_rpms=(3420.0, 3420.0, 3420.0, 3420.0),
                    throttle_pct=65.0,
                    roll_deg=0.4,
                    pitch_deg=-0.3,
                )
                system.gps.set_simulated_position_ned(north_m=20.0, east_m=0.0, down_m=-0.22)
                system.radar.set_simulated_radar(surface_distance_m=0.22, vertical_velocity_mps=0.04)
                system.camera.set_simulated_target(detected=True, pixel_u=320.0, pixel_v=240.0)

            # ------------------------------------------------------------------
            # AŞAMA 4 (1350 - 1950 ms): Eve Dönüşte Pilot (100p) Tam Gaz Verirken LiDAR Engeli (3.0m -> 0.55m)
            # ------------------------------------------------------------------
            elif 1350.0 <= elapsed_ms < 1950.0:
                if 4 not in phase_logged:
                    phase_logged.add(4)
                    print("\n--- [ASAMA 4] PILOT (100 PUAN) ILERI KOMUT VERIRKEN LIDAR ENGELI YAKLASIYOR (80->100 PUAN) ---")
                system.landing_algo.release_ika_enabled = False
                system.arbiter.set_mission_phase(MissionPhase.RETURN_TO_HOME)
                system.camera.set_simulated_target(detected=False)
                system.radar.set_simulated_radar(surface_distance_m=8.0, vertical_velocity_mps=0.0)
                system.pilot_algo.set_pilot_input(active=True, vx_mps=4.0, request_ika_release=False)

                # Engel 3.2m'den 0.55m'ye doğru yaklaşsın
                sub_p = (elapsed_ms - 1350.0) / 600.0
                obs_x = max(0.55, 3.2 - sub_p * 3.0)
                system.lidar.set_simulated_obstacle((obs_x, 0.0, 0.0))

            # ------------------------------------------------------------------
            # AŞAMA 5 (1950 - 2400 ms): Sensör Kesintisi -> Watchdog (200ms) EMERGENCY_HOLD
            # ------------------------------------------------------------------
            else:
                if 5 not in phase_logged:
                    phase_logged.add(5)
                    print("\n--- [ASAMA 5] SENSOR KESINTISI SIMULASYONU -> WATCHDOG (200ms) ACIL DURUS ---")
                # Sensörleri sustur, sadece Watchdog kontrolünü çalıştır
                system.watchdog.check_timeout(curr_ms)
                time.sleep(0.02)
                continue

            system.pixhawk.simulate_heartbeat_received(curr_ms)
            system.step_once(curr_ms)
            time.sleep(0.002)
    finally:
        system.stop()

    print("\n" + "=" * 115)
    print(" KANIT VE DOĞRULAMA RAPORU (SQLite Kara Kutu & Alt Sistem İstatistikleri) ")
    print("=" * 115)
    print(f"  1. Hacimsel Merkez (Centroid) Noktası : {system.tf_engine.centroid_xyz} m")
    print(f"  2. Zaman Eşleyici (TimeSynchronizer)  : {system.synchronizer.stats['synced_bundles_published']} Eşzamanlı Paket, {system.synchronizer.stats['dropped_due_to_time_skew']} Reddedilen Skew")
    print(f"  3. 100ms Yoğunluk Filtresi            : {system.density_filter.filtered_count} Komut Filtrelendi")
    print(f"  4. Safety Interlock (WGM46-A Kepçe)   : {system.interlock.stats['denied_count']} Kez Tehlikeli Açılış Engellendi, {system.interlock.stats['approved_count']} Kez Güvenli Onay Verildi")
    print(f"  5. Watchdog (200ms Zaman Aşımı)       : {system.watchdog.trip_count} Kez Tetiklendi (Son Durum Tripped={system.watchdog.is_tripped})")
    print(f"  6. Pixhawk 6C MAVLink Köprüsü         : {system.pixhawk.sent_packet_count} MAVLink Paketi Gönderildi")
    if system.sql_logger is not None:
        safety_rows = system.sql_logger.query_sql(
            "SELECT severity, event_code, description FROM safety_events"
        )
        print(f"  7. Kara Kutu SQLite Toplam Kayıt      : {system.sql_logger.logged_count} Satır ({system.sql_logger.db_path})")
        print("  8. SQLite 'safety_events' Tablosundan Çekilen Kanıt Kayıtları:")
        if isinstance(safety_rows, list):
            for r in safety_rows:
                print(f"       -> [{r['severity']}] {r['event_code']}: {r['description']}")
        else:
            for _, r in safety_rows.iterrows():
                print(f"       -> [{r['severity']}] {r['event_code']}: {r['description']}")
    print("=" * 115)


def main() -> None:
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
