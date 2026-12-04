"""
GÖKAY İHA TAKIMI - Gerçek Zamanlı Kontrol Döngüsü, ZeroMQ Çok Süreçli Mimari,
MsgPack Serileştirme ve Eksik Alt Sistem Birim Testleri
"""

import dataclasses
from pathlib import Path
import tempfile
import time
import unittest

import msgpack

from algorithms.collision_avoidance import CollisionAvoidanceSubscriber
from algorithms.precision_landing import PrecisionLandingSubscriber
from config.settings import (
    ACTIVE_CONTROL_HZ,
    BASE_SCORES,
    COLLISION_STOP_DIST_M,
    COLLISION_WARN_DIST_M,
    Topics,
)
from control.arbiter import CommandArbiter
from control.density_filter import DensityConsensusFilter
from control.pixhawk_bridge import PixhawkBridge
from core.clock import now_ms
from core.latest_store import LatestStore
from core.messages import (
    MESSAGE_SCHEMA_VERSION,
    AlgorithmOutputMsg,
    BatteryStatusMsg,
    CameraFrameMsg,
    DecisionAuditMsg,
    EmergencyOverrideMsg,
    FinalFlightCommandMsg,
    FlightCoreHeartbeatMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MissionPhase,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SafetyEventMsg,
    SyncedSensorBundle,
    SystemHealthMsg,
    deserialize_msgpack,
    message_from_dict,
    serialize_msgpack,
)
from core.pubsub import PubSubBus
from core.zmq_bus import ZmqBus
from runtime.main import GokayAutonomySystem
from runtime.run_multiprocess import MultiprocessOrchestrator


def _make_bundle(
    *,
    bundle_id: int = 1,
    ts_ms: float = 1000.0,
    alt_m: float = 5.0,
    throttle_pct: float = 65.0,
    target_detected: bool = False,
    target_u: float = 320.0,
    target_v: float = 240.0,
    target_conf: float = 0.0,
    target_offset: tuple[float, float, float] | None = None,
    obstacle_vec: tuple[float, float, float] | None = None,
    obstacle_dist: float = 99.0,
    vz_radar_mps: float = 0.0,
) -> SyncedSensorBundle:
    cam = CameraFrameMsg(
        timestamp_ms=ts_ms,
        frame_id=bundle_id,
        target_detected=target_detected,
        target_pixel_u=target_u,
        target_pixel_v=target_v,
        target_confidence=target_conf,
        capture_perf_ns=123456789,
    )
    gps = GpsRtkMsg(timestamp_ms=ts_ms, north_m=19.5, east_m=0.0, down_m=-alt_m)
    rad = RadarAltimeterMsg(
        timestamp_ms=ts_ms,
        surface_distance_m=alt_m,
        vertical_velocity_mps=vz_radar_mps,
    )
    mot = MotorPowerStateMsg(
        timestamp_ms=ts_ms,
        motor_rpms=(3400.0, 3400.0, 3400.0, 3400.0),
        motor_currents_a=(18.0, 18.0, 18.0, 18.0),
        throttle_pct=throttle_pct,
    )
    lid = (
        LidarScanMsg(
            timestamp_ms=ts_ms,
            min_distance_m=obstacle_dist,
            obstacle_Vector_frd_m=obstacle_vec,
            points_count=64,
        )
        if obstacle_vec is not None
        else None
    )
    return SyncedSensorBundle(
        bundle_id=bundle_id,
        sync_timestamp_ms=ts_ms,
        max_time_skew_ms=1.0,
        camera=cam,
        gps=gps,
        radar=rad,
        motors=mot,
        lidar=lid,
        centroid_ned_m=(19.5, 0.0, -alt_m),
        centroid_altitude_agl_m=alt_m,
        target_offset_from_centroid_m=target_offset,
        obstacle_from_centroid_m=obstacle_vec,
        obstacle_distance_from_centroid_m=obstacle_dist,
    )


class TestRealtimeAndMultiprocessSuite(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. Vision donması (inproc ve multiprocess)
    # ------------------------------------------------------------------
    def test_01_vision_freeze_inproc(self) -> None:
        system = GokayAutonomySystem(
            simulation_mode=True,
            enable_lidar=True,
            enable_sql_logger=False,
            verbose_terminal=False,
            manual_tick=False,
        )
        # 30 Hz Aktif Moda geçir
        system.gps.set_simulated_position_ned(19.5, 0.0, -3.0)
        system.radar.set_simulated_radar(surface_distance_m=3.0, vertical_velocity_mps=0.1)
        system.motors.set_simulated_motor_and_imu(throttle_pct=64.0)
        system.camera.set_simulated_target(detected=True, confidence=0.96, thermal_max_temp_c=39.0)

        freeze_state = {"done": False}

        def _hook(frame: CameraFrameMsg) -> CameraFrameMsg:
            # İlk kareleri hızlı geçir, sonra YOLO 500 ms donsun
            if frame.frame_id >= 4 and not freeze_state["done"]:
                freeze_state["done"] = True
                time.sleep(0.55)
            return frame

        system.vision_worker.set_inference_hook(_hook)
        system.start()
        try:
            time.sleep(1.3)
            stats = system.flight_core.get_timing_stats()
            stale_vision = system.flight_core.stale_counts["vision"]
            last_bundle = system.flight_core.last_bundle
            wd_tripped = system.watchdog.is_tripped
        finally:
            system.stop()

        self.assertTrue(freeze_state["done"])
        self.assertGreater(stale_vision, 0, "YOLO 500ms dondugunda hedef bayat sayilmaliydi")
        self.assertGreaterEqual(stats["achieved_hz"], ACTIVE_CONTROL_HZ * 0.90)
        self.assertLessEqual(stats["achieved_hz"], ACTIVE_CONTROL_HZ * 1.10)
        self.assertFalse(wd_tripped, "Vision donmasi watchdog'u tetiklememeli")
        self.assertIsNotNone(last_bundle)

    def test_02_vision_freeze_multiprocess(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            orch = MultiprocessOrchestrator(
                simulation_mode=True,
                db_filename="mp_vision_freeze.db",
                log_dir=Path(tmpdir),
                base_port=5710,
                namespace="t02_vfreeze",
                sim_target_detected=True,
                vision_hz=ACTIVE_CONTROL_HZ,
                vision_freeze_after_sec=0.45,
                vision_freeze_duration_sec=0.60,
            )
            reports = orch.run_for(2.0)

        fc = reports["flight_core_proc"]
        wd = reports["watchdog_proc"]
        vp = reports["vision_proc"]
        self.assertTrue(vp["freeze_injected"])
        self.assertGreater(fc["vision_stale_ticks"], 0, "Multiprocess modda da hedef bayat sayilmali")
        self.assertGreaterEqual(fc["active_tick_count"], 20)
        self.assertGreaterEqual(fc["active_achieved_hz"], ACTIVE_CONTROL_HZ * 0.90)
        self.assertLessEqual(fc["active_achieved_hz"], ACTIVE_CONTROL_HZ * 1.10)
        self.assertEqual(wd["trip_count"], 0, "Vision donmasinda watchdog_proc tetiklenmemeli")

    # ------------------------------------------------------------------
    # 2. FlightCore donması -> <= 250 ms EMERGENCY_HOLD & 1100 PWM
    # ------------------------------------------------------------------
    def test_03_flight_core_freeze_inproc_and_multiprocess(self) -> None:
        # (A) Inproc: watchdog ayrı thread'de izlerken FlightCore durursa <=250ms EMERGENCY_HOLD
        sys_in = GokayAutonomySystem(
            simulation_mode=True,
            enable_lidar=True,
            enable_sql_logger=False,
            verbose_terminal=False,
            manual_tick=False,
        )
        sys_in.start()
        try:
            time.sleep(0.25)
            # FlightCore durdurulur (takılma/çökme simülasyonu); watchdog thread çalışmaya devam eder
            t_freeze = now_ms()
            sys_in.flight_core.stop()
            deadline = time.monotonic() + 0.35
            while not sys_in.watchdog.is_tripped and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertTrue(sys_in.watchdog.is_tripped)
            self.assertIsNotNone(sys_in.watchdog.last_trip_timestamp_ms)
            trip_delay = float(sys_in.watchdog.last_trip_timestamp_ms) - t_freeze
            self.assertLessEqual(trip_delay, 250.0)
            payload = sys_in.pixhawk.last_mavlink_payload
            self.assertIsNotNone(payload)
            self.assertEqual(payload["claw_pwm"], PixhawkBridge.CLAW_PWM_LOCKED)
            self.assertEqual(payload["vx_mps"], 0.0)
            self.assertTrue(payload["watchdog_tripped"])
        finally:
            sys_in.stop()

        # (B) Multiprocess: flight_core_proc donduruldugunda <= 250 ms icinde EMERGENCY_HOLD
        with tempfile.TemporaryDirectory() as tmpdir:
            orch = MultiprocessOrchestrator(
                simulation_mode=True,
                db_filename="mp_fc_freeze.db",
                log_dir=Path(tmpdir),
                base_port=5740,
                namespace="t03_fcfreeze",
                sim_target_detected=True,
                flight_core_freeze_after_sec=0.80,
                flight_core_freeze_duration_sec=0.60,
            )
            reports = orch.run_for(2.0)

        wd = reports["watchdog_proc"]
        mv = reports["mavlink_proc"]
        self.assertGreaterEqual(wd["trip_count"], 1)
        self.assertIsNotNone(wd["first_trip_dt_ms"])
        self.assertLessEqual(wd["first_trip_dt_ms"], 250.0)
        self.assertGreaterEqual(mv["override_count"], 1)
        self.assertTrue(
            any(ev["claw_pwm"] == 1100 for ev in mv["emergency_events"]),
            "EMERGENCY_HOLD sirasinda kepce 1100 PWM olmali",
        )

    # ------------------------------------------------------------------
    # 3. mavlink_proc komut kesintisinde KENDİ İÇİNDE güvenli moda geçmeli
    # ------------------------------------------------------------------
    def test_04_mavlink_proc_command_cutout_self_failsafe(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            orch = MultiprocessOrchestrator(
                simulation_mode=True,
                db_filename="mp_mav_cutout.db",
                log_dir=Path(tmpdir),
                base_port=5770,
                namespace="t04_mavself",
                sim_target_detected=True,
                enable_watchdog_proc=False,  # watchdog_proc yokken bile mavlink_proc kendini korumali!
                flight_core_freeze_after_sec=0.80,
                flight_core_freeze_duration_sec=0.65,
            )
            reports = orch.run_for(2.0)

        mv = reports["mavlink_proc"]
        self.assertGreaterEqual(mv["cmd_rx_count"], 1, "Kesinti oncesi normal komut akmis olmali")
        self.assertGreaterEqual(mv["self_failsafe_count"], 1)
        self.assertIsNotNone(mv["self_failsafe_latency_ms"])
        self.assertLessEqual(mv["self_failsafe_latency_ms"], 260.0)
        self.assertTrue(
            any(
                ev["source"] == "MAVLINK_PROC_SELF_FAILSAFE" and ev["claw_pwm"] == 1100
                for ev in mv["emergency_events"]
            )
        )

    # ------------------------------------------------------------------
    # 4. Bayat veri (LatestStore + ZmqBus CONFLATE) & kayıpsız SAFETY_EVENTS
    # ------------------------------------------------------------------
    def test_05_stale_data_latest_store_conflate_and_lossless_safety_events(self) -> None:
        # LatestStore: O(1) referans ve bayat veri eleme
        store = LatestStore()
        cam_msg = CameraFrameMsg(timestamp_ms=1000.0, frame_id=7, target_detected=True)
        store.put(Topics.SENSOR_CAMERA, cam_msg, ts_ms=1000.0)
        got_fresh = store.get(Topics.SENSOR_CAMERA, now_ms=1120.0, max_age_ms=150.0)
        self.assertIs(got_fresh, cam_msg)
        got_stale = store.get(Topics.SENSOR_CAMERA, now_ms=1160.0, max_age_ms=150.0)
        self.assertIsNone(got_stale)

        # ZmqBus CONFLATE=1 (sensörlerde eskiyi ele) & NO-CONFLATE (SAFETY_EVENTS kayıpsız)
        pub_bus = ZmqBus(base_port=5800, namespace="t05_zmq", deliver_local=False)
        sub_bus = ZmqBus(base_port=5800, namespace="t05_zmq", deliver_local=False)
        try:
            cams_rx: list[CameraFrameMsg] = []
            events_rx: list[SafetyEventMsg] = []
            pub_bus.ensure_publisher(Topics.SENSOR_CAMERA)
            pub_bus.ensure_publisher(Topics.SAFETY_EVENTS)
            sub_bus.subscribe(Topics.SENSOR_CAMERA, cams_rx.append)
            sub_bus.subscribe(Topics.SAFETY_EVENTS, events_rx.append)
            time.sleep(0.25)  # ZeroMQ PUB-SUB abonelik el sıkışması (slow joiner önlemi)

            for i in range(1, 11):
                pub_bus.publish(Topics.SENSOR_CAMERA, CameraFrameMsg(timestamp_ms=1000.0 + i, frame_id=i))
            for i in range(20):
                pub_bus.publish(
                    Topics.SAFETY_EVENTS,
                    SafetyEventMsg(
                        timestamp_ms=2000.0 + i,
                        severity="WARNING",
                        event_code=f"EV_{i:02d}",
                        description="lossless",
                    ),
                )

            time.sleep(0.05)  # Tüm TCP çerçevelerinin alıcı kuyruğuna inmesi için kısa bekleme
            deadline = time.monotonic() + 1.0
            while (len(events_rx) < 20 or len(cams_rx) < 1) and time.monotonic() < deadline:
                sub_bus.poll(timeout_ms=10)
                time.sleep(0.01)

            self.assertEqual(len(events_rx), 20, "SAFETY_EVENTS mesajlari kaybolmamali")
            self.assertEqual([e.event_code for e in events_rx], [f"EV_{i:02d}" for i in range(20)])
            self.assertGreaterEqual(len(cams_rx), 1)
            self.assertLess(len(cams_rx), 10, "CONFLATE=1 eski kamera karelerini elemeli")
            self.assertEqual(cams_rx[-1].frame_id, 10)
        finally:
            sub_bus.close()
            pub_bus.close()

    # ------------------------------------------------------------------
    # 5. Tüm core/messages.py tipleri için MsgPack roundtrip ve schema_v
    # ------------------------------------------------------------------
    def test_06_msgpack_serialization_roundtrip_all_messages(self) -> None:
        cam = CameraFrameMsg(
            timestamp_ms=1234.5,
            frame_id=42,
            width=640,
            height=480,
            target_detected=True,
            target_pixel_u=310.25,
            target_pixel_v=245.5,
            target_confidence=0.94,
            thermal_max_temp_c=37.8,
            raw_frame=None,
            processing_time_ms=1.75,
            capture_perf_ns=987654321,
        )
        gps = GpsRtkMsg(1234.5, 41.0, 29.0, 100.0, 12.3, -4.5, -10.0, 6, 0.4)
        rad = RadarAltimeterMsg(1234.5, 9.8, 0.25, 0.99)
        mot = MotorPowerStateMsg(
            1234.5,
            (3500.0, 3510.0, 3490.0, 3505.0),
            (18.1, 18.2, 17.9, 18.0),
            64.5,
            1.2,
            -2.3,
            45.0,
        )
        lid = LidarScanMsg(1234.5, 2.4, (2.4, -0.5, 0.1), 120)
        bundle = SyncedSensorBundle(
            bundle_id=99,
            sync_timestamp_ms=1234.5,
            max_time_skew_ms=3.2,
            camera=cam,
            gps=gps,
            radar=rad,
            motors=mot,
            lidar=lid,
            centroid_ned_m=(12.35, -4.5, -10.0),
            centroid_altitude_agl_m=9.82,
            target_offset_from_centroid_m=(0.15, -0.1, 9.82),
            obstacle_from_centroid_m=(2.5, -0.5, 0.05),
            obstacle_distance_from_centroid_m=2.55,
        )
        samples = [
            cam,
            gps,
            rad,
            mot,
            lid,
            bundle,
            AlgorithmOutputMsg(1234.5, "COLLISION_AVOIDANCE", 80.0, 1.15, 0.65, -0.5, 1.2, 0.0, 10.0, False, 555),
            FinalFlightCommandMsg(1234.5, "PILOT", 100.0, 0.9, 2.5, 0.0, -0.1, 5.0, False, False, MissionPhase.CRUISE_TO_TARGET.value, 1230.0, 555),
            FlightCoreHeartbeatMsg(1234.5, 77, MissionPhase.TARGET_VERIFY.value, 30.0, False),
            EmergencyOverrideMsg(1234.5, "WATCHDOG_PROC", "TIMEOUT", "LOITER", 0.0, 0.0, 0.0, 0.0, 1100, MissionPhase.EMERGENCY_HOLD.value),
            BatteryStatusMsg(1234.5, 47.6, 65.2, 82.0, 38.5),
            SafetyEventMsg(1234.5, "CRITICAL", "WATCHDOG_TIMEOUT", "Test aciklama"),
            SystemHealthMsg(1234.5, "Linux aarch64", True, "ACTIVE_30_50HZ", 29.8, 49.6, 18.2, 42.1, 54.0, "0x0", 62.5, 31.0, 0.0, 128.0, "VideoCore-VI", 1.2, 2.3, 2.5, 4.1, 6.0, 0.3, 0.8),
            DecisionAuditMsg(1234.5, MissionPhase.RELEASE_IKA.value, "PRECISION_LANDING", 0.1, -0.1, 0.0, True, 0.1, -0.1, 0.0, True, 1900, "NOMINAL", "PASS", ("ALL_CRITERIA_MET",), 0.25, 20.0, 0.0, 99.0, 47.6),
        ]

        for orig in samples:
            d = orig.to_dict()
            self.assertEqual(d["schema_v"], MESSAGE_SCHEMA_VERSION)
            packed = serialize_msgpack(orig)
            raw_unpacked = msgpack.unpackb(packed, raw=False)
            self.assertEqual(raw_unpacked["schema_v"], MESSAGE_SCHEMA_VERSION)
            restored = deserialize_msgpack(packed)
            self.assertEqual(restored, orig)

        # Geçersiz schema_v reddedilmeli
        bad_dict = cam.to_dict()
        bad_dict["schema_v"] = 999
        with self.assertRaises(ValueError):
            message_from_dict(bad_dict)

    # ------------------------------------------------------------------
    # 6. Eksik birim testleri
    # ------------------------------------------------------------------
    def test_07_command_arbiter_edge_cases(self) -> None:
        bus = PubSubBus()
        arbiter = CommandArbiter(bus, active_timeout_ms=100.0)

        # safety_filter_fn bağlı değilken talep gelse bile kepçe False kalmalı
        t0 = now_ms()
        bus.publish(
            Topics.DENSITY_FILTERED_OUTPUT,
            AlgorithmOutputMsg(
                timestamp_ms=t0,
                source_name="PRECISION_LANDING",
                base_score=BASE_SCORES["PRECISION_LANDING"],
                dynamic_multiplier=1.0,
                braking_damping_factor=1.5,  # >1.0 clamp kontrolü
                vx_mps=2.0,
                request_ika_release=True,
            ),
        )
        cmd1 = arbiter.last_command
        self.assertIsNotNone(cmd1)
        self.assertFalse(cmd1.ika_claw_open_approved)
        self.assertEqual(cmd1.applied_braking_factor, 1.0)
        self.assertEqual(cmd1.vx_mps, 2.0)

        # Sıfır öncelikli kaynak dikkate alınmamalı; negatif fren çarpanı 0.0'a kırpılmalı
        bus.publish(
            Topics.DENSITY_FILTERED_OUTPUT,
            AlgorithmOutputMsg(
                timestamp_ms=t0 + 10.0,
                source_name="ZERO_SRC",
                base_score=0.0,
                vx_mps=99.0,
            ),
        )
        bus.publish(
            Topics.DENSITY_FILTERED_OUTPUT,
            AlgorithmOutputMsg(
                timestamp_ms=t0 + 15.0,
                source_name="COLLISION_AVOIDANCE",
                base_score=80.0,
                dynamic_multiplier=1.25,  # 100.0 öncelik -> baskın
                braking_damping_factor=-0.25,
                vx_mps=0.0,
            ),
        )
        cmd2 = arbiter.last_command
        self.assertEqual(cmd2.dominant_source, "COLLISION_AVOIDANCE")
        self.assertEqual(cmd2.applied_braking_factor, 0.0)
        self.assertEqual(cmd2.vx_mps, 0.0)

        # active_timeout_ms aşıldığında girdiler temizlenmeli -> NONE güvenli çıkış
        cmd_empty = arbiter.evaluate_now(t0 + 500.0)
        self.assertEqual(cmd_empty.dominant_source, "NONE")
        self.assertEqual(cmd_empty.vx_mps, 0.0)
        self.assertFalse(cmd_empty.ika_claw_open_approved)

    def test_08_collision_avoidance_ground_inhibit_and_escape_latch(self) -> None:
        bus = PubSubBus()
        col = CollisionAvoidanceSubscriber(bus)

        # 1) Yerdeyken (alt < 0.50m veya throttle < 10%) devre dışı kalmalı
        ground_b = _make_bundle(alt_m=0.30, throttle_pct=60.0, obstacle_vec=(1.2, 0.4, 0.0), obstacle_dist=1.26)
        self.assertIsNone(col.compute_output(ground_b))
        low_thr_b = _make_bundle(alt_m=3.0, throttle_pct=5.0, obstacle_vec=(1.2, 0.4, 0.0), obstacle_dist=1.26)
        self.assertIsNone(col.compute_output(low_thr_b))

        # 2) Yanal bileşen oy > 0 (sağda ağaç) -> sola (-1.0) kaçış kilidi
        b_right = _make_bundle(alt_m=3.0, throttle_pct=65.0, obstacle_vec=(2.5, 0.6, 0.0), obstacle_dist=2.57)
        out_right = col.compute_output(b_right)
        self.assertIsNotNone(out_right)
        self.assertLess(out_right.vy_mps, 0.0)
        self.assertLess(out_right.vx_mps, 0.0)  # Sert ters fren

        # Engel burun açısı değişip -oy tarafına geçse bile kilit korunmalı
        b_flip = _make_bundle(alt_m=3.0, throttle_pct=65.0, obstacle_vec=(2.2, -0.3, 0.0), obstacle_dist=2.22)
        out_flip = col.compute_output(b_flip)
        self.assertIsNotNone(out_flip)
        self.assertLess(out_flip.vy_mps, 0.0)

        # Engel arkada kaldığında (ox < -0.6) kilit çözülmeli ve ileri devam etmeli
        b_behind = _make_bundle(alt_m=3.0, throttle_pct=65.0, obstacle_vec=(-0.8, 0.5, 0.0), obstacle_dist=0.94)
        out_behind = col.compute_output(b_behind)
        self.assertIsNotNone(out_behind)
        self.assertGreater(out_behind.vx_mps, 0.0)
        self.assertEqual(out_behind.vy_mps, 0.0)

        # Tam durma mesafesinde (<= COLLISION_STOP_DIST_M) doğrusal engelde braking=0 ve efektif öncelik=100
        b_stop = _make_bundle(alt_m=3.0, throttle_pct=65.0, obstacle_vec=(COLLISION_STOP_DIST_M - 0.1, 0.0, 0.0), obstacle_dist=COLLISION_STOP_DIST_M - 0.1)
        out_stop = col.compute_output(b_stop)
        self.assertIsNotNone(out_stop)
        self.assertEqual(out_stop.braking_damping_factor, 0.0)
        self.assertAlmostEqual(out_stop.effective_score, 100.0)

        # Uyarı mesafesi dışında pasif
        b_far = _make_bundle(alt_m=3.0, throttle_pct=65.0, obstacle_vec=(COLLISION_WARN_DIST_M + 2.0, 0.0, 0.0), obstacle_dist=COLLISION_WARN_DIST_M + 2.0)
        self.assertIsNone(col.compute_output(b_far))

    def test_09_precision_landing_subscriber_unit(self) -> None:
        bus = PubSubBus()
        land = PrecisionLandingSubscriber(bus, min_consecutive_frames=3, alignment_radius_m=0.2)

        # İlk 2 karede henüz doğrulanmadığı için None
        for idx in range(1, 3):
            b = _make_bundle(
                bundle_id=idx,
                ts_ms=1000.0 + idx * 30.0,
                alt_m=2.5,
                target_detected=True,
                target_conf=0.95,
                target_offset=(0.8, -0.4, 2.5),
            )
            self.assertIsNone(land.compute_output(b))

        # 3. tutarlı karede doğrulanır; yatay hata > 3*alignment_radius -> vz=0.0 (önce yatay hizalan)
        b3 = _make_bundle(
            bundle_id=3,
            ts_ms=1090.0,
            alt_m=2.5,
            target_detected=True,
            target_conf=0.95,
            target_offset=(0.8, -0.4, 2.5),
        )
        out3 = land.compute_output(b3)
        self.assertIsNotNone(out3)
        self.assertTrue(land.is_target_verified)
        self.assertGreater(out3.vx_mps, 0.0)
        self.assertLess(out3.vy_mps, 0.0)
        self.assertEqual(out3.vz_mps, 0.0)
        self.assertFalse(out3.request_ika_release)

        # Kısa kayıpta coasting -> güvenli sıfır hız hover
        b4_coast = _make_bundle(bundle_id=4, ts_ms=1120.0, alt_m=2.5, target_detected=False)
        out4 = land.compute_output(b4_coast)
        self.assertIsNotNone(out4)
        self.assertEqual((out4.vx_mps, out4.vy_mps, out4.vz_mps), (0.0, 0.0, 0.0))

        # Hizalı ve alçak irtifada (0.20m) kepçe bırakma talebi True ve vz=0.0
        b5_rel = _make_bundle(
            bundle_id=5,
            ts_ms=1150.0,
            alt_m=0.20,
            vz_radar_mps=0.05,
            target_detected=True,
            target_conf=0.97,
            target_offset=(0.05, -0.05, 0.20),
        )
        out5 = land.compute_output(b5_rel)
        self.assertIsNotNone(out5)
        self.assertTrue(out5.request_ika_release)
        self.assertEqual(out5.vz_mps, 0.0)

    def test_10_density_consensus_filter_edge_cases(self) -> None:
        from collections import deque

        bus = PubSubBus()
        df = DensityConsensusFilter(bus, window_ms=100.0, velocity_bin_width_mps=0.15)

        # Boş pencere
        self.assertEqual(df.get_window_snapshot("NON_EXISTENT"), ())
        self.assertEqual(df._dominant_bin_mean(deque(), lambda m: m.vx_mps, 0.15), 0.0)

        # Tek örnekte aynı değeri döndürmeli
        t0 = now_ms()
        out_msgs: list[AlgorithmOutputMsg] = []
        bus.subscribe(Topics.DENSITY_FILTERED_OUTPUT, out_msgs.append)
        bus.publish(
            Topics.ALGO_RAW_OUTPUT,
            AlgorithmOutputMsg(timestamp_ms=t0, source_name="NAV", vx_mps=1.8, request_ika_release=True),
        )
        self.assertEqual(out_msgs[-1].vx_mps, 1.8)
        self.assertTrue(out_msgs[-1].request_ika_release)

        # 3 normal (2.0 m/s) + 1 tek aykırı değer (18.0 m/s) -> aykırı değer elenmeli
        for k, vx in enumerate((2.0, 2.02, 18.0, 1.98), start=1):
            bus.publish(
                Topics.ALGO_RAW_OUTPUT,
                AlgorithmOutputMsg(
                    timestamp_ms=t0 + k * 10.0,
                    source_name="TEST_SRC",
                    vx_mps=vx,
                    request_ika_release=(k <= 2),  # 2 True, 2 False -> eşitlikte güvenli False!
                ),
            )
        last = out_msgs[-1]
        self.assertAlmostEqual(last.vx_mps, 2.0, delta=0.05)
        self.assertFalse(last.request_ika_release, "Esit oylamada guvenli taraf False olmali")
        self.assertEqual(len(df.get_window_snapshot("TEST_SRC")), 4)


if __name__ == "__main__":
    unittest.main()
