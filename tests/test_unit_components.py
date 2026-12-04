"""
GÖKAY İHA TAKIMI - Alt Sistem Birim Testleri (Unit Tests)
pytest ile çalıştırılır: python -B -m pytest -p no:cacheprovider
"""

import math
from pathlib import Path
import tempfile
import time

from config.settings import (
    CAMERA_HEIGHT_PX,
    CAMERA_HFOV_DEG,
    CAMERA_VFOV_DEG,
    CAMERA_WIDTH_PX,
    PASSIVE_STANDBY_HZ,
    ACTIVE_CONTROL_HZ,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine, SensorCalibrationBiases
from core.clock import now_ms
from core.messages import (
    AlgorithmOutputMsg,
    CameraFrameMsg,
    FinalFlightCommandMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MissionPhase,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SafetyEventMsg,
    SyncedSensorBundle,
    SystemHealthMsg,
)
from core.profiler import SystemPerformanceMonitor, decode_rpi_throttled
from core.pubsub import PubSubBus
from core.rate_controller import AdaptiveRateController
from core.time_synchronizer import TimeSynchronizer
from control.arbiter import CommandArbiter
from control.density_filter import DensityConsensusFilter
from control.pixhawk_bridge import PixhawkBridge
from control.safety_interlock import SafetyInterlock
from control.watchdog import ControlWatchdog
from sensors import (
    FakeBatteryPdbPublisher,
    FakeCameraPublisher,
    FakeGpsRtkPublisher,
    FakeLidarPublisher,
    FakeMotorPowerPublisher,
    FakeRadarAltimeterPublisher,
)
from storage.sql_logger import BlackBoxSqlLogger


def test_centroid_tf_volumetric_and_tilt_clamp() -> None:
    """Sensörlerin hacimsel merkezinin (Centroid) ve aşırı açı sınırlamasının doğrulanması."""
    tf = CentroidTransformEngine()
    assert tf.centroid_xyz == (0.054, 0.0, -0.008)

    cam = CameraFrameMsg(
        timestamp_ms=now_ms(),
        target_detected=True,
        target_pixel_u=639.0,
        target_pixel_v=0.0,
    )
    # 85 derece aşırı eğimde bile tan(90) patlaması olmamalı (±75 derece clamp)
    motors = MotorPowerStateMsg(timestamp_ms=now_ms(), roll_deg=85.0, pitch_deg=-85.0)
    offset = tf.compute_target_offset_from_centroid(cam, centroid_alt_m=5.0, motors=motors)
    assert offset is not None
    assert abs(offset[0]) < 25.0 and abs(offset[1]) < 25.0


def test_time_synchronizer_matches_and_rejects_skew() -> None:
    """TimeSynchronizer uyumlu zaman damgalarını birleştirmeli, uyumsuzları reddetmeli."""
    bus = PubSubBus()
    sync = TimeSynchronizer(bus, tolerance_ms=40.0)
    bundles: list[SyncedSensorBundle] = []
    bus.subscribe(Topics.SYNCED_BUNDLE, lambda b: bundles.append(b))

    t0 = now_ms()
    # 1. Uyumlu paketler (max fark = 10 ms <= 40 ms)
    bus.publish(Topics.SENSOR_GPS, GpsRtkMsg(timestamp_ms=t0))
    bus.publish(Topics.SENSOR_RADAR, RadarAltimeterMsg(timestamp_ms=t0 + 5.0, surface_distance_m=4.0))
    bus.publish(Topics.SENSOR_MOTORS, MotorPowerStateMsg(timestamp_ms=t0 + 8.0))
    bus.publish(Topics.SENSOR_CAMERA, CameraFrameMsg(timestamp_ms=t0 + 10.0))

    assert len(bundles) == 1
    assert bundles[0].max_time_skew_ms <= 40.0

    # 2. Uyumsuz kamera zaman damgası (fark = 120 ms > 40 ms) -> Eşleşmemeli
    bus.publish(Topics.SENSOR_CAMERA, CameraFrameMsg(timestamp_ms=t0 + 130.0))
    assert len(bundles) == 1


def test_adaptive_rate_controller_5hz_to_30hz() -> None:
    """Nöbet modunda 5 Hz, tetikleyici geldiğinde 30 Hz Aktif Moda geçiş."""
    rc = AdaptiveRateController(target_waypoint_ned_m=(100.0, 100.0, -20.0))
    assert rc.current_rate_hz == PASSIVE_STANDBY_HZ

    ts = now_ms()
    # Uzak konum, yüksek irtifa (15m), hedef yok -> 5 Hz kalmalı
    far_bundle = SyncedSensorBundle(
        bundle_id=1,
        sync_timestamp_ms=ts,
        max_time_skew_ms=1.0,
        camera=CameraFrameMsg(timestamp_ms=ts, target_detected=False),
        gps=GpsRtkMsg(timestamp_ms=ts),
        radar=RadarAltimeterMsg(timestamp_ms=ts, surface_distance_m=15.0),
        motors=MotorPowerStateMsg(timestamp_ms=ts),
        lidar=None,
        centroid_ned_m=(0.0, 0.0, -15.0),
        centroid_altitude_agl_m=15.0,
        target_offset_from_centroid_m=None,
        obstacle_from_centroid_m=None,
        obstacle_distance_from_centroid_m=99.0,
    )
    assert rc.evaluate_bundle(far_bundle) == PASSIVE_STANDBY_HZ

    # Kamerada hedef tespit edildiği an -> 30 Hz Aktif Moda geçmeli
    active_bundle = SyncedSensorBundle(
        bundle_id=2,
        sync_timestamp_ms=now_ms(),
        max_time_skew_ms=1.0,
        camera=CameraFrameMsg(timestamp_ms=now_ms(), target_detected=True),
        gps=GpsRtkMsg(timestamp_ms=now_ms()),
        radar=RadarAltimeterMsg(timestamp_ms=now_ms(), surface_distance_m=15.0),
        motors=MotorPowerStateMsg(timestamp_ms=now_ms()),
        lidar=None,
        centroid_ned_m=(0.0, 0.0, -15.0),
        centroid_altitude_agl_m=15.0,
        target_offset_from_centroid_m=(0.5, 0.1, 15.0),
        obstacle_from_centroid_m=None,
        obstacle_distance_from_centroid_m=99.0,
    )
    assert rc.evaluate_bundle(active_bundle) == ACTIVE_CONTROL_HZ
    assert rc.is_active_mode is True


def test_density_consensus_filter_outlier_rejection() -> None:
    """100 ms penceresindeki tekil hız sıçraması (outlier) ve hatalı kepçe komutu elenmeli."""
    bus = PubSubBus()
    df = DensityConsensusFilter(bus, window_ms=100.0, velocity_bin_width_mps=0.15)
    filtered: list[AlgorithmOutputMsg] = []
    bus.subscribe(Topics.DENSITY_FILTERED_OUTPUT, lambda m: filtered.append(m))

    t0 = now_ms()
    inputs = [
        (t0 + 0.0, 1.50, False),
        (t0 + 20.0, 1.52, False),
        (t0 + 40.0, -12.0, True),  # Gürültü / Anlık sıçrama
        (t0 + 60.0, 1.48, False),
        (t0 + 80.0, 1.51, False),
    ]
    for ts, vx, rel in inputs:
        bus.publish(
            Topics.ALGO_RAW_OUTPUT,
            AlgorithmOutputMsg(
                timestamp_ms=ts,
                source_name="PRECISION_LANDING",
                base_score=60.0,
                vx_mps=vx,
                request_ika_release=rel,
            ),
        )

    res = filtered[-1]
    assert abs(res.vx_mps - 1.5025) < 0.03
    assert res.request_ika_release is False


def test_sql_blackbox_logger_and_replay() -> None:
    """SQLite kara kutu kaydı ve zaman damgalı Replay doğrulaması."""
    with tempfile.TemporaryDirectory() as tmpdir:
        bus = PubSubBus()
        logger = BlackBoxSqlLogger(bus, db_filename="unit_test.db", log_dir=Path(tmpdir))
        sync = TimeSynchronizer(bus)

        cam = FakeCameraPublisher(bus)
        gps = FakeGpsRtkPublisher(bus)
        rad = FakeRadarAltimeterPublisher(bus)
        mot = FakeMotorPowerPublisher(bus)
        bat = FakeBatteryPdbPublisher(bus)

        for s in (gps, rad, mot, cam, bat):
            s.publish_once()

        logger.stop()
        assert sync.stats["synced_bundles_published"] == 1

        # Replay için yeni bus
        replay_bus = PubSubBus()
        replay_sync = TimeSynchronizer(replay_bus)
        replayed_count = logger.replay(replay_bus)
        assert replayed_count == 5
        assert replay_sync.stats["synced_bundles_published"] == 1


def test_performance_profiler_and_system_health() -> None:
    """
    RPi vcgencmd throttle ayrıştırıcı, kare/E2E/telemetri gecikme ölçümü ve
    SystemHealthMsg SQLite kaydı doğrulaması.
    """
    import math
    from algorithms import AutonomousNavSubscriber

    ok_thr = decode_rpi_throttled("throttled=0x0")
    assert ok_thr["is_healthy"] is True
    assert ok_thr["active_flags"] == []

    bad_thr = decode_rpi_throttled("throttled=0x50005")
    assert bad_thr["is_healthy"] is False
    assert "UNDERVOLTAGE_NOW" in bad_thr["active_flags"]
    assert "THROTTLED_NOW" in bad_thr["active_flags"]
    assert "UNDERVOLTAGE_OCCURRED" in bad_thr["history_flags"]

    with tempfile.TemporaryDirectory() as tmpdir:
        bus = PubSubBus()
        logger = BlackBoxSqlLogger(bus, db_filename="perf_unit.db", log_dir=Path(tmpdir))
        TimeSynchronizer(bus)
        rc = AdaptiveRateController(target_waypoint_ned_m=(20.0, 0.0, -10.0))
        bus.subscribe(Topics.SYNCED_BUNDLE, rc.evaluate_bundle)
        DensityConsensusFilter(bus)
        interlock = SafetyInterlock(bus)
        watchdog = ControlWatchdog(bus)
        arbiter = CommandArbiter(
            bus,
            safety_filter_fn=lambda cmd: watchdog.enforce_command(interlock.validate_command(cmd)),
        )
        PixhawkBridge(bus, simulation_mode=True).connect()
        AutonomousNavSubscriber(bus, target_ned_m=(20.0, 0.0, -10.0))

        profiler = SystemPerformanceMonitor(
            bus,
            rate_controller=rc,
            rate_hz=2.0,
            enable_gpu_probe=False,
        )
        health_msgs: list[SystemHealthMsg] = []
        bus.subscribe(Topics.TELEMETRY_SYSTEM_HEALTH, health_msgs.append)

        cam = FakeCameraPublisher(bus, synthetic_cv_workload=True)
        gps = FakeGpsRtkPublisher(bus)
        rad = FakeRadarAltimeterPublisher(bus)
        mot = FakeMotorPowerPublisher(bus)
        lid = FakeLidarPublisher(bus, enabled=True)

        t0 = now_ms()
        # 5 Hz Nöbet Modu örnekleri
        for step in range(3):
            ts = t0 + step * 200.0
            for s in (mot, gps, rad, lid, cam):
                s.publish_once(timestamp_ms=ts)

        # 30/50 Hz Aktif Mod örnekleri
        cam.set_simulated_target(detected=True, confidence=0.95)
        t_act = t0 + 450.0
        for step in range(4):
            ts = t_act + step * 33.3
            mot.publish_once(timestamp_ms=ts)
            mot.publish_once(timestamp_ms=ts + 16.0)
            for s in (gps, rad, lid, cam):
                s.publish_once(timestamp_ms=ts)

        health = profiler.publish_once(timestamp_ms=t_act + 120.0)
        logger.stop()

        assert len(health_msgs) == 1
        assert health.ram_rss_mb > 0.0
        assert math.isfinite(health.frame_proc_p95_ms) and health.frame_proc_p95_ms > 0.0
        assert math.isfinite(health.e2e_cmd_p95_ms) and health.e2e_cmd_p95_ms > 0.0
        assert math.isfinite(health.telemetry_p95_ms) and health.telemetry_p95_ms >= 0.0
        assert arbiter.last_command is not None

        summary = profiler.get_summary(sql_logger=logger)
        assert summary["standby_5hz"]["achieved_sensor_hz"] > 0.0
        assert summary["active_30_50hz"]["achieved_sensor_hz"] > 15.0
        assert summary["active_30_50hz"]["achieved_motor_hz"] > 20.0

        rows = logger.query_sql("SELECT rate_mode, ram_rss_mb, e2e_cmd_p95_ms FROM system_health")
        row_list = rows if isinstance(rows, list) else rows.to_dict("records")
        assert len(row_list) == 1
        assert row_list[0]["ram_rss_mb"] > 0.0


def test_centroid_tf_lever_arm_tilt_and_bias_accuracy() -> None:
    """
    Eğim (roll/pitch/yaw), 3B montaj kolu (lever-arm) ve statik kalibrasyon ofsetleri
    (SensorCalibrationBiases) altında Centroid TF geri-projeksiyon doğruluğunu test eder.
    """
    biases = SensorCalibrationBiases(
        radar_range_bias_m=0.40,
        imu_roll_bias_deg=2.5,
        imu_pitch_bias_deg=-1.5,
        camera_u_bias_px=12.0,
        camera_v_bias_px=-9.0,
    )
    tf = CentroidTransformEngine(calibration_biases=biases)

    true_roll, true_pitch, true_yaw = 16.0, -14.0, 42.0
    true_alt = 12.5
    true_ned = (25.0, -18.0, -12.5)
    true_tx, true_ty = 1.8, -1.4
    true_obs = (3.2, -1.1, 0.25)

    motors = MotorPowerStateMsg(
        timestamp_ms=5000.0,
        throttle_pct=60.0,
        roll_deg=true_roll + biases.imu_roll_bias_deg,
        pitch_deg=true_pitch + biases.imu_pitch_bias_deg,
        yaw_deg=true_yaw,
    )

    r_off = tf.offsets_from_centroid["mmwave_radar_24ghz"]
    r_cos = max(0.1, math.cos(math.radians(true_roll)) * math.cos(math.radians(true_pitch)))
    r_arm_z = tf.rotate_body_to_ned(r_off, true_roll, true_pitch, 0.0)[2]
    slant_range = (true_alt - r_arm_z) / r_cos
    radar = RadarAltimeterMsg(
        timestamp_ms=5000.0,
        surface_distance_m=slant_range + biases.radar_range_bias_m,
    )

    est_alt = tf.compute_centroid_altitude_agl(radar, motors)
    assert abs(est_alt - true_alt) < 0.005
    # Kalibre edilmemiş ham radar hatası eğim + bias nedeniyle > 1.0 m olmalıdır
    assert abs(radar.surface_distance_m - true_alt) > 1.0

    gps_off = tf.offsets_from_centroid["here4_rtk_gps"]
    gps_ned_arm = tf.rotate_body_to_ned(gps_off, true_roll, true_pitch, true_yaw)
    gps = GpsRtkMsg(
        timestamp_ms=5000.0,
        north_m=true_ned[0] + gps_ned_arm[0],
        east_m=true_ned[1] + gps_ned_arm[1],
        down_m=true_ned[2] + gps_ned_arm[2],
    )
    est_ned = tf.compute_centroid_ned_from_gps(gps, motors)
    for est_c, true_c in zip(est_ned, true_ned):
        assert abs(est_c - true_c) < 0.002

    cam_dx, cam_dy, cam_dz = tf.offsets_from_centroid["downward_camera"]
    eff_h = max(0.10, true_alt - cam_dz)
    ang_fwd = math.degrees(math.atan2(true_tx - cam_dx, eff_h))
    ang_right = math.degrees(math.atan2(true_ty - cam_dy, eff_h))
    norm_v = -(ang_fwd + true_pitch) / CAMERA_VFOV_DEG
    norm_u = (ang_right - true_roll) / CAMERA_HFOV_DEG
    cam = CameraFrameMsg(
        timestamp_ms=5000.0,
        frame_id=1,
        width=CAMERA_WIDTH_PX,
        height=CAMERA_HEIGHT_PX,
        target_detected=True,
        target_pixel_u=(norm_u + 0.5) * CAMERA_WIDTH_PX + biases.camera_u_bias_px,
        target_pixel_v=(norm_v + 0.5) * CAMERA_HEIGHT_PX + biases.camera_v_bias_px,
        target_confidence=0.95,
    )
    est_tgt = tf.compute_target_offset_from_centroid(cam, est_alt, motors)
    assert est_tgt is not None
    assert abs(est_tgt[0] - true_tx) < 0.005
    assert abs(est_tgt[1] - true_ty) < 0.005

    ldx, ldy, ldz = tf.offsets_from_centroid["lidar_3d"]
    lidar = LidarScanMsg(
        timestamp_ms=5000.0,
        min_distance_m=3.3,
        obstacle_Vector_frd_m=(true_obs[0] - ldx, true_obs[1] - ldy, true_obs[2] - ldz),
        points_count=360,
    )
    est_obs, est_dist = tf.compute_obstacle_from_centroid(lidar)
    assert est_obs is not None and est_dist < 10.0
    for est_c, true_c in zip(est_obs, true_obs):
        assert abs(est_c - true_c) < 0.002


def test_sensor_fusion_clock_drift_packet_loss_and_delayed_replay() -> None:
    """
    1) Gazebo+SITL uçuş izi üzerinde saat kayması (drift/offset), kalibrasyon bias'ı ve paket
       kaybı altında >=%90 RMSE iyileşmesini ve LiDAR'sız kısmi bundle esnekliğini doğrular.
    2) Geçmiş zaman damgalı SQLite kaydının 300ms zaman aşımından sonra (delayed replay)
       TimeSynchronizer tarafından temiz şekilde tekrar senkronize edildiğini doğrular.
    """
    from scripts.verify_sensor_fusion import run_fusion_verification

    res = run_fusion_verification(clock_drift_ppm=150.0, seed=42)
    assert res["passed"] is True, f"Fusion verification failed: {res['checks']}"
    assert res["total_trace_frames"] == 200
    assert res["unaligned_synced_bundles"] == 0
    stats = res["synchronizer_stats"]
    assert stats["dropped_due_to_time_skew"] > 0
    assert stats["partial_bundles_without_lidar"] > 0
    assert stats["skew_max_ms"] <= 40.0
    for key, metric in res["accuracy_metrics"].items():
        assert metric["reduction_pct"] >= 90.0, f"{key} reduction too low: {metric}"

    # Gecikmeli (historical) SQLite replay doğrulaması
    with tempfile.TemporaryDirectory() as tmpdir:
        rec_bus = PubSubBus()
        logger = BlackBoxSqlLogger(rec_bus, db_filename="delayed_replay.db", log_dir=tmpdir)
        historical_timestamps = (1000.0, 1080.0, 1160.0)
        for idx, ts in enumerate(historical_timestamps, start=1):
            rec_bus.publish(Topics.SENSOR_MOTORS, MotorPowerStateMsg(timestamp_ms=ts - 4.0, throttle_pct=52.0))
            rec_bus.publish(Topics.SENSOR_GPS, GpsRtkMsg(timestamp_ms=ts + 2.0, north_m=float(idx), east_m=0.0, down_m=-5.0))
            rec_bus.publish(Topics.SENSOR_RADAR, RadarAltimeterMsg(timestamp_ms=ts - 2.0, surface_distance_m=5.0))
            rec_bus.publish(Topics.SENSOR_LIDAR, LidarScanMsg(timestamp_ms=ts + 3.0, min_distance_m=4.5, obstacle_Vector_frd_m=(4.5, 0.0, 0.0), points_count=180))
            rec_bus.publish(Topics.SENSOR_CAMERA, CameraFrameMsg(timestamp_ms=ts, frame_id=idx, target_detected=True))
        logger.flush()
        logger.stop()

        # Gerçek zamanlı saat STALE_DATA_TIMEOUT_MS (300 ms) üzerine çıkana kadar bekle
        time.sleep(0.35)

        replay_bus = PubSubBus()
        sync_replay = TimeSynchronizer(replay_bus)
        replayed_bundles = []
        replay_bus.subscribe(Topics.SYNCED_BUNDLE, replayed_bundles.append)

        reader = BlackBoxSqlLogger(
            PubSubBus(), db_filename="delayed_replay.db", log_dir=tmpdir, auto_start=False
        )
        replayed_count = reader.replay(replay_bus, realtime=False)
        assert replayed_count == 15
        assert len(replayed_bundles) == 3
        assert sync_replay.stats["synced_bundles_published"] == 3


import unittest


class TestUnitComponentsSuite(unittest.TestCase):
    """Hem pytest hem de standart unittest ile çalıştırılabilen birim test sınıfı."""

    def test_01_centroid_tf(self) -> None:
        test_centroid_tf_volumetric_and_tilt_clamp()

    def test_02_time_synchronizer(self) -> None:
        test_time_synchronizer_matches_and_rejects_skew()

    def test_03_adaptive_rate_controller(self) -> None:
        test_adaptive_rate_controller_5hz_to_30hz()

    def test_04_density_consensus_filter(self) -> None:
        test_density_consensus_filter_outlier_rejection()

    def test_05_sql_blackbox_logger_and_replay(self) -> None:
        test_sql_blackbox_logger_and_replay()

    def test_06_performance_profiler_and_system_health(self) -> None:
        test_performance_profiler_and_system_health()

    def test_07_centroid_tf_lever_arm_tilt_and_bias_accuracy(self) -> None:
        test_centroid_tf_lever_arm_tilt_and_bias_accuracy()

    def test_08_sensor_fusion_clock_drift_packet_loss_and_delayed_replay(self) -> None:
        test_sensor_fusion_clock_drift_packet_loss_and_delayed_replay()


if __name__ == "__main__":
    unittest.main()

