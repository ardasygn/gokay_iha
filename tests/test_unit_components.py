"""
GÖKAY İHA TAKIMI - Alt Sistem Birim Testleri (Unit Tests)
pytest ile çalıştırılır: python -B -m pytest -p no:cacheprovider
"""

from pathlib import Path
import tempfile

from config.settings import (
    PASSIVE_STANDBY_HZ,
    ACTIVE_CONTROL_HZ,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine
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
)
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


if __name__ == "__main__":
    unittest.main()

