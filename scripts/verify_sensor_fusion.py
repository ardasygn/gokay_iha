"""
GÖKAY İHA TAKIMI - Çoklu Sensör Füzyonu (Saat Kayması, Kalibrasyon Bias & Paket Kaybı) Doğrulama Betiği

Gazebo Harmonic + ArduPilot SITL uçuş kaydından (gokay_gazebo_flight.db / gazebo_sitl_fusion_trace.jsonl)
çıkarılan 200 gerçekçi manevra durumuna (tırmanış + ±22° roll/pitch manevraları):
  1. Farklı sensör saat başlangıç ofsetleri (+110 ms, -85 ms, +65 ms, -140 ms), doğrusal saat
     kayması (clock drift ppm), zamanlama jitter'ı ve >55 ms kasıtlı skew sıçramaları,
  2. Fiziksel montaj kolu (lever-arm) + statik sensör kalibrasyon ofsetleri (SensorCalibrationBiases),
  3. Gerçekçi paket kayıpları (%6 GPS, %6 Radar, %15 LiDAR)
uygulayarak `TimeSynchronizer` ve `CentroidTransformEngine` doğruluğunu nicel olarak ölçer.
Ayrıca `--replay-db` ile mevcut SQLite kara kutu kayıtlarını yeniden oynatarak doğrular.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import random
import shutil
import sqlite3
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple, Union

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

# Windows konsollarında Türkçe UTF-8 çıktısının bozulmasını önle
for _stream_name in ("stdout", "stderr"):
    _stream = getattr(sys, _stream_name, None)
    if _stream is not None and hasattr(_stream, "reconfigure"):
        try:
            _stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass

from config.settings import (
    CAMERA_HEIGHT_PX,
    CAMERA_HFOV_DEG,
    CAMERA_VFOV_DEG,
    CAMERA_WIDTH_PX,
    SYNC_TOLERANCE_MS,
    Topics,
)
from core.centroid_tf import CentroidTransformEngine, SensorCalibrationBiases
from core.messages import (
    CameraFrameMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus
from core.time_synchronizer import TimeSynchronizer
from storage.sql_logger import BlackBoxSqlLogger

DEFAULT_TRACE_PATH = PROJECT_ROOT / "tests" / "fixtures" / "gazebo_sitl_fusion_trace.jsonl"

# Donanım saatleri arası statik başlangıç kaymaları (ham_ts = ref_ts - offset)
# TimeSynchronizer tarafında düzeltilmiş_ts = ham_ts + offset olarak hizalanır.
DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS: Dict[str, float] = {
    "gps": -110.0,
    "radar": 85.0,
    "motors": -65.0,
    "lidar": 140.0,
}

DEFAULT_CALIBRATION_BIASES = SensorCalibrationBiases(
    radar_range_bias_m=0.35,
    imu_roll_bias_deg=2.2,
    imu_pitch_bias_deg=-1.8,
    camera_u_bias_px=14.0,
    camera_v_bias_px=-11.0,
)


def load_gazebo_fusion_trace(trace_path: Union[str, Path] = DEFAULT_TRACE_PATH) -> List[Dict[str, Any]]:
    path = Path(trace_path)
    records: List[Dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            stripped = line.strip()
            if stripped:
                records.append(json.loads(stripped))
    return records


def _rmse(errors: List[float]) -> float:
    if not errors:
        return 0.0
    return math.sqrt(sum(e * e for e in errors) / len(errors))


def _reduction_pct(raw_val: float, fused_val: float) -> float:
    if raw_val <= 1e-12:
        return 0.0
    return (1.0 - (fused_val / raw_val)) * 100.0


def run_fusion_verification(
    trace_path: Union[str, Path] = DEFAULT_TRACE_PATH,
    clock_drift_ppm: float = 150.0,
    seed: int = 42,
    calibration_biases: Optional[SensorCalibrationBiases] = None,
    gps_loss_prob: float = 0.06,
    radar_loss_prob: float = 0.06,
    lidar_loss_prob: float = 0.15,
) -> Dict[str, Any]:
    records = load_gazebo_fusion_trace(trace_path)
    if not records:
        raise ValueError(f"Fusion trace is empty: {trace_path}")

    biases = calibration_biases or DEFAULT_CALIBRATION_BIASES
    rng = random.Random(seed)

    # 1) Doğrulanan hizalı ve kalibreli boru hattı
    aligned_bus = PubSubBus()
    tf_engine = CentroidTransformEngine(calibration_biases=biases)
    sync_engine = TimeSynchronizer(
        aligned_bus,
        tf_engine=tf_engine,
        clock_offsets_ms={
            "gps": DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["gps"],
            "radar": DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["radar"],
            "motors": DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["motors"],
        },
    )
    # Çalışma zamanı güncellemesini de doğrula
    sync_engine.set_sensor_clock_offset_ms("lidar", DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["lidar"])

    # 2) Saat hizalaması olmayan referans karşılaştırması (saat kayması altındaki davranış)
    unaligned_bus = PubSubBus()
    unaligned_sync = TimeSynchronizer(unaligned_bus, tf_engine=CentroidTransformEngine())

    synced_bundles: Dict[int, SyncedSensorBundle] = {}
    unaligned_bundles: List[SyncedSensorBundle] = []
    aligned_bus.subscribe(Topics.SYNCED_BUNDLE, lambda b: synced_bundles.__setitem__(b.camera.frame_id, b))
    unaligned_bus.subscribe(Topics.SYNCED_BUNDLE, unaligned_bundles.append)

    radar_offset = tf_engine.offsets_from_centroid["mmwave_radar_24ghz"]
    gps_offset = tf_engine.offsets_from_centroid["here4_rtk_gps"]
    cam_dx, cam_dy, cam_dz = tf_engine.offsets_from_centroid["downward_camera"]
    lidar_dx, lidar_dy, lidar_dz = tf_engine.offsets_from_centroid["lidar_3d"]

    t0_ms = float(records[0]["t_ms"])
    drift_rate = clock_drift_ppm * 1e-6

    ground_truth_by_frame: Dict[int, Dict[str, Any]] = {}
    raw_by_frame: Dict[int, Dict[str, Any]] = {}

    dropped_counts = {"gps": 0, "radar": 0, "lidar": 0, "skew_spikes": 0}

    for i, rec in enumerate(records):
        frame_id = int(rec["seq"]) + 1
        t_ref = float(rec["t_ms"])
        elapsed_ms = max(0.0, t_ref - t0_ms)

        true_n, true_e, true_d = [float(x) for x in rec["true_centroid_ned"]]
        true_alt = float(rec["true_alt_agl_m"])
        true_roll = float(rec["roll_deg"])
        true_pitch = float(rec["pitch_deg"])
        true_yaw = float(rec["yaw_deg"])
        true_obs = tuple(float(x) for x in rec["true_obstacle_centroid_frd"])

        # Gerçekçi sensör ölçümleri (fiziksel kol + eğim + statik bias + küçük stokastik gürültü)
        imu_roll_noise = rng.gauss(0.0, 0.08)
        imu_pitch_noise = rng.gauss(0.0, 0.08)
        meas_roll = true_roll + biases.imu_roll_bias_deg + imu_roll_noise
        meas_pitch = true_pitch + biases.imu_pitch_bias_deg + imu_pitch_noise

        # Radar ileri model (gerçek eğim ve kol vektörü -> eğik mesafe + bias + gürültü)
        r_roll_rad = math.radians(true_roll)
        r_pitch_rad = math.radians(true_pitch)
        r_tilt_cos = max(0.1, math.cos(r_roll_rad) * math.cos(r_pitch_rad))
        radar_lever_z = tf_engine.rotate_body_to_ned(radar_offset, true_roll, true_pitch, 0.0)[2]
        true_slant_range = (true_alt - radar_lever_z) / r_tilt_cos
        meas_radar_dist = max(0.05, true_slant_range + biases.radar_range_bias_m + rng.gauss(0.0, 0.012))

        # RTK GPS ileri model (gerçek 3B kol dönüşümü + sabit RTK gürültüsü)
        gps_ned_arm = tf_engine.rotate_body_to_ned(gps_offset, true_roll, true_pitch, true_yaw)
        meas_gps_n = true_n + gps_ned_arm[0] + rng.gauss(0.0, 0.004)
        meas_gps_e = true_e + gps_ned_arm[1] + rng.gauss(0.0, 0.004)
        meas_gps_d = true_d + gps_ned_arm[2] + rng.gauss(0.0, 0.004)

        # Aşağı bakan kamera hedef ileri modeli (kamera görüş alanı içinde kalacak şekilde ölçekli hedef)
        eff_h = max(0.10, true_alt - cam_dz)
        max_ground_span = 0.24 * eff_h
        true_tx = cam_dx + max_ground_span * math.sin(i * 0.17)
        true_ty = cam_dy + max_ground_span * math.cos(i * 0.13)
        ang_fwd_deg = math.degrees(math.atan2(true_tx - cam_dx, eff_h))
        ang_right_deg = math.degrees(math.atan2(true_ty - cam_dy, eff_h))
        norm_v = -(ang_fwd_deg + true_pitch) / CAMERA_VFOV_DEG
        norm_u = (ang_right_deg - true_roll) / CAMERA_HFOV_DEG
        true_u = (norm_u + 0.5) * CAMERA_WIDTH_PX
        true_v = (norm_v + 0.5) * CAMERA_HEIGHT_PX
        meas_u = true_u + biases.camera_u_bias_px + rng.gauss(0.0, 0.30)
        meas_v = true_v + biases.camera_v_bias_px + rng.gauss(0.0, 0.30)

        # 3B LiDAR ileri modeli (Centroid engel vektöründen sensör kolu çıkarılır)
        meas_ox = true_obs[0] - lidar_dx + rng.gauss(0.0, 0.004)
        meas_oy = true_obs[1] - lidar_dy + rng.gauss(0.0, 0.004)
        meas_oz = true_obs[2] - lidar_dz + rng.gauss(0.0, 0.004)
        meas_min_d = math.sqrt(meas_ox * meas_ox + meas_oy * meas_oy + meas_oz * meas_oz)

        # Zamanlama, saat kayması (drift), jitter ve kasıtlı skew sıçramaları (>55 ms)
        is_interior = 1 <= i < len(records) - 1
        is_skew_spike = is_interior and (i % 24 == 10)

        gps_dropped = is_interior and (not is_skew_spike) and (rng.random() < gps_loss_prob)
        radar_dropped = is_interior and (not is_skew_spike) and (not gps_dropped) and (rng.random() < radar_loss_prob)
        lidar_dropped = is_interior and (rng.random() < lidar_loss_prob)

        if gps_dropped:
            dropped_counts["gps"] += 1
        if radar_dropped:
            dropped_counts["radar"] += 1
        if lidar_dropped:
            dropped_counts["lidar"] += 1

        # Saat ofseti ters yönde uygulanarak ham sensör damgası üretilir;
        # senkronizatörün `DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS` ile düzeltmesi doğrulanan değerleri eşler.
        motor_raw_ts_1 = (
            t_ref - 10.0 - DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["motors"]
            + (-0.4 * drift_rate * elapsed_ms) + rng.uniform(-2.0, 2.0)
        )
        motor_raw_ts_2 = (
            t_ref - DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["motors"]
            + (-0.4 * drift_rate * elapsed_ms) + rng.uniform(-3.0, 3.0)
        )
        gps_spike = 65.0 if is_skew_spike else 0.0
        if is_skew_spike:
            dropped_counts["skew_spikes"] += 1
        gps_raw_ts = (
            t_ref - DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["gps"]
            + (0.65 * drift_rate * elapsed_ms) + rng.uniform(-3.5, 3.5) + gps_spike
        )
        radar_raw_ts = (
            t_ref - DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["radar"]
            + (-0.55 * drift_rate * elapsed_ms) + rng.uniform(-3.5, 3.5)
        )
        lidar_raw_ts = (
            t_ref - DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS["lidar"]
            + (0.45 * drift_rate * elapsed_ms) + rng.uniform(-4.0, 4.0)
        )
        cam_raw_ts = t_ref

        motor_msg_1 = MotorPowerStateMsg(
            timestamp_ms=motor_raw_ts_1,
            throttle_pct=58.0,
            motor_rpms=(5200.0, 5210.0, 5190.0, 5205.0),
            motor_currents_a=(12.0, 12.1, 11.9, 12.0),
            roll_deg=meas_roll,
            pitch_deg=meas_pitch,
            yaw_deg=true_yaw,
        )
        motor_msg_2 = MotorPowerStateMsg(
            timestamp_ms=motor_raw_ts_2,
            throttle_pct=58.0,
            motor_rpms=(5200.0, 5210.0, 5190.0, 5205.0),
            motor_currents_a=(12.0, 12.1, 11.9, 12.0),
            roll_deg=meas_roll,
            pitch_deg=meas_pitch,
            yaw_deg=true_yaw,
        )
        gps_msg = GpsRtkMsg(
            timestamp_ms=gps_raw_ts,
            latitude_deg=39.9334 + (meas_gps_n / 111320.0),
            longitude_deg=32.8597 + (meas_gps_e / 85390.0),
            altitude_msl_m=850.0 - meas_gps_d,
            north_m=meas_gps_n,
            east_m=meas_gps_e,
            down_m=meas_gps_d,
            rtk_fix_type=6,
            hdop=0.48,
        )
        radar_msg = RadarAltimeterMsg(
            timestamp_ms=radar_raw_ts,
            surface_distance_m=meas_radar_dist,
            signal_quality=0.96,
        )
        lidar_msg = LidarScanMsg(
            timestamp_ms=lidar_raw_ts,
            min_distance_m=meas_min_d,
            obstacle_Vector_frd_m=(meas_ox, meas_oy, meas_oz),
            points_count=360,
        )
        cam_msg = CameraFrameMsg(
            timestamp_ms=cam_raw_ts,
            frame_id=frame_id,
            width=CAMERA_WIDTH_PX,
            height=CAMERA_HEIGHT_PX,
            target_detected=True,
            target_pixel_u=meas_u,
            target_pixel_v=meas_v,
            target_confidence=0.95,
            thermal_max_temp_c=29.5,
        )

        # Ham baseline hatasını kaydet
        raw_norm_u = (meas_u - (CAMERA_WIDTH_PX / 2.0)) / float(CAMERA_WIDTH_PX)
        raw_norm_v = (meas_v - (CAMERA_HEIGHT_PX / 2.0)) / float(CAMERA_HEIGHT_PX)
        raw_cam_x = meas_radar_dist * math.tan(math.radians(-raw_norm_v * CAMERA_VFOV_DEG))
        raw_cam_y = meas_radar_dist * math.tan(math.radians(raw_norm_u * CAMERA_HFOV_DEG))

        ground_truth_by_frame[frame_id] = {
            "alt": true_alt,
            "ned": (true_n, true_e, true_d),
            "target_xy": (true_tx, true_ty),
            "obs": true_obs,
        }
        raw_by_frame[frame_id] = {
            "alt": meas_radar_dist,
            "ned": (meas_gps_n, meas_gps_e, meas_gps_d),
            "target_xy": (raw_cam_x, raw_cam_y),
            "obs": (meas_ox, meas_oy, meas_oz),
        }

        # Sensör paketlerini PubSubBus üzerinden yayınla (kamera çıkarım gecikmesi ile son gelir)
        for bus in (aligned_bus, unaligned_bus):
            bus.publish(Topics.SENSOR_MOTORS, motor_msg_1)
            if not radar_dropped:
                bus.publish(Topics.SENSOR_RADAR, radar_msg)
            if not gps_dropped:
                bus.publish(Topics.SENSOR_GPS, gps_msg)
            bus.publish(Topics.SENSOR_MOTORS, motor_msg_2)
            if not lidar_dropped:
                bus.publish(Topics.SENSOR_LIDAR, lidar_msg)
            bus.publish(Topics.SENSOR_CAMERA, cam_msg)

    # Eşleşen kareler üzerinde Ham vs Füzyon RMSE hesapla
    alt_err_raw: List[float] = []
    alt_err_fused: List[float] = []
    gps_err_raw: List[float] = []
    gps_err_fused: List[float] = []
    cam_err_raw: List[float] = []
    cam_err_fused: List[float] = []
    lidar_err_raw: List[float] = []
    lidar_err_fused: List[float] = []

    for frame_id, bundle in synced_bundles.items():
        gt = ground_truth_by_frame[frame_id]
        raw = raw_by_frame[frame_id]

        alt_err_raw.append(abs(raw["alt"] - gt["alt"]))
        alt_err_fused.append(abs(bundle.centroid_altitude_agl_m - gt["alt"]))

        rn, re, rd = raw["ned"]
        fn, fe, fd = bundle.centroid_ned_m
        gn, ge, gd = gt["ned"]
        gps_err_raw.append(math.sqrt((rn - gn) ** 2 + (re - ge) ** 2 + (rd - gd) ** 2))
        gps_err_fused.append(math.sqrt((fn - gn) ** 2 + (fe - ge) ** 2 + (fd - gd) ** 2))

        if bundle.target_offset_from_centroid_m is not None:
            rtx, rty = raw["target_xy"]
            ftx, fty, _ = bundle.target_offset_from_centroid_m
            gtx, gty = gt["target_xy"]
            cam_err_raw.append(math.hypot(rtx - gtx, rty - gty))
            cam_err_fused.append(math.hypot(ftx - gtx, fty - gty))

        if bundle.obstacle_from_centroid_m is not None:
            rox, roy, roz = raw["obs"]
            fox, foy, foz = bundle.obstacle_from_centroid_m
            gox, goy, goz = gt["obs"]
            lidar_err_raw.append(math.sqrt((rox - gox) ** 2 + (roy - goy) ** 2 + (roz - goz) ** 2))
            lidar_err_fused.append(math.sqrt((fox - gox) ** 2 + (foy - goy) ** 2 + (foz - goz) ** 2))

    metrics = {
        "altitude_agl_m": {
            "raw_rmse": round(_rmse(alt_err_raw), 4),
            "fused_rmse": round(_rmse(alt_err_fused), 4),
            "reduction_pct": round(_reduction_pct(_rmse(alt_err_raw), _rmse(alt_err_fused)), 2),
            "samples": len(alt_err_fused),
        },
        "gps_ned_3d_m": {
            "raw_rmse": round(_rmse(gps_err_raw), 4),
            "fused_rmse": round(_rmse(gps_err_fused), 4),
            "reduction_pct": round(_reduction_pct(_rmse(gps_err_raw), _rmse(gps_err_fused)), 2),
            "samples": len(gps_err_fused),
        },
        "camera_target_xy_m": {
            "raw_rmse": round(_rmse(cam_err_raw), 4),
            "fused_rmse": round(_rmse(cam_err_fused), 4),
            "reduction_pct": round(_reduction_pct(_rmse(cam_err_raw), _rmse(cam_err_fused)), 2),
            "samples": len(cam_err_fused),
        },
        "lidar_obstacle_3d_m": {
            "raw_rmse": round(_rmse(lidar_err_raw), 4),
            "fused_rmse": round(_rmse(lidar_err_fused), 4),
            "reduction_pct": round(_reduction_pct(_rmse(lidar_err_raw), _rmse(lidar_err_fused)), 2),
            "samples": len(lidar_err_fused),
        },
    }

    sync_stats = sync_engine.stats
    checks = {
        "trace_has_200_frames": len(records) == 200,
        "unaligned_clock_rejected": len(unaligned_bundles) == 0,
        "skew_spikes_rejected": sync_stats["dropped_due_to_time_skew"] > 0,
        "partial_bundles_without_lidar": sync_stats["partial_bundles_without_lidar"] > 0,
        "max_skew_within_40ms": sync_stats["skew_max_ms"] <= SYNC_TOLERANCE_MS,
        "altitude_rmse_reduction_ge_90pct": metrics["altitude_agl_m"]["reduction_pct"] >= 90.0,
        "gps_ned_rmse_reduction_ge_90pct": metrics["gps_ned_3d_m"]["reduction_pct"] >= 90.0,
        "camera_target_rmse_reduction_ge_90pct": metrics["camera_target_xy_m"]["reduction_pct"] >= 90.0,
        "lidar_obstacle_rmse_reduction_ge_90pct": metrics["lidar_obstacle_3d_m"]["reduction_pct"] >= 90.0,
    }

    return {
        "trace_path": str(trace_path),
        "total_trace_frames": len(records),
        "clock_drift_ppm": clock_drift_ppm,
        "clock_alignment_offsets_ms": dict(DEFAULT_CLOCK_ALIGNMENT_OFFSETS_MS),
        "calibration_biases": {
            "radar_range_bias_m": biases.radar_range_bias_m,
            "imu_roll_bias_deg": biases.imu_roll_bias_deg,
            "imu_pitch_bias_deg": biases.imu_pitch_bias_deg,
            "camera_u_bias_px": biases.camera_u_bias_px,
            "camera_v_bias_px": biases.camera_v_bias_px,
        },
        "injected_drops": dropped_counts,
        "unaligned_synced_bundles": len(unaligned_bundles),
        "synchronizer_stats": sync_stats,
        "accuracy_metrics": metrics,
        "checks": checks,
        "passed": all(checks.values()),
    }


def run_sqlite_replay_verification(db_path: Union[str, Path]) -> Dict[str, Any]:
    """
    Mevcut bir SQLite kara kutu kaydını orijinal veritabanını salt-okunur (.backup ile geçici kopya)
    koruyarak `BlackBoxSqlLogger.replay()` üzerinden zaman damgası sırasıyla tekrar oynatır.
    """
    src_path = Path(db_path).resolve()
    if not src_path.exists():
        raise FileNotFoundError(f"SQLite veritabanı bulunamadı: {src_path}")

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_db = Path(tmpdir) / src_path.name
        ro_uri = f"file:{src_path.as_posix()}?mode=ro"
        src_conn = sqlite3.connect(ro_uri, uri=True)
        try:
            recorded_bundles = int(
                src_conn.execute("SELECT COUNT(*) FROM synced_bundles").fetchone()[0]
            )
            dst_conn = sqlite3.connect(str(tmp_db))
            try:
                src_conn.backup(dst_conn)
            finally:
                dst_conn.close()
        finally:
            src_conn.close()

        replay_bus = PubSubBus()
        tf_engine = CentroidTransformEngine()
        sync_engine = TimeSynchronizer(replay_bus, tf_engine=tf_engine)
        replayed_bundles: List[SyncedSensorBundle] = []
        replay_bus.subscribe(Topics.SYNCED_BUNDLE, replayed_bundles.append)

        reader_logger = BlackBoxSqlLogger(
            bus=PubSubBus(),
            db_filename=tmp_db.name,
            log_dir=str(tmp_db.parent),
            auto_start=False,
        )
        replayed_events = reader_logger.replay(replay_bus, realtime=False)

    stats = sync_engine.stats
    checks = {
        "replayed_events_positive": replayed_events > 0,
        "synced_bundles_positive": stats["synced_bundles_published"] > 0,
        "skew_within_tolerance": stats["skew_max_ms"] <= SYNC_TOLERANCE_MS,
        "covers_recorded_bundle_count": (
            stats["synced_bundles_published"] >= recorded_bundles
            and abs(stats["synced_bundles_published"] - recorded_bundles) <= 1
        ),
    }
    return {
        "db_path": str(src_path),
        "replayed_sensor_events": replayed_events,
        "recorded_synced_bundles": recorded_bundles,
        "replayed_synced_bundles": len(replayed_bundles),
        "synchronizer_stats": stats,
        "checks": checks,
        "passed": all(checks.values()),
    }


def format_fusion_report_markdown(
    fusion_res: Dict[str, Any],
    replay_res: Optional[Dict[str, Any]] = None,
) -> str:
    stats = fusion_res["synchronizer_stats"]
    m = fusion_res["accuracy_metrics"]
    lines = [
        "# Sensör Füzyonu (Saat Kayması, Bias & Paket Kaybı) Doğrulama Çıktısı",
        "",
        f"- **Kayıt İzi:** `{fusion_res['trace_path']}` ({fusion_res['total_trace_frames']} kare)",
        f"- **Saat Kayması (Clock Drift):** `{fusion_res['clock_drift_ppm']} ppm` + başlangıç ofsetleri `{fusion_res['clock_alignment_offsets_ms']}`",
        f"- **Hizalama Olmadan Eşleşen Bundle:** `{fusion_res['unaligned_synced_bundles']}`",
        f"- **Hizalı Eşleşen Bundle:** `{stats['synced_bundles_published']}` | Reddedilen Skew (`>40 ms`): `{stats['dropped_due_to_time_skew']}` | LiDAR'sız Kısmi Bundle: `{stats['partial_bundles_without_lidar']}`",
        f"- **Zaman Kayması (Skew):** avg=`{stats['skew_avg_ms']} ms`, p95=`{stats['skew_p95_ms']} ms`, max=`{stats['skew_max_ms']} ms`",
        "",
        "## Ham Sensör vs Centroid TF + Bias Telafisi Doğruluk Tablosu",
        "",
        "| Eksen / Metrik | Ham RMSE | Füzyon RMSE | İyileşme (%) | Örnek |",
        "|---|---:|---:|---:|---:|",
        f"| Yükseklik AGL (m) | {m['altitude_agl_m']['raw_rmse']:.4f} | {m['altitude_agl_m']['fused_rmse']:.4f} | %{m['altitude_agl_m']['reduction_pct']:.2f} | {m['altitude_agl_m']['samples']} |",
        f"| GPS 3B NED (m) | {m['gps_ned_3d_m']['raw_rmse']:.4f} | {m['gps_ned_3d_m']['fused_rmse']:.4f} | %{m['gps_ned_3d_m']['reduction_pct']:.2f} | {m['gps_ned_3d_m']['samples']} |",
        f"| Kamera Hedef XY (m) | {m['camera_target_xy_m']['raw_rmse']:.4f} | {m['camera_target_xy_m']['fused_rmse']:.4f} | %{m['camera_target_xy_m']['reduction_pct']:.2f} | {m['camera_target_xy_m']['samples']} |",
        f"| LiDAR Engel 3B (m) | {m['lidar_obstacle_3d_m']['raw_rmse']:.4f} | {m['lidar_obstacle_3d_m']['fused_rmse']:.4f} | %{m['lidar_obstacle_3d_m']['reduction_pct']:.2f} | {m['lidar_obstacle_3d_m']['samples']} |",
    ]
    if replay_res is not None:
        rs = replay_res["synchronizer_stats"]
        lines.extend(
            [
                "",
                "## SQLite Kara Kutu Tekrar Oynatma (Replay) Sonucu",
                "",
                f"- **Veritabanı:** `{replay_res['db_path']}`",
                f"- **Oynatılan Ham Olay:** `{replay_res['replayed_sensor_events']}`",
                f"- **Yeniden Oluşturulan / Kayıtlı Bundle:** `{rs['synced_bundles_published']} / {replay_res['recorded_synced_bundles']}`",
                f"- **Replay Skew (ms):** avg=`{rs['skew_avg_ms']}`, p95=`{rs['skew_p95_ms']}`, max=`{rs['skew_max_ms']}`",
            ]
        )
    lines.append("")
    lines.append(f"- **Genel Sonuç:** `{'PASS' if fusion_res['passed'] and (replay_res is None or replay_res['passed']) else 'FAIL'}`")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="GÖKAY İHA çoklu sensör füzyonu (saat kayması, bias ve paket kaybı) doğrulaması."
    )
    parser.add_argument("--trace", type=Path, default=DEFAULT_TRACE_PATH, help="JSONL uçuş izi yolu.")
    parser.add_argument("--replay-db", type=Path, default=None, help="Opsiyonel SQLite kara kutu Replay yolu.")
    parser.add_argument("--clock-drift-ppm", type=float, default=150.0, help="Simüle edilecek saat sürüklenmesi (ppm).")
    parser.add_argument("--seed", type=int, default=42, help="Deterministik rastgelelik tohumu.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Markdown rapor çıktı dosyası.")
    parser.add_argument("--json-out", type=Path, default=None, help="JSON sonuç çıktı dosyası.")
    args = parser.parse_args()

    fusion_res = run_fusion_verification(
        trace_path=args.trace,
        clock_drift_ppm=args.clock_drift_ppm,
        seed=args.seed,
    )
    replay_res = run_sqlite_replay_verification(args.replay_db) if args.replay_db else None

    md_text = format_fusion_report_markdown(fusion_res, replay_res)
    print(md_text)

    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(md_text, encoding="utf-8")

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        payload = {"fusion": fusion_res, "replay": replay_res}
        args.json_out.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    overall_passed = bool(fusion_res["passed"]) and (replay_res is None or bool(replay_res["passed"]))
    return 0 if overall_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
