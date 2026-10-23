"""
GÖKAY İHA TAKIMI - SQLite + Pandas/pandasql Kara Kutu Kayıt ve Replay Sistemi
PubSubBus.subscribe_all() üzerinden geçen tüm zaman damgalı mesajları gerçek zamanlı
uçuş döngüsünü bloklamadan (arka plan kuyruğu ile) storage/logs/*.db SQLite veritabanına
kaydeder. Pandas / pandasql ile SQL sorgulama ve zaman damgalı Replay (tekrar oynatma) sağlar.
"""

import dataclasses
import json
import os
import queue
import sqlite3
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from config.settings import Topics
from core.clock import now_ms, wall_timestamp_ms
from core.messages import (
    AlgorithmOutputMsg,
    BatteryStatusMsg,
    CameraFrameMsg,
    FinalFlightCommandMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus

# Pandas ve pandasql kütüphanelerini opsiyonel import et
try:
    import pandas as pd  # type: ignore
    HAS_PANDAS = True
except ImportError:
    pd = None  # type: ignore
    HAS_PANDAS = False

try:
    import pandasql  # type: ignore
    HAS_PANDASQL = True
except ImportError:
    pandasql = None  # type: ignore
    HAS_PANDASQL = False


_DEFAULT_LOG_DIR = Path(__file__).resolve().parent / "logs"

_MESSAGE_CLASS_MAP: Dict[str, Any] = {
    "CameraFrameMsg": CameraFrameMsg,
    "GpsRtkMsg": GpsRtkMsg,
    "RadarAltimeterMsg": RadarAltimeterMsg,
    "MotorPowerStateMsg": MotorPowerStateMsg,
    "LidarScanMsg": LidarScanMsg,
    "AlgorithmOutputMsg": AlgorithmOutputMsg,
    "FinalFlightCommandMsg": FinalFlightCommandMsg,
    "BatteryStatusMsg": BatteryStatusMsg,
    "SafetyEventMsg": SafetyEventMsg,
}


class BlackBoxSqlLogger:
    """
    Asenkron SQLite Kara Kutu kaydedici, SQL/pandasql sorgulayıcı ve Replay motoru.
    """

    def __init__(
        self,
        bus: PubSubBus,
        db_filename: str = "gokay_blackbox.db",
        log_dir: Optional[os.PathLike] = None,
        auto_start: bool = True,
    ) -> None:
        self.bus = bus
        target_dir = Path(log_dir) if log_dir is not None else _DEFAULT_LOG_DIR
        target_dir.mkdir(parents=True, exist_ok=True)
        self.db_path: Path = target_dir / db_filename

        self._queue: "queue.Queue[Optional[Tuple[str, Any, float]]]" = queue.Queue()
        self._running: bool = False
        self._worker_thread: Optional[threading.Thread] = None
        self._logged_count: int = 0
        self._db_lock = threading.RLock()

        self._init_schema()
        self.bus.subscribe_all(self._on_any_message)
        if auto_start:
            self.start()

    def _init_schema(self) -> None:
        """SQLite tablolarını ve WAL performans modunu oluşturur."""
        with self._db_lock:
            conn = sqlite3.connect(str(self.db_path))
            try:
                conn.execute("PRAGMA journal_mode=WAL;")
                conn.execute("PRAGMA synchronous=NORMAL;")
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS raw_events (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        timestamp_ms REAL NOT NULL,
                        wall_time_ms REAL NOT NULL,
                        topic TEXT NOT NULL,
                        msg_type TEXT NOT NULL,
                        payload_json TEXT NOT NULL
                    );
                    """
                )
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS synced_bundles (
                        bundle_id INTEGER PRIMARY KEY,
                        sync_timestamp_ms REAL NOT NULL,
                        max_time_skew_ms REAL NOT NULL,
                        centroid_north_m REAL,
                        centroid_east_m REAL,
                        centroid_down_m REAL,
                        centroid_altitude_agl_m REAL,
                        target_detected INTEGER,
                        target_offset_x_m REAL,
                        target_offset_y_m REAL,
                        obstacle_dist_m REAL,
                        roll_deg REAL,
                        pitch_deg REAL,
                        yaw_deg REAL,
                        throttle_pct REAL
                    );
                    """
                )
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS final_commands (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        timestamp_ms REAL NOT NULL,
                        dominant_source TEXT,
                        combined_effective_score REAL,
                        applied_braking_factor REAL,
                        vx_mps REAL,
                        vy_mps REAL,
                        vz_mps REAL,
                        yaw_rate_dps REAL,
                        ika_claw_open_approved INTEGER,
                        watchdog_tripped INTEGER,
                        mission_phase TEXT
                    );
                    """
                )
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS battery_telemetry (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        timestamp_ms REAL NOT NULL,
                        voltage_v REAL,
                        total_current_a REAL,
                        remaining_pct REAL,
                        pdb_temp_c REAL
                    );
                    """
                )
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS safety_events (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        timestamp_ms REAL NOT NULL,
                        severity TEXT,
                        event_code TEXT,
                        description TEXT
                    );
                    """
                )
                conn.commit()
            finally:
                conn.close()

    def start(self) -> None:
        """Arka plan SQLite yazıcı iş parçacığını (thread) başlatır."""
        if self._running:
            return
        self._running = True
        self._worker_thread = threading.Thread(
            target=self._writer_loop, name="GokaySqlLoggerThread", daemon=True
        )
        self._worker_thread.start()

    def stop(self) -> None:
        """Kuyruktaki tüm verileri diske yazar ve arka plan iş parçacığını kapatır."""
        if not self._running:
            return
        self.flush()
        self._running = False
        self._queue.put(None)
        if self._worker_thread is not None:
            self._worker_thread.join(timeout=2.0)
            self._worker_thread = None

    def flush(self, timeout_sec: float = 2.0) -> None:
        """Kuyrukta bekleyen tüm mesajların SQLite'a yazılmasını bekler."""
        deadline = time.perf_counter() + timeout_sec
        while not self._queue.empty() and time.perf_counter() < deadline:
            time.sleep(0.005)

    def _on_any_message(self, topic: str, message: Any) -> None:
        """PubSubBus.subscribe_all callback'i: Sıfır bloklama ile kuyruğa atar."""
        if not self._running:
            return
        self._queue.put_nowait((topic, message, wall_timestamp_ms()))

    @staticmethod
    def _extract_timestamp_ms(message: Any) -> float:
        if hasattr(message, "timestamp_ms"):
            return float(getattr(message, "timestamp_ms"))
        if hasattr(message, "sync_timestamp_ms"):
            return float(getattr(message, "sync_timestamp_ms"))
        return now_ms()

    @staticmethod
    def _serialize_message(message: Any) -> str:
        if dataclasses.is_dataclass(message):
            data = dataclasses.asdict(message)
            # raw_frame gibi serileştirilemeyen alanları temizle
            if "raw_frame" in data:
                data["raw_frame"] = None
            if "camera" in data and isinstance(data["camera"], dict):
                data["camera"]["raw_frame"] = None
            return json.dumps(data)
        return json.dumps({"repr": str(message)})

    def _writer_loop(self) -> None:
        """Kuyruktan gelen mesajları toplu (batch) olarak SQLite'a yazar."""
        conn = sqlite3.connect(str(self.db_path), check_same_thread=False)
        try:
            while self._running or not self._queue.empty():
                try:
                    item = self._queue.get(timeout=0.05)
                except queue.Empty:
                    continue

                if item is None:
                    self._queue.task_done()
                    break

                batch = [item]
                while len(batch) < 64:
                    try:
                        nxt = self._queue.get_nowait()
                        if nxt is None:
                            self._running = False
                            self._queue.task_done()
                            break
                        batch.append(nxt)
                    except queue.Empty:
                        break

                with self._db_lock:
                    cur = conn.cursor()
                    for topic, msg, wall_ms in batch:
                        ts_ms = self._extract_timestamp_ms(msg)
                        msg_type = type(msg).__name__
                        payload_str = self._serialize_message(msg)
                        cur.execute(
                            "INSERT INTO raw_events (timestamp_ms, wall_time_ms, topic, msg_type, payload_json) "
                            "VALUES (?, ?, ?, ?, ?)",
                            (ts_ms, wall_ms, topic, msg_type, payload_str),
                        )

                        if isinstance(msg, SyncedSensorBundle):
                            tx = (
                                msg.target_offset_from_centroid_m[0]
                                if msg.target_offset_from_centroid_m
                                else None
                            )
                            ty = (
                                msg.target_offset_from_centroid_m[1]
                                if msg.target_offset_from_centroid_m
                                else None
                            )
                            cur.execute(
                                "INSERT OR REPLACE INTO synced_bundles VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                                (
                                    msg.bundle_id,
                                    msg.sync_timestamp_ms,
                                    msg.max_time_skew_ms,
                                    msg.centroid_ned_m[0],
                                    msg.centroid_ned_m[1],
                                    msg.centroid_ned_m[2],
                                    msg.centroid_altitude_agl_m,
                                    1 if msg.camera.target_detected else 0,
                                    tx,
                                    ty,
                                    msg.obstacle_distance_from_centroid_m,
                                    msg.motors.roll_deg,
                                    msg.motors.pitch_deg,
                                    msg.motors.yaw_deg,
                                    msg.motors.throttle_pct,
                                ),
                            )
                        elif isinstance(msg, FinalFlightCommandMsg):
                            cur.execute(
                                "INSERT INTO final_commands "
                                "(timestamp_ms, dominant_source, combined_effective_score, applied_braking_factor, "
                                "vx_mps, vy_mps, vz_mps, yaw_rate_dps, ika_claw_open_approved, watchdog_tripped, mission_phase) "
                                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                                (
                                    msg.timestamp_ms,
                                    msg.dominant_source,
                                    msg.combined_effective_score,
                                    msg.applied_braking_factor,
                                    msg.vx_mps,
                                    msg.vy_mps,
                                    msg.vz_mps,
                                    msg.yaw_rate_dps,
                                    1 if msg.ika_claw_open_approved else 0,
                                    1 if msg.watchdog_tripped else 0,
                                    msg.mission_phase,
                                ),
                            )
                        elif isinstance(msg, BatteryStatusMsg):
                            cur.execute(
                                "INSERT INTO battery_telemetry "
                                "(timestamp_ms, voltage_v, total_current_a, remaining_pct, pdb_temp_c) "
                                "VALUES (?, ?, ?, ?, ?)",
                                (
                                    msg.timestamp_ms,
                                    msg.voltage_v,
                                    msg.total_current_a,
                                    msg.remaining_pct,
                                    msg.pdb_temp_c,
                                ),
                            )
                        elif isinstance(msg, SafetyEventMsg):
                            cur.execute(
                                "INSERT INTO safety_events "
                                "(timestamp_ms, severity, event_code, description) "
                                "VALUES (?, ?, ?, ?)",
                                (msg.timestamp_ms, msg.severity, msg.event_code, msg.description),
                            )

                        self._logged_count += 1
                    conn.commit()

                for _ in batch:
                    self._queue.task_done()
        finally:
            conn.close()

    def query_sql(self, sql_query: str, params: Tuple[Any, ...] = ()) -> Any:
        """
        SQLite veritabanı üzerinde doğrudan SQL sorgusu çalıştırır.
        Pandas kuruluysa DataFrame, değilse sözlük listesi (List[Dict]) döndürür.
        """
        self.flush()
        with self._db_lock:
            conn = sqlite3.connect(str(self.db_path))
            try:
                if HAS_PANDAS and pd is not None:
                    return pd.read_sql_query(sql_query, conn, params=params)
                conn.row_factory = sqlite3.Row
                cur = conn.execute(sql_query, params)
                return [dict(row) for row in cur.fetchall()]
            finally:
                conn.close()

    def query_pandasql(self, sql_query: str) -> Any:
        """
        Tabloları Pandas DataFrame olarak yükler ve pandasql (veya SQLite motoru)
        ile SQL sorgusunu çalıştırır.
        """
        self.flush()
        if HAS_PANDAS and HAS_PANDASQL and pd is not None and pandasql is not None:
            with self._db_lock:
                conn = sqlite3.connect(str(self.db_path))
                try:
                    env = {
                        "raw_events": pd.read_sql_query("SELECT * FROM raw_events", conn),
                        "synced_bundles": pd.read_sql_query("SELECT * FROM synced_bundles", conn),
                        "final_commands": pd.read_sql_query("SELECT * FROM final_commands", conn),
                        "battery_telemetry": pd.read_sql_query("SELECT * FROM battery_telemetry", conn),
                        "safety_events": pd.read_sql_query("SELECT * FROM safety_events", conn),
                    }
                finally:
                    conn.close()
            return pandasql.sqldf(sql_query, env)
        return self.query_sql(sql_query)

    @staticmethod
    def _reconstruct_message(msg_type: str, payload: Dict[str, Any]) -> Any:
        """JSON verisinden orijinal frozen dataclass nesnesini yeniden inşa eder."""
        if msg_type == "MotorPowerStateMsg":
            payload["motor_rpms"] = tuple(payload["motor_rpms"])
            payload["motor_currents_a"] = tuple(payload["motor_currents_a"])
            return MotorPowerStateMsg(**payload)
        if msg_type == "LidarScanMsg":
            payload["obstacle_Vector_frd_m"] = tuple(payload["obstacle_Vector_frd_m"])
            return LidarScanMsg(**payload)
        if msg_type in _MESSAGE_CLASS_MAP:
            cls = _MESSAGE_CLASS_MAP[msg_type]
            return cls(**payload)
        return payload

    def replay(
        self,
        target_bus: PubSubBus,
        start_ts_ms: Optional[float] = None,
        end_ts_ms: Optional[float] = None,
        topics_filter: Optional[Sequence[str]] = None,
        realtime: bool = False,
    ) -> int:
        """
        Kaydedilmiş sensör veya kontrol mesajlarını zaman damgası sırasıyla
        target_bus üzerine tekrar yayınlar (Replay).
        Varsayılan olarak ham sensör mesajlarını (sensor/* ve telemetry/battery_pdb)
        oynatarak tüm kontrol hattının aynı verilerle yeniden koşmasını sağlar.
        """
        self.flush()
        if topics_filter is None:
            topics_filter = (
                Topics.SENSOR_CAMERA,
                Topics.SENSOR_GPS,
                Topics.SENSOR_RADAR,
                Topics.SENSOR_MOTORS,
                Topics.SENSOR_LIDAR,
                Topics.TELEMETRY_BATTERY,
            )

        placeholders = ",".join("?" for _ in topics_filter)
        query = (
            f"SELECT timestamp_ms, topic, msg_type, payload_json "
            f"FROM raw_events WHERE topic IN ({placeholders})"
        )
        params: List[Any] = list(topics_filter)

        if start_ts_ms is not None:
            query += " AND timestamp_ms >= ?"
            params.append(float(start_ts_ms))
        if end_ts_ms is not None:
            query += " AND timestamp_ms <= ?"
            params.append(float(end_ts_ms))

        query += " ORDER BY timestamp_ms ASC, id ASC"

        with self._db_lock:
            conn = sqlite3.connect(str(self.db_path))
            try:
                rows = conn.execute(query, tuple(params)).fetchall()
            finally:
                conn.close()

        replayed = 0
        prev_ts: Optional[float] = None
        for ts_ms, topic, msg_type, payload_json in rows:
            if realtime and prev_ts is not None:
                dt_sec = max(0.0, (float(ts_ms) - prev_ts) / 1000.0)
                if dt_sec > 0.0:
                    time.sleep(min(dt_sec, 0.2))
            prev_ts = float(ts_ms)

            payload_dict = json.loads(payload_json)
            msg_obj = self._reconstruct_message(msg_type, payload_dict)
            target_bus.publish(topic, msg_obj)
            replayed += 1

        return replayed

    @property
    def logged_count(self) -> int:
        return self._logged_count
