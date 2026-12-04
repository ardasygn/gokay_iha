"""
GÖKAY İHA TAKIMI - Zaman Damgalı Pub/Sub Mesaj Veri Yapıları
ZeroMQ / MsgPack çok süreçli haberleşme için açık şema sürümlü (`schema_v`)
`to_dict` / `from_dict` serileştirme yardımcıları içerir (pickle kullanılmaz).
"""

import dataclasses
from dataclasses import dataclass, field
from enum import Enum
import time
from typing import Any, Dict, Optional, Tuple, Type

from core.clock import now_ms

try:
    import msgpack  # type: ignore
    HAS_MSGPACK = True
except ImportError:
    msgpack = None  # type: ignore
    HAS_MSGPACK = False


MESSAGE_SCHEMA_VERSION: int = 1


def _normalize_for_dict(val: Any) -> Any:
    if isinstance(val, Enum):
        return val.value
    if isinstance(val, tuple):
        return [_normalize_for_dict(x) for x in val]
    if isinstance(val, list):
        return [_normalize_for_dict(x) for x in val]
    if dataclasses.is_dataclass(val):
        return val.to_dict() if hasattr(val, "to_dict") else dataclasses.asdict(val)
    return val


def _validate_schema_version(data: Dict[str, Any]) -> None:
    if "schema_v" not in data:
        raise ValueError("Mesaj sozlugunde 'schema_v' alani eksik.")
    sv = int(data["schema_v"])
    if sv != MESSAGE_SCHEMA_VERSION:
        raise ValueError(
            f"Desteklenmeyen mesaj sema surumu: schema_v={sv} (beklenen={MESSAGE_SCHEMA_VERSION})"
        )


def _as_float_tuple3(raw: Any, default: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Tuple[float, float, float]:
    if raw is None:
        return default
    if len(raw) != 3:
        raise ValueError(f"3 elemanli tuple bekleniyordu, alinan: {raw!r}")
    return (float(raw[0]), float(raw[1]), float(raw[2]))


def _as_float_tuple4(raw: Any, default: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)) -> Tuple[float, float, float, float]:
    if raw is None:
        return default
    if len(raw) != 4:
        raise ValueError(f"4 elemanli tuple bekleniyordu, alinan: {raw!r}")
    return (float(raw[0]), float(raw[1]), float(raw[2]), float(raw[3]))


class _SerializableMsgMixin:
    """Tüm mesaj dataclass'ları için ortak `to_dict` / `schema_v` yardımcısı."""

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "schema_v": MESSAGE_SCHEMA_VERSION,
            "msg_type": type(self).__name__,
        }
        for f in dataclasses.fields(self):  # type: ignore[arg-type]
            val = getattr(self, f.name)
            if f.name == "raw_frame":
                out[f.name] = None
            else:
                out[f.name] = _normalize_for_dict(val)
        return out


class MissionPhase(str, Enum):
    """Görev Durum Makinesi (FSM) Aşamaları"""
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    CRUISE_TO_TARGET = "CRUISE_TO_TARGET"
    TARGET_VERIFY = "TARGET_VERIFY"
    DESCEND_AND_ALIGN = "DESCEND_AND_ALIGN"
    RELEASE_IKA = "RELEASE_IKA"
    RETURN_TO_HOME = "RETURN_TO_HOME"
    RTL = "RTL"
    PRECISION_LANDING = "PRECISION_LANDING"
    EMERGENCY_HOLD = "EMERGENCY_HOLD"
    COMPLETED = "COMPLETED"


# ==============================================================================
# 1. SENKRONİZE HATTI SENSÖR MESAJLARI (Zaman Eşlemeye Girenler)
# ==============================================================================

@dataclass(frozen=True)
class CameraFrameMsg(_SerializableMsgMixin):
    """Kamera (RGB / FLIR Lepton Termal) Zaman Damgalı Veri Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    frame_id: int = 0
    width: int = 640
    height: int = 480
    # Hedef / İniş Pist / ArUco tespit bilgisi
    target_detected: bool = False
    target_pixel_u: float = 320.0       # Hedefin yatay piksel koordinatı
    target_pixel_v: float = 240.0       # Hedefin dikey piksel koordinatı
    target_confidence: float = 0.0      # [0.0 - 1.0] güven skoru
    thermal_max_temp_c: float = 25.0    # FLIR Lepton en yüksek sıcaklık (°C)
    raw_frame: Optional[Any] = None     # OpenCV numpy array referansı (opsiyonel)
    processing_time_ms: float = 0.0     # Kare yakalama / CV işleme süresi (ms)
    capture_perf_ns: int = field(default_factory=time.perf_counter_ns)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CameraFrameMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            frame_id=int(data.get("frame_id", 0)),
            width=int(data.get("width", 640)),
            height=int(data.get("height", 480)),
            target_detected=bool(data.get("target_detected", False)),
            target_pixel_u=float(data.get("target_pixel_u", 320.0)),
            target_pixel_v=float(data.get("target_pixel_v", 240.0)),
            target_confidence=float(data.get("target_confidence", 0.0)),
            thermal_max_temp_c=float(data.get("thermal_max_temp_c", 25.0)),
            raw_frame=None,
            processing_time_ms=float(data.get("processing_time_ms", 0.0)),
            capture_perf_ns=int(data.get("capture_perf_ns", 0)),
        )


@dataclass(frozen=True)
class GpsRtkMsg(_SerializableMsgMixin):
    """Here3+ / Here4 RTK GPS Zaman Damgalı Konum Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    latitude_deg: float = 0.0
    longitude_deg: float = 0.0
    altitude_msl_m: float = 0.0
    # Kalkış noktasına göre yerel NED (Kuzey, Doğu, Aşağı) metre koordinatları
    north_m: float = 0.0
    east_m: float = 0.0
    down_m: float = 0.0
    rtk_fix_type: int = 6               # 6 = RTK Fixed (cm hassasiyeti)
    hdop: float = 0.5

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "GpsRtkMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            latitude_deg=float(data.get("latitude_deg", 0.0)),
            longitude_deg=float(data.get("longitude_deg", 0.0)),
            altitude_msl_m=float(data.get("altitude_msl_m", 0.0)),
            north_m=float(data.get("north_m", 0.0)),
            east_m=float(data.get("east_m", 0.0)),
            down_m=float(data.get("down_m", 0.0)),
            rtk_fix_type=int(data.get("rtk_fix_type", 6)),
            hdop=float(data.get("hdop", 0.5)),
        )


@dataclass(frozen=True)
class RadarAltimeterMsg(_SerializableMsgMixin):
    """24GHz mmWave Radar Altimetre Zaman Damgalı Mesafe Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    surface_distance_m: float = 0.0     # Toz/dumandan etkilenmeyen gerçek yer mesafesi
    vertical_velocity_mps: float = 0.0  # Dikey alçalma/yükselme hızı (m/s)
    signal_quality: float = 1.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "RadarAltimeterMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            surface_distance_m=float(data.get("surface_distance_m", 0.0)),
            vertical_velocity_mps=float(data.get("vertical_velocity_mps", 0.0)),
            signal_quality=float(data.get("signal_quality", 1.0)),
        )


@dataclass(frozen=True)
class MotorPowerStateMsg(_SerializableMsgMixin):
    """
    4x Hobbywing X8 İtki Sistemi + Pixhawk 6C Gövde Eğim (IMU) Paketi
    Motor sırası: (Motor1_ÖnSağ, Motor2_ArkaSol, Motor3_ÖnSol, Motor4_ArkaSağ)
    """
    timestamp_ms: float = field(default_factory=now_ms)
    motor_rpms: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    motor_currents_a: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    throttle_pct: float = 0.0           # Ortalama gaz açıklığı (%)
    # Koordinat dönüşümü (Centroid TF) için anlık gövde açıları
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "MotorPowerStateMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            motor_rpms=_as_float_tuple4(data.get("motor_rpms")),
            motor_currents_a=_as_float_tuple4(data.get("motor_currents_a")),
            throttle_pct=float(data.get("throttle_pct", 0.0)),
            roll_deg=float(data.get("roll_deg", 0.0)),
            pitch_deg=float(data.get("pitch_deg", 0.0)),
            yaw_deg=float(data.get("yaw_deg", 0.0)),
        )


@dataclass(frozen=True)
class LidarScanMsg(_SerializableMsgMixin):
    """Gelecekte Eklenecek LiDAR Sensörü Zaman Damgalı Engel Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    min_distance_m: float = 99.0        # En yakın engelin mesafesi (metre)
    obstacle_Vector_frd_m: Tuple[float, float, float] = (99.0, 0.0, 0.0)  # Sensöre göre (x,y,z)
    points_count: int = 0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "LidarScanMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            min_distance_m=float(data.get("min_distance_m", 99.0)),
            obstacle_Vector_frd_m=_as_float_tuple3(
                data.get("obstacle_Vector_frd_m"), (99.0, 0.0, 0.0)
            ),
            points_count=int(data.get("points_count", 0)),
        )


# ==============================================================================
# 2. EŞZAMANLI VE TEK NOKTAYA (CENTROID) DÖNÜŞTÜRÜLMÜŞ ATOMİK PAKET
# ==============================================================================

@dataclass(frozen=True)
class SyncedSensorBundle(_SerializableMsgMixin):
    """
    TimeSynchronizer ve CentroidTransformEngine tarafından üretilen,
    tüm zaman damgaları doğrulanmış ve drone'un hacimsel merkezine (tek noktaya)
    hizalanmış paket. Kontrol algoritmaları SADECE bu pakete abone olur.
    """
    bundle_id: int
    sync_timestamp_ms: float
    max_time_skew_ms: float             # Paketteki sensörler arası en büyük zaman farkı (ms)

    # Ham sensör verileri
    camera: CameraFrameMsg
    gps: GpsRtkMsg
    radar: RadarAltimeterMsg
    motors: MotorPowerStateMsg
    lidar: Optional[LidarScanMsg]       # LiDAR takılı değilse None

    # --- Drone Hacimsel Merkezine (Centroid) Göre Hesaplanmış Net Değerler ---
    # 1. Drone merkezinin Dünya (NED) koordinatı (metre)
    centroid_ned_m: Tuple[float, float, float]
    # 2. Drone merkezinin yerden gerçek yüksekliği (eğim ve radar montaj farkı düzeltilmiş)
    centroid_altitude_agl_m: float
    # 3. Kameradaki hedefin drone merkezine göre (İleri_X, Sağ_Y, Aşağı_Z) metre cinsinden farkı
    target_offset_from_centroid_m: Optional[Tuple[float, float, float]]
    # 4. En yakın engelin drone merkezine göre (İleri_X, Sağ_Y, Aşağı_Z) metre vektörü ve net mesafesi
    obstacle_from_centroid_m: Optional[Tuple[float, float, float]]
    obstacle_distance_from_centroid_m: float = 99.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SyncedSensorBundle":
        _validate_schema_version(data)
        lidar_raw = data.get("lidar")
        tgt_raw = data.get("target_offset_from_centroid_m")
        obs_raw = data.get("obstacle_from_centroid_m")
        return cls(
            bundle_id=int(data["bundle_id"]),
            sync_timestamp_ms=float(data["sync_timestamp_ms"]),
            max_time_skew_ms=float(data["max_time_skew_ms"]),
            camera=CameraFrameMsg.from_dict(data["camera"]),
            gps=GpsRtkMsg.from_dict(data["gps"]),
            radar=RadarAltimeterMsg.from_dict(data["radar"]),
            motors=MotorPowerStateMsg.from_dict(data["motors"]),
            lidar=LidarScanMsg.from_dict(lidar_raw) if lidar_raw is not None else None,
            centroid_ned_m=_as_float_tuple3(data["centroid_ned_m"]),
            centroid_altitude_agl_m=float(data["centroid_altitude_agl_m"]),
            target_offset_from_centroid_m=_as_float_tuple3(tgt_raw) if tgt_raw is not None else None,
            obstacle_from_centroid_m=_as_float_tuple3(obs_raw) if obs_raw is not None else None,
            obstacle_distance_from_centroid_m=float(
                data.get("obstacle_distance_from_centroid_m", 99.0)
            ),
        )


# ==============================================================================
# 3. ALGORİTMA ÇIKTILARI VE KOMUT HAKEMİ MESAJLARI
# ==============================================================================

@dataclass(frozen=True)
class AlgorithmOutputMsg(_SerializableMsgMixin):
    """
    Abone algoritmaların (Pilot, Çarpışma, Hassas İniş, Otonom Sürüş)
    ürettiği öncelikli ve çarpanlı hız/aksiyon talebi.
    """
    timestamp_ms: float = field(default_factory=now_ms)
    source_name: str = "AUTONOMOUS_NAV"
    base_score: float = 50.0            # Örn: Pilot=100, Çarpışma=80, İniş=60, Otonom=50
    dynamic_multiplier: float = 1.0     # Çarpışma yakınlığına göre 1.0 -> 1.25 (80 -> 100 öncelik)
    braking_damping_factor: float = 1.0 # [0.0 - 1.0] Pilot dahil hızı sönümleyen fren çarpanı

    # Drone Merkezine (Centroid) göre talep edilen hızlar
    vx_mps: float = 0.0                 # İleri (+) / Geri (-) hız [m/s]
    vy_mps: float = 0.0                 # Sağ (+) / Sol (-) hız [m/s]
    vz_mps: float = 0.0                 # Aşağı (+) / Yukarı (-) hız [m/s]
    yaw_rate_dps: float = 0.0           # Dönüş hızı [derece/sn]

    request_ika_release: bool = False   # WGM46-A kepçe açma talebi
    source_capture_ns: Optional[int] = None

    @property
    def effective_score(self) -> float:
        """Taban öncelik ile dinamik çarpanın çarpımı (Örn: 80 * 1.25 = 100)"""
        return self.base_score * self.dynamic_multiplier

    @property
    def effective_priority(self) -> float:
        """effective_score için okunabilir öncelik takma adı."""
        return self.effective_score

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "AlgorithmOutputMsg":
        _validate_schema_version(data)
        cap_ns = data.get("source_capture_ns")
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            source_name=str(data.get("source_name", "AUTONOMOUS_NAV")),
            base_score=float(data.get("base_score", 50.0)),
            dynamic_multiplier=float(data.get("dynamic_multiplier", 1.0)),
            braking_damping_factor=float(data.get("braking_damping_factor", 1.0)),
            vx_mps=float(data.get("vx_mps", 0.0)),
            vy_mps=float(data.get("vy_mps", 0.0)),
            vz_mps=float(data.get("vz_mps", 0.0)),
            yaw_rate_dps=float(data.get("yaw_rate_dps", 0.0)),
            request_ika_release=bool(data.get("request_ika_release", False)),
            source_capture_ns=int(cap_ns) if cap_ns is not None else None,
        )


@dataclass(frozen=True)
class FinalFlightCommandMsg(_SerializableMsgMixin):
    """
    100ms Yoğunluk Filtresi + Öncelikli Hakem + Safety Interlock sonrasında
    Pixhawk 6C'ye gönderilen nihai güvenli komut.
    """
    timestamp_ms: float = field(default_factory=now_ms)
    dominant_source: str = "NONE"
    combined_effective_score: float = 0.0
    applied_braking_factor: float = 1.0
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    yaw_rate_dps: float = 0.0
    ika_claw_open_approved: bool = False
    watchdog_tripped: bool = False
    mission_phase: str = MissionPhase.IDLE.value
    source_sensor_ts_ms: Optional[float] = None
    source_capture_ns: Optional[int] = None

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "FinalFlightCommandMsg":
        _validate_schema_version(data)
        src_ts = data.get("source_sensor_ts_ms")
        cap_ns = data.get("source_capture_ns")
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            dominant_source=str(data.get("dominant_source", "NONE")),
            combined_effective_score=float(data.get("combined_effective_score", 0.0)),
            applied_braking_factor=float(data.get("applied_braking_factor", 1.0)),
            vx_mps=float(data.get("vx_mps", 0.0)),
            vy_mps=float(data.get("vy_mps", 0.0)),
            vz_mps=float(data.get("vz_mps", 0.0)),
            yaw_rate_dps=float(data.get("yaw_rate_dps", 0.0)),
            ika_claw_open_approved=bool(data.get("ika_claw_open_approved", False)),
            watchdog_tripped=bool(data.get("watchdog_tripped", False)),
            mission_phase=str(data.get("mission_phase", MissionPhase.IDLE.value)),
            source_sensor_ts_ms=float(src_ts) if src_ts is not None else None,
            source_capture_ns=int(cap_ns) if cap_ns is not None else None,
        )


@dataclass(frozen=True)
class FlightCoreHeartbeatMsg(_SerializableMsgMixin):
    """FlightCore sürecinin her kontrol tick'inde yayınladığı canlılık mesajı."""
    timestamp_ms: float = field(default_factory=now_ms)
    tick_seq: int = 0
    mission_phase: str = MissionPhase.IDLE.value
    target_hz: float = 5.0
    vision_stale: bool = False

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "FlightCoreHeartbeatMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            tick_seq=int(data.get("tick_seq", 0)),
            mission_phase=str(data.get("mission_phase", MissionPhase.IDLE.value)),
            target_hz=float(data.get("target_hz", 5.0)),
            vision_stale=bool(data.get("vision_stale", False)),
        )


@dataclass(frozen=True)
class EmergencyOverrideMsg(_SerializableMsgMixin):
    """Watchdog veya üst güvenlik katmanından mavlink_proc'a gönderilen öncelikli acil duruş."""
    timestamp_ms: float = field(default_factory=now_ms)
    source: str = "WATCHDOG_PROC"
    reason: str = "HEARTBEAT_TIMEOUT"
    target_mode: str = "LOITER"
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    yaw_rate_dps: float = 0.0
    claw_pwm: int = 1100
    mission_phase: str = MissionPhase.EMERGENCY_HOLD.value

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "EmergencyOverrideMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            source=str(data.get("source", "WATCHDOG_PROC")),
            reason=str(data.get("reason", "HEARTBEAT_TIMEOUT")),
            target_mode=str(data.get("target_mode", "LOITER")),
            vx_mps=float(data.get("vx_mps", 0.0)),
            vy_mps=float(data.get("vy_mps", 0.0)),
            vz_mps=float(data.get("vz_mps", 0.0)),
            yaw_rate_dps=float(data.get("yaw_rate_dps", 0.0)),
            claw_pwm=int(data.get("claw_pwm", 1100)),
            mission_phase=str(data.get("mission_phase", MissionPhase.EMERGENCY_HOLD.value)),
        )


# ==============================================================================
# 4. BAĞIMSIZ (KONTROL DÖNGÜSÜ DIŞI) TELEMETRİ MESAJLARI
# ==============================================================================

@dataclass(frozen=True)
class BatteryStatusMsg(_SerializableMsgMixin):
    """Endüstriyel 150A/350A Hall Effect PDB / BMS Bağımsız Zaman Damgalı Paket"""
    timestamp_ms: float = field(default_factory=now_ms)
    voltage_v: float = 48.0             # 12S LiPo/Li-Ion voltajı
    total_current_a: float = 0.0        # Hall Effect sensörden okunan toplam akım (A)
    remaining_pct: float = 100.0
    pdb_temp_c: float = 30.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "BatteryStatusMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            voltage_v=float(data.get("voltage_v", 48.0)),
            total_current_a=float(data.get("total_current_a", 0.0)),
            remaining_pct=float(data.get("remaining_pct", 100.0)),
            pdb_temp_c=float(data.get("pdb_temp_c", 30.0)),
        )


@dataclass(frozen=True)
class SafetyEventMsg(_SerializableMsgMixin):
    """Safety Interlock ve Watchdog Uyarı/Kilit Kayıt Mesajı"""
    timestamp_ms: float = field(default_factory=now_ms)
    severity: str = "INFO"              # INFO, WARNING, CRITICAL
    event_code: str = ""
    description: str = ""

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SafetyEventMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            severity=str(data.get("severity", "INFO")),
            event_code=str(data.get("event_code", "")),
            description=str(data.get("description", "")),
        )


@dataclass(frozen=True)
class SystemHealthMsg(_SerializableMsgMixin):
    """CPU, RAM, GPU, Gerçekleşen Frekans ve Gecikme (Latency) Performans Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    platform_tag: str = ""
    is_raspberry_pi: bool = False
    rate_mode: str = "STANDBY_5HZ"
    achieved_sensor_hz: float = 0.0
    achieved_motor_hz: float = 0.0
    cpu_process_pct: float = 0.0
    cpu_system_pct: float = 0.0
    cpu_temp_c: Optional[float] = None
    rpi_throttled_hex: str = "N/A"
    ram_rss_mb: float = 0.0
    ram_system_pct: float = 0.0
    gpu_util_pct: Optional[float] = None
    gpu_mem_mb: Optional[float] = None
    gpu_backend: str = "CPU-Only"
    frame_proc_avg_ms: float = 0.0
    frame_proc_p95_ms: float = 0.0
    e2e_cmd_avg_ms: float = 0.0
    e2e_cmd_p95_ms: float = 0.0
    e2e_cmd_max_ms: float = 0.0
    telemetry_avg_ms: float = 0.0
    telemetry_p95_ms: float = 0.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SystemHealthMsg":
        _validate_schema_version(data)
        cpu_t = data.get("cpu_temp_c")
        gpu_u = data.get("gpu_util_pct")
        gpu_m = data.get("gpu_mem_mb")
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            platform_tag=str(data.get("platform_tag", "")),
            is_raspberry_pi=bool(data.get("is_raspberry_pi", False)),
            rate_mode=str(data.get("rate_mode", "STANDBY_5HZ")),
            achieved_sensor_hz=float(data.get("achieved_sensor_hz", 0.0)),
            achieved_motor_hz=float(data.get("achieved_motor_hz", 0.0)),
            cpu_process_pct=float(data.get("cpu_process_pct", 0.0)),
            cpu_system_pct=float(data.get("cpu_system_pct", 0.0)),
            cpu_temp_c=float(cpu_t) if cpu_t is not None else None,
            rpi_throttled_hex=str(data.get("rpi_throttled_hex", "N/A")),
            ram_rss_mb=float(data.get("ram_rss_mb", 0.0)),
            ram_system_pct=float(data.get("ram_system_pct", 0.0)),
            gpu_util_pct=float(gpu_u) if gpu_u is not None else None,
            gpu_mem_mb=float(gpu_m) if gpu_m is not None else None,
            gpu_backend=str(data.get("gpu_backend", "CPU-Only")),
            frame_proc_avg_ms=float(data.get("frame_proc_avg_ms", 0.0)),
            frame_proc_p95_ms=float(data.get("frame_proc_p95_ms", 0.0)),
            e2e_cmd_avg_ms=float(data.get("e2e_cmd_avg_ms", 0.0)),
            e2e_cmd_p95_ms=float(data.get("e2e_cmd_p95_ms", 0.0)),
            e2e_cmd_max_ms=float(data.get("e2e_cmd_max_ms", 0.0)),
            telemetry_avg_ms=float(data.get("telemetry_avg_ms", 0.0)),
            telemetry_p95_ms=float(data.get("telemetry_p95_ms", 0.0)),
        )


@dataclass(frozen=True)
class DecisionAuditMsg(_SerializableMsgMixin):
    """'Bu karar neden verildi?' açıklaması için uçuş kararı denetim kaydı."""

    timestamp_ms: float = field(default_factory=now_ms)
    mission_phase: str = MissionPhase.IDLE.value
    dominant_source: str = "NONE"
    raw_vx_mps: float = 0.0
    raw_vy_mps: float = 0.0
    raw_vz_mps: float = 0.0
    raw_release_req: bool = False
    final_vx_mps: float = 0.0
    final_vy_mps: float = 0.0
    final_vz_mps: float = 0.0
    claw_open_approved: bool = False
    claw_pwm: int = 1100
    sensor_health_summary: str = "NOMINAL"
    safety_action: str = "PASS"
    reason_codes: Tuple[str, ...] = ()
    altitude_agl_m: float = 0.0
    north_m: float = 0.0
    east_m: float = 0.0
    obstacle_dist_m: float = 99.0
    battery_v: float = 48.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "DecisionAuditMsg":
        _validate_schema_version(data)
        return cls(
            timestamp_ms=float(data["timestamp_ms"]),
            mission_phase=str(data.get("mission_phase", MissionPhase.IDLE.value)),
            dominant_source=str(data.get("dominant_source", "NONE")),
            raw_vx_mps=float(data.get("raw_vx_mps", 0.0)),
            raw_vy_mps=float(data.get("raw_vy_mps", 0.0)),
            raw_vz_mps=float(data.get("raw_vz_mps", 0.0)),
            raw_release_req=bool(data.get("raw_release_req", False)),
            final_vx_mps=float(data.get("final_vx_mps", 0.0)),
            final_vy_mps=float(data.get("final_vy_mps", 0.0)),
            final_vz_mps=float(data.get("final_vz_mps", 0.0)),
            claw_open_approved=bool(data.get("claw_open_approved", False)),
            claw_pwm=int(data.get("claw_pwm", 1100)),
            sensor_health_summary=str(data.get("sensor_health_summary", "NOMINAL")),
            safety_action=str(data.get("safety_action", "PASS")),
            reason_codes=tuple(str(r) for r in data.get("reason_codes", ())),
            altitude_agl_m=float(data.get("altitude_agl_m", 0.0)),
            north_m=float(data.get("north_m", 0.0)),
            east_m=float(data.get("east_m", 0.0)),
            obstacle_dist_m=float(data.get("obstacle_dist_m", 99.0)),
            battery_v=float(data.get("battery_v", 48.0)),
        )


MESSAGE_REGISTRY: Dict[str, Type[Any]] = {
    "CameraFrameMsg": CameraFrameMsg,
    "GpsRtkMsg": GpsRtkMsg,
    "RadarAltimeterMsg": RadarAltimeterMsg,
    "MotorPowerStateMsg": MotorPowerStateMsg,
    "LidarScanMsg": LidarScanMsg,
    "SyncedSensorBundle": SyncedSensorBundle,
    "AlgorithmOutputMsg": AlgorithmOutputMsg,
    "FinalFlightCommandMsg": FinalFlightCommandMsg,
    "FlightCoreHeartbeatMsg": FlightCoreHeartbeatMsg,
    "EmergencyOverrideMsg": EmergencyOverrideMsg,
    "BatteryStatusMsg": BatteryStatusMsg,
    "SafetyEventMsg": SafetyEventMsg,
    "SystemHealthMsg": SystemHealthMsg,
    "DecisionAuditMsg": DecisionAuditMsg,
}


def message_to_dict(msg: Any) -> Dict[str, Any]:
    """Mesaj nesnesini açık `schema_v` içeren MsgPack-uyumlu sözlüğe çevirir."""
    if hasattr(msg, "to_dict"):
        return msg.to_dict()
    if dataclasses.is_dataclass(msg):
        data = dataclasses.asdict(msg)
        data["schema_v"] = MESSAGE_SCHEMA_VERSION
        data["msg_type"] = type(msg).__name__
        return data
    if isinstance(msg, dict):
        out = dict(msg)
        out.setdefault("schema_v", MESSAGE_SCHEMA_VERSION)
        out.setdefault("msg_type", "dict")
        return out
    raise TypeError(f"Serilestirilemeyen mesaj tipi: {type(msg)!r}")


def message_from_dict(data: Dict[str, Any]) -> Any:
    """Açık `schema_v` ve `msg_type` doğrulaması yaparak mesaj nesnesini geri kurar."""
    _validate_schema_version(data)
    msg_type = data.get("msg_type")
    if msg_type == "dict":
        out = dict(data)
        out.pop("schema_v", None)
        out.pop("msg_type", None)
        return out
    cls = MESSAGE_REGISTRY.get(str(msg_type))
    if cls is None:
        raise ValueError(f"Bilinmeyen mesaj tipi: {msg_type!r}")
    return cls.from_dict(data)


def serialize_msgpack(msg: Any) -> bytes:
    """Mesajı pickle kullanmadan MsgPack baytlarına serileştirir."""
    if not HAS_MSGPACK or msgpack is None:
        raise RuntimeError("msgpack paketi kurulu degil: pip install msgpack")
    return msgpack.packb(message_to_dict(msg), use_bin_type=True)


def deserialize_msgpack(raw: bytes) -> Any:
    """MsgPack baytlarından `schema_v` kontrollü mesaj nesnesini geri kurar."""
    if not HAS_MSGPACK or msgpack is None:
        raise RuntimeError("msgpack paketi kurulu degil: pip install msgpack")
    data = msgpack.unpackb(raw, raw=False)
    if not isinstance(data, dict):
        raise ValueError("MsgPack yukunun kok tipi dict olmalidir.")
    return message_from_dict(data)


def pack_envelope(topic: str, msg: Any, ts_ms: Optional[float] = None) -> bytes:
    """
    ZMQ_CONFLATE=1 ile uyumlu tek-çerçeveli (single-frame) MsgPack zarfı üretir.
    İçerik: {schema_v, topic, ts_ms, payload}.
    """
    if not HAS_MSGPACK or msgpack is None:
        raise RuntimeError("msgpack paketi kurulu degil: pip install msgpack")
    if ts_ms is None:
        raw_ts = getattr(msg, "timestamp_ms", None)
        if raw_ts is None:
            raw_ts = getattr(msg, "sync_timestamp_ms", None)
        ts = now_ms() if raw_ts is None else float(raw_ts)
    else:
        ts = float(ts_ms)
    envelope = {
        "schema_v": MESSAGE_SCHEMA_VERSION,
        "topic": str(topic),
        "ts_ms": ts,
        "payload": message_to_dict(msg),
    }
    return msgpack.packb(envelope, use_bin_type=True)


def unpack_envelope(frame: bytes) -> Tuple[str, float, Any]:
    """Tek-çerçeveli MsgPack zarfını açar ve `(topic, ts_ms, message_obj)` döndürür."""
    if not HAS_MSGPACK or msgpack is None:
        raise RuntimeError("msgpack paketi kurulu degil: pip install msgpack")
    envelope = msgpack.unpackb(frame, raw=False)
    if not isinstance(envelope, dict):
        raise ValueError("ZeroMQ zarfi dict olmalidir.")
    _validate_schema_version(envelope)
    topic = str(envelope["topic"])
    ts_ms = float(envelope["ts_ms"])
    payload = envelope["payload"]
    if isinstance(payload, dict) and "msg_type" in payload:
        msg_obj = message_from_dict(payload)
    else:
        msg_obj = payload
    return topic, ts_ms, msg_obj
