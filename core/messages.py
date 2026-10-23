"""
GÖKAY İHA TAKIMI - Zaman Damgalı Pub/Sub Mesaj Veri Yapıları
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple, Any
from core.clock import now_ms


class MissionPhase(str, Enum):
    """Görev Durum Makinesi (FSM) Aşamaları"""
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    CRUISE_TO_TARGET = "CRUISE_TO_TARGET"
    DESCEND_AND_ALIGN = "DESCEND_AND_ALIGN"
    RELEASE_IKA = "RELEASE_IKA"
    RETURN_TO_HOME = "RETURN_TO_HOME"
    PRECISION_LANDING = "PRECISION_LANDING"
    EMERGENCY_HOLD = "EMERGENCY_HOLD"


# ==============================================================================
# 1. SENKRONİZE HATTI SENSÖR MESAJLARI (Zaman Eşlemeye Girenler)
# ==============================================================================

@dataclass(frozen=True)
class CameraFrameMsg:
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


@dataclass(frozen=True)
class GpsRtkMsg:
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


@dataclass(frozen=True)
class RadarAltimeterMsg:
    """24GHz mmWave Radar Altimetre Zaman Damgalı Mesafe Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    surface_distance_m: float = 0.0     # Toz/dumandan etkilenmeyen gerçek yer mesafesi
    vertical_velocity_mps: float = 0.0  # Dikey alçalma/yükselme hızı (m/s)
    signal_quality: float = 1.0


@dataclass(frozen=True)
class MotorPowerStateMsg:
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


@dataclass(frozen=True)
class LidarScanMsg:
    """Gelecekte Eklenecek LiDAR Sensörü Zaman Damgalı Engel Paketi"""
    timestamp_ms: float = field(default_factory=now_ms)
    min_distance_m: float = 99.0        # En yakın engelin mesafesi (metre)
    obstacle_Vector_frd_m: Tuple[float, float, float] = (99.0, 0.0, 0.0)  # Sensöre göre (x,y,z)
    points_count: int = 0


# ==============================================================================
# 2. EŞZAMANLI VE TEK NOKTAYA (CENTROID) DÖNÜŞTÜRÜLMÜŞ ATOMİK PAKET
# ==============================================================================

@dataclass(frozen=True)
class SyncedSensorBundle:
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


# ==============================================================================
# 3. ALGORİTMA ÇIKTILARI VE KOMUT HAKEMİ MESAJLARI
# ==============================================================================

@dataclass(frozen=True)
class AlgorithmOutputMsg:
    """
    Abone algoritmaların (Pilot, Çarpışma, Hassas İniş, Otonom Sürüş)
    ürettiği puanlı ve çarpanlı hız/aksiyon talebi.
    """
    timestamp_ms: float = field(default_factory=now_ms)
    source_name: str = "AUTONOMOUS_NAV"
    base_score: float = 50.0            # Örn: Pilot=100, Çarpışma=80, İniş=60, Otonom=50
    dynamic_multiplier: float = 1.0     # Çarpışma yakınlığına göre 1.0 -> 1.25 (80 -> 100 puan)
    braking_damping_factor: float = 1.0 # [0.0 - 1.0] Pilot dahil hızı sönümleyen fren çarpanı

    # Drone Merkezine (Centroid) göre talep edilen hızlar
    vx_mps: float = 0.0                 # İleri (+) / Geri (-) hız [m/s]
    vy_mps: float = 0.0                 # Sağ (+) / Sol (-) hız [m/s]
    vz_mps: float = 0.0                 # Aşağı (+) / Yukarı (-) hız [m/s]
    yaw_rate_dps: float = 0.0           # Dönüş hızı [derece/sn]

    request_ika_release: bool = False   # WGM46-A kepçe açma talebi

    @property
    def effective_score(self) -> float:
        """Taban puan ile dinamik çarpanın çarpımı (Örn: 80 * 1.25 = 100)"""
        return self.base_score * self.dynamic_multiplier


@dataclass(frozen=True)
class FinalFlightCommandMsg:
    """
    100ms Yoğunluk Filtresi + Puanlı Hakem + Safety Interlock sonrasında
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


# ==============================================================================
# 4. BAĞIMSIZ (KONTROL DÖNGÜSÜ DIŞI) TELEMETRİ MESAJLARI
# ==============================================================================

@dataclass(frozen=True)
class BatteryStatusMsg:
    """Endüstriyel 150A/350A Hall Effect PDB / BMS Bağımsız Zaman Damgalı Paket"""
    timestamp_ms: float = field(default_factory=now_ms)
    voltage_v: float = 48.0             # 12S LiPo/Li-Ion voltajı
    total_current_a: float = 0.0        # Hall Effect sensörden okunan toplam akım (A)
    remaining_pct: float = 100.0
    pdb_temp_c: float = 30.0


@dataclass(frozen=True)
class SafetyEventMsg:
    """Safety Interlock ve Watchdog Uyarı/Kilit Kayıt Mesajı"""
    timestamp_ms: float = field(default_factory=now_ms)
    severity: str = "INFO"              # INFO, WARNING, CRITICAL
    event_code: str = ""
    description: str = ""
