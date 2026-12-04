"""
GÖKAY İHA TAKIMI - Sistem Konfigürasyon ve Sabitler Dosyası
28 kg MTOW Ana Taşıyıcı Drone (Mothership) + 8 kg 4x4 İKA
"""

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Tuple, Optional


# ==============================================================================
# 0. DİNAMİK PROJE DİZİN YAPISI (Kök Klasör ve Alt Modül Yolları)
# ==============================================================================
PROJECT_ROOT_DIR: Path = Path(__file__).resolve().parent.parent
APPS_DIR: Path = PROJECT_ROOT_DIR / "apps"
AIKAMERA_DIR: Path = APPS_DIR / "aikamera"
AIKAMERA_SOURCE_DIR: Path = AIKAMERA_DIR / "0_source"
STORAGE_LOGS_DIR: Path = PROJECT_ROOT_DIR / "storage" / "logs"
SCRIPTS_DIR: Path = PROJECT_ROOT_DIR / "scripts"
DEFAULT_WSL_DISTRO: str = os.environ.get("GOKAY_WSL_DISTRO", "Ubuntu-22.04")


@dataclass(frozen=True)
class SensorMountPose:
    """
    Sensörün drone şasesi üzerindeki montaj konumu ve açısı.
    Eksen Takımı (FRD - Gövde Ekseni):
      +X : Drone Burnu (İleri) [metre]
      +Y : Drone Sağ Kanadı (Sağ) [metre]
      +Z : Drone Altı (Aşağı) [metre]
    """
    name: str
    pos_xyz_m: Tuple[float, float, float]  # (x, y, z) metre
    rot_rpy_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # (roll, pitch, yaw) derece


# ==============================================================================
# 1. SENSÖR HACİMSEL KONUMLARI (Tek Nokta / Centroid Hesabı İçin)
# ==============================================================================
SENSOR_MOUNTS: Dict[str, SensorMountPose] = {
    "pixhawk_imu": SensorMountPose(
        name="Holybro Pixhawk 6C IMU",
        pos_xyz_m=(0.00, 0.00, 0.00),
    ),
    "here4_rtk_gps": SensorMountPose(
        name="Here3+/Here4 RTK GPS Anteni",
        pos_xyz_m=(0.05, 0.00, -0.18),  # Gövdenin 18 cm üstünde, 5 cm önünde
    ),
    "downward_camera": SensorMountPose(
        name="Aşağı Bakan Kamera (RGB / FLIR Lepton)",
        pos_xyz_m=(0.12, 0.00, 0.08),   # Gövdenin 12 cm önünde, 8 cm altında
        rot_rpy_deg=(0.0, -90.0, 0.0),  # Tam aşağı (-Z/+Z FRD) bakıyor
    ),
    "mmwave_radar_24ghz": SensorMountPose(
        name="24GHz mmWave Radar Altimetre",
        pos_xyz_m=(-0.08, 0.00, 0.10),  # Gövdenin 8 cm arkasında, 10 cm altında
    ),
    "lidar_3d": SensorMountPose(
        name="Gelecekte Eklenecek LiDAR Sensörü",
        pos_xyz_m=(0.18, 0.00, -0.04),  # Burun kısmında
    ),
}

# Manuel ağırlık merkezi (CoG) verilmezse (None), sistem otomatik olarak
# yukarıdaki tüm sensörlerin hacimsel ortalamasını (Centroid) tek merkez kabul eder.
MANUAL_CENTER_OF_GRAVITY_XYZ: Optional[Tuple[float, float, float]] = None

# Kamera Optik Parametreleri (Piksel -> Metre dönüşümü için)
CAMERA_WIDTH_PX: int = 640
CAMERA_HEIGHT_PX: int = 480
CAMERA_HFOV_DEG: float = 62.2  # Raspberry Pi Cam / Küresel lens yatay görüş açısı
CAMERA_VFOV_DEG: float = 48.8


# ==============================================================================
# 2. ZAMAN EŞLEME (TIME SYNCHRONIZER) AYARLARI
# ==============================================================================
# Sensörlerin aynı pakete girmesi için izin verilen maksimum zaman farkı (ms)
SYNC_TOLERANCE_MS: float = 40.0

# Bellekten silinecek bayat (eski) sensör verisi zaman aşımı (ms)
STALE_DATA_TIMEOUT_MS: float = 300.0

# LatestStore girdi bazlı maksimum geçerlilik süreleri (ms)
SENSOR_MAX_AGE_VISION_MS: float = 150.0
SENSOR_MAX_AGE_LIDAR_MS: float = 100.0
SENSOR_MAX_AGE_GPS_MS: float = 300.0
SENSOR_MAX_AGE_RADAR_MS: float = 150.0
SENSOR_MAX_AGE_MOTORS_MS: float = 150.0
SENSOR_MAX_AGE_BATTERY_MS: float = 2000.0

# LiDAR şu an opsiyonel; takıldığında True yapılabilir veya otomatik algılanır
LIDAR_REQUIRED_FOR_SYNC: bool = False


# ==============================================================================
# 3. ADAPTİF FREKANS (5Hz NÖBET MODU ⇄ AKTİF MOD) AYARLARI
# ==============================================================================
PASSIVE_STANDBY_HZ: float = 5.0          # Nöbet modunda tüm sensör/algoritma hızı
ACTIVE_CONTROL_HZ: float = 30.0          # Tetikleme geldiğinde aktif çalışma hızı
ACTIVE_MOTOR_TELEMETRY_HZ: float = 50.0  # Aktif modda motor/IMU okuma hızı
STANDBY_COOLDOWN_SEC: float = 2.5        # Tetik bittikten kaç sn sonra 5Hz'e dönsün

# 5Hz'den 30Hz'e geçiş tetikleme eşikleri
TRIGGER_WAYPOINT_DIST_M: float = 15.0    # Hedefe 15m kalınca aktif moda geç
TRIGGER_RADAR_ALT_M: float = 5.0         # Yere 5m'den yakınsa aktif moda geç
TRIGGER_LIDAR_OBSTACLE_M: float = 4.5    # 4.5m içinde engel varsa aktif moda geç


# ==============================================================================
# 4. ÖNCELİK VE ÇARPANLI KOMUT HAKEMİ (ARBITER) AYARLARI
# ==============================================================================
BASE_PRIORITIES: Dict[str, float] = {
    "PILOT": 100.0,               # Herelink pilot kumandası taban önceliği
    "COLLISION_AVOIDANCE": 80.0,  # LiDAR/Radar tehlikesine göre 80 -> 100 önceliğe çıkar
    "PRECISION_LANDING": 60.0,    # Hassas geri iniş ve İKA bırakma hizalaması önceliği
    "AUTONOMOUS_NAV": 50.0,       # Normal otonom rota sürüşü önceliği
}
# Geriye dönük uyumluluk takma adı (eski içe aktarımlar için)
BASE_SCORES: Dict[str, float] = BASE_PRIORITIES

# Çarpışma Önleme Dinamik Öncelik (80->100) ve Frenleme Çarpanı Mesafeleri
COLLISION_WARN_DIST_M: float = 5.0   # 5.0 metrede öncelik 80, yavaşlatma başlar
COLLISION_STOP_DIST_M: float = 1.0  # 1.0 metrede öncelik 100, hız çarpanı 0.0 (Tam Duruş)


# ==============================================================================
# 5. 100ms BELLEK VE YOĞUNLUK SEÇİCİ (DENSITY FILTER) AYARLARI
# ==============================================================================
DENSITY_WINDOW_MS: float = 100.0     # Çıktıların bellekte tutulacağı süre (100 ms)
VELOCITY_BIN_WIDTH_MPS: float = 0.15 # Yoğunluk kümesi (histogram) aralığı (m/s)


# ==============================================================================
# 6. DONANIM GÜVENLİK KİLİDİ (SAFETY INTERLOCK) & WATCHDOG
# ==============================================================================
# WGM46-A Sonsuz Dişli Kepçe Motorları ile 8 kg İKA'yı bırakma şartları:
IKA_RELEASE_MAX_RADAR_ALT_M: float = 0.35  # Yere en fazla 35 cm mesafede olmalı
IKA_RELEASE_MAX_VERTICAL_SPEED_MPS: float = 0.20  # Dikey hız < 0.20 m/s olmalı
IKA_RELEASE_MAX_TILT_DEG: float = 8.0      # Drone eğimi < 8 derece olmalı

# Kontrol döngüsü ses kesilme süresi (Watchdog)
WATCHDOG_TIMEOUT_MS: float = 200.0


# ==============================================================================
# 6B. SENSÖR BÜTÜNLÜĞÜ, FALSE-POSITIVE & BATARYA HATA EŞİKLERİ
# ==============================================================================
# Here4 RTK GPS bütünlük ve spoofing algılama sınırları
MIN_GPS_FIX_TYPE: int = 3                # 3D Fix altı = GPS fix kaybı
MAX_GPS_HDOP: float = 2.5                # HDOP > 2.5 = güvenilmez GPS çözümü
GPS_SPOOF_JUMP_DIST_M: float = 75.0      # >= 75m anlık sahte konum sıçraması eşiği
GPS_SPOOF_IMPLIED_SPEED_MPS: float = 120.0  # Fiziksel imkansız anlık hız eşiği (m/s)
GPS_MAX_PHYSICAL_SPEED_MPS: float = 22.0 # 28 kg MTOW drone azami fiziksel hız zarfı (m/s)

# 3B LiDAR körleşme / nokta bulutu kaybı sınırı
MIN_LIDAR_POINTS: int = 5                # < 5 nokta = LiDAR körleşmesi

# Aşağı bakan kamera false-positive kapıları
CAMERA_MIN_TARGET_CONFIDENCE: float = 0.65  # < 0.65 güven skoru = sahte tespit
PRECISION_LANDING_MAX_ALT_M: float = 8.0    # > 8.0m seyir irtifasında sahte dalış engeli
TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES: int = 3
TARGET_VERIFY_MAX_JUMP_M: float = 1.2
TARGET_LOST_TIMEOUT_MS: float = 400.0

# Bağımsız Güvenlik Amiri (SafetySupervisor) Fiziksel Zarflar & FSM Limitleri
GEOFENCE_MAX_RADIUS_M: float = 120.0
GEOFENCE_MAX_ALT_AGL_M: float = 45.0
SUPERVISOR_MAX_HORIZ_SPEED_MPS: float = 6.0
SUPERVISOR_DEGRADED_SPEED_MPS: float = 1.2
SUPERVISOR_MAX_CLIMB_SPEED_MPS: float = 2.5
SUPERVISOR_MAX_DESCENT_SPEED_MPS: float = 1.5
SUPERVISOR_MAX_YAW_RATE_DPS: float = 60.0
SUPERVISOR_MAX_TILT_DEG: float = 35.0
MAVLINK_LOSS_RTL_TIMEOUT_MS: float = 1500.0
PAYLOAD_SEPARATION_CONFIRM_TIMEOUT_MS: float = 600.0

# 12S LiPo / 150A PDB batarya uyarı (RTL) ve kritik acil iniş eşikleri
BATTERY_WARN_VOLTAGE_V: float = 43.2     # 3.60V/hücre (12S) -> RTL uyarısı
BATTERY_CRITICAL_VOLTAGE_V: float = 41.4 # 3.45V/hücre (12S) -> Kritik acil iniş
BATTERY_WARN_REMAINING_PCT: float = 20.0
BATTERY_CRITICAL_REMAINING_PCT: float = 10.0
BATTERY_MAX_CONTINUOUS_CURRENT_A: float = 165.0
BATTERY_MAX_PDB_TEMP_C: float = 80.0


# ==============================================================================
# 7. PUB/SUB TOPİC İSİMLERİ
# ==============================================================================
class Topics:
    # Ham Sensör Topic'leri (Zaman Damgalı)
    SENSOR_CAMERA = "sensor/camera"
    SENSOR_GPS = "sensor/gps_rtk"
    SENSOR_RADAR = "sensor/radar_24ghz"
    SENSOR_MOTORS = "sensor/motor_power"
    SENSOR_LIDAR = "sensor/lidar"

    # Görüntü işleme / TargetVerifier çıktısı
    VISION_TARGET = "vision/target_verified"

    # Birleştirilmiş ve Tek Noktaya (Centroid) Dönüştürülmüş Paket
    SYNCED_BUNDLE = "synced/sensor_bundle"

    # Algoritma Ham Çıktıları ve Filtrelenmiş Komutlar
    ALGO_RAW_OUTPUT = "control/algo_raw_output"
    DENSITY_FILTERED_OUTPUT = "control/density_filtered_output"
    FINAL_PIXHAWK_CMD = "control/final_pixhawk_cmd"
    FLIGHT_CORE_HEARTBEAT = "control/flight_core_heartbeat"
    EMERGENCY_OVERRIDE = "control/emergency_override"
    MISSION_CONTROL = "mission/control"
    GCS_PILOT_CMD = "gcs/pilot_cmd"
    SITL_TELEMETRY = "sitl/telemetry"
    FLIGHT_CORE_STATUS = "flight_core/status"

    # Bağımsız (Kontrol Dışı) Telemetri Topic'leri
    TELEMETRY_BATTERY = "telemetry/battery_pdb"
    TELEMETRY_SYSTEM_HEALTH = "telemetry/system_health"
    SAFETY_EVENTS = "telemetry/safety_events"
    DECISION_AUDIT = "telemetry/decision_audit"


SENSOR_MAX_AGE_MS: Dict[str, float] = {
    Topics.SENSOR_CAMERA: SENSOR_MAX_AGE_VISION_MS,
    Topics.VISION_TARGET: SENSOR_MAX_AGE_VISION_MS,
    Topics.SENSOR_LIDAR: SENSOR_MAX_AGE_LIDAR_MS,
    Topics.SENSOR_GPS: SENSOR_MAX_AGE_GPS_MS,
    Topics.SENSOR_RADAR: SENSOR_MAX_AGE_RADAR_MS,
    Topics.SENSOR_MOTORS: SENSOR_MAX_AGE_MOTORS_MS,
    Topics.TELEMETRY_BATTERY: SENSOR_MAX_AGE_BATTERY_MS,
}
