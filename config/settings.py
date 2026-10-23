"""
GÖKAY İHA TAKIMI - Sistem Konfigürasyon ve Sabitler Dosyası
28 kg MTOW Ana Taşıyıcı Drone (Mothership) + 8 kg 4x4 İKA
"""

from dataclasses import dataclass
from typing import Dict, Tuple, Optional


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
# 4. PUAN VE ÇARPANLI KOMUT HAKEMİ (ARBITER) AYARLARI
# ==============================================================================
BASE_SCORES: Dict[str, float] = {
    "PILOT": 100.0,               # Herelink pilot kumandası
    "COLLISION_AVOIDANCE": 80.0,  # LiDAR/Radar tehlikesine göre 80 -> 100'e çıkar
    "PRECISION_LANDING": 60.0,    # Hassas geri iniş ve İKA bırakma hizalaması
    "AUTONOMOUS_NAV": 50.0,       # Normal otonom rota sürüşü
}

# Çarpışma Önleme Dinamik Puan (80->100) ve Frenleme Çarpanı Mesafeleri
COLLISION_WARN_DIST_M: float = 5.0   # 5.0 metrede puan 80, yavaşlatma başlar
COLLISION_STOP_DIST_M: float = 1.0  # 1.0 metrede puan 100, hız çarpanı 0.0 (Tam Duruş)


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
# 7. PUB/SUB TOPİC İSİMLERİ
# ==============================================================================
class Topics:
    # Ham Sensör Topic'leri (Zaman Damgalı)
    SENSOR_CAMERA = "sensor/camera"
    SENSOR_GPS = "sensor/gps_rtk"
    SENSOR_RADAR = "sensor/radar_24ghz"
    SENSOR_MOTORS = "sensor/motor_power"
    SENSOR_LIDAR = "sensor/lidar"

    # Birleştirilmiş ve Tek Noktaya (Centroid) Dönüştürülmüş Paket
    SYNCED_BUNDLE = "synced/sensor_bundle"

    # Algoritma Ham Çıktıları ve Filtrelenmiş Komutlar
    ALGO_RAW_OUTPUT = "control/algo_raw_output"
    DENSITY_FILTERED_OUTPUT = "control/density_filtered_output"
    FINAL_PIXHAWK_CMD = "control/final_pixhawk_cmd"

    # Bağımsız (Kontrol Dışı) Telemetri Topic'leri
    TELEMETRY_BATTERY = "telemetry/battery_pdb"
    TELEMETRY_SYSTEM_HEALTH = "telemetry/system_health"
    SAFETY_EVENTS = "telemetry/safety_events"
