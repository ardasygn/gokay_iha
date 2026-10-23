"""
GÖKAY İHA TAKIMI - AI Kamera İstasyonu (C:\\Users\\Arda\\source\\repos\\aikamera) Tam Entegrasyon Köprüsü
========================================================================================================
Bu modül, C# WPF tabanlı 'aikamera' projesindeki tüm alt sistemleri doğrudan Gökay otonomi ve
Gazebo simülasyonuna yamalar (entegre eder):

1. MediaMTX Canlı RTSP Kamera Yayıncısı (Publisher -> rtsp://kamera.ardas.online:8554/live/kamera):
   - Seçilebilir Kaynak (C Şıkkı):
     * 'gazebo' / 'auto' (Simülasyon Modu): Gazebo kamerası veya 3B Perspektif FPV + Ağaçlar +
       Plakalı Yer Araçları (4x4 İKA / Hedef Araçlar) + HUD/OSD sentetik kamera akışı üretir.
     * 'webcam' (Gerçek Uçuş Modu): USB/CSI kameradan (cv2.VideoCapture(0)) gerçek görüntü okur.
   - Görüntüyü gerçek zamanlı H.264 (ultrafast / zerolatency / TCP) olarak MediaMTX sunucusuna basar.

2. YOLOv8 ONNX Araç & Plaka Tespit Motoru + Canlı Mesafe Ölçer (PlakaTespitMotoru.cs karşılığı):
   - 'C:\\Users\\Arda\\source\\repos\\aikamera\\aikamera\\ai_engine\\models\\yolov8n.onnx' ve
     'yolov8_plate.onnx' modellerini OpenCV DNN ile yükler.
   - Araç tespiti (Otomobil, Motosiklet, Otobüs, Kamyon), IoU + merkez mesafesi takibi,
     Canlı Mesafe Ölçer (IsMesafeOlcerAktif) ve Türk plaka formatı doğrulaması yapar.

3. MAVLink 2.0 UDP Kontrol ve Telemetri Köprüsü (DroneControlWindow.xaml.cs karşılığı - UDP 14550):
   - UDP 14550 üzerinden 'aikamera' Uçuş Kontrol Penceresi ile çift yönlü haberleşir.
   - Dronun canlı GPS (GLOBAL_POSITION_INT), Hız/Gaz (VFR_HUD), Batarya (SYS_STATUS) ve
     ARM durumu (HEARTBEAT) telemetrisini gönderir.
   - 'aikamera' üzerinden gelen WASD/QE/Shift/Ctrl (MANUAL_CONTROL), Akıllı İrtifa Sabitleme (Space Hover PD)
     ve ARM/TAKEOFF/RTL/LAND (COMMAND_LONG) komutlarını doğrudan Gökay Hakem (100 Puan Pilot) ve
     Pixhawk köprüsüne uygular.

4. 4-Bant RF Spektrum ve GNSS L1 Jammer Telemetri Üreticisi (rfcontroller.xaml.cs karşılığı - UDP 14555):
   - UDP 14555 portuna 4 bantta (2.4 GHz RC, 5.8 GHz FPV, 1575.42 MHz GNSS L1, 868 MHz LoRa)
     canlı JSON telemetri paketleri (Esp32RfPacket) gönderir ve 'SET_GAIN' komutlarını dinler.

5. Bulut Güvenlik Tokeni (apitoken.cs), Gemini Görsel Sorgu (gemini.cs) ve Upscayl 4x (upscayl-bin.exe):
   - SHA-256 zaman damgalı 'X-Request-Token' üretimi, 'https://api.ardas.online/api/kamera/geminisorgula'
     görsel analiz sorgusu ve 4x AI fotoğraf netleştirme fonksiyonlarını içerir.
"""

import hashlib
import json
import math
import os
import re
import socket
import subprocess
import threading
import sys
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

# Proje kök dizinini sys.path'e ekle
_ROOT_DIR = str(Path(__file__).resolve().parent.parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from pymavlink import mavutil

from core.messages import MissionPhase
try:
    from simulation.gokay_random_item import GokayRandomItem, TreeObstacle
except ImportError:
    from gokay_random_item import GokayRandomItem, TreeObstacle

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
    HAS_CV2 = True
except ImportError:
    cv2 = None  # type: ignore
    np = None  # type: ignore
    HAS_CV2 = False


# Varsayılan Sabitler (aikamera projesinden birebir)
DEFAULT_MEDIAMTX_RTSP_URL = "rtsp://kamera.ardas.online:8554/live/kamera"
AIKAMERA_REPO_DIR = r"C:\Users\Arda\source\repos\aikamera\aikamera"
AIKAMERA_MODELS_DIR = os.path.join(AIKAMERA_REPO_DIR, "ai_engine", "models")
AIKAMERA_UPSCAYL_EXE = os.path.join(AIKAMERA_REPO_DIR, "ai_engine", "upscayl-bin.exe")
GEMINI_API_URL = "https://api.ardas.online/api/kamera/geminisorgula"
DEFAULT_LICENSE_KEY = "12345"

MAVLINK_UDP_PORT = 14550
RF_SPECTRUM_UDP_PORT = 14555
DEFAULT_VDS_HOST = "dronekontrol.ardas.online"
DEFAULT_VDS_DRONE_PORT = 14540

# Türk Plaka Regex (PlakaTespitMotoru.cs -> ValidateAndFormatTurkishPlate)
TR_PLATE_REGEX = re.compile(r"^([0-9]{2})([A-Z]{1,3})([0-9]{2,4})$")


@dataclass
class DetectedVehicleTrack:
    """TespitEdilenArac.cs sınıfının Python karşılığı."""
    track_id: int
    vehicle_type: str
    bbox: Tuple[int, int, int, int]  # (x, y, w, h)
    confidence: float
    distance_m: float
    plate_text: str = "OKUNUYOR..."
    plate_confirmed: bool = False
    last_seen_sec: float = 0.0
    vote_counts: Dict[str, int] = field(default_factory=dict)


@dataclass
class SimGroundVehicle:
    """Simülasyon sahnesinde hareket eden ve kamerada tespit edilen plakalı yer aracı / İKA."""
    vehicle_id: int
    label: str
    plate: str
    north_m: float
    east_m: float
    heading_deg: float
    speed_mps: float
    color_bgr: Tuple[int, int, int]


class AiKameraSecurityAndCloud:
    """
    apitoken.cs, hesap.cs ve gemini.cs sınıflarının birebir Python karşılığı.
    """

    @staticmethod
    def build_security_headers(license_key: str = DEFAULT_LICENSE_KEY) -> Dict[str, str]:
        """HttpClientSecurityHelper.AddSecurityHeaders karşılığı (SHA-256 X-Request-Token)."""
        timestamp = str(int(time.time()))
        raw_data = f"{license_key}:{timestamp}".encode("utf-8")
        token = hashlib.sha256(raw_data).hexdigest()
        return {
            "X-License-Key": license_key,
            "X-Timestamp": timestamp,
            "X-Request-Token": token,
            "User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64) GokayAutonomy/1.0",
        }

    @staticmethod
    def query_gemini_vision(
        frame_bgr: Any,
        prompt: str = "Bu drone kamerası görüntüsündeki araçları, engelleri ve ortamı analiz et.",
        license_key: str = DEFAULT_LICENSE_KEY,
        timeout_sec: float = 12.0,
    ) -> str:
        """gemini.cs -> AnalizEtAsync karşılığı: Görüntüyü api.ardas.online Gemini servisine gönderir."""
        if not HAS_CV2 or frame_bgr is None:
            return "OpenCV mevcut değil veya kare boş."
        ok, buf = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok:
            return "Görüntü JPEG formatına dönüştürülemedi."

        boundary = f"----GokayBoundary{int(time.time() * 1000)}"
        jpg_bytes = buf.tobytes()

        body_parts = [
            f"--{boundary}\r\n".encode("utf-8"),
            b'Content-Disposition: form-data; name="prompt"\r\n\r\n',
            prompt.encode("utf-8"),
            b"\r\n",
            f"--{boundary}\r\n".encode("utf-8"),
            b'Content-Disposition: form-data; name="file"; filename="drone_frame.jpg"\r\n',
            b"Content-Type: image/jpeg\r\n\r\n",
            jpg_bytes,
            b"\r\n",
            f"--{boundary}--\r\n".encode("utf-8"),
        ]
        body = b"".join(body_parts)

        headers = AiKameraSecurityAndCloud.build_security_headers(license_key)
        headers["Content-Type"] = f"multipart/form-data; boundary={boundary}"

        req = urllib.request.Request(GEMINI_API_URL, data=body, headers=headers, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
                raw_resp = resp.read().decode("utf-8", errors="replace")
                try:
                    parsed = json.loads(raw_resp)
                    return str(parsed.get("analiz") or parsed.get("message") or raw_resp)
                except Exception:
                    return raw_resp
        except Exception as exc:
            return f"Gemini API bağlantı hatası: {exc}"

    @staticmethod
    def upscale_image_4x(input_path: str, output_path: str, model_name: str = "ultrasharp-4x") -> bool:
        """DronePage.xaml.cs -> RunUpscaylAsync karşılığı (upscayl-bin.exe ile 4x netleştirme)."""
        if not os.path.exists(AIKAMERA_UPSCAYL_EXE) or not os.path.exists(input_path):
            return False
        try:
            res = subprocess.run(
                [
                    AIKAMERA_UPSCAYL_EXE,
                    "-i", input_path,
                    "-o", output_path,
                    "-m", AIKAMERA_MODELS_DIR,
                    "-n", model_name,
                    "-s", "4",
                    "-f", "jpg",
                ],
                capture_output=True,
                timeout=30.0,
                check=False,
            )
            return res.returncode == 0 and os.path.exists(output_path)
        except Exception:
            return False


class AiKameraVisionEngine:
    """
    PlakaTespitMotoru.cs sınıfının Python / OpenCV DNN karşılığı.
    - yolov8n.onnx ile araç tespiti (Otomobil=2, Motosiklet=3, Otobüs=5, Kamyon=7)
    - yolov8_plate.onnx ile plaka bölgesi tespiti
    - Canlı Mesafe Ölçer (IsMesafeOlcerAktif)
    - Türk Plaka doğrulama ve 50-oy konsensüs takibi
    """

    VEHICLE_CLASSES = {
        2: "OTOMOBIL",
        3: "MOTOSIKLET",
        5: "OTOBUS",
        7: "KAMYON",
    }

    def __init__(self, enable_yolo_onnx: bool = True, enable_distance_meter: bool = True) -> None:
        self.enable_distance_meter = enable_distance_meter
        self.vehicle_net: Optional[Any] = None
        self.plate_net: Optional[Any] = None
        self.tracks: Dict[int, DetectedVehicleTrack] = {}
        self._next_track_id = 1
        self._frame_counter = 0

        if HAS_CV2 and enable_yolo_onnx:
            veh_onnx = os.path.join(AIKAMERA_MODELS_DIR, "yolov8n.onnx")
            plate_onnx = os.path.join(AIKAMERA_MODELS_DIR, "yolov8_plate.onnx")
            try:
                if os.path.exists(veh_onnx):
                    self.vehicle_net = cv2.dnn.readNetFromONNX(veh_onnx)
                if os.path.exists(plate_onnx):
                    self.plate_net = cv2.dnn.readNetFromONNX(plate_onnx)
            except Exception:
                self.vehicle_net = None
                self.plate_net = None

    @staticmethod
    def validate_turkish_plate(raw_text: str) -> Optional[str]:
        """PlakaTespitMotoru.cs -> ValidateAndFormatTurkishPlate karşılığı."""
        cleaned = re.sub(r"[^A-Z0-9]", "", raw_text.upper())
        if len(cleaned) < 5 or len(cleaned) > 9:
            return None
        m = TR_PLATE_REGEX.match(cleaned)
        if not m:
            return None
        city_code = int(m.group(1))
        if not (1 <= city_code <= 81):
            return None
        return f"{m.group(1)} {m.group(2)} {m.group(3)}"

    @staticmethod
    def estimate_distance_m(bbox_w: int, bbox_h: int, frame_h: int = 480, drone_alt_m: float = 10.0) -> float:
        """Canlı Mesafe Ölçer: Araç kutusu boyutu ve dron irtifasından 3B eğik mesafe tahmini."""
        apparent_size = max(12.0, math.hypot(bbox_w, bbox_h))
        horiz_est = (frame_h * 2.2) / apparent_size
        return round(math.hypot(horiz_est, max(1.0, drone_alt_m)), 1)

    def run_yolo_inference(self, frame_bgr: Any, drone_alt_m: float = 10.0) -> List[DetectedVehicleTrack]:
        """
        Görüntü üzerinde YOLOv8n ONNX çıkarımı yapar (Gerçek kamera modunda veya ONNX tetiklendiğinde).
        Performans için her 4 karede bir tam ONNX, ara karelerde iz sürme (tracking) uygular.
        """
        if not HAS_CV2 or self.vehicle_net is None or frame_bgr is None:
            return list(self.tracks.values())

        self._frame_counter += 1
        if self._frame_counter % 4 != 0:
            return list(self.tracks.values())

        h, w = frame_bgr.shape[:2]
        blob = cv2.dnn.blobFromImage(frame_bgr, 1.0 / 255.0, (640, 640), swapRB=True, crop=False)
        self.vehicle_net.setInput(blob)
        preds = self.vehicle_net.forward()  # (1, 84, 8400)
        if preds is None or len(preds.shape) != 3:
            return list(self.tracks.values())

        out = preds[0].T  # (8400, 84)
        boxes: List[List[int]] = []
        confs: List[float] = []
        class_ids: List[int] = []

        x_scale = w / 640.0
        y_scale = h / 640.0

        for row in out:
            scores = row[4:]
            cid = int(np.argmax(scores))
            conf = float(scores[cid])
            if cid in self.VEHICLE_CLASSES and conf >= 0.35:
                cx, cy, bw, bh = row[0], row[1], row[2], row[3]
                x1 = int((cx - bw / 2.0) * x_scale)
                y1 = int((cy - bh / 2.0) * y_scale)
                boxes.append([max(0, x1), max(0, y1), int(bw * x_scale), int(bh * y_scale)])
                confs.append(conf)
                class_ids.append(cid)

        indices = cv2.dnn.NMSBoxes(boxes, confs, 0.35, 0.45) if boxes else []
        now_s = time.time()
        detected_list: List[DetectedVehicleTrack] = []

        if len(indices) > 0:
            for idx in np.array(indices).flatten():
                bx, by, bw, bh = boxes[idx]
                vtype = self.VEHICLE_CLASSES.get(class_ids[idx], "ARAC")
                dist_m = self.estimate_distance_m(bw, bh, h, drone_alt_m)
                track = DetectedVehicleTrack(
                    track_id=self._next_track_id,
                    vehicle_type=vtype,
                    bbox=(bx, by, bw, bh),
                    confidence=confs[idx],
                    distance_m=dist_m,
                    plate_text="TARANIYOR...",
                    last_seen_sec=now_s,
                )
                self._next_track_id += 1
                detected_list.append(track)

        if detected_list:
            self.tracks = {t.track_id: t for t in detected_list}
        return list(self.tracks.values())


class AiKameraMavlinkUdpBridge:
    """
    DroneControlWindow.xaml.cs sınıfının bağlandığı UDP 14550 MAVLink 2.0 Sunucusu ve Köprüsü.
    - 'aikamera' içindeki Drone Uçuş Kontrol ekranına 127.0.0.1:14550 üzerinden bağlanıldığında:
      * Canlı İrtifa, Hız, Batarya (%), GPS Enlem/Boylam (Google Maps uyumlu) ve ARM durumunu gönderir.
      * 'aikamera' arayüzünden gönderilen WASD / Q-E / Shift-Ctrl / Space (Otomatik İrtifa Sabitleme PD)
        ve ARM / Kalkış / Eve Dön (RTL) / İniş komutlarını doğrudan simülasyondaki drona uygular.
    """

    def __init__(
        self,
        system: Any,
        udp_port: int = MAVLINK_UDP_PORT,
        vds_host: str = DEFAULT_VDS_HOST,
        vds_drone_port: int = DEFAULT_VDS_DRONE_PORT,
    ) -> None:
        self.system = system
        self.udp_port = udp_port
        self.vds_host = vds_host
        self.vds_drone_port = vds_drone_port
        self.vds_endpoint: Optional[Tuple[str, int]] = None
        self.sock: Optional[socket.socket] = None
        # DroneControlWindow UdpClient() ile bağlandığında istemci adresi otomatik kaydedilir
        self.remote_clients: List[Tuple[str, int]] = []
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Telemetri durumu
        self.lat_deg: float = -35.363261
        self.lon_deg: float = 149.165230
        self.curr_north_m: float = 0.0
        self.curr_east_m: float = 0.0
        self.alt_m: float = 0.0
        self.groundspeed_mps: float = 0.0
        self.climb_mps: float = 0.0
        self.throttle_pct: int = 0
        self.battery_mv: int = 24600
        self.battery_pct: int = 96
        self.is_armed: bool = True

        # Pilot kontrol durumu (DroneControlWindow MANUAL_CONTROL için)
        # operating_mode:
        #   "MANUAL"     -> Tüm kontrol AIKamera üzerinden pilotta (tuş bırakılınca yerinde sabit kalır)
        #   "AUTONOMOUS" -> Kendi zekası ile uçuş (pilot araya girip bırakınca kaldığı yerden yeni rota ile devam eder)
        self.operating_mode: str = "MANUAL"
        self.last_manual_packet_time: float = 0.0
        self.pilot_override_active: bool = False
        self.pilot_hover_locked: bool = False
        self.manual_disarmed: bool = False
        self._last_ground_liftoff_time: float = 0.0

    def set_operating_mode(self, mode: str) -> None:
        """
        Çalışma modunu "MANUAL" (AIKamera Kontrolcüsü) veya "AUTONOMOUS" (Kendi Zekası) olarak ayarlar.
        """
        mode_upper = mode.upper()
        self.operating_mode = "MANUAL" if mode_upper == "MANUAL" else "AUTONOMOUS"

        if self.operating_mode == "MANUAL":
            self.pilot_override_active = True
            self.system.nav_algo.enabled = False
            self.system.landing_algo.enabled = False
            with self.system.arbiter._lock:
                self.system.arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
            if not self.manual_disarmed:
                self.system.pilot_algo.set_pilot_input(
                    active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                )
        else:
            self.manual_disarmed = False
            self.pilot_override_active = False
            self.pilot_hover_locked = False
            self.last_manual_packet_time = 0.0
            self.system.pilot_algo.set_pilot_input(active=False)
            with self.system.arbiter._lock:
                self.system.arbiter._active_inputs.pop("PILOT", None)
                self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
            self.system.nav_algo.enabled = True

    def start(self) -> None:
        if self._running:
            return
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                self.sock.bind(("0.0.0.0", self.udp_port))
            except Exception:
                self.sock.bind(("0.0.0.0", 0))

            self.sock.setblocking(False)

            # VDS Köprüsünü (mavp2p 14540 portu) otomatik hedef olarak kaydet
            try:
                vds_ip = socket.gethostbyname(self.vds_host)
                self.vds_endpoint = (vds_ip, self.vds_drone_port)
                if self.vds_endpoint not in self.remote_clients:
                    self.remote_clients.append(self.vds_endpoint)
                print(
                    f"[+] MAVLink VDS Bulut Köprüsü Açıldı: {self.vds_host} ({vds_ip}:{self.vds_drone_port})",
                    flush=True,
                )
            except Exception as ex:
                print(f"[-] VDS DNS çözülemedi ({self.vds_host}): {ex}", flush=True)

            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True, name="AiKameraMavlinkUDP")
            self._thread.start()
        except Exception as e:
            print(f"[-] AiKameraMavlinkUdpBridge başlatılamadı: {e}", flush=True)
            self.sock = None
            self._running = False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _resume_autonomous_with_new_route(self) -> None:
        """
        OTONOM moddayken pilot araya girip kontrolü bıraktığında çağrılır:
        1. Pilot girdisini kapatır ve hakemden temizler.
        2. Otonom navigasyonu yeniden etkinleştirir.
        3. Dronun bırakıldığı anlık (curr_north_m, curr_east_m, alt_m) konumundan
           itibaren yeni bir görev rotası (+ HOME dönüşü) hesaplayarak göreve devam ettirir.
        """
        if not self.pilot_override_active or self.operating_mode == "MANUAL":
            return

        self.pilot_override_active = False
        self.pilot_hover_locked = False
        self.last_manual_packet_time = 0.0

        self.system.pilot_algo.set_pilot_input(active=False)
        with self.system.arbiter._lock:
            self.system.arbiter._active_inputs.pop("PILOT", None)

        if self.manual_disarmed:
            return

        self.system.nav_algo.enabled = True
        if self.system.arbiter.mission_phase not in (
            MissionPhase.PRECISION_LANDING,
            MissionPhase.RETURN_TO_HOME,
        ):
            self.system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET
            self.system.pixhawk.set_mode("GUIDED")
            resume_alt = max(5.0, self.alt_m)
            new_wps = self.system.nav_algo.replan_from_current_position(
                curr_north_m=self.curr_north_m,
                curr_east_m=self.curr_east_m,
                curr_alt_m=resume_alt,
                timestamp_ms=now_ms(),
            )
            wp_summary = " -> ".join(
                [f"WP{i+1}({w[0]:+.0f},{w[1]:+.0f}m)" for i, w in enumerate(new_wps[:-1])]
                + [f"HOME({new_wps[-1][0]:+.0f},{new_wps[-1][1]:+.0f}m)"]
            )
            print(
                f"\n[+] PİLOT KONTROLÜ BIRAKTI -> Otonom Algoritma kaldığı yerden "
                f"[Kuzey={self.curr_north_m:+.1f}m, Doğu={self.curr_east_m:+.1f}m, İrtifa={resume_alt:.1f}m] "
                f"YENİ ROTA ({wp_summary}) ile göreve devam ediyor!",
                flush=True,
            )

    def update_telemetry(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        throttle_pct: float,
        battery_v: float = 24.4,
        battery_pct: float = 95.0,
        is_armed: bool = True,
        curr_north_m: float = 0.0,
        curr_east_m: float = 0.0,
    ) -> None:
        self.lat_deg = lat_deg
        self.lon_deg = lon_deg
        self.curr_north_m = curr_north_m
        self.curr_east_m = curr_east_m
        self.alt_m = alt_m
        self.groundspeed_mps = math.hypot(vx_mps, vy_mps)
        self.climb_mps = -vz_mps
        self.throttle_pct = 0 if self.manual_disarmed else int(max(0.0, min(100.0, throttle_pct)))
        self.battery_mv = int(battery_v * 1000)
        self.battery_pct = int(max(0.0, min(100.0, battery_pct)))
        self.is_armed = False if self.manual_disarmed else is_armed

        if self.operating_mode == "MANUAL":
            # Manuel modda tuşlara basılmasa bile pilot algoritmasını 0 hızla (Hover) aktif tut
            if (
                not self.manual_disarmed
                and self.system.arbiter.mission_phase
                not in (
                    MissionPhase.TAKEOFF,
                    MissionPhase.PRECISION_LANDING,
                    MissionPhase.RETURN_TO_HOME,
                )
                and (time.time() - self.last_manual_packet_time) > 0.25
            ):
                self.system.pilot_algo.set_pilot_input(
                    active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                )
        else:
            # OTONOM modda: Eğer pilot kontrolü devraldıysa ve 0.85 saniyedir aktif tuş/gaz komutu gelmediyse
            # (ve Sabit Kal / Hover kilidi açık değilse) kaldığı yerden yeni otonom rota ile devam et!
            if (
                self.pilot_override_active
                and not self.pilot_hover_locked
                and self.last_manual_packet_time > 0
                and (time.time() - self.last_manual_packet_time) > 0.85
            ):
                self._resume_autonomous_with_new_route()

    def _loop(self) -> None:
        mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        last_tx = 0.0

        while self._running and self.sock is not None:
            # 1. Gelen MAVLink paketlerini oku (DroneControlWindow'dan)
            while True:
                try:
                    data, addr = self.sock.recvfrom(2048)
                except BlockingIOError:
                    break
                except Exception:
                    break

                if addr[1] != self.udp_port and addr not in self.remote_clients:
                    self.remote_clients.append(addr)

                try:
                    for b in data:
                        msg = mav.parse_char(bytes([b]))
                        if msg is not None:
                            self._handle_incoming_mavlink(msg, addr=addr, mav=mav)
                except Exception:
                    pass

            # 2. 10 Hz'de MAVLink Telemetri Paketlerini Gönder (HEARTBEAT, GLOBAL_POSITION_INT, VFR_HUD, SYS_STATUS)
            now = time.time()
            if now - last_tx >= 0.10:
                last_tx = now
                if self.remote_clients:
                    self._broadcast_telemetry(mav)

            time.sleep(0.02)

    def _handle_incoming_mavlink(
        self,
        msg: Any,
        addr: Optional[Tuple[str, int]] = None,
        mav: Optional[Any] = None,
    ) -> None:
        mtype = msg.get_type()
        if mtype == "MANUAL_CONTROL":
            # DroneControlWindow.xaml.cs:
            # x = pitch (-600..+600), y = roll (-600..+600), z = throttle (0..1000), r = yaw (-600..+600)
            # buttons bitmask:
            #   bit 0 (1)  : Yön / Yaw (WASD / QE / Mouse)
            #   bit 1 (2)  : Gaz Artır / Yüksel (LeftShift / Up)
            #   bit 2 (4)  : Gaz Azalt / Alçal (LeftCtrl / Down)
            #   bit 3 (8)  : Sabit Kal (Auto-Hover / Space)
            #   bit 4 (16) : Throttle Slider (Motor Gücü Çubuğu) aktif
            pitch_norm = float(getattr(msg, "x", 0)) / 600.0
            roll_norm = float(getattr(msg, "y", 0)) / 600.0
            thr_raw = float(getattr(msg, "z", 500))
            yaw_norm = float(getattr(msg, "r", 0)) / 600.0
            buttons = int(getattr(msg, "buttons", 0))

            has_dir = (
                (buttons & 1) != 0
                or abs(pitch_norm) > 0.05
                or abs(roll_norm) > 0.05
                or abs(yaw_norm) > 0.05
            )
            has_climb = (buttons & 2) != 0
            has_descend = (buttons & 4) != 0
            has_hover = (buttons & 8) != 0
            has_slider = (buttons & 16) != 0

            is_controlling = has_dir or has_climb or has_descend or has_hover or has_slider

            # Eğer dron yerdeyse (alt_m < 0.80) ve kullanıcı gaz verip yükselmeye (Shift / Up / Slider > %62) bastıysa
            # ArduCopter GUIDED modda yerden kesilebilmek için otomatik ARM + TAKEOFF tetikle!
            if (has_climb or (has_slider and thr_raw > 620.0)) and self.alt_m < 0.80:
                if (time.time() - self._last_ground_liftoff_time) > 1.8:
                    self._last_ground_liftoff_time = time.time()
                    self.manual_disarmed = False
                    self.system.nav_algo.cruise_alt_agl_m = 4.5
                    self.system.arbiter.mission_phase = MissionPhase.TAKEOFF
                    self.system.pixhawk.set_mode("GUIDED")
                    self.system.pixhawk.arm(force=True)
                    if not self.is_armed:
                        time.sleep(0.12)
                    self.is_armed = True
                    self.system.pixhawk.takeoff(4.5)
                    print(
                        "\n[+] AIKAMERA GAZ KOMUTU: Dron yerden manuel gaz ile havalanıyor (GUIDED Liftoff)!",
                        flush=True,
                    )

            if is_controlling and not self.manual_disarmed:
                self.last_manual_packet_time = time.time()
                self.pilot_hover_locked = has_hover and not (has_dir or has_climb or has_descend or has_slider)

                vx_cmd = pitch_norm * 4.5
                vy_cmd = roll_norm * 4.5
                yaw_rate_cmd = yaw_norm * 45.0

                # Dikey hız (FRD: negatif vz = YÜKSEL, pozitif vz = ALÇAL)
                if has_climb:
                    vz_cmd = -2.5
                elif has_descend:
                    vz_cmd = 2.2
                elif has_slider:
                    vz_cmd = -((thr_raw - 500.0) / 500.0) * 3.0
                else:
                    vz_cmd = 0.0

                if not self.pilot_override_active:
                    self.pilot_override_active = True
                    self.system.nav_algo.enabled = False
                    self.system.landing_algo.enabled = False
                    with self.system.arbiter._lock:
                        self.system.arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                        self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
                    if self.alt_m >= 1.2:
                        self.system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET
                    self.system.pixhawk.set_mode("GUIDED")
                    if self.operating_mode == "AUTONOMOUS":
                        print(
                            "\n[!] PİLOT KONTROLÜ DEVRALDI (100 Puan - AIKamera MAVLink): "
                            "Otonom algoritma beklemeye alındı, kontrol pilotta!",
                            flush=True,
                        )
                elif self.system.arbiter.mission_phase == MissionPhase.TAKEOFF and self.alt_m >= 1.2:
                    self.system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET

                self.system.nav_algo.cruise_alt_agl_m = max(5.0, self.alt_m)
                self.system.pilot_algo.set_pilot_input(
                    active=True,
                    vx_mps=vx_cmd,
                    vy_mps=vy_cmd,
                    vz_mps=vz_cmd,
                    yaw_rate_dps=yaw_rate_cmd,
                )
            else:
                if self.operating_mode == "MANUAL":
                    # Manuel modda tuşlar bırakıldığında otonom rotaya geçmez; olduğu yerde sabit (Hover) bekler
                    if (
                        not self.manual_disarmed
                        and self.system.arbiter.mission_phase
                        not in (
                            MissionPhase.TAKEOFF,
                            MissionPhase.PRECISION_LANDING,
                            MissionPhase.RETURN_TO_HOME,
                        )
                    ):
                        self.system.pilot_algo.set_pilot_input(
                            active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                        )
                else:
                    # OTONOM modda: Pilot tüm tuşları ve gaz çubuğunu bıraktıysa 0.70sn sonra yeni rota ile otonoma dön
                    if (
                        self.pilot_override_active
                        and not self.pilot_hover_locked
                        and (time.time() - self.last_manual_packet_time) > 0.70
                    ):
                        self._resume_autonomous_with_new_route()

        elif mtype == "COMMAND_LONG":
            cmd_id = int(getattr(msg, "command", 0))
            p1 = float(getattr(msg, "param1", 0.0))
            p7 = float(getattr(msg, "param7", 10.0))

            # Komut alındı onayını (COMMAND_ACK) hemen geri gönder
            if mav is not None and addr is not None and self.sock is not None:
                try:
                    ack_pkt = mav.command_ack_encode(
                        cmd_id,
                        mavutil.mavlink.MAV_RESULT_ACCEPTED,
                    ).pack(mav)
                    self.sock.sendto(ack_pkt, addr)
                except Exception:
                    pass

            if cmd_id == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if p1 > 0.5:
                    self.manual_disarmed = False
                    self.is_armed = True
                    self.system.pixhawk.set_mode("GUIDED")
                    self.system.pixhawk.arm(force=True)
                    print("\n[+] AIKAMERA KOMUTU: Motorlar Çalıştırıldı (ARM - GUIDED)!", flush=True)
                else:
                    self.manual_disarmed = True
                    self.is_armed = False
                    self.pilot_override_active = (self.operating_mode == "MANUAL")
                    self.pilot_hover_locked = False
                    self.system.pilot_algo.set_pilot_input(active=False)
                    self.system.nav_algo.enabled = False
                    with self.system.arbiter._lock:
                        self.system.arbiter._active_inputs.clear()
                    self.system.pixhawk.disarm(force=True)
                    print("\n[!] AIKAMERA KOMUTU: Motorlar Acil Durduruldu (FORCE DISARM)!", flush=True)

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                self.manual_disarmed = False
                self.is_armed = True
                self.pilot_hover_locked = False
                takeoff_alt = max(5.0, p7)
                self.system.nav_algo.cruise_alt_agl_m = takeoff_alt
                self.system.arbiter.mission_phase = MissionPhase.TAKEOFF
                if self.operating_mode == "MANUAL":
                    self.pilot_override_active = True
                    self.system.nav_algo.enabled = False
                    self.system.pilot_algo.set_pilot_input(
                        active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                    )
                else:
                    self.pilot_override_active = False
                    self.system.pilot_algo.set_pilot_input(active=False)
                    self.system.nav_algo.enabled = True
                self.system.pixhawk.set_mode("GUIDED")
                self.system.pixhawk.arm(force=True)
                self.system.pixhawk.takeoff(takeoff_alt)
                print(
                    f"\n[+] AIKAMERA KOMUTU: Kalkış (TAKEOFF -> {takeoff_alt:.1f}m) başlatıldı! "
                    f"[Mod: {'MANUEL KONTROL' if self.operating_mode == 'MANUAL' else 'OTONOM GÖREV'}]",
                    flush=True,
                )

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                self.manual_disarmed = False
                self.pilot_override_active = False
                self.pilot_hover_locked = False
                self.system.pilot_algo.set_pilot_input(active=False)
                with self.system.arbiter._lock:
                    self.system.arbiter._active_inputs.pop("PILOT", None)
                    self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
                self.system.nav_algo.enabled = True
                home_wp = self.system.nav_algo.trigger_rtl_to_home(timestamp_ms=now_ms())
                self.system.arbiter.mission_phase = MissionPhase.RETURN_TO_HOME
                self.system.pixhawk.set_mode("GUIDED")
                print(
                    f"\n[+] AIKAMERA KOMUTU: Eve Geri Dönüş (RTL -> HOME: Kuzey={home_wp[0]:+.1f}m, Doğu={home_wp[1]:+.1f}m) başlatıldı!",
                    flush=True,
                )

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_LAND:
                self.pilot_override_active = False
                self.pilot_hover_locked = False
                self.system.pilot_algo.set_pilot_input(active=False)
                self.system.nav_algo.enabled = False
                self.system.arbiter.mission_phase = MissionPhase.PRECISION_LANDING
                self.system.pixhawk.set_mode("LAND")
                print("\n[+] AIKAMERA KOMUTU: Dikey İniş (LAND) başlatıldı!", flush=True)

            elif cmd_id == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                # Sabit Kal (Hover) butonu LOITER (5) gönderdiğinde GUIDED hız sıfırlama ile havada asılı tut
                self.pilot_hover_locked = True
                self.pilot_override_active = True
                self.last_manual_packet_time = time.time()
                self.system.nav_algo.enabled = False
                self.system.pixhawk.set_mode("GUIDED")
                self.system.pilot_algo.set_pilot_input(
                    active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                )
                print("\n[+] AIKAMERA KOMUTU: Havada Sabit Kalma (HOVER / LOITER) aktif!", flush=True)

    def _broadcast_telemetry(self, mav: Any) -> None:
        if not self.sock:
            return
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.is_armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED

        boot_ms = int((time.time() * 1000) % 4294967295)
        packets = [
            mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                4,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(mav),
            mav.global_position_int_encode(
                boot_ms,
                int(self.lat_deg * 1e7),
                int(self.lon_deg * 1e7),
                int((self.alt_m + 584.0) * 1000),
                int(self.alt_m * 1000),
                0,
                0,
                int(-self.climb_mps * 100),
                0,
            ).pack(mav),
            mav.vfr_hud_encode(
                float(self.groundspeed_mps),
                float(self.groundspeed_mps),
                0,
                int(self.throttle_pct),
                float(self.alt_m),
                float(self.climb_mps),
            ).pack(mav),
            mav.sys_status_encode(
                0, 0, 0, 500,
                int(self.battery_mv),
                1500,
                int(self.battery_pct),
                0, 0, 0, 0, 0, 0,
            ).pack(mav),
        ]

        for client in list(self.remote_clients):
            for pkt in packets:
                try:
                    self.sock.sendto(pkt, client)
                except Exception:
                    pass


class AiKameraRfSpectrumBridge:
    """
    rfcontroller.xaml.cs sınıfının beklediği UDP 14555 RF Spektrum & GNSS Jammer Telemetri Üreticisi.
    4 Bantta (2.4 GHz RC, 5.8 GHz FPV, 1575.42 MHz GNSS L1, 868 MHz LoRa) canlı Esp32RfPacket JSON basar.
    """

    BANDS = [
        ("ISM 2.4 GHz (Drone RC)", 2400.0, 2483.5, 2442.0),
        ("FPV 5.8 GHz (Video)", 5725.0, 5875.0, 5800.0),
        ("GNSS GPS L1", 1560.0, 1590.0, 1575.42),
        ("LoRa / Telemetri", 863.0, 870.0, 868.0),
    ]

    def __init__(self, system: Any, udp_port: int = RF_SPECTRUM_UDP_PORT) -> None:
        self.system = system
        self.udp_port = udp_port
        self.sock: Optional[socket.socket] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self.rx_gain_db: float = 20.0
        self.drone_distance_m: float = 1.0
        self.esc_temp_c: float = 38.5
        self.supply_volt_v: float = 5.02
        self.simulate_gnss_jammer: bool = False
        self.last_rssi_dbm: float = -48.0

    def start(self) -> None:
        if self._running:
            return
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True, name="AiKameraRfUDP")
            self._thread.start()
        except Exception:
            self.sock = None
            self._running = False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _loop(self) -> None:
        band_idx = 0
        sweep_step = 0
        while self._running and self.sock is not None:
            # Gelen SET_GAIN komutlarını kontrol et
            try:
                data, _ = self.sock.recvfrom(1024)
                cmd_obj = json.loads(data.decode("utf-8", errors="ignore"))
                if cmd_obj.get("cmd") == "SET_GAIN":
                    self.rx_gain_db = float(cmd_obj.get("gain", 20.0))
            except Exception:
                pass

            band_name, f_min, f_max, f_center = self.BANDS[band_idx]
            band_idx = (band_idx + 1) % len(self.BANDS)
            sweep_step += 1

            # Mesafeye bağlı gerçekçi serbest uzay yol kaybı (FSPL) + kazanç modeli
            dist = max(1.0, self.drone_distance_m)
            path_loss = 20.0 * math.log10(dist)
            jitter = math.sin(sweep_step * 0.35) * 2.5

            if "GNSS" in band_name:
                freq = 1575.42
                if self.simulate_gnss_jammer:
                    rssi = -36.0 + jitter  # > -45 dBm -> rfcontroller.xaml.cs içinde JAMMER TEHDİDİ!
                    snr = -5.0
                else:
                    rssi = -64.0 - 0.15 * path_loss + (self.rx_gain_db - 20.0) * 0.3 + jitter
                    snr = 18.5 + jitter * 0.5
            else:
                freq = round(f_center + math.sin(sweep_step * 0.2) * ((f_max - f_min) * 0.25), 2)
                rssi = round(-38.0 - 0.55 * path_loss + (self.rx_gain_db - 20.0) * 0.4 + jitter, 1)
                snr = round(max(5.0, 95.0 + rssi), 1)

            self.last_rssi_dbm = rssi
            pkt = {
                "freq": round(freq, 2),
                "band": band_name,
                "rssi": round(rssi, 1),
                "snr": round(snr, 1),
                "volt": round(self.supply_volt_v, 2),
                "temp": round(self.esc_temp_c, 1),
            }
            payload = json.dumps(pkt).encode("utf-8")
            try:
                self.sock.sendto(payload, ("127.0.0.1", self.udp_port))
            except Exception:
                pass

            time.sleep(0.08)


class MediaMtxRtspPublisher:
    """
    Seçilebilir Kamera Kaynağı (C Şıkkı: Simülasyon Kamerası veya Gerçek USB/CSI Kamera) +
    AI Araç/Plaka Tespiti + Canlı Mesafe Ölçer + HUD Katmanı ->
    rtsp://kamera.ardas.online:8554/live/kamera adresine canlı RTSP H.264 Publisher!
    """

    def __init__(
        self,
        system: Any,
        vision_engine: AiKameraVisionEngine,
        rtsp_url: str = DEFAULT_MEDIAMTX_RTSP_URL,
        camera_source: str = "auto",  # "auto" | "gazebo" | "webcam"
        width: int = 640,
        height: int = 480,
        fps: int = 20,
    ) -> None:
        self.system = system
        self.vision = vision_engine
        self.rtsp_url = rtsp_url
        self.camera_source = camera_source.lower()
        self.width = width
        self.height = height
        self.fps = fps

        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._ffmpeg_proc: Optional[subprocess.Popen] = None
        self._webcam_cap: Optional[Any] = None
        self.is_streaming_live: bool = False
        self.frames_streamed: int = 0
        self.active_source_label: str = "3B_GAZEBO_FPV_HUD"

        # Canlı simülasyon durum verileri (gazebo_mission.py tarafından her adımda güncellenir)
        self.curr_north_m: float = 0.0
        self.curr_east_m: float = 0.0
        self.curr_alt_m: float = 8.0
        self.roll_deg: float = 0.0
        self.pitch_deg: float = 0.0
        self.yaw_deg: float = 0.0
        self.home_ned_m: Tuple[float, float] = (0.0, 0.0)
        self.target_ned_m: Tuple[float, float, float] = (0.0, 0.0, -10.0)
        self.wp_label: str = "WP-1"
        self.dominant_source: str = "AUTONOMOUS_NAV"
        self.mission_phase: str = "TAKEOFF"
        self.nearest_tree_label: str = "TEMIZ"
        self.trees: List[TreeObstacle] = []
        self.rf_rssi_dbm: float = -46.0

        # Simülasyon sahnesinde PlakaTespitMotoru'nun canlı test edilmesi için yer araçları (4x4 İKA + Görev Araçları)
        self.sim_vehicles: List[SimGroundVehicle] = [
            SimGroundVehicle(
                vehicle_id=1,
                label="4x4 IKA (GOKAY)",
                plate="06 GKY 2026",
                north_m=8.0,
                east_m=2.5,
                heading_deg=45.0,
                speed_mps=0.8,
                color_bgr=(40, 140, 255),
            ),
            SimGroundVehicle(
                vehicle_id=2,
                label="HEDEF OTOMOBIL",
                plate="34 TEK 1923",
                north_m=11.5,
                east_m=-2.0,
                heading_deg=130.0,
                speed_mps=1.1,
                color_bgr=(210, 90, 50),
            ),
            SimGroundVehicle(
                vehicle_id=3,
                label="LOJISTIK KAMYON",
                plate="16 IHA 028",
                north_m=14.0,
                east_m=4.0,
                heading_deg=260.0,
                speed_mps=0.6,
                color_bgr=(60, 180, 75),
            ),
        ]
        self.latest_frame_bgr: Optional[Any] = None

    def start(self) -> bool:
        if not HAS_CV2:
            return False
        if self._running:
            return True

        # Seçenek C: Gerçek uçuşta webcam ("webcam"), simülasyonda Gazebo ("gazebo" / "auto")
        if self.camera_source == "webcam":
            self._webcam_cap = cv2.VideoCapture(0)
            if self._webcam_cap and self._webcam_cap.isOpened():
                self.active_source_label = "GERCEK_USB_CSI_KAMERA"
            else:
                self._webcam_cap = None
                self.active_source_label = "3B_GAZEBO_FPV_HUD (YEDEK)"
        else:
            self.active_source_label = "3B_GAZEBO_FPV_HUD"

        self._start_ffmpeg_pipeline()
        self._running = True
        self._thread = threading.Thread(target=self._stream_loop, daemon=True, name="MediaMtxRtspPublisher")
        self._thread.start()
        return True

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._close_ffmpeg()
        if self._webcam_cap is not None:
            try:
                self._webcam_cap.release()
            except Exception:
                pass
            self._webcam_cap = None

    def _start_ffmpeg_pipeline(self) -> None:
        """
        WSL2 üzerindeki FFmpeg aracılığıyla BGR24 kareleri alıp
        rtsp://kamera.ardas.online:8554/live/kamera adresine H.264 RTSP (TCP) olarak basar.
        """
        self._close_ffmpeg()
        ffmpeg_cmd = (
            f"ffmpeg -hide_banner -loglevel error "
            f"-f rawvideo -pix_fmt bgr24 -s {self.width}x{self.height} -r {self.fps} -i - "
            f"-c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p "
            f"-g {self.fps} -b:v 850k -maxrate 1000k -bufsize 1000k "
            f"-f rtsp -rtsp_transport tcp {self.rtsp_url}"
        )
        try:
            self._ffmpeg_proc = subprocess.Popen(
                ["wsl", "-d", "Ubuntu-22.04", "--", "bash", "-c", ffmpeg_cmd],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            self.is_streaming_live = True
        except Exception:
            self._ffmpeg_proc = None
            self.is_streaming_live = False

    def _close_ffmpeg(self) -> None:
        self.is_streaming_live = False
        if self._ffmpeg_proc is not None:
            try:
                if self._ffmpeg_proc.stdin:
                    self._ffmpeg_proc.stdin.close()
                self._ffmpeg_proc.terminate()
                self._ffmpeg_proc.wait(timeout=1.5)
            except Exception:
                pass
            self._ffmpeg_proc = None

    def _stream_loop(self) -> None:
        frame_interval = 1.0 / float(self.fps)
        last_reconnect_attempt = 0.0

        while self._running:
            t0 = time.time()

            # 1. Kareyi Kaynaktan Al (Gerçek Kamera veya Gazebo 3B FPV + AI Kamera Simülatörü)
            frame = None
            if self._webcam_cap is not None:
                ret, raw = self._webcam_cap.read()
                if ret and raw is not None:
                    frame = cv2.resize(raw, (self.width, self.height))
                    tracks = self.vision.run_yolo_inference(frame, drone_alt_m=self.curr_alt_m)
                    self._draw_ai_detections_and_hud(frame, tracks)

            if frame is None:
                frame = self._render_3d_gazebo_fpv_and_ai_frame()

            self.latest_frame_bgr = frame

            # 2. FFmpeg RTSP borusuna (pipe) yaz -> rtsp://kamera.ardas.online:8554/live/kamera
            if self._ffmpeg_proc is not None and self._ffmpeg_proc.poll() is None and self._ffmpeg_proc.stdin:
                try:
                    self._ffmpeg_proc.stdin.write(frame.tobytes())
                    self._ffmpeg_proc.stdin.flush()
                    self.frames_streamed += 1
                    self.is_streaming_live = True
                except Exception:
                    self.is_streaming_live = False
                    self._close_ffmpeg()
            else:
                self.is_streaming_live = False
                if time.time() - last_reconnect_attempt >= 4.0:
                    last_reconnect_attempt = time.time()
                    self._start_ffmpeg_pipeline()

            elapsed = time.time() - t0
            sleep_s = max(0.002, frame_interval - elapsed)
            time.sleep(sleep_s)

    def _render_3d_gazebo_fpv_and_ai_frame(self) -> Any:
        """
        Gazebo dünyasındaki dronun gerçek anlık konumu, yönelimi (Roll/Pitch/Yaw),
        haritadaki 3B ağaçları, kalkış (HOME) pisti ve sahadaki plakalı araçları (4x4 İKA vb.)
        birleştirerek 640x480 3B FPV + AI Kamera Plaka/Mesafe Ölçer görüntüsü üretir.
        """
        w, h = self.width, self.height
        img = np.zeros((h, w, 3), dtype=np.uint8)

        # Ufuk çizgisi (Pitch ve Roll açısına duyarlı)
        pitch_px = int(self.pitch_deg * 5.0)
        horizon_y = int(h * 0.42) + pitch_px
        horizon_y = max(60, min(h - 60, horizon_y))

        # Gökyüzü ve Arazi (Çim/Pist)
        img[:horizon_y, :] = (185, 135, 75)   # Açık mavi gökyüzü (BGR)
        img[horizon_y:, :] = (48, 92, 42)     # Orman zemini yeşili (BGR)

        # Kamera parametreleri (İleri ve hafif aşağı bakan gimbal açısı: -22 derece)
        cam_pitch_rad = math.radians(-22.0 + self.pitch_deg)
        yaw_rad = math.radians(self.yaw_deg)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        fx = 420.0
        fy = 420.0
        cx = w / 2.0
        cy = h / 2.0
        eff_alt = max(2.5, self.curr_alt_m)

        def project_ned_to_pixel(north_m: float, east_m: float, up_m: float = 0.0) -> Optional[Tuple[int, int, float]]:
            dn = north_m - self.curr_north_m
            de = east_m - self.curr_east_m
            dz_up = up_m - eff_alt  # Yer noktası için negatif

            # Dron gövde eksenine (Forward, Right, Up) çevir
            fwd = dn * cos_y + de * sin_y
            right = -dn * sin_y + de * cos_y

            # Gimbal pitch dönüşümü
            cam_z = fwd * math.cos(cam_pitch_rad) - dz_up * math.sin(cam_pitch_rad)
            cam_y_up = fwd * math.sin(cam_pitch_rad) + dz_up * math.cos(cam_pitch_rad)

            if cam_z <= 1.2:
                return None

            u = int(cx + (right / cam_z) * fx)
            v = int(cy - (cam_y_up / cam_z) * fy)
            dist_3d = math.sqrt(dn * dn + de * de + dz_up * dz_up)
            return u, v, dist_3d

        # 1. Zemine Perspektif Izgara ve HOME Kalkış Pistini Çiz
        home_n, home_e = self.home_ned_m
        home_proj = project_ned_to_pixel(home_n, home_e, 0.0)
        if home_proj is not None:
            hu, hv, hdist = home_proj
            if 0 <= hu < w and horizon_y <= hv < h:
                rad_px = max(8, min(90, int(350.0 / max(2.0, hdist))))
                cv2.circle(img, (hu, hv), rad_px, (0, 215, 255), 2)
                cv2.putText(
                    img, f"HOME ({hdist:.1f}m)", (hu - 40, hv - rad_px - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 235, 255), 1, cv2.LINE_AA
                )

        # 2. Canlı Şehir Öğelerini ('gokay_random_item': Ağaç, İnsan, Hareketli Cisim, Hareketli Drone) Çiz
        detected_tracks: List[DetectedVehicleTrack] = []
        best_target_uv: Optional[Tuple[int, int, float]] = None

        item_render_list = []
        for idx_it, it in enumerate(self.trees):
            cat = getattr(it, "category", "TREE")
            z_ref = getattr(it, "base_alt_m", 0.0)
            proj_base = project_ned_to_pixel(it.north_m, it.east_m, z_ref)
            if proj_base is not None:
                item_render_list.append((proj_base[2], idx_it, it, proj_base))
        item_render_list.sort(key=lambda x: x[0], reverse=True)

        for dist_3d, idx_it, it, (tu, tv, _) in item_render_list:
            if dist_3d > 68.0 or tu < -100 or tu > w + 100:
                continue
            scale = fx / max(2.0, dist_3d)
            cat = getattr(it, "category", "TREE")
            tag_txt = getattr(it, "tag_text", it.name)

            if cat == "HUMAN":
                # 3B Yürüyen İnsan (Bacaklar + Gövde + Baş)
                person_h = max(18, min(140, int(1.78 * scale * 0.85)))
                person_w = max(10, int(person_h * 0.42))
                head_r = max(4, int(person_h * 0.16))
                col_bgr = getattr(it, "color_bgr", (210, 120, 40))

                # Bacaklar & Gövde
                cv2.rectangle(img, (tu - person_w // 3, tv - person_h // 2), (tu + person_w // 3, tv), (45, 50, 70), -1)
                cv2.rectangle(img, (tu - person_w // 2, tv - int(person_h * 0.82)), (tu + person_w // 2, tv - person_h // 2), col_bgr, -1)
                # Baş
                cv2.circle(img, (tu, tv - int(person_h * 0.90)), head_r, (150, 190, 235), -1)

                bx = tu - person_w // 2 - 4
                by = tv - person_h - 4
                bw = person_w + 8
                bh = person_h + 8
                if 10 <= tu < w - 10 and 15 <= tv < h - 10 and dist_3d < 48.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=100 + idx_it,
                            vehicle_type="YAYA INSAN",
                            bbox=(bx, by, bw, bh),
                            confidence=0.92,
                            distance_m=round(dist_3d, 1),
                            plate_text=tag_txt,
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )

            elif cat == "MOVING_OBJECT":
                # 3B Hareketli Cisim / Otonom Kargo & Şehir Aracı
                bw = max(32, min(155, int(1050.0 / max(3.2, dist_3d))))
                bh = max(22, int(bw * 0.62))
                bx = tu - bw // 2
                by = tv - bh
                col_bgr = getattr(it, "color_bgr", (40, 140, 255))

                cv2.rectangle(img, (bx, by), (bx + bw, by + bh), col_bgr, -1)
                cv2.rectangle(img, (bx + 4, by + 3), (bx + bw - 4, by + bh // 2), (215, 215, 215), -1)
                # Sarı uyarı tepe lambası
                cv2.circle(img, (tu, max(5, by - 4)), max(3, bw // 12), (0, 230, 255), -1)

                if 15 <= tu < w - 15 and 20 <= tv < h - 10 and dist_3d < 55.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=200 + idx_it,
                            vehicle_type="HAREKETLI CISIM",
                            bbox=(bx, by, bw, bh),
                            confidence=0.95,
                            distance_m=round(dist_3d, 1),
                            plate_text=tag_txt,
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )
                    if best_target_uv is None or dist_3d < best_target_uv[2]:
                        best_target_uv = (tu, tv, dist_3d)

            elif cat == "MOVING_DRONE":
                # 3B Havada Uçan Komşu Drone / İHA (Kollar + Rotor Halka + LED)
                arm_span = max(22, min(130, int(1.6 * scale)))
                core_r = max(5, arm_span // 5)
                rotor_r = max(6, arm_span // 3)

                # Çapraz kollar ve rotor halkaları
                cv2.line(img, (tu - arm_span // 2, tv - arm_span // 5), (tu + arm_span // 2, tv + arm_span // 5), (50, 50, 230), 2)
                cv2.line(img, (tu - arm_span // 2, tv + arm_span // 5), (tu + arm_span // 2, tv - arm_span // 5), (50, 50, 230), 2)
                cv2.ellipse(img, (tu - arm_span // 2, tv), (rotor_r, max(3, rotor_r // 2)), 0, 0, 360, (255, 235, 0), 1)
                cv2.ellipse(img, (tu + arm_span // 2, tv), (rotor_r, max(3, rotor_r // 2)), 0, 0, 360, (255, 235, 0), 1)
                cv2.circle(img, (tu, tv), core_r, (35, 35, 45), -1)
                cv2.circle(img, (tu, tv), max(2, core_r // 2), (0, 255, 0), -1)

                bx = tu - arm_span // 2 - rotor_r
                by = tv - arm_span // 3 - 6
                bw = arm_span + 2 * rotor_r
                bh = max(20, (arm_span * 2) // 3 + 12)
                if 10 <= tu < w - 10 and 15 <= tv < h - 10 and dist_3d < 58.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=300 + idx_it,
                            vehicle_type="HAREKETLI DRONE",
                            bbox=(bx, by, bw, bh),
                            confidence=0.96,
                            distance_m=round(dist_3d, 1),
                            plate_text=f"{tag_txt} ({it.base_alt_m:.0f}m)",
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )

            else:
                # 3B Ağaç (TREE)
                trunk_w = max(3, int(it.canopy_radius_m * 0.45 * scale))
                canopy_r = max(8, int(it.canopy_radius_m * scale))
                tree_h_px = max(16, int(it.height_m * scale * 0.65))

                cv2.rectangle(
                    img,
                    (tu - trunk_w // 2, tv - tree_h_px // 2),
                    (tu + trunk_w // 2, tv),
                    (30, 65, 115),
                    -1,
                )
                canopy_center = (tu, tv - int(tree_h_px * 0.65))
                color_leaf = (35, 130, 45) if not it.on_route else (25, 110, 175)
                cv2.circle(img, canopy_center, canopy_r, color_leaf, -1)
                cv2.circle(img, canopy_center, canopy_r, (20, 220, 20) if dist_3d > 8.0 else (0, 0, 255), 2)

                if dist_3d < 22.0 and 0 <= tu < w and 0 <= canopy_center[1] < h:
                    cv2.putText(
                        img,
                        f"{it.name} [{dist_3d:.1f}m]",
                        (tu - canopy_r, max(20, canopy_center[1] - canopy_r - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.42,
                        (120, 255, 120) if dist_3d > 7.5 else (60, 60, 255),
                        1,
                        cv2.LINE_AA,
                    )

        # 3. Sahadaki Ek Plakalı Görev Araçlarını (4x4 İKA vb.) Güncelle ve Çiz
        dt = 1.0 / float(self.fps)

        for veh in self.sim_vehicles:
            veh.north_m += math.cos(math.radians(veh.heading_deg)) * veh.speed_mps * dt
            veh.east_m += math.sin(math.radians(veh.heading_deg)) * veh.speed_mps * dt
            if math.hypot(veh.north_m - home_n, veh.east_m - home_e) > 22.0:
                veh.heading_deg = (veh.heading_deg + 145.0) % 360.0

            vproj = project_ned_to_pixel(veh.north_m, veh.east_m, 0.5)
            if vproj is None:
                continue
            vu, vv, vdist = vproj
            if not (20 <= vu < w - 20 and horizon_y - 10 <= vv < h - 15) or vdist > 55.0:
                continue

            bw = max(36, min(160, int(1100.0 / max(3.5, vdist))))
            bh = max(22, int(bw * 0.60))
            bx = vu - bw // 2
            by = vv - bh // 2

            # Araç gövdesi ve beyaz TR plaka tabelası
            cv2.rectangle(img, (bx, by), (bx + bw, by + bh), veh.color_bgr, -1)
            cv2.rectangle(img, (bx + 4, by + 4), (bx + bw - 4, by + bh // 2), (210, 210, 210), -1)

            # Plaka dikdörtgeni (Alt orta)
            pw = max(30, int(bw * 0.78))
            ph = max(11, int(bh * 0.30))
            px = vu - pw // 2
            py = by + bh - ph - 2
            cv2.rectangle(img, (px, py), (px + pw, py + ph), (245, 245, 245), -1)
            cv2.rectangle(img, (px, py), (px + 6, py + ph), (190, 60, 20), -1)  # TR mavi şerit

            validated_plate = self.vision.validate_turkish_plate(veh.plate) or veh.plate
            detected_tracks.append(
                DetectedVehicleTrack(
                    track_id=veh.vehicle_id,
                    vehicle_type=veh.label,
                    bbox=(bx, by, bw, bh),
                    confidence=0.94,
                    distance_m=round(vdist, 1),
                    plate_text=validated_plate,
                    plate_confirmed=True,
                    last_seen_sec=time.time(),
                )
            )
            if best_target_uv is None or vdist < best_target_uv[2]:
                best_target_uv = (vu, vv, vdist)

        # Gökay Pub/Sub kamera sensörünü yalnızca hassas iniş (PRECISION_LANDING) fazındayken tetikle;
        # aksi halde PrecisionLandingSubscriber (60 puan) seyir/pilot kontrolündeki irtifa (vz) komutunu ezer!
        if best_target_uv is not None and self.mission_phase == "PRECISION_LANDING":
            self.system.camera.set_simulated_target(
                detected=True,
                pixel_u=float(best_target_uv[0]),
                pixel_v=float(best_target_uv[1]),
                confidence=0.94,
                thermal_max_temp_c=39.2,
            )
        else:
            self.system.camera.set_simulated_target(detected=False)

        # 4. aikamera HUD, AI Araç/Plaka Kutuları ve Canlı Mesafe Ölçer Çizimi
        self._draw_ai_detections_and_hud(img, detected_tracks)
        return img

    def _draw_ai_detections_and_hud(self, img: Any, tracks: List[DetectedVehicleTrack]) -> None:
        """
        DronePage.xaml.cs ve PlakaTespitMotoru.cs içerisindeki görsel arayüz katmanlarını
        (Yeşil/Sarı AI kutusu, Plaka Etiketi, Canlı Mesafe Ölçer ve Uçuş Telemetri OSD'si) çizer.
        """
        w, h = self.width, self.height

        # A) Tespit edilen araçlar, plakalar ve Canlı Mesafe Ölçer çizgileri
        for trk in tracks:
            bx, by, bw, bh = trk.bbox
            color = (0, 255, 120) if trk.plate_confirmed else (0, 215, 255)
            cv2.rectangle(img, (bx, by), (bx + bw, by + bh), color, 2)

            # Üst etiket: [ID] ARAÇ TİPİ | PLAKA
            header_txt = f"#{trk.track_id} {trk.vehicle_type} | {trk.plate_text}"
            cv2.rectangle(img, (bx, max(0, by - 20)), (min(w - 2, bx + 215), by), (15, 25, 15), -1)
            cv2.putText(
                img, header_txt, (bx + 4, max(14, by - 5)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, color, 1, cv2.LINE_AA
            )

            # Canlı Mesafe Ölçer (IsMesafeOlcerAktif)
            if self.vision.enable_distance_meter:
                cx_box = bx + bw // 2
                cy_box = by + bh // 2
                cv2.line(img, (w // 2, h - 30), (cx_box, cy_box), (255, 200, 0), 1, cv2.LINE_AA)
                cv2.putText(
                    img, f"MESAFE: {trk.distance_m:.1f}m", (bx, min(h - 8, by + bh + 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 230, 80), 1, cv2.LINE_AA
                )

        # B) Üst Telemetri Barı (GÖKAY İHA + AIKAMERA CANLI RTSP YAYINI)
        cv2.rectangle(img, (0, 0), (w, 54), (18, 22, 30), -1)
        cv2.putText(
            img,
            f"GOKAY IHA x AIKAMERA LIVE | KAYNAK: {self.active_source_label}",
            (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (0, 230, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            img,
            f"IRTIFA: {self.curr_alt_m:05.2f}m | KONUM(N,E): [{self.curr_north_m:+05.1f},{self.curr_east_m:+05.1f}]m | HEDEF: {self.wp_label}",
            (10, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (220, 240, 255),
            1,
            cv2.LINE_AA,
        )

        # C) Merkez Nişangah (Crosshair)
        cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 180), cv2.MARKER_CROSS, 22, 1)

        # D) Alt Durum Çubuğu (Hakem Lideri, En Yakın Ağaç, RF RSSI, Faz)
        cv2.rectangle(img, (0, h - 32), (w, h), (18, 22, 30), -1)
        status_color = (80, 255, 120) if "COLLISION" not in self.dominant_source else (60, 70, 255)
        cv2.putText(
            img,
            f"HAKEM: {self.dominant_source} | AGAC: {self.nearest_tree_label} | RF: {self.rf_rssi_dbm:.0f}dBm | FAZ: {self.mission_phase}",
            (10, h - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            status_color,
            1,
            cv2.LINE_AA,
        )


class AiKameraIntegrationSuite:
    """
    Tüm 'aikamera' bileşenlerini (MediaMTX RTSP Publisher, YOLOv8 Plaka/Araç Motoru,
    UDP 14550 MAVLink Kontrol Köprüsü ve UDP 14555 RF Spektrum Köprüsü) tek çatı altında yönetir.
    """

    def __init__(
        self,
        system: Any,
        rtsp_url: str = DEFAULT_MEDIAMTX_RTSP_URL,
        camera_source: str = "auto",
    ) -> None:
        self.system = system
        self.rtsp_url = rtsp_url
        self.camera_source = camera_source

        self.vision_engine = AiKameraVisionEngine(enable_yolo_onnx=True, enable_distance_meter=True)
        self.mavlink_udp = AiKameraMavlinkUdpBridge(system=system, udp_port=MAVLINK_UDP_PORT)
        self.rf_udp = AiKameraRfSpectrumBridge(system=system, udp_port=RF_SPECTRUM_UDP_PORT)
        self.rtsp_publisher = MediaMtxRtspPublisher(
            system=system,
            vision_engine=self.vision_engine,
            rtsp_url=rtsp_url,
            camera_source=camera_source,
        )

    def start_all(self) -> None:
        self.mavlink_udp.start()
        self.rf_udp.start()
        self.rtsp_publisher.start()

    def stop_all(self) -> None:
        self.rtsp_publisher.stop()
        self.rf_udp.stop()
        self.mavlink_udp.stop()

    def update_live_state(
        self,
        curr_north_m: float,
        curr_east_m: float,
        curr_alt_m: float,
        roll_deg: float,
        pitch_deg: float,
        yaw_deg: float,
        lat_deg: float,
        lon_deg: float,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        home_ned_m: Tuple[float, float],
        wp_label: str,
        dominant_source: str,
        mission_phase: str,
        nearest_tree_label: str,
        trees: List[TreeObstacle],
        is_armed: bool = True,
    ) -> None:
        # 1. MediaMTX RTSP Kamera ve HUD durumunu güncelle
        self.rtsp_publisher.curr_north_m = curr_north_m
        self.rtsp_publisher.curr_east_m = curr_east_m
        self.rtsp_publisher.curr_alt_m = curr_alt_m
        self.rtsp_publisher.roll_deg = roll_deg
        self.rtsp_publisher.pitch_deg = pitch_deg
        self.rtsp_publisher.yaw_deg = yaw_deg
        self.rtsp_publisher.home_ned_m = home_ned_m
        self.rtsp_publisher.wp_label = wp_label
        self.rtsp_publisher.dominant_source = dominant_source
        self.rtsp_publisher.mission_phase = mission_phase
        self.rtsp_publisher.nearest_tree_label = nearest_tree_label
        self.rtsp_publisher.trees = trees
        self.rtsp_publisher.rf_rssi_dbm = self.rf_udp.last_rssi_dbm

        # 2. RF Spektrum (UDP 14555) mesafesini güncelle
        dist_from_home = math.hypot(curr_north_m - home_ned_m[0], curr_east_m - home_ned_m[1])
        self.rf_udp.drone_distance_m = math.hypot(dist_from_home, curr_alt_m)

        # 3. MAVLink UDP (14550) telemetrisini güncelle
        thr_pct = 68.0 if curr_alt_m > 0.4 else 15.0
        self.mavlink_udp.update_telemetry(
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_m=curr_alt_m,
            vx_mps=vx_mps,
            vy_mps=vy_mps,
            vz_mps=vz_mps,
            throttle_pct=thr_pct,
            is_armed=is_armed,
            curr_north_m=curr_north_m,
            curr_east_m=curr_east_m,
        )
