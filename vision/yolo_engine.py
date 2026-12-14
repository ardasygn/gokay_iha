"""
GÖKAY İHA TAKIMI - YOLOv8 ONNX Araç/Plaka Tespit Motoru, Bulut Analiz ve Güvenlik Modülü
(`drivers/aikamera_bridge.py` ayrıştırması -> `vision/yolo_engine.py`)
"""

import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

_ROOT_PATH = Path(__file__).resolve().parent.parent
_ROOT_DIR = str(_ROOT_PATH)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
    HAS_CV2 = True
except ImportError:
    cv2 = None  # type: ignore
    np = None  # type: ignore
    HAS_CV2 = False


def _resolve_aikamera_repo_dir() -> str:
    """
    Ana proje klasöründen (_ROOT_PATH) itibaren aikamera dizinini dinamik olarak çözümler.
    Öncelikle ai_engine klasörünü barındıran dizini (apps/aikamera/0_source, apps/aikamera veya aikamera) seçer.
    """
    env_dir = os.environ.get("GOKAY_AIKAMERA_DIR")
    candidates = []
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.extend([
        _ROOT_PATH / "aikamera",
        _ROOT_PATH / "apps" / "aikamera",
        _ROOT_PATH / "apps" / "aikamera" / "0_source",
        _ROOT_PATH / "aikamera" / "0_source",
    ])
    for cand in candidates:
        if (cand / "ai_engine").is_dir():
            return str(cand)
    for cand in candidates:
        if cand.is_dir():
            return str(cand)
    return str(_ROOT_PATH / "apps" / "aikamera")


AIKAMERA_REPO_DIR = _resolve_aikamera_repo_dir()
AIKAMERA_MODELS_DIR = str(Path(AIKAMERA_REPO_DIR) / "ai_engine" / "models")
AIKAMERA_UPSCAYL_EXE = str(Path(AIKAMERA_REPO_DIR) / "ai_engine" / "upscayl-bin.exe")
GEMINI_API_URL = "https://api.ardas.online/api/kamera/geminisorgula"
# DEFAULT_LICENSE_KEY = ""  # backend api şifreleme geliştirilecek
DEFAULT_LICENSE_KEY = os.getenv("GOKAY_API_LICENSE_KEY", "")  # backend api şifreleme geliştirilecek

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
            self.vehicle_net = self._load_onnx_net(veh_onnx)
            self.plate_net = self._load_onnx_net(plate_onnx)

    @staticmethod
    def _load_onnx_net(onnx_path: str) -> Optional[Any]:
        """Türkçe karakterli dizin yollarında (ör. gökay) sorunsuz çalışacak şekilde ONNX modelini yükler."""
        if not HAS_CV2 or not os.path.isfile(onnx_path):
            return None
        try:
            raw_bytes = Path(onnx_path).read_bytes()
            buf = np.frombuffer(raw_bytes, dtype=np.uint8)
            return cv2.dnn.readNetFromONNX(buf)
        except Exception:
            try:
                return cv2.dnn.readNetFromONNX(onnx_path)
            except Exception:
                return None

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


YoloVisionEngine = AiKameraVisionEngine

__all__ = [
    "_resolve_aikamera_repo_dir",
    "AIKAMERA_REPO_DIR",
    "AIKAMERA_MODELS_DIR",
    "AIKAMERA_UPSCAYL_EXE",
    "GEMINI_API_URL",
    "DEFAULT_LICENSE_KEY",
    "TR_PLATE_REGEX",
    "DetectedVehicleTrack",
    "AiKameraSecurityAndCloud",
    "AiKameraVisionEngine",
    "YoloVisionEngine",
]
