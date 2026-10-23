"""
GÖKAY İHA TAKIMI - Kamera Sensör Yayıncısı (RGB + FLIR Lepton Termal)
OpenCV (cv2) kuruluysa ve donanım modu aktifse gerçek kameradan görüntü okur;
aksi halde otomatik olarak simülasyon (Fake) modunda çalışır.
"""

from typing import Any, Optional

from config.settings import (
    CAMERA_WIDTH_PX,
    CAMERA_HEIGHT_PX,
    PASSIVE_STANDBY_HZ,
    Topics,
)
from core.clock import now_ms
from core.messages import CameraFrameMsg
from core.pubsub import PubSubBus
from sensors.base import ISensor

# Donanım bağımlılığını opsiyonel import et
try:
    import cv2  # type: ignore
    HAS_OPENCV = True
except ImportError:
    cv2 = None  # type: ignore
    HAS_OPENCV = False


class CameraPublisher(ISensor):
    """
    Aşağı bakan RGB kamera ve FLIR Lepton termal veri yayıncısı.
    Topics.SENSOR_CAMERA topiğine CameraFrameMsg yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        camera_index: int = 0,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        simulation_mode: bool = True,
    ) -> None:
        effective_sim = simulation_mode or (not HAS_OPENCV)
        super().__init__(
            bus=bus,
            name="DownwardCamera_RGB_Thermal",
            topic=Topics.SENSOR_CAMERA,
            rate_hz=rate_hz,
            simulation_mode=effective_sim,
        )
        self.camera_index = camera_index
        self._cap: Optional[Any] = None
        self._frame_id: int = 0

        # Simülasyon durum değişkenleri
        self._sim_target_detected: bool = False
        self._sim_pixel_u: float = CAMERA_WIDTH_PX / 2.0
        self._sim_pixel_v: float = CAMERA_HEIGHT_PX / 2.0
        self._sim_confidence: float = 0.0
        self._sim_thermal_temp_c: float = 24.5

    def start(self) -> None:
        super().start()
        if not self.simulation_mode and HAS_OPENCV and cv2 is not None:
            self._cap = cv2.VideoCapture(self.camera_index)
            if not self._cap or not self._cap.isOpened():
                self.simulation_mode = True
                self._cap = None

    def stop(self) -> None:
        super().stop()
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def set_simulated_target(
        self,
        detected: bool,
        pixel_u: float = 320.0,
        pixel_v: float = 240.0,
        confidence: float = 0.95,
        thermal_max_temp_c: float = 25.0,
    ) -> None:
        """Test ve simülasyon senaryolarında hedef pikselini ve sıcaklığı günceller."""
        self._sim_target_detected = detected
        self._sim_pixel_u = float(pixel_u)
        self._sim_pixel_v = float(pixel_v)
        self._sim_confidence = float(confidence) if detected else 0.0
        self._sim_thermal_temp_c = float(thermal_max_temp_c)

    def read_message(self, timestamp_ms: Optional[float] = None) -> Optional[CameraFrameMsg]:
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        self._frame_id += 1

        if not self.simulation_mode and self._cap is not None and cv2 is not None:
            ret, frame = self._cap.read()
            if ret and frame is not None:
                h, w = frame.shape[:2]
                # Gerçek donanımda hafif parlaklık/kontur merkezi veya ArUco tespiti
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                _, max_val, _, max_loc = cv2.minMaxLoc(gray)
                detected = bool(max_val > 240)
                return CameraFrameMsg(
                    timestamp_ms=ts,
                    frame_id=self._frame_id,
                    width=w,
                    height=h,
                    target_detected=detected,
                    target_pixel_u=float(max_loc[0]) if detected else w / 2.0,
                    target_pixel_v=float(max_loc[1]) if detected else h / 2.0,
                    target_confidence=0.90 if detected else 0.0,
                    thermal_max_temp_c=self._sim_thermal_temp_c,
                    raw_frame=None,  # Bellek şişmemesi için ham matris opsiyonel tutulur
                )

        return CameraFrameMsg(
            timestamp_ms=ts,
            frame_id=self._frame_id,
            width=CAMERA_WIDTH_PX,
            height=CAMERA_HEIGHT_PX,
            target_detected=self._sim_target_detected,
            target_pixel_u=self._sim_pixel_u,
            target_pixel_v=self._sim_pixel_v,
            target_confidence=self._sim_confidence,
            thermal_max_temp_c=self._sim_thermal_temp_c,
            raw_frame=None,
        )


class FakeCameraPublisher(CameraPublisher):
    """Gerçek donanım olmadan test için doğrudan simülasyon modunda başlayan kamera."""

    def __init__(self, bus: PubSubBus, rate_hz: float = PASSIVE_STANDBY_HZ) -> None:
        super().__init__(bus=bus, rate_hz=rate_hz, simulation_mode=True)
