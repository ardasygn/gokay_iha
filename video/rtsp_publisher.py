"""
GÖKAY İHA TAKIMI - MediaMTX Canlı RTSP Kamera Yayıncısı
(`drivers/aikamera_bridge.py` ayrıştırması -> `video/rtsp_publisher.py`)
"""

import subprocess
import threading
import time
from typing import Any, List, Optional, Tuple

from config.settings import DEFAULT_WSL_DISTRO
from simulation.camera_renderer import GazeboCameraRenderer, SimGroundVehicle
from vision.yolo_engine import AiKameraVisionEngine, DetectedVehicleTrack

try:
    from simulation.gokay_random_item import TreeObstacle
except ImportError:
    from gokay_random_item import TreeObstacle

try:
    import cv2  # type: ignore
    HAS_CV2 = True
except ImportError:
    cv2 = None  # type: ignore
    HAS_CV2 = False

DEFAULT_MEDIAMTX_RTSP_URL = "rtsp://kamera.ardas.online:8554/live/kamera"


class MediaMtxRtspPublisher:
    """
    Seçilebilir Kamera Kaynağı (Simülasyon Kamerası veya Gerçek USB/CSI Kamera) +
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

        self.renderer = GazeboCameraRenderer(
            vision_engine=vision_engine,
            width=width,
            height=height,
            fps=fps,
        )
        self.sim_vehicles: List[SimGroundVehicle] = self.renderer.sim_vehicles
        self.latest_frame_bgr: Optional[Any] = None

    def start(self) -> bool:
        if not HAS_CV2:
            return False
        if self._running:
            return True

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
        WSL2 üzerindeki FFmpeg aracılığıyla BGR24 kareleri alıp MediaMTX RTSP'ye basar.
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
                ["wsl", "-d", DEFAULT_WSL_DISTRO, "--", "bash", "-c", ffmpeg_cmd],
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
        return self.renderer.render_3d_gazebo_fpv_frame(
            curr_north_m=self.curr_north_m,
            curr_east_m=self.curr_east_m,
            curr_alt_m=self.curr_alt_m,
            roll_deg=self.roll_deg,
            pitch_deg=self.pitch_deg,
            yaw_deg=self.yaw_deg,
            home_ned_m=self.home_ned_m,
            wp_label=self.wp_label,
            dominant_source=self.dominant_source,
            mission_phase=self.mission_phase,
            nearest_tree_label=self.nearest_tree_label,
            trees=self.trees,
            rf_rssi_dbm=self.rf_rssi_dbm,
            active_source_label=self.active_source_label,
            system=self.system,
        )

    def _draw_ai_detections_and_hud(self, img: Any, tracks: List[DetectedVehicleTrack]) -> None:
        self.renderer.draw_ai_detections_and_hud(
            img,
            tracks,
            curr_north_m=self.curr_north_m,
            curr_east_m=self.curr_east_m,
            curr_alt_m=self.curr_alt_m,
            wp_label=self.wp_label,
            dominant_source=self.dominant_source,
            mission_phase=self.mission_phase,
            nearest_tree_label=self.nearest_tree_label,
            rf_rssi_dbm=self.rf_rssi_dbm,
            active_source_label=self.active_source_label,
        )


__all__ = [
    "DEFAULT_MEDIAMTX_RTSP_URL",
    "MediaMtxRtspPublisher",
]
