"""
GÖKAY İHA TAKIMI - AI Kamera İstasyonu (apps/aikamera) Modüler Orkestrasyon Köprüsü
Sorumlulukları ayrıştırılmış paketleri (`vision.yolo_engine`, `video.rtsp_publisher`,
`mavlink.gcs_gateway`, `rf.spectrum_telemetry`, `simulation.camera_renderer`) birleştirir.
"""

import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Any, List, Optional, Tuple

_ROOT_PATH = Path(__file__).resolve().parent.parent
if str(_ROOT_PATH) not in sys.path:
    sys.path.insert(0, str(_ROOT_PATH))

try:
    from simulation.gokay_random_item import TreeObstacle
except ImportError:
    from gokay_random_item import TreeObstacle

from mavlink.gcs_gateway import (
    DEFAULT_VDS_DRONE_PORT,
    DEFAULT_VDS_HOST,
    MAVLINK_UDP_PORT,
    AiKameraMavlinkUdpBridge,
    GcsMavlinkGateway,
)
from rf.spectrum_telemetry import (
    RF_SPECTRUM_UDP_PORT,
    AiKameraRfSpectrumBridge,
    RfSpectrumTelemetry,
)
from simulation.camera_renderer import GazeboCameraRenderer, SimGroundVehicle
from video.rtsp_publisher import DEFAULT_MEDIAMTX_RTSP_URL, MediaMtxRtspPublisher
from vision.yolo_engine import (
    AIKAMERA_MODELS_DIR,
    AIKAMERA_REPO_DIR,
    AIKAMERA_UPSCAYL_EXE,
    DEFAULT_LICENSE_KEY,
    GEMINI_API_URL,
    TR_PLATE_REGEX,
    AiKameraSecurityAndCloud,
    AiKameraVisionEngine,
    DetectedVehicleTrack,
    YoloVisionEngine,
    _resolve_aikamera_repo_dir,
)


def _resolve_aikamera_exe_path() -> Optional[str]:
    """Proje klasörü içinde aikamera.exe mevcutsa yolunu döndürür."""
    candidates = [
        _ROOT_PATH / "aikamera" / "aikamera.exe",
        _ROOT_PATH / "apps" / "aikamera" / "aikamera.exe",
        _ROOT_PATH / "aikamera.exe",
        _ROOT_PATH / "apps" / "aikamera" / "0_source" / "aikamera.exe",
    ]
    for cand in candidates:
        if cand.is_file():
            return str(cand)
    for search_dir in (_ROOT_PATH / "apps" / "aikamera", _ROOT_PATH / "aikamera"):
        if search_dir.is_dir():
            for found in search_dir.rglob("aikamera.exe"):
                if found.is_file():
                    return str(found)
    return None


AIKAMERA_EXE_PATH = _resolve_aikamera_exe_path()


def launch_aikamera_exe_if_exists() -> Optional[str]:
    """Klasörde aikamera.exe mevcutsa (ve çalışmıyorsa) başlatır."""
    exe_path = _resolve_aikamera_exe_path()
    if not exe_path or not os.path.isfile(exe_path) or os.name != "nt":
        return None
    try:
        chk = subprocess.run(
            ["tasklist", "/FI", "IMAGENAME eq aikamera.exe", "/NH"],
            capture_output=True, text=True, timeout=3.0,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        if "aikamera.exe" in (chk.stdout or "").lower():
            return exe_path
    except Exception:
        pass
    try:
        subprocess.Popen(
            [exe_path], cwd=os.path.dirname(exe_path),
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        return exe_path
    except Exception:
        return None


class AiKameraIntegrationSuite:
    """MAVLink, RF Spektrum, YOLOv8 Vizyon ve RTSP Video akışlarını tek çatı altında yönetir."""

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
            system=system, vision_engine=self.vision_engine, rtsp_url=rtsp_url, camera_source=camera_source
        )

    def start_all(self, launch_exe: bool = True) -> None:
        if launch_exe:
            launch_aikamera_exe_if_exists()
        self.mavlink_udp.start()
        self.rf_udp.start()
        self.rtsp_publisher.start()

    def stop_all(self) -> None:
        self.rtsp_publisher.stop()
        self.rf_udp.stop()
        self.mavlink_udp.stop()

    def update_live_state(
        self, curr_north_m: float, curr_east_m: float, curr_alt_m: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float, lat_deg: float, lon_deg: float,
        vx_mps: float, vy_mps: float, vz_mps: float, home_ned_m: Tuple[float, float],
        wp_label: str, dominant_source: str, mission_phase: str,
        nearest_tree_label: str, trees: List[TreeObstacle], is_armed: bool = True,
        battery_v: float = 48.8, battery_pct: float = 95.0,
    ) -> None:
        pub = self.rtsp_publisher
        pub.curr_north_m, pub.curr_east_m, pub.curr_alt_m = curr_north_m, curr_east_m, curr_alt_m
        pub.roll_deg, pub.pitch_deg, pub.yaw_deg = roll_deg, pitch_deg, yaw_deg
        pub.home_ned_m, pub.wp_label = home_ned_m, wp_label
        pub.dominant_source, pub.mission_phase = dominant_source, mission_phase
        pub.nearest_tree_label, pub.trees, pub.rf_rssi_dbm = nearest_tree_label, trees, self.rf_udp.last_rssi_dbm

        dist_from_home = math.hypot(curr_north_m - home_ned_m[0], curr_east_m - home_ned_m[1])
        self.rf_udp.drone_distance_m = math.hypot(dist_from_home, curr_alt_m)
        thr_pct = 68.0 if curr_alt_m > 0.4 else 15.0
        self.mavlink_udp.update_telemetry(
            lat_deg=lat_deg, lon_deg=lon_deg, alt_m=curr_alt_m, vx_mps=vx_mps, vy_mps=vy_mps,
            vz_mps=vz_mps, throttle_pct=thr_pct,
            battery_v=battery_v, battery_pct=battery_pct,
            is_armed=is_armed,
            curr_north_m=curr_north_m, curr_east_m=curr_east_m,
            yaw_deg=yaw_deg,
        )


__all__ = [
    "_resolve_aikamera_repo_dir", "_resolve_aikamera_exe_path", "launch_aikamera_exe_if_exists",
    "DEFAULT_MEDIAMTX_RTSP_URL", "AIKAMERA_REPO_DIR", "AIKAMERA_MODELS_DIR", "AIKAMERA_UPSCAYL_EXE",
    "AIKAMERA_EXE_PATH", "GEMINI_API_URL", "DEFAULT_LICENSE_KEY", "MAVLINK_UDP_PORT",
    "RF_SPECTRUM_UDP_PORT", "DEFAULT_VDS_HOST", "DEFAULT_VDS_DRONE_PORT", "TR_PLATE_REGEX",
    "DetectedVehicleTrack", "SimGroundVehicle", "AiKameraSecurityAndCloud", "AiKameraVisionEngine",
    "YoloVisionEngine", "AiKameraMavlinkUdpBridge", "GcsMavlinkGateway", "AiKameraRfSpectrumBridge",
    "RfSpectrumTelemetry", "MediaMtxRtspPublisher", "GazeboCameraRenderer", "AiKameraIntegrationSuite",
]
