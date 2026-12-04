"""
GÖKAY İHA TAKIMI - Sürücüler (Drivers) Paketi
============================================
Donanım, sensör, haberleşme ve otopilot sürücülerini tek çatı altında toplar:
  - PixhawkBridge: Pixhawk 6C MAVLink 2.0 otopilot donanım sürücüsü
  - AiKameraIntegrationSuite: AI Kamera, MediaMTX RTSP, RF Spektrum ve MAVLink köprüsü
  - Sensör Sürücüleri: GPS RTK, LiDAR, 24GHz Radar, Kamera, Motor Güç/ESC, Batarya/PDB
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent.parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from drivers.pixhawk_bridge import PixhawkBridge, discover_pixhawk_ports
from drivers.aikamera_bridge import (
    AiKameraIntegrationSuite,
    AiKameraMavlinkUdpBridge,
    MediaMtxRtspPublisher,
    AiKameraRfSpectrumBridge,
    AiKameraSecurityAndCloud,
    AiKameraVisionEngine,
    DetectedVehicleTrack,
    SimGroundVehicle,
    DEFAULT_MEDIAMTX_RTSP_URL,
    MAVLINK_UDP_PORT,
    RF_SPECTRUM_UDP_PORT,
)
from sensors import (
    ISensor,
    CameraPublisher,
    FakeCameraPublisher,
    GpsRtkPublisher,
    FakeGpsRtkPublisher,
    RadarAltimeterPublisher,
    FakeRadarAltimeterPublisher,
    MotorPowerPublisher,
    FakeMotorPowerPublisher,
    LidarPublisher,
    FakeLidarPublisher,
    BatteryPdbPublisher,
    FakeBatteryPdbPublisher,
)

__all__ = [
    # Otopilot & Haberleşme Köprü Sürücüleri
    "PixhawkBridge",
    "discover_pixhawk_ports",
    "AiKameraIntegrationSuite",
    "AiKameraMavlinkUdpBridge",
    "MediaMtxRtspPublisher",
    "AiKameraRfSpectrumBridge",
    "AiKameraSecurityAndCloud",
    "AiKameraVisionEngine",
    "DetectedVehicleTrack",
    "SimGroundVehicle",
    "DEFAULT_MEDIAMTX_RTSP_URL",
    "MAVLINK_UDP_PORT",
    "RF_SPECTRUM_UDP_PORT",
    # Sensör Sürücüleri
    "ISensor",
    "CameraPublisher",
    "FakeCameraPublisher",
    "GpsRtkPublisher",
    "FakeGpsRtkPublisher",
    "RadarAltimeterPublisher",
    "FakeRadarAltimeterPublisher",
    "MotorPowerPublisher",
    "FakeMotorPowerPublisher",
    "LidarPublisher",
    "FakeLidarPublisher",
    "BatteryPdbPublisher",
    "FakeBatteryPdbPublisher",
]
