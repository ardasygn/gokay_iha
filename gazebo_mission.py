"""
GÖKAY İHA TAKIMI - Gazebo Harmonic + ArduPilot SITL Görev Yürütücüsü (Kök İleri Yönlendirici)
=============================================================================================
Bu dosya geriye dönük uyumluluk ve hızlı çalıştırma amacıyla kök dizinde tutulmaktadır.
Gerçek kaynak kod 'simulation/gazebo_mission.py' konumundadır.
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from simulation.gazebo_mission import *

if __name__ == "__main__":
    import argparse
    from drivers.aikamera_bridge import DEFAULT_MEDIAMTX_RTSP_URL
    from simulation.gazebo_mission import run_live_gazebo_mission

    parser = argparse.ArgumentParser(description="Gökay İHA Gazebo + AIKamera Tam Entegrasyon Uçuş Görevi")
    parser.add_argument(
        "--camera-source",
        type=str,
        default="auto",
        choices=["auto", "gazebo", "webcam"],
        help="Kamera kaynağı: 'auto'/'gazebo' (Simülasyon 3B FPV + AI Kamera) veya 'webcam' (Gerçek USB/CSI Kamera)",
    )
    parser.add_argument(
        "--rtsp-url",
        type=str,
        default=DEFAULT_MEDIAMTX_RTSP_URL,
        help="MediaMTX RTSP Yayın (Publisher) Adresi",
    )
    args = parser.parse_args()

    run_live_gazebo_mission(camera_source=args.camera_source, rtsp_url=args.rtsp_url)
    print("\n[*] Gökay Otonomi Sistemi kapatılıyor. İyi uçuşlar!")
