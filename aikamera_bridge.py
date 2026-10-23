"""
GÖKAY İHA TAKIMI - AI Kamera İstasyonu Entegrasyon Köprüsü (Kök İleri Yönlendirici)
===================================================================================
Bu dosya geriye dönük uyumluluk amacıyla kök dizinde tutulmaktadır.
Gerçek kaynak kod ve sürücü uygulaması 'drivers/aikamera_bridge.py' konumundadır.
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from drivers.aikamera_bridge import *
