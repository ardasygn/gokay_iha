"""
GÖKAY İHA TAKIMI - Gazebo Harmonic Şehir & Dinamik Öğe Üretici (Kök İleri Yönlendirici)
========================================================================================
Bu dosya geriye dönük uyumluluk amacıyla kök dizinde tutulmaktadır.
Gerçek kaynak kod 'simulation/gokay_random_item.py' konumundadır.
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from simulation.gokay_random_item import *

if __name__ == "__main__":
    from simulation import gokay_random_item as _mod
    if hasattr(_mod, "main"):
        _mod.main()
