"""
GÖKAY İHA TAKIMI - Geriye Dönük Uyumluluk Sarmalayıcısı (gazebo_forest.py)
Tüm öğe üretimi 'simulation/gokay_random_item.py' modülündedir.
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from simulation.gazebo_forest import *
