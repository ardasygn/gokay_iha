"""
GÖKAY İHA TAKIMI - Simülasyon Paketi (simulation)
================================================
Gazebo Harmonic 3B Fizik Simülasyonu ve ArduPilot SITL Modülleri:
  - gazebo_mission: Tam otonom rota, rastgele devriye ve eve dönüş (RTL) yürütücüsü
  - gazebo_multiprocess: 5 süreçli ZeroMQ Gazebo simülasyon orkestratörü
  - gokay_random_item: Birleşik 3B orman (eski gazebo_forest) ve dinamik şehir öğesi üreticisi
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent.parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from simulation.camera_renderer import (
    GazeboCameraRenderer,
    SimGroundVehicle,
)
from simulation.gokay_random_item import (
    GokayRandomItem,
    TreeObstacle,
    generate_random_items,
    generate_random_trees,
    step_dynamic_items,
    build_random_item_sdf_xml,
    build_forest_sdf_xml,
    spawn_random_items_in_gazebo,
    spawn_forest_in_gazebo,
    compute_nearest_item_lidar_frd,
    compute_nearest_tree_lidar_frd,
    stop_random_items_animator,
)

__all__ = [
    "GazeboCameraRenderer",
    "SimGroundVehicle",
    "GokayRandomItem",
    "TreeObstacle",
    "generate_random_items",
    "generate_random_trees",
    "step_dynamic_items",
    "build_random_item_sdf_xml",
    "build_forest_sdf_xml",
    "spawn_random_items_in_gazebo",
    "spawn_forest_in_gazebo",
    "compute_nearest_item_lidar_frd",
    "compute_nearest_tree_lidar_frd",
    "stop_random_items_animator",
]
