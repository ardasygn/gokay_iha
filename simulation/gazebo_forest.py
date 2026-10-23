"""
GÖKAY İHA TAKIMI - Geriye Dönük Uyumluluk Sarmalayıcısı (gazebo_forest.py -> gokay_random_item.py)
Tüm rastgele ağaç, insan, hareketli cisim ve hareketli drone üretimi 'gokay_random_item.py'
modülündeki GokayRandomItem sınıfına taşınmıştır.
"""

import sys
from pathlib import Path

_ROOT_DIR = str(Path(__file__).resolve().parent.parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

try:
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
    )
except ImportError:
    from gokay_random_item import (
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
    )

__all__ = [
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
]
