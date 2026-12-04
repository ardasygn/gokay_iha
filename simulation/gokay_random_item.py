"""
GÖKAY İHA TAKIMI - Gazebo Harmonic Birleşik Orman & Canlı Şehir Öğe Üreticisi (gokay_random_item.py)
Model Adı: 'gokay_random_item' (eski gazebo_forest modülü bu dosyada birleştirilmiştir)

Tüm şehir ve orman öğelerini (Ağaçlar, İnsanlar, Hareketli Cisimler ve Hareketli Dronelar)
hedef noktaları (waypoint) ve kalkış alanı (HOME) etrafında güvenli tampon bölge bırakarak üretir,
'gokay_random_item' modeli altında toplar ve WSL2 gz.transport13 üzerinden 30 Hz animasyonla yürütür.
"""

import json
import math
import os
import random
import subprocess
import time
from dataclasses import asdict, dataclass
from typing import Any, Dict, List, Optional, Tuple


@dataclass
class GokayRandomItem:
    """
    Canlı şehir haritasındaki tek bir 3B varlığın (Ağaç, İnsan, Hareketli Cisim veya Hareketli Drone)
    konum, boyut, hız ve yörünge bilgisi.
    """
    name: str
    north_m: float                      # ArduPilot NED Kuzey (Gazebo +Y)
    east_m: float                       # ArduPilot NED Doğu  (Gazebo +X)
    canopy_radius_m: float              # Etkili çarpışma/gövde yarıçapı (m)
    height_m: float                     # Cisim boyu / dikey kalınlığı (m)
    on_route: bool = False              # Görev rotası üstüne mi yerleştirildi?
    category: str = "TREE"              # "TREE" | "HUMAN" | "MOVING_OBJECT" | "MOVING_DRONE"
    base_alt_m: float = 0.0             # Yerden taban yüksekliği (m) - Dronelar için 7.0..12.5m
    is_dynamic: bool = False            # Hareketli mi?
    speed_mps: float = 0.0              # Hareket hızı (m/s)
    heading_deg: float = 0.0            # Hareket yönü (derece, 0=Kuzey, 90=Doğu)
    patrol_mode: str = "STATIC"         # "STATIC" | "LINEAR" | "ORBIT" | "FIG8"
    origin_north_m: float = 0.0         # Devriye merkez Kuzey (m)
    origin_east_m: float = 0.0          # Devriye merkez Doğu (m)
    origin_alt_m: float = 0.0           # Devriye merkez İrtifa (m)
    patrol_radius_m: float = 6.0        # Devriye yarıçapı / menzili (m)
    phase_rad: float = 0.0              # Yörünge faz açısı (radyan)
    tag_text: str = ""                  # AIKamera kutusunda görünecek plaka/kimlik etiketi
    color_bgr: Tuple[int, int, int] = (35, 130, 45)

    @property
    def item_type_tr(self) -> str:
        if self.category == "HUMAN":
            return "İNSAN (Yaya)"
        if self.category == "MOVING_OBJECT":
            return "HAREKETLİ CİSİM"
        if self.category == "MOVING_DRONE":
            return "HAREKETLİ DRONE"
        return "AĞAÇ (Rota)" if self.on_route else "AĞAÇ (Çevre)"

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["color_bgr"] = list(self.color_bgr)
        return d

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "GokayRandomItem":
        d_copy = dict(d)
        if "color_bgr" in d_copy and isinstance(d_copy["color_bgr"], list):
            d_copy["color_bgr"] = tuple(d_copy["color_bgr"])
        return cls(**d_copy)


# Geriye dönük tip uyumluluğu
TreeObstacle = GokayRandomItem


def generate_random_items(
    waypoints: List[Tuple[float, float, float]],
    num_route_trees: int = 2,
    num_random_trees: int = 3,
    num_humans: int = 4,
    num_moving_objects: int = 4,
    num_moving_drones: int = 3,
    home_safe_radius_m: float = 8.0,
    wp_safe_radius_m: float = 7.5,
    min_spacing_m: float = 3.6,
    home_ned_m: Tuple[float, float] = (0.0, 0.0),
) -> List[GokayRandomItem]:
    """
    Canlı bir şehir ve orman ortamı oluşturacak şekilde:
      - Rastgele 3B Ağaçlar (TREE)
      - Rastgele Yürüyen İnsanlar (HUMAN)
      - Rastgele Hareketli Cisimler / Otonom Araçlar (MOVING_OBJECT)
      - Rastgele Havada Uçan Dronelar (MOVING_DRONE)
    üretir. Tüm statik engellerin ve dinamik devriye yörüngelerinin hedef
    noktalarından (waypoint) ve HOME noktasından >= 6.2 m yüzey açıklığı bırakmasını garantiler.
    """
    items: List[GokayRandomItem] = []
    home_n, home_e = float(home_ned_m[0]), float(home_ned_m[1])

    def _keepout_zones(canopy_r: float = 0.0) -> List[Tuple[float, float, float]]:
        zones: List[Tuple[float, float, float]] = [
            (home_n, home_e, max(float(home_safe_radius_m), 6.2 + float(canopy_r)))
        ]
        wp_eff = max(float(wp_safe_radius_m), 6.2 + float(canopy_r))
        for wp in waypoints:
            zones.append((float(wp[0]), float(wp[1]), wp_eff))
        return zones

    def _is_point_clear(n: float, e: float, zones: List[Tuple[float, float, float]]) -> bool:
        for zn, ze, zr in zones:
            if math.hypot(n - zn, e - ze) < zr:
                return False
        return True

    def _is_valid_pos(
        n: float,
        e: float,
        min_dist: float = min_spacing_m,
        canopy_r: float = 0.0,
    ) -> bool:
        if not _is_point_clear(n, e, _keepout_zones(canopy_r)):
            return False
        for it in items:
            if math.hypot(n - it.north_m, e - it.east_m) < min_dist:
                return False
        return True

    def _is_patrol_path_clear(
        orig_n: float,
        orig_e: float,
        patrol_mode: str,
        patrol_r: float,
        canopy_r: float,
    ) -> bool:
        zones = _keepout_zones(canopy_r)
        if not _is_point_clear(orig_n, orig_e, zones):
            return False
        if patrol_mode == "ORBIT":
            for k in range(24):
                ph = (2.0 * math.pi * k) / 24.0
                if not _is_point_clear(orig_n + patrol_r * math.cos(ph), orig_e + patrol_r * math.sin(ph), zones):
                    return False
        elif patrol_mode == "FIG8":
            for k in range(24):
                ph = (2.0 * math.pi * k) / 24.0
                pn = orig_n + patrol_r * math.sin(ph)
                pe = orig_e + (patrol_r * 0.65) * math.sin(2.0 * ph)
                if not _is_point_clear(pn, pe, zones):
                    return False
        return True

    def _pick_clear_heading(orig_n: float, orig_e: float, canopy_r: float) -> float:
        zones = _keepout_zones(canopy_r)
        for _ in range(16):
            cand_hdg = round(random.uniform(0.0, 360.0), 1)
            rad_h = math.radians(cand_hdg)
            step_n = orig_n + 2.5 * math.cos(rad_h)
            step_e = orig_e + 2.5 * math.sin(rad_h)
            if _is_point_clear(step_n, step_e, zones):
                return cand_hdg
        return round(random.uniform(0.0, 360.0), 1)

    # 1. RASTGELE AĞAÇLAR (Rota Üstü + Çevre)
    pts = [(home_n, home_e)] + [(w[0], w[1]) for w in waypoints]
    tree_idx = 1
    for i in range(min(num_route_trees, max(0, len(pts) - 1))):
        p1_n, p1_e = pts[i]
        p2_n, p2_e = pts[i + 1]
        seg_len = math.hypot(p2_n - p1_n, p2_e - p1_e)
        if seg_len < 15.5:
            continue
        for _ in range(20):
            ratio = random.uniform(0.42, 0.58)
            lateral = random.uniform(-0.6, 0.6)
            dir_n = (p2_n - p1_n) / seg_len
            dir_e = (p2_e - p1_e) / seg_len
            perp_n = -dir_e
            perp_e = dir_n
            cand_n = round(p1_n + ratio * (p2_n - p1_n) + lateral * perp_n, 2)
            cand_e = round(p1_e + ratio * (p2_e - p1_e) + lateral * perp_e, 2)
            canopy_r = round(random.uniform(1.1, 1.4), 2)
            if _is_valid_pos(cand_n, cand_e, canopy_r=canopy_r):
                items.append(
                    GokayRandomItem(
                        name=f"Agac_{tree_idx}",
                        north_m=cand_n,
                        east_m=cand_e,
                        canopy_radius_m=canopy_r,
                        height_m=round(random.uniform(13.0, 15.5), 1),
                        on_route=True,
                        category="TREE",
                        base_alt_m=0.0,
                        is_dynamic=False,
                        origin_north_m=cand_n,
                        origin_east_m=cand_e,
                        tag_text=f"AGAC-{tree_idx:02d}",
                        color_bgr=(25, 115, 175),
                    )
                )
                tree_idx += 1
                break

    attempts = 0
    target_trees = tree_idx - 1 + num_random_trees
    while (tree_idx - 1) < target_trees and attempts < 160:
        attempts += 1
        angle = random.uniform(0.0, 2.0 * math.pi)
        dist = random.uniform(8.5, 29.0)
        cand_n = round(home_n + dist * math.cos(angle), 2)
        cand_e = round(home_e + dist * math.sin(angle), 2)
        canopy_r = round(random.uniform(1.1, 1.5), 2)
        if _is_valid_pos(cand_n, cand_e, canopy_r=canopy_r):
            items.append(
                GokayRandomItem(
                    name=f"Agac_{tree_idx}",
                    north_m=cand_n,
                    east_m=cand_e,
                    canopy_radius_m=canopy_r,
                    height_m=round(random.uniform(12.0, 15.5), 1),
                    on_route=False,
                    category="TREE",
                    base_alt_m=0.0,
                    is_dynamic=False,
                    origin_north_m=cand_n,
                    origin_east_m=cand_e,
                    tag_text=f"AGAC-{tree_idx:02d}",
                    color_bgr=(35, 135, 45),
                )
            )
            tree_idx += 1

    # 2. RASTGELE İNSANLAR (HUMAN - Şehir Yayaları)
    human_colors = [
        (210, 120, 40),
        (50, 180, 230),
        (70, 70, 210),
        (180, 90, 160),
    ]
    for h_idx in range(1, num_humans + 1):
        for _ in range(140):
            angle = random.uniform(0.0, 2.0 * math.pi)
            dist = random.uniform(8.5, 29.0)
            cand_n = round(home_n + dist * math.cos(angle), 2)
            cand_e = round(home_e + dist * math.sin(angle), 2)
            canopy_r = 0.55
            if _is_valid_pos(cand_n, cand_e, min_dist=2.8, canopy_r=canopy_r):
                hdg = _pick_clear_heading(cand_n, cand_e, canopy_r)
                spd = round(random.uniform(0.95, 1.45), 2)
                items.append(
                    GokayRandomItem(
                        name=f"Insan_{h_idx}",
                        north_m=cand_n,
                        east_m=cand_e,
                        canopy_radius_m=canopy_r,
                        height_m=1.78,
                        on_route=False,
                        category="HUMAN",
                        base_alt_m=0.0,
                        is_dynamic=True,
                        speed_mps=spd,
                        heading_deg=hdg,
                        patrol_mode="LINEAR",
                        origin_north_m=cand_n,
                        origin_east_m=cand_e,
                        patrol_radius_m=round(random.uniform(4.0, 7.5), 1),
                        phase_rad=random.uniform(0.0, 2.0 * math.pi),
                        tag_text=f"YAYA-INSAN-{h_idx:02d}",
                        color_bgr=human_colors[(h_idx - 1) % len(human_colors)],
                    )
                )
                break

    # 3. RASTGELE HAREKETLİ CİSİMLER (MOVING_OBJECT)
    obj_plates = ["06 GKY 2026", "34 TEK 1923", "16 IHA 028", "06 KRG 404"]
    obj_colors = [
        (40, 140, 255),
        (210, 95, 50),
        (60, 185, 75),
        (190, 190, 50),
    ]
    for o_idx in range(1, num_moving_objects + 1):
        patrol_mode = "ORBIT" if (o_idx % 2 == 0) else "LINEAR"
        canopy_r = 1.25
        for _ in range(140):
            angle = random.uniform(0.0, 2.0 * math.pi)
            dist = random.uniform(8.5, 29.0)
            cand_n = round(home_n + dist * math.cos(angle), 2)
            cand_e = round(home_e + dist * math.sin(angle), 2)
            if not _is_valid_pos(cand_n, cand_e, min_dist=3.2, canopy_r=canopy_r):
                continue
            chosen_rad: Optional[float] = None
            if patrol_mode == "ORBIT":
                base_r = round(random.uniform(4.0, 7.5), 1)
                for cand_r in (base_r, 4.5, 3.5, 3.0):
                    if _is_patrol_path_clear(cand_n, cand_e, patrol_mode, cand_r, canopy_r):
                        chosen_rad = cand_r
                        break
            else:
                chosen_rad = round(random.uniform(4.5, 7.5), 1)
            if chosen_rad is None:
                continue
            hdg = _pick_clear_heading(cand_n, cand_e, canopy_r)
            spd = round(random.uniform(1.6, 2.8), 2)
            items.append(
                GokayRandomItem(
                    name=f"Cisim_{o_idx}",
                    north_m=cand_n,
                    east_m=cand_e,
                    canopy_radius_m=canopy_r,
                    height_m=round(random.uniform(2.0, 3.2), 2),
                    on_route=(o_idx == 1),
                    category="MOVING_OBJECT",
                    base_alt_m=0.0,
                    is_dynamic=True,
                    speed_mps=spd,
                    heading_deg=hdg,
                    patrol_mode=patrol_mode,
                    origin_north_m=cand_n,
                    origin_east_m=cand_e,
                    patrol_radius_m=chosen_rad,
                    phase_rad=random.uniform(0.0, 2.0 * math.pi),
                    tag_text=obj_plates[(o_idx - 1) % len(obj_plates)],
                    color_bgr=obj_colors[(o_idx - 1) % len(obj_colors)],
                )
            )
            break

    # 4. RASTGELE HAREKETLİ DRONELAR (MOVING_DRONE)
    drone_tags = ["HAVA-IHA-01", "KARGO-DRONE-02", "DEVRİYE-IHA-03", "TRAFIK-DRONE-04"]
    for d_idx in range(1, num_moving_drones + 1):
        patrol_mode = "FIG8" if (d_idx % 2 == 1) else "ORBIT"
        canopy_r = 1.15
        for _ in range(140):
            angle = random.uniform(0.0, 2.0 * math.pi)
            dist = random.uniform(8.5, 29.0)
            cand_n = round(home_n + dist * math.cos(angle), 2)
            cand_e = round(home_e + dist * math.sin(angle), 2)
            if not _is_valid_pos(cand_n, cand_e, min_dist=3.5, canopy_r=canopy_r):
                continue
            chosen_rad: Optional[float] = None
            base_r = round(random.uniform(4.0, 7.5), 1)
            for cand_r in (base_r, 4.5, 3.5, 3.0):
                if _is_patrol_path_clear(cand_n, cand_e, patrol_mode, cand_r, canopy_r):
                    chosen_rad = cand_r
                    break
            if chosen_rad is None:
                continue
            alt_m = round(random.uniform(7.5, 12.0), 1)
            spd = round(random.uniform(2.0, 3.4), 2)
            items.append(
                GokayRandomItem(
                    name=f"Drone_{d_idx}",
                    north_m=cand_n,
                    east_m=cand_e,
                    canopy_radius_m=canopy_r,
                    height_m=0.85,
                    on_route=(d_idx == 1),
                    category="MOVING_DRONE",
                    base_alt_m=alt_m,
                    is_dynamic=True,
                    speed_mps=spd,
                    heading_deg=round(random.uniform(0.0, 360.0), 1),
                    patrol_mode=patrol_mode,
                    origin_north_m=cand_n,
                    origin_east_m=cand_e,
                    origin_alt_m=alt_m,
                    patrol_radius_m=chosen_rad,
                    phase_rad=random.uniform(0.0, 2.0 * math.pi),
                    tag_text=drone_tags[(d_idx - 1) % len(drone_tags)],
                    color_bgr=(0, 65, 255),
                )
            )
            break

    return items


generate_random_trees = generate_random_items


_WSL_DISTRO = os.environ.get("GOKAY_WSL_DISTRO", "Ubuntu-22.04")


def _get_wsl_tmp_dirs() -> List[str]:
    """WSL veya yerel Linux tmp dizinlerini dinamik olarak bulur."""
    dirs: List[str] = []
    if os.name != "nt" and os.path.isdir("/tmp"):
        dirs.append("/tmp")
    for prefix in (r"\\wsl.localhost", r"\\wsl$"):
        cand = os.path.join(prefix, _WSL_DISTRO, "tmp")
        if cand not in dirs:
            dirs.append(cand)
    return dirs


_WSL_LIVE_JSON_PATHS = [
    os.path.join(d, "gokay_city_live.json") for d in _get_wsl_tmp_dirs()
]


def read_wsl_live_items_snapshot(max_age_sec: float = 2.0) -> Optional[Dict[str, Any]]:
    """
    WSL2 /tmp/gokay_city_live.json dosyasından 30 Hz animatörün anlık konum
    sözlüğünü okur. Windows 9P dosya sistemi gecikmesinden gerçek zamanlı kontrol
    döngüsünü korumak için arka plan okuyucu thread tarafından çağrılması önerilir.
    """
    for live_path in _WSL_LIVE_JSON_PATHS:
        if os.path.exists(live_path):
            try:
                mtime = os.path.getmtime(live_path)
                if (time.time() - mtime) < max_age_sec:
                    with open(live_path, "r", encoding="utf-8") as f:
                        data = json.load(f)
                    if isinstance(data, dict) and data:
                        return data
            except Exception:
                pass
    return None


def _resolve_keepout(
    cur_n: float,
    cur_e: float,
    next_n: float,
    next_e: float,
    hdg: float,
    spd: float,
    dt_sec: float,
    canopy_r: float,
    zones: List[Tuple[float, float, float]],
    is_linear: bool,
) -> Tuple[float, float, float]:
    """Dinamik öğenin HOME veya hedef waypoint tampon bölgesine girmesini önler."""
    bounced = False
    for zn, ze, zr in zones:
        eff_r = max(float(zr), 6.0 + float(canopy_r))
        dn = next_n - zn
        de = next_e - ze
        if math.hypot(dn, de) < eff_r:
            if is_linear and not bounced:
                bounced = True
                away = math.degrees(math.atan2(cur_e - ze, cur_n - zn)) % 360.0
                hdg = (away + 25.0) % 360.0
                hdg_rad = math.radians(hdg)
                next_n = cur_n + math.cos(hdg_rad) * spd * dt_sec
                next_e = cur_e + math.sin(hdg_rad) * spd * dt_sec
            break

    # Birden fazla yakın bölge olması durumuna karşı iki geçişte radyüs dışına güvenli projeksiyon uygula
    for _ in range(2):
        adjusted = False
        for zn, ze, zr in zones:
            eff_r = max(float(zr), 6.0 + float(canopy_r))
            dn = next_n - zn
            de = next_e - ze
            d = math.hypot(dn, de)
            if d < eff_r:
                if d < 1e-4:
                    ang = math.radians(hdg)
                    dn, de = math.cos(ang), math.sin(ang)
                    d = 1.0
                scale = (eff_r + 0.05) / d
                next_n = zn + dn * scale
                next_e = ze + de * scale
                adjusted = True
        if not adjusted:
            break
    return next_n, next_e, hdg


def step_dynamic_items(
    items: List[GokayRandomItem],
    dt_sec: float,
    home_ned_m: Tuple[float, float] = (0.0, 0.0),
    home_keepout_m: float = 7.0,
    *,
    waypoints: Optional[List[Tuple[float, ...]]] = None,
    wp_keepout_m: float = 7.0,
    live_coords: Optional[Dict[str, Any]] = None,
    allow_disk_sync: bool = True,
) -> None:
    """
    Canlı şehirdeki tüm hareketli öğeleri (İnsanlar, Hareketli Cisimler ve Havada Uçan Dronelar)
    dt_sec zaman adımı kadar akıcı (kesintisiz) kinematik modelle ilerletir.
    HOME ve tüm hedef waypoint noktaları için >= 6.0m yüzey koruma bölgesi uygular.
    `live_coords` verilirse disk/9P G/Ç yapmadan doğrudan bellekten senkronize olur;
    `allow_disk_sync=False` iken disk okuması yapmaz (sıfır I/O bloklaması).
    """
    # 1. Bellek içi anlık koordinatlar varsa sıfır G/Ç ile uygula
    data = live_coords if isinstance(live_coords, dict) and live_coords else (
        read_wsl_live_items_snapshot() if allow_disk_sync else None
    )
    if data:
        for it in items:
            if it.name in data:
                vals = data[it.name]
                it.north_m = vals[0]
                it.east_m = vals[1]
                it.base_alt_m = vals[2]
                it.heading_deg = vals[3]
        return

    # 2. Yerel kinematik hesaplama (Animatör kapalıysa veya birim testlerde)
    if dt_sec <= 0.0 or dt_sec > 0.5:
        dt_sec = 0.033

    home_n, home_e = float(home_ned_m[0]), float(home_ned_m[1])
    keepout_zones: List[Tuple[float, float, float]] = [(home_n, home_e, float(home_keepout_m))]
    for w in (waypoints or []):
        if len(w) >= 2:
            keepout_zones.append((float(w[0]), float(w[1]), float(wp_keepout_m)))

    for it in items:
        if not it.is_dynamic or it.speed_mps <= 0.01:
            continue

        prev_n, prev_e = it.north_m, it.east_m

        if it.patrol_mode == "ORBIT":
            omega = it.speed_mps / max(2.5, it.patrol_radius_m)
            it.phase_rad = (it.phase_rad + omega * dt_sec) % (2.0 * math.pi)
            cand_n = it.origin_north_m + it.patrol_radius_m * math.cos(it.phase_rad)
            cand_e = it.origin_east_m + it.patrol_radius_m * math.sin(it.phase_rad)
            cand_n, cand_e, _ = _resolve_keepout(
                prev_n, prev_e, cand_n, cand_e, it.heading_deg, it.speed_mps, dt_sec,
                it.canopy_radius_m, keepout_zones, False,
            )
            it.north_m = round(cand_n, 3)
            it.east_m = round(cand_e, 3)
            it.heading_deg = round((math.degrees(it.phase_rad) + 90.0) % 360.0, 1)

        elif it.patrol_mode == "FIG8":
            omega = it.speed_mps / max(3.0, it.patrol_radius_m)
            it.phase_rad = (it.phase_rad + omega * dt_sec) % (2.0 * math.pi)
            cand_n = it.origin_north_m + it.patrol_radius_m * math.sin(it.phase_rad)
            cand_e = it.origin_east_m + (it.patrol_radius_m * 0.65) * math.sin(2.0 * it.phase_rad)
            cand_n, cand_e, _ = _resolve_keepout(
                prev_n, prev_e, cand_n, cand_e, it.heading_deg, it.speed_mps, dt_sec,
                it.canopy_radius_m, keepout_zones, False,
            )
            it.north_m = round(cand_n, 3)
            it.east_m = round(cand_e, 3)
            dn = it.north_m - prev_n
            de = it.east_m - prev_e
            if abs(dn) + abs(de) > 1e-4:
                it.heading_deg = round(math.degrees(math.atan2(de, dn)) % 360.0, 1)

        else:  # "LINEAR"
            hdg_rad = math.radians(it.heading_deg)
            next_n = it.north_m + math.cos(hdg_rad) * it.speed_mps * dt_sec
            next_e = it.east_m + math.sin(hdg_rad) * it.speed_mps * dt_sec

            if math.hypot(next_n - it.origin_north_m, next_e - it.origin_east_m) > it.patrol_radius_m:
                back_hdg = math.degrees(math.atan2(it.origin_east_m - it.east_m, it.origin_north_m - it.north_m)) % 360.0
                it.heading_deg = round((back_hdg + random.uniform(-18.0, 18.0)) % 360.0, 1)
                hdg_rad = math.radians(it.heading_deg)
                next_n = it.north_m + math.cos(hdg_rad) * it.speed_mps * dt_sec
                next_e = it.east_m + math.sin(hdg_rad) * it.speed_mps * dt_sec

            next_n, next_e, new_hdg = _resolve_keepout(
                prev_n, prev_e, next_n, next_e, it.heading_deg, it.speed_mps, dt_sec,
                it.canopy_radius_m, keepout_zones, True,
            )
            it.heading_deg = round(new_hdg, 1)
            it.north_m = round(next_n, 3)
            it.east_m = round(next_e, 3)

        if it.category == "MOVING_DRONE":
            it.base_alt_m = round(it.origin_alt_m + 0.85 * math.sin(it.phase_rad * 1.5), 2)


def _build_single_item_link_xml(it: GokayRandomItem, local_pose: bool = True) -> str:
    """
    Kategoriye göre (TREE, HUMAN, MOVING_OBJECT, MOVING_DRONE) 3B Gazebo SDF link XML bloğu üretir.
    """
    gz_x = 0.0 if local_pose else it.east_m
    gz_y = 0.0 if local_pose else it.north_m
    gz_z = 0.0 if local_pose else it.base_alt_m
    yaw_rad = 0.0 if local_pose else math.radians(90.0 - it.heading_deg)

    dyn_phys = (
        "\n        <gravity>false</gravity>"
        "\n        <kinematic>true</kinematic>"
        "\n        <inertial><mass>5.0</mass>"
        "<inertia><ixx>1.0</ixx><iyy>1.0</iyy><izz>1.0</izz></inertia>"
        "</inertial>"
        if local_pose
        else ""
    )

    if it.category == "HUMAN":
        return f"""
      <link name="link">
        <pose>{gz_x} {gz_y} {gz_z} 0 0 {yaw_rad:.3f}</pose>{dyn_phys}
        <collision name="collision">
          <pose>0 0 0.88 0 0 0</pose>
          <geometry><cylinder><radius>0.32</radius><length>1.76</length></cylinder></geometry>
        </collision>
        <visual name="legs_visual">
          <pose>0 0 0.42 0 0 0</pose>
          <geometry><box><size>0.26 0.36 0.84</size></box></geometry>
          <material><ambient>0.15 0.18 0.28 1</ambient><diffuse>0.18 0.22 0.35 1</diffuse></material>
        </visual>
        <visual name="torso_visual">
          <pose>0 0 1.12 0 0 0</pose>
          <geometry><box><size>0.30 0.46 0.62</size></box></geometry>
          <material><ambient>0.15 0.52 0.85 1</ambient><diffuse>0.18 0.58 0.92 1</diffuse></material>
        </visual>
        <visual name="head_visual">
          <pose>0 0 1.58 0 0 0</pose>
          <geometry><sphere><radius>0.15</radius></sphere></geometry>
          <material><ambient>0.85 0.68 0.55 1</ambient><diffuse>0.92 0.74 0.60 1</diffuse></material>
        </visual>
      </link>"""

    if it.category == "MOVING_OBJECT":
        body_h = round(max(1.2, it.height_m * 0.55), 2)
        cabin_h = round(max(0.7, it.height_m * 0.40), 2)
        return f"""
      <link name="link">
        <pose>{gz_x} {gz_y} {gz_z} 0 0 {yaw_rad:.3f}</pose>{dyn_phys}
        <collision name="collision">
          <pose>0 0 {round(it.height_m / 2.0, 2)} 0 0 0</pose>
          <geometry><box><size>2.10 1.35 {it.height_m}</size></box></geometry>
        </collision>
        <visual name="chassis_visual">
          <pose>0 0 {round(body_h / 2.0, 2)} 0 0 0</pose>
          <geometry><box><size>2.10 1.35 {body_h}</size></box></geometry>
          <material><ambient>0.90 0.52 0.12 1</ambient><diffuse>0.95 0.58 0.15 1</diffuse></material>
        </visual>
        <visual name="cabin_visual">
          <pose>0.15 0 {round(body_h + cabin_h / 2.0, 2)} 0 0 0</pose>
          <geometry><box><size>1.20 1.15 {cabin_h}</size></box></geometry>
          <material><ambient>0.22 0.28 0.35 1</ambient><diffuse>0.28 0.35 0.42 1</diffuse></material>
        </visual>
        <visual name="beacon_visual">
          <pose>0.15 0 {round(body_h + cabin_h + 0.15, 2)} 0 0 0</pose>
          <geometry><cylinder><radius>0.16</radius><length>0.25</length></cylinder></geometry>
          <material><ambient>1.0 0.85 0.0 1</ambient><diffuse>1.0 0.90 0.0 1</diffuse></material>
        </visual>
      </link>"""

    if it.category == "MOVING_DRONE":
        return f"""
      <link name="link">
        <pose>{gz_x} {gz_y} {gz_z} 0 0 {yaw_rad:.3f}</pose>{dyn_phys}
        <collision name="collision">
          <pose>0 0 0 0 0 0</pose>
          <geometry><cylinder><radius>0.95</radius><length>0.65</length></cylinder></geometry>
        </collision>
        <visual name="core_visual">
          <pose>0 0 0 0 0 0</pose>
          <geometry><box><size>0.55 0.40 0.24</size></box></geometry>
          <material><ambient>0.15 0.15 0.18 1</ambient><diffuse>0.22 0.22 0.26 1</diffuse></material>
        </visual>
        <visual name="arm1_visual">
          <pose>0 0 0 0 0 0.785</pose>
          <geometry><box><size>1.45 0.10 0.08</size></box></geometry>
          <material><ambient>0.85 0.15 0.15 1</ambient><diffuse>0.95 0.20 0.20 1</diffuse></material>
        </visual>
        <visual name="arm2_visual">
          <pose>0 0 0 0 0 -0.785</pose>
          <geometry><box><size>1.45 0.10 0.08</size></box></geometry>
          <material><ambient>0.85 0.15 0.15 1</ambient><diffuse>0.95 0.20 0.20 1</diffuse></material>
        </visual>
        <visual name="rotor_glow_visual">
          <pose>0 0 0.14 0 0 0</pose>
          <geometry><cylinder><radius>0.85</radius><length>0.04</length></cylinder></geometry>
          <material><ambient>0.0 0.90 1.0 0.55</ambient><diffuse>0.0 0.95 1.0 0.55</diffuse></material>
        </visual>
      </link>"""

    # TREE
    trunk_h = round(it.height_m * 0.35, 2)
    trunk_z = round(trunk_h / 2.0, 2)
    trunk_r = round(max(0.22, it.canopy_radius_m * 0.25), 2)
    lower_h = round(it.height_m * 0.42, 2)
    lower_z = round(trunk_h + lower_h * 0.40, 2)
    lower_r = round(it.canopy_radius_m, 2)
    upper_h = round(it.height_m * 0.38, 2)
    upper_z = round(trunk_h + lower_h * 0.72 + upper_h * 0.35, 2)
    upper_r = round(it.canopy_radius_m * 0.72, 2)
    col_z = round(it.height_m / 2.0, 2)
    green_r = "0.10" if it.on_route else "0.14"
    green_g = "0.58" if it.on_route else "0.45"
    green_b = "0.15" if it.on_route else "0.12"

    return f"""
    <link name="{it.name}">
      <pose>{gz_x} {gz_y} 0 0 0 0</pose>
      <collision name="collision">
        <pose>0 0 {col_z} 0 0 0</pose>
        <geometry><cylinder><radius>{trunk_r}</radius><length>{it.height_m}</length></cylinder></geometry>
      </collision>
      <visual name="trunk_visual">
        <pose>0 0 {trunk_z} 0 0 0</pose>
        <geometry><cylinder><radius>{trunk_r}</radius><length>{trunk_h}</length></cylinder></geometry>
        <material><ambient>0.38 0.24 0.11 1</ambient><diffuse>0.42 0.26 0.12 1</diffuse></material>
      </visual>
      <visual name="canopy_lower_visual">
        <pose>0 0 {lower_z} 0 0 0</pose>
        <geometry><cone><radius>{lower_r}</radius><length>{lower_h}</length></cone></geometry>
        <material><ambient>{green_r} {green_g} {green_b} 1</ambient><diffuse>{green_r} {green_g} {green_b} 1</diffuse></material>
      </visual>
      <visual name="canopy_upper_visual">
        <pose>0 0 {upper_z} 0 0 0</pose>
        <geometry><cone><radius>{upper_r}</radius><length>{upper_h}</length></cone></geometry>
        <material><ambient>0.16 0.65 0.18 1</ambient><diffuse>0.16 0.65 0.18 1</diffuse></material>
      </visual>
    </link>"""


# Windows tarafında aktif olan WSL2 30 Hz animatör sürecinin Popen tanıtıcısı
_ANIMATOR_PROC: Optional[subprocess.Popen] = None


def build_random_item_sdf_xml(
    items: List[GokayRandomItem],
    model_name: str = "gokay_random_item",
) -> str:
    """
    Gazebo haritası için statik ağaçları tek bir model ('gokay_random_item') altında toplar.
    """
    static_links = []
    for it in items:
        if not it.is_dynamic:
            static_links.append(_build_single_item_link_xml(it, local_pose=False))

    joined_links = "\n".join(static_links)
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{model_name}">
    <static>true</static>
{joined_links}
  </model>
</sdf>
"""


def build_dynamic_item_model_sdf(it: GokayRandomItem) -> str:
    """
    Hareketli bir öğe (İnsan, Cisim veya Drone) için Gazebo'da bağımsız
    ve 30 Hz set_pose_vector ile serbestçe hareket ettirilebilir SDF modeli üretir.
    """
    gz_x = it.east_m
    gz_y = it.north_m
    gz_z = it.base_alt_m
    yaw_rad = math.radians(90.0 - it.heading_deg)
    link_xml = _build_single_item_link_xml(it, local_pose=True)
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{it.name}">
    <static>false</static>
    <pose>{gz_x:.3f} {gz_y:.3f} {gz_z:.3f} 0 0 {yaw_rad:.3f}</pose>
{link_xml}
  </model>
</sdf>"""


build_forest_sdf_xml = build_random_item_sdf_xml


# WSL2 içinde çalışan ve create_multiple ile tüm modelleri tek seferde yükleyen spawner kodu
_WSL_SPAWNER_SCRIPT = """#!/usr/bin/env python3
import json
import sys
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.scene_pb2 import Scene
except ImportError:
    sys.exit(1)

CONFIG_PATH = '/tmp/gokay_city_config.json'
with open(CONFIG_PATH, 'r', encoding='utf-8') as f:
    cfg = json.load(f)

world = cfg.get('world_name', 'iris_runway')
node = Node()

# Sahnedeki gercek model adlarini oku (var olmayan modellere remove gonderip [Err] uretme!)
existing_models = set()
sc_ok, sc_rep = node.request(f'/world/{world}/scene/info', Empty(), Empty, Scene, 2000)
if sc_ok and sc_rep is not None:
    existing_models = {m.name for m in sc_rep.model}

# 1. Yalnizca sahnede gercekten bulunan eski modelleri temizle
to_remove = set(['gokay_random_forest', 'gokay_random_item'])
for it in cfg.get('items', []):
    if it.get('is_dynamic', False):
        to_remove.add(it['name'])
for pfx in ['Insan_', 'Cisim_', 'Drone_']:
    for i in range(1, 15):
        to_remove.add(f"{pfx}{i}")

targets = sorted(existing_models & to_remove) if sc_ok else []
for mname in targets:
    e = Entity()
    e.name = mname
    e.type = Entity.MODEL
    node.request(f'/world/{world}/remove', e, Entity, Boolean, 600)
if targets:
    time.sleep(0.15)

# 2. EntityFactory_V ile statik ağaçları ve dinamik modelleri tek çağrıda oluştur
factories = EntityFactory_V()

trees_sdf = cfg.get('trees_sdf', '')
if trees_sdf:
    f_trees = factories.data.add()
    f_trees.sdf = trees_sdf

for d_sdf in cfg.get('dynamic_sdfs', []):
    f_dyn = factories.data.add()
    f_dyn.sdf = d_sdf

res, rep = node.request(f'/world/{world}/create_multiple', factories, EntityFactory_V, Boolean, 6000)
data_ok = getattr(rep, 'data', False)
print('SPAWN_RESULT:', res, data_ok)
sys.exit(0 if (res and data_ok) else 1)
"""


# WSL2 içinde yerleşik gz.transport13 ile çalışan 30 Hz akıcı animatör kodu
_WSL_ANIMATOR_SCRIPT = """#!/usr/bin/env python3
import json
import math
import os
import signal
import sys
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.scene_pb2 import Scene
except ImportError:
    sys.exit(1)

CONFIG_PATH = '/tmp/gokay_city_config.json'
LIVE_PATH = '/tmp/gokay_city_live.json'
RUNNING = True

def handle_sig(sig, frame):
    global RUNNING
    RUNNING = False

signal.signal(signal.SIGTERM, handle_sig)
signal.signal(signal.SIGINT, handle_sig)

if not os.path.exists(CONFIG_PATH):
    sys.exit(0)

with open(CONFIG_PATH, 'r', encoding='utf-8') as f:
    cfg = json.load(f)

items = cfg.get('items', [])
home_n = float(cfg.get('home_n', 0.0))
home_e = float(cfg.get('home_e', 0.0))
keepout = float(cfg.get('keepout', 7.0))
wp_keepout = float(cfg.get('wp_keepout_m', 7.0))
waypoints = cfg.get('waypoints', [])
world_name = cfg.get('world_name', 'iris_runway')

zones = [(home_n, home_e, keepout)]
for wp in waypoints:
    if isinstance(wp, (list, tuple)) and len(wp) >= 2:
        zones.append((float(wp[0]), float(wp[1]), wp_keepout))

def _resolve_zone_keepout(cur_n, cur_e, next_n, next_e, hdg, spd, dt_step, canopy_r, is_linear):
    bounced = False
    for zn, ze, zr in zones:
        eff_r = max(float(zr), 6.0 + float(canopy_r))
        if math.hypot(next_n - zn, next_e - ze) < eff_r:
            if is_linear and not bounced:
                bounced = True
                away = math.degrees(math.atan2(cur_e - ze, cur_n - zn)) % 360.0
                hdg = (away + 25.0) % 360.0
                hdg_rad = math.radians(hdg)
                next_n = cur_n + math.cos(hdg_rad) * spd * dt_step
                next_e = cur_e + math.sin(hdg_rad) * spd * dt_step
            break
    for _ in range(2):
        adjusted = False
        for zn, ze, zr in zones:
            eff_r = max(float(zr), 6.0 + float(canopy_r))
            dn = next_n - zn
            de = next_e - ze
            d = math.hypot(dn, de)
            if d < eff_r:
                if d < 1e-4:
                    ang = math.radians(hdg)
                    dn, de = math.cos(ang), math.sin(ang)
                    d = 1.0
                scale = (eff_r + 0.05) / d
                next_n = zn + dn * scale
                next_e = ze + de * scale
                adjusted = True
        if not adjusted:
            break
    return next_n, next_e, hdg

node = Node()
srv_name = f'/world/{world_name}/set_pose_vector'
scene_srv = f'/world/{world_name}/scene/info'

dyn_names = {it['name'] for it in items if it.get('is_dynamic', False)}
present_names = set()
wait_deadline = time.time() + 3.0
while RUNNING and dyn_names and time.time() < wait_deadline:
    sc_ok, sc_rep = node.request(scene_srv, Empty(), Empty, Scene, 800)
    if sc_ok and sc_rep is not None:
        present_names = {m.name for m in sc_rep.model} & dyn_names
        if len(present_names) >= len(dyn_names):
            break
    time.sleep(0.1)

target_hz = 30.0
dt = 1.0 / target_hz
consecutive_failures = 0

while RUNNING:
    t0 = time.time()
    
    # Kinematik güncelleme (30 Hz kesintisiz akıcı hareket)
    live_dict = {}
    p_req = Pose_V()
    
    for it in items:
        if not it.get('is_dynamic', False):
            continue
            
        spd = float(it.get('speed_mps', 0.0))
        if spd <= 0.01:
            continue
            
        mode = it.get('patrol_mode', 'LINEAR')
        rad = float(it.get('patrol_radius_m', 6.0))
        ph = float(it.get('phase_rad', 0.0))
        orig_n = float(it.get('origin_north_m', 0.0))
        orig_e = float(it.get('origin_east_m', 0.0))
        cur_n = float(it.get('north_m', orig_n))
        cur_e = float(it.get('east_m', orig_e))
        hdg = float(it.get('heading_deg', 0.0))
        cat = it.get('category', 'HUMAN')
        canopy_r = float(it.get('canopy_radius_m', 0.8))
        alt = float(it.get('base_alt_m', 0.0))
        orig_alt = float(it.get('origin_alt_m', alt))
        
        if mode == 'ORBIT':
            omega = spd / max(2.5, rad)
            ph = (ph + omega * dt) % (2.0 * math.pi)
            cand_n = orig_n + rad * math.cos(ph)
            cand_e = orig_e + rad * math.sin(ph)
            cur_n, cur_e, _ = _resolve_zone_keepout(cur_n, cur_e, cand_n, cand_e, hdg, spd, dt, canopy_r, False)
            hdg = (math.degrees(ph) + 90.0) % 360.0
        elif mode == 'FIG8':
            omega = spd / max(3.0, rad)
            ph = (ph + omega * dt) % (2.0 * math.pi)
            prev_n, prev_e = cur_n, cur_e
            cand_n = orig_n + rad * math.sin(ph)
            cand_e = orig_e + (rad * 0.65) * math.sin(2.0 * ph)
            cur_n, cur_e, _ = _resolve_zone_keepout(prev_n, prev_e, cand_n, cand_e, hdg, spd, dt, canopy_r, False)
            dn, de = cur_n - prev_n, cur_e - prev_e
            if abs(dn) + abs(de) > 1e-4:
                hdg = math.degrees(math.atan2(de, dn)) % 360.0
        else: # LINEAR
            hdg_rad = math.radians(hdg)
            next_n = cur_n + math.cos(hdg_rad) * spd * dt
            next_e = cur_e + math.sin(hdg_rad) * spd * dt
            if math.hypot(next_n - orig_n, next_e - orig_e) > rad:
                hdg = math.degrees(math.atan2(orig_e - cur_e, orig_n - cur_n)) % 360.0
                hdg_rad = math.radians(hdg)
                next_n = cur_n + math.cos(hdg_rad) * spd * dt
                next_e = cur_e + math.sin(hdg_rad) * spd * dt
            cur_n, cur_e, hdg = _resolve_zone_keepout(cur_n, cur_e, next_n, next_e, hdg, spd, dt, canopy_r, True)

        if cat == 'MOVING_DRONE':
            alt = orig_alt + 0.85 * math.sin(ph * 1.5)

        it['north_m'] = cur_n
        it['east_m'] = cur_e
        it['phase_rad'] = ph
        it['heading_deg'] = hdg
        it['base_alt_m'] = alt

        live_dict[it['name']] = [round(cur_n, 3), round(cur_e, 3), round(alt, 3), round(hdg, 1)]

        if present_names and it['name'] not in present_names:
            continue

        # Gazebo pose paketi
        p = p_req.pose.add()
        p.name = it['name']
        p.position.x = cur_e
        p.position.y = cur_n
        p.position.z = alt
        yaw_rad = math.radians(90.0 - hdg)
        p.orientation.z = math.sin(yaw_rad * 0.5)
        p.orientation.w = math.cos(yaw_rad * 0.5)

    if len(p_req.pose) > 0:
        try:
            req_ok, req_rep = node.request(srv_name, p_req, Pose_V, Boolean, 1000)
            if req_ok and getattr(req_rep, 'data', False):
                consecutive_failures = 0
            else:
                consecutive_failures += 1
        except Exception:
            consecutive_failures += 1
        if consecutive_failures >= 15:
            break

    # Windows'un LiDAR ve RTSP kamerasının tam senkron okuması için anlık durum dosyası
    try:
        tmp_live = LIVE_PATH + '.tmp'
        with open(tmp_live, 'w', encoding='utf-8') as f:
            json.dump(live_dict, f)
        os.replace(tmp_live, LIVE_PATH)
    except Exception:
        pass

    elapsed = time.time() - t0
    sleep_s = max(0.002, dt - elapsed)
    time.sleep(sleep_s)
"""


def stop_random_items_animator() -> None:
    """WSL2 içindeki arka plan 30 Hz animatör sürecini durdurur."""
    global _ANIMATOR_PROC
    if _ANIMATOR_PROC is not None:
        try:
            _ANIMATOR_PROC.terminate()
            _ANIMATOR_PROC.wait(timeout=1.0)
        except Exception:
            try:
                _ANIMATOR_PROC.kill()
            except Exception:
                pass
        _ANIMATOR_PROC = None

    try:
        subprocess.run(
            ["wsl", "-d", _WSL_DISTRO, "--", "bash", "-c", "pkill -f gokay_city_animator.py || true"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            timeout=2.0,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
    except Exception:
        pass


def spawn_random_items_in_gazebo(
    items: List[GokayRandomItem],
    world_name: str = "iris_runway",
    model_name: str = "gokay_random_item",
    home_ned_m: Tuple[float, float] = (0.0, 0.0),
    waypoints: Optional[List[Tuple[float, ...]]] = None,
    wp_keepout_m: float = 7.0,
) -> bool:
    """
    WSL2 içindeki Gazebo dünyasında:
      1. Eski 'gokay_random_forest', 'gokay_random_item' ve dinamik modelleri temizler.
      2. Statik ağaçları 'gokay_random_item' altında, dinamik öğeleri (İnsanlar, Cisimler, Dronelar)
         kendi modelleri olarak 'create_multiple' ile Gazebo'ya atomik olarak yükler.
      3. Windows üzerinden WSL2 içinde 30 Hz gz.transport13 animatörünü (Popen) başlatır (akıcı gerçek hareket!).
    """
    global _ANIMATOR_PROC
    stop_random_items_animator()

    trees_sdf = build_random_item_sdf_xml(items, model_name=model_name)
    dynamic_sdfs = [build_dynamic_item_model_sdf(it) for it in items if it.is_dynamic]

    cfg_payload = {
        "world_name": world_name,
        "model_name": model_name,
        "home_n": float(home_ned_m[0]),
        "home_e": float(home_ned_m[1]),
        "keepout": 7.0,
        "wp_keepout_m": float(wp_keepout_m),
        "waypoints": [[float(w[0]), float(w[1])] for w in (waypoints or []) if len(w) >= 2],
        "trees_sdf": trees_sdf,
        "dynamic_sdfs": dynamic_sdfs,
        "items": [it.to_dict() for it in items],
    }
    cfg_json = json.dumps(cfg_payload)

    config_path_wsl = "/tmp/gokay_city_config.json"
    spawner_path_wsl = "/tmp/gokay_city_spawner.py"
    animator_path_wsl = "/tmp/gokay_city_animator.py"

    # WSL tmp dizinine doğrudan Windows dosya paylaşımı üzerinden yaz (WinError 206 komut satırı sınırını engeller)
    wsl_tmp_win = None
    for cand in _get_wsl_tmp_dirs():
        if os.path.exists(cand):
            wsl_tmp_win = cand
            break

    wrote_direct = False
    if wsl_tmp_win is not None:
        try:
            with open(os.path.join(wsl_tmp_win, "gokay_city_config.json"), "w", encoding="utf-8") as f:
                json.dump(cfg_payload, f)
            with open(os.path.join(wsl_tmp_win, "gokay_city_spawner.py"), "w", encoding="utf-8") as f:
                f.write(_WSL_SPAWNER_SCRIPT)
            with open(os.path.join(wsl_tmp_win, "gokay_city_animator.py"), "w", encoding="utf-8") as f:
                f.write(_WSL_ANIMATOR_SCRIPT)
            wrote_direct = True
        except Exception:
            wrote_direct = False

    if not wrote_direct:
        # Yedekleme: stdin üzerinden aktar (Windows CreateProcess komut satırı uzunluk sınırı oluşmaz)
        setup_payload = (
            f"cat << 'EOF' > {config_path_wsl}\n{cfg_json}\nEOF\n"
            f"cat << 'EOF' > {spawner_path_wsl}\n{_WSL_SPAWNER_SCRIPT}\nEOF\n"
            f"cat << 'EOF' > {animator_path_wsl}\n{_WSL_ANIMATOR_SCRIPT}\nEOF\n"
            f"chmod +x {spawner_path_wsl} {animator_path_wsl}\n"
        )
        try:
            subprocess.run(
                ["wsl", "-d", _WSL_DISTRO, "--", "bash"],
                input=setup_payload,
                capture_output=True,
                text=True,
                timeout=10.0,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        except Exception:
            pass

    # WSL içinde spawner'ı çalıştırıp modelleri Gazebo'ya yükle
    spawn_ok = False
    try:
        res = subprocess.run(
            ["wsl", "-d", _WSL_DISTRO, "--", "python3", spawner_path_wsl],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=15.0,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        spawn_ok = (res.returncode == 0 and "SPAWN_RESULT: True True" in (res.stdout or ""))
    except Exception:
        spawn_ok = False

    # 30 Hz Akıcı Animatör sürecini yalnız spawner başarılıysa başlat (eksik modellere hata basma)
    if spawn_ok:
        try:
            _ANIMATOR_PROC = subprocess.Popen(
                ["wsl", "-d", _WSL_DISTRO, "--", "python3", animator_path_wsl],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        except Exception:
            _ANIMATOR_PROC = None
    else:
        _ANIMATOR_PROC = None

    return spawn_ok


spawn_forest_in_gazebo = spawn_random_items_in_gazebo


def compute_nearest_item_lidar_frd(
    curr_north_m: float,
    curr_east_m: float,
    curr_alt_m: float,
    yaw_deg: float,
    items: List[GokayRandomItem],
) -> Tuple[Tuple[float, float, float], Optional[GokayRandomItem], float]:
    """
    Dronun anlık NED konumuna ve Yaw açısına göre şehirdeki en yakın öğenin
    (Ağaç, İnsan, Hareketli Cisim veya Havada Uçan Drone) yüzey mesafesini
    ve Gövde (FRD: İleri_X, Sağ_Y, Aşağı_Z) eksenindeki 3B LiDAR vektörünü hesaplar.
    """
    if not items:
        return (99.0, 0.0, 0.0), None, 99.0

    best_dist = 99.0
    best_vec_frd = (99.0, 0.0, 0.0)
    nearest_item: Optional[GokayRandomItem] = None

    yaw_rad = math.radians(yaw_deg)
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)

    for it in items:
        if it.category == "MOVING_DRONE":
            alt_diff = abs(curr_alt_m - it.base_alt_m)
            if alt_diff > 4.0:
                continue
        else:
            top_alt = it.base_alt_m + it.height_m
            if curr_alt_m > (top_alt + 1.5):
                continue

        dn = it.north_m - curr_north_m
        de = it.east_m - curr_east_m
        center_dist = math.hypot(dn, de)
        surface_dist = max(0.15, center_dist - it.canopy_radius_m)

        if surface_dist < best_dist:
            best_dist = surface_dist
            nearest_item = it
            if center_dist > 1e-4:
                ux_fwd = (dn * cos_y + de * sin_y) / center_dist
                uy_right = (-dn * sin_y + de * cos_y) / center_dist
                if abs(uy_right) < 0.02:
                    uy_right = 0.02 if uy_right >= 0.0 else -0.02
                best_vec_frd = (
                    round(ux_fwd * surface_dist, 4),
                    round(uy_right * surface_dist, 4),
                    0.0,
                )
            else:
                best_vec_frd = (0.15, 0.02, 0.0)

    return best_vec_frd, nearest_item, round(best_dist, 2)


compute_nearest_tree_lidar_frd = compute_nearest_item_lidar_frd
