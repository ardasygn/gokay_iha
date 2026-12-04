"""
GÖKAY İHA TAKIMI - 3B Perspektif Gazebo FPV & AI Kamera Sahne Çizicisi (Renderer)
(`drivers/aikamera_bridge.py` ayrıştırması -> `simulation/camera_renderer.py`)
"""

import math
import time
from dataclasses import dataclass
from typing import Any, List, Optional, Tuple

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
    HAS_CV2 = True
except ImportError:
    cv2 = None  # type: ignore
    np = None  # type: ignore
    HAS_CV2 = False

try:
    from simulation.gokay_random_item import TreeObstacle
except ImportError:
    from gokay_random_item import TreeObstacle

from vision.yolo_engine import AiKameraVisionEngine, DetectedVehicleTrack


@dataclass
class SimGroundVehicle:
    """Simülasyon sahnesinde hareket eden ve kamerada tespit edilen plakalı yer aracı / İKA."""

    vehicle_id: int
    label: str
    plate: str
    north_m: float
    east_m: float
    heading_deg: float
    speed_mps: float
    color_bgr: Tuple[int, int, int]


class GazeboCameraRenderer:
    """
    3B NED-piksel perspektif projeksiyonu, şehir/ağaç/araç sahne çizimi ve AI HUD katmanı.
    """

    def __init__(
        self,
        vision_engine: AiKameraVisionEngine,
        width: int = 640,
        height: int = 480,
        fps: int = 20,
    ) -> None:
        self.vision = vision_engine
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.sim_vehicles: List[SimGroundVehicle] = [
            SimGroundVehicle(
                vehicle_id=1,
                label="4x4 IKA (GOKAY)",
                plate="06 GKY 2026",
                north_m=8.0,
                east_m=2.5,
                heading_deg=45.0,
                speed_mps=0.8,
                color_bgr=(40, 140, 255),
            ),
            SimGroundVehicle(
                vehicle_id=2,
                label="HEDEF OTOMOBIL",
                plate="34 TEK 1923",
                north_m=11.5,
                east_m=-2.0,
                heading_deg=130.0,
                speed_mps=1.1,
                color_bgr=(210, 90, 50),
            ),
            SimGroundVehicle(
                vehicle_id=3,
                label="LOJISTIK KAMYON",
                plate="16 IHA 028",
                north_m=14.0,
                east_m=4.0,
                heading_deg=260.0,
                speed_mps=0.6,
                color_bgr=(60, 180, 75),
            ),
        ]

    def render_3d_gazebo_fpv_frame(
        self,
        *,
        curr_north_m: float,
        curr_east_m: float,
        curr_alt_m: float,
        roll_deg: float,
        pitch_deg: float,
        yaw_deg: float,
        home_ned_m: Tuple[float, float],
        wp_label: str,
        dominant_source: str,
        mission_phase: str,
        nearest_tree_label: str,
        trees: List[TreeObstacle],
        rf_rssi_dbm: float,
        active_source_label: str,
        system: Optional[Any] = None,
    ) -> Any:
        """
        Gazebo dünyasındaki dronun anlık konumu, yönelimi ve sahadaki nesneleri birleştirerek
        3B FPV + AI Kamera Plaka/Mesafe Ölçer karesi üretir.
        """
        if not HAS_CV2:
            return None

        w, h = self.width, self.height
        img = np.zeros((h, w, 3), dtype=np.uint8)

        pitch_px = int(pitch_deg * 5.0)
        horizon_y = max(60, min(h - 60, int(h * 0.42) + pitch_px))

        img[:horizon_y, :] = (185, 135, 75)
        img[horizon_y:, :] = (48, 92, 42)

        cam_pitch_rad = math.radians(-22.0 + pitch_deg)
        yaw_rad = math.radians(yaw_deg)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        fx = 420.0
        fy = 420.0
        cx = w / 2.0
        cy = h / 2.0
        eff_alt = max(2.5, curr_alt_m)

        def project_ned_to_pixel(north_m: float, east_m: float, up_m: float = 0.0) -> Optional[Tuple[int, int, float]]:
            dn = north_m - curr_north_m
            de = east_m - curr_east_m
            dz_up = up_m - eff_alt

            fwd = dn * cos_y + de * sin_y
            right = -dn * sin_y + de * cos_y
            cam_z = fwd * math.cos(cam_pitch_rad) - dz_up * math.sin(cam_pitch_rad)
            cam_y_up = fwd * math.sin(cam_pitch_rad) + dz_up * math.cos(cam_pitch_rad)

            if cam_z <= 1.2:
                return None

            u = int(cx + (right / cam_z) * fx)
            v = int(cy - (cam_y_up / cam_z) * fy)
            dist_3d = math.sqrt(dn * dn + de * de + dz_up * dz_up)
            return u, v, dist_3d

        home_n, home_e = home_ned_m
        home_proj = project_ned_to_pixel(home_n, home_e, 0.0)
        if home_proj is not None:
            hu, hv, hdist = home_proj
            if 0 <= hu < w and horizon_y <= hv < h:
                rad_px = max(8, min(90, int(350.0 / max(2.0, hdist))))
                cv2.circle(img, (hu, hv), rad_px, (0, 215, 255), 2)
                cv2.putText(
                    img, f"HOME ({hdist:.1f}m)", (hu - 40, hv - rad_px - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 235, 255), 1, cv2.LINE_AA
                )

        detected_tracks: List[DetectedVehicleTrack] = []
        best_target_uv: Optional[Tuple[int, int, float]] = None

        item_render_list = []
        for idx_it, it in enumerate(trees):
            z_ref = getattr(it, "base_alt_m", 0.0)
            proj_base = project_ned_to_pixel(it.north_m, it.east_m, z_ref)
            if proj_base is not None:
                item_render_list.append((proj_base[2], idx_it, it, proj_base))
        item_render_list.sort(key=lambda x: x[0], reverse=True)

        for dist_3d, idx_it, it, (tu, tv, _) in item_render_list:
            if dist_3d > 68.0 or tu < -100 or tu > w + 100:
                continue
            scale = fx / max(2.0, dist_3d)
            cat = getattr(it, "category", "TREE")
            tag_txt = getattr(it, "tag_text", it.name)

            if cat == "HUMAN":
                person_h = max(18, min(140, int(1.78 * scale * 0.85)))
                person_w = max(10, int(person_h * 0.42))
                head_r = max(4, int(person_h * 0.16))
                col_bgr = getattr(it, "color_bgr", (210, 120, 40))

                cv2.rectangle(img, (tu - person_w // 3, tv - person_h // 2), (tu + person_w // 3, tv), (45, 50, 70), -1)
                cv2.rectangle(img, (tu - person_w // 2, tv - int(person_h * 0.82)), (tu + person_w // 2, tv - person_h // 2), col_bgr, -1)
                cv2.circle(img, (tu, tv - int(person_h * 0.90)), head_r, (150, 190, 235), -1)

                bx, by = tu - person_w // 2 - 4, tv - person_h - 4
                bw, bh = person_w + 8, person_h + 8
                if 10 <= tu < w - 10 and 15 <= tv < h - 10 and dist_3d < 48.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=100 + idx_it,
                            vehicle_type="YAYA INSAN",
                            bbox=(bx, by, bw, bh),
                            confidence=0.92,
                            distance_m=round(dist_3d, 1),
                            plate_text=tag_txt,
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )
            elif cat == "MOVING_OBJECT":
                bw = max(32, min(155, int(1050.0 / max(3.2, dist_3d))))
                bh = max(22, int(bw * 0.62))
                bx, by = tu - bw // 2, tv - bh
                col_bgr = getattr(it, "color_bgr", (40, 140, 255))

                cv2.rectangle(img, (bx, by), (bx + bw, by + bh), col_bgr, -1)
                cv2.rectangle(img, (bx + 4, by + 3), (bx + bw - 4, by + bh // 2), (215, 215, 215), -1)
                cv2.circle(img, (tu, max(5, by - 4)), max(3, bw // 12), (0, 230, 255), -1)

                if 15 <= tu < w - 15 and 20 <= tv < h - 10 and dist_3d < 55.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=200 + idx_it,
                            vehicle_type="HAREKETLI CISIM",
                            bbox=(bx, by, bw, bh),
                            confidence=0.95,
                            distance_m=round(dist_3d, 1),
                            plate_text=tag_txt,
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )
                    if best_target_uv is None or dist_3d < best_target_uv[2]:
                        best_target_uv = (tu, tv, dist_3d)
            elif cat == "MOVING_DRONE":
                arm_span = max(22, min(130, int(1.6 * scale)))
                core_r = max(5, arm_span // 5)
                rotor_r = max(6, arm_span // 3)

                cv2.line(img, (tu - arm_span // 2, tv - arm_span // 5), (tu + arm_span // 2, tv + arm_span // 5), (50, 50, 230), 2)
                cv2.line(img, (tu - arm_span // 2, tv + arm_span // 5), (tu + arm_span // 2, tv - arm_span // 5), (50, 50, 230), 2)
                cv2.ellipse(img, (tu - arm_span // 2, tv), (rotor_r, max(3, rotor_r // 2)), 0, 0, 360, (255, 235, 0), 1)
                cv2.ellipse(img, (tu + arm_span // 2, tv), (rotor_r, max(3, rotor_r // 2)), 0, 0, 360, (255, 235, 0), 1)
                cv2.circle(img, (tu, tv), core_r, (35, 35, 45), -1)
                cv2.circle(img, (tu, tv), max(2, core_r // 2), (0, 255, 0), -1)

                bx = tu - arm_span // 2 - rotor_r
                by = tv - arm_span // 3 - 6
                bw = arm_span + 2 * rotor_r
                bh = max(20, (arm_span * 2) // 3 + 12)
                if 10 <= tu < w - 10 and 15 <= tv < h - 10 and dist_3d < 58.0:
                    detected_tracks.append(
                        DetectedVehicleTrack(
                            track_id=300 + idx_it,
                            vehicle_type="HAREKETLI DRONE",
                            bbox=(bx, by, bw, bh),
                            confidence=0.96,
                            distance_m=round(dist_3d, 1),
                            plate_text=f"{tag_txt} ({it.base_alt_m:.0f}m)",
                            plate_confirmed=True,
                            last_seen_sec=time.time(),
                        )
                    )
            else:
                trunk_w = max(3, int(it.canopy_radius_m * 0.45 * scale))
                canopy_r = max(8, int(it.canopy_radius_m * scale))
                tree_h_px = max(16, int(it.height_m * scale * 0.65))

                cv2.rectangle(img, (tu - trunk_w // 2, tv - tree_h_px // 2), (tu + trunk_w // 2, tv), (30, 65, 115), -1)
                canopy_center = (tu, tv - int(tree_h_px * 0.65))
                color_leaf = (35, 130, 45) if not it.on_route else (25, 110, 175)
                cv2.circle(img, canopy_center, canopy_r, color_leaf, -1)
                cv2.circle(img, canopy_center, canopy_r, (20, 220, 20) if dist_3d > 8.0 else (0, 0, 255), 2)

                if dist_3d < 22.0 and 0 <= tu < w and 0 <= canopy_center[1] < h:
                    cv2.putText(
                        img,
                        f"{it.name} [{dist_3d:.1f}m]",
                        (tu - canopy_r, max(20, canopy_center[1] - canopy_r - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.42,
                        (120, 255, 120) if dist_3d > 7.5 else (60, 60, 255),
                        1,
                        cv2.LINE_AA,
                    )

        dt = 1.0 / float(self.fps)
        for veh in self.sim_vehicles:
            veh.north_m += math.cos(math.radians(veh.heading_deg)) * veh.speed_mps * dt
            veh.east_m += math.sin(math.radians(veh.heading_deg)) * veh.speed_mps * dt
            if math.hypot(veh.north_m - home_n, veh.east_m - home_e) > 22.0:
                veh.heading_deg = (veh.heading_deg + 145.0) % 360.0

            vproj = project_ned_to_pixel(veh.north_m, veh.east_m, 0.5)
            if vproj is None:
                continue
            vu, vv, vdist = vproj
            if not (20 <= vu < w - 20 and horizon_y - 10 <= vv < h - 15) or vdist > 55.0:
                continue

            bw = max(36, min(160, int(1100.0 / max(3.5, vdist))))
            bh = max(22, int(bw * 0.60))
            bx, by = vu - bw // 2, vv - bh // 2

            cv2.rectangle(img, (bx, by), (bx + bw, by + bh), veh.color_bgr, -1)
            cv2.rectangle(img, (bx + 4, by + 4), (bx + bw - 4, by + bh // 2), (210, 210, 210), -1)

            pw = max(30, int(bw * 0.78))
            ph = max(11, int(bh * 0.30))
            px, py = vu - pw // 2, by + bh - ph - 2
            cv2.rectangle(img, (px, py), (px + pw, py + ph), (245, 245, 245), -1)
            cv2.rectangle(img, (px, py), (px + 6, py + ph), (190, 60, 20), -1)

            validated_plate = self.vision.validate_turkish_plate(veh.plate) or veh.plate
            detected_tracks.append(
                DetectedVehicleTrack(
                    track_id=veh.vehicle_id,
                    vehicle_type=veh.label,
                    bbox=(bx, by, bw, bh),
                    confidence=0.94,
                    distance_m=round(vdist, 1),
                    plate_text=validated_plate,
                    plate_confirmed=True,
                    last_seen_sec=time.time(),
                )
            )
            if best_target_uv is None or vdist < best_target_uv[2]:
                best_target_uv = (vu, vv, vdist)

        if system is not None and hasattr(system, "camera"):
            if best_target_uv is not None and mission_phase == "PRECISION_LANDING":
                system.camera.set_simulated_target(
                    detected=True,
                    pixel_u=float(best_target_uv[0]),
                    pixel_v=float(best_target_uv[1]),
                    confidence=0.94,
                    thermal_max_temp_c=39.2,
                )
            else:
                system.camera.set_simulated_target(detected=False)

        self.draw_ai_detections_and_hud(
            img,
            detected_tracks,
            curr_north_m=curr_north_m,
            curr_east_m=curr_east_m,
            curr_alt_m=curr_alt_m,
            wp_label=wp_label,
            dominant_source=dominant_source,
            mission_phase=mission_phase,
            nearest_tree_label=nearest_tree_label,
            rf_rssi_dbm=rf_rssi_dbm,
            active_source_label=active_source_label,
        )
        return img

    def draw_ai_detections_and_hud(
        self,
        img: Any,
        tracks: List[DetectedVehicleTrack],
        *,
        curr_north_m: float,
        curr_east_m: float,
        curr_alt_m: float,
        wp_label: str,
        dominant_source: str,
        mission_phase: str,
        nearest_tree_label: str,
        rf_rssi_dbm: float,
        active_source_label: str,
    ) -> None:
        """
        DronePage.xaml.cs ve PlakaTespitMotoru.cs görsel arayüz katmanlarını (OSD, AI kutuları, mesafe ölçer) çizer.
        """
        if not HAS_CV2 or img is None:
            return
        w, h = self.width, self.height

        for trk in tracks:
            bx, by, bw, bh = trk.bbox
            color = (0, 255, 120) if trk.plate_confirmed else (0, 215, 255)
            cv2.rectangle(img, (bx, by), (bx + bw, by + bh), color, 2)

            header_txt = f"#{trk.track_id} {trk.vehicle_type} | {trk.plate_text}"
            cv2.rectangle(img, (bx, max(0, by - 20)), (min(w - 2, bx + 215), by), (15, 25, 15), -1)
            cv2.putText(
                img, header_txt, (bx + 4, max(14, by - 5)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, color, 1, cv2.LINE_AA
            )

            if self.vision.enable_distance_meter:
                cx_box = bx + bw // 2
                cy_box = by + bh // 2
                cv2.line(img, (w // 2, h - 30), (cx_box, cy_box), (255, 200, 0), 1, cv2.LINE_AA)
                cv2.putText(
                    img, f"MESAFE: {trk.distance_m:.1f}m", (bx, min(h - 8, by + bh + 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 230, 80), 1, cv2.LINE_AA
                )

        cv2.rectangle(img, (0, 0), (w, 54), (18, 22, 30), -1)
        cv2.putText(
            img,
            f"GOKAY IHA x AIKAMERA LIVE | KAYNAK: {active_source_label}",
            (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (0, 230, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            img,
            f"IRTIFA: {curr_alt_m:05.2f}m | KONUM(N,E): [{curr_north_m:+05.1f},{curr_east_m:+05.1f}]m | HEDEF: {wp_label}",
            (10, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (220, 240, 255),
            1,
            cv2.LINE_AA,
        )

        cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 180), cv2.MARKER_CROSS, 22, 1)

        cv2.rectangle(img, (0, h - 32), (w, h), (18, 22, 30), -1)
        status_color = (80, 255, 120) if "COLLISION" not in dominant_source else (60, 70, 255)
        cv2.putText(
            img,
            f"HAKEM: {dominant_source} | AGAC: {nearest_tree_label} | RF: {rf_rssi_dbm:.0f}dBm | FAZ: {mission_phase}",
            (10, h - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            status_color,
            1,
            cv2.LINE_AA,
        )


__all__ = [
    "SimGroundVehicle",
    "GazeboCameraRenderer",
]
