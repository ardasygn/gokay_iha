"""
GÖKAY İHA TAKIMI - Otonom Sürüş / Çoklu Rota Takip Algoritması (AutonomousNavSubscriber)
Taban Önceliği: 50.0 (BASE_PRIORITIES["AUTONOMOUS_NAV"])

Drone'un anlık hacimsel merkez koordinatını (bundle.centroid_ned_m) kullanarak
sıralı hedef noktalara (Waypoint List) doğru gövde (FRD) hız ve yaw yönelim komutları üretir.
Rastgele konum üretme (generate_random_mission) ve tüm noktalar bitince kalktığı noktaya
(Home: 0, 0) otonom geri dönüş (RTL) özelliklerini barındırır.
"""

import math
import random
from typing import List, Optional, Tuple

from config.settings import BASE_PRIORITIES, MAX_GPS_HDOP, MIN_GPS_FIX_TYPE, Topics
from core.messages import AlgorithmOutputMsg, SafetyEventMsg, SyncedSensorBundle
from core.pubsub import PubSubBus
from algorithms.base import ISubscriber


class AutonomousNavSubscriber(ISubscriber):
    """
    Here4 RTK GPS (Centroid düzeltmeli) konumuna göre hedefe veya
    rastgele üretilen görev rotasına otonom uçuş algoritması.
    Hedeflere sırayla uçar, tamamlayınca kalktığı noktaya (Home: 0, 0) geri döner.
    """

    def __init__(
        self,
        bus: PubSubBus,
        target_ned_m: Tuple[float, float, float] = (20.0, 0.0, -10.0),
        cruise_alt_agl_m: float = 10.0,
        kp_xy: float = 0.45,
        kp_z: float = 0.60,
        max_xy_speed_mps: float = 3.0,
        max_z_speed_mps: float = 1.2,
        arrival_radius_m: float = 2.0,
        enabled: bool = True,
    ) -> None:
        super().__init__(
            bus=bus,
            source_name="AUTONOMOUS_NAV",
            base_score=BASE_PRIORITIES["AUTONOMOUS_NAV"],
            enabled=enabled,
        )
        self.target_ned_m = target_ned_m
        self.cruise_alt_agl_m = float(cruise_alt_agl_m)
        self.kp_xy = float(kp_xy)
        self.kp_z = float(kp_z)
        self.max_xy_speed_mps = float(max_xy_speed_mps)
        self.max_z_speed_mps = float(max_z_speed_mps)
        self.arrival_radius_m = float(arrival_radius_m)

        # Çoklu rota takibi ve Dinamik Kalkış (Home) Koordinat Belleği
        self._waypoint_list: List[Tuple[float, float, float]] = [target_ned_m]
        self._wp_index: int = 0
        self.all_waypoints_completed: bool = False
        self.home_ned_m: Optional[Tuple[float, float]] = None
        self._home_latched: bool = False
        self._has_rtl_leg: bool = False
        self._nav_escape_dir: float = 0.0

    def latch_home_position(
        self, north_m: float, east_m: float, timestamp_ms: float = 0.0
    ) -> Tuple[float, float]:
        """
        Motorların başlatıldığı (ARM / İlk Gaz) andaki GPS koordinatını kalkış noktası (HOME)
        olarak belleğe kaydeder ve varsa görev sonundaki Eve Dönüş (RTL) hedefini günceller.
        """
        self.home_ned_m = (round(float(north_m), 2), round(float(east_m), 2))
        self._home_latched = True

        # Eğer çoklu görev rotasında RTL (Eve Dönüş) bacağı varsa son hedefi bu koordinata güncelle
        if self._has_rtl_leg and len(self._waypoint_list) >= 2:
            home_down = self._waypoint_list[-1][2]
            self._waypoint_list[-1] = (self.home_ned_m[0], self.home_ned_m[1], home_down)
            if self._wp_index == len(self._waypoint_list) - 1:
                self.target_ned_m = self._waypoint_list[-1]

        self.bus.publish(
            Topics.SAFETY_EVENTS,
            SafetyEventMsg(
                timestamp_ms=timestamp_ms,
                severity="INFO",
                event_code="HOME_GPS_LATCHED",
                description=(
                    f"Motor baslatma ani GPS kalkis koordinati (HOME) bellege alindi: "
                    f"N={self.home_ned_m[0]:+.2f}m, E={self.home_ned_m[1]:+.2f}m"
                ),
            ),
        )
        return self.home_ned_m

    def set_target_waypoint(
        self, north_m: float, east_m: float, cruise_alt_agl_m: float = 10.0
    ) -> None:
        """Tekil hedef koordinat atar."""
        wp = (float(north_m), float(east_m), -float(cruise_alt_agl_m))
        self.target_ned_m = wp
        self.cruise_alt_agl_m = float(cruise_alt_agl_m)
        self._waypoint_list = [wp]
        self._wp_index = 0
        self.all_waypoints_completed = False
        self._has_rtl_leg = False
        self._nav_escape_dir = 0.0

    def set_waypoint_list(
        self, waypoints: List[Tuple[float, float, float]], has_rtl_leg: bool = False
    ) -> None:
        """Sırayla gezilecek hedef koordinat listesini atar."""
        if not waypoints:
            return
        self._waypoint_list = [
            (float(w[0]), float(w[1]), float(w[2])) for w in waypoints
        ]
        self._wp_index = 0
        self.target_ned_m = self._waypoint_list[0]
        self.cruise_alt_agl_m = abs(self.target_ned_m[2])
        self.all_waypoints_completed = False
        self._has_rtl_leg = has_rtl_leg
        self._nav_escape_dir = 0.0

    def generate_random_mission(
        self,
        count: int = 3,
        radius_range_m: Tuple[float, float] = (10.0, 25.0),
        alt_range_m: Tuple[float, float] = (8.0, 12.0),
        home_ned_m: Optional[Tuple[float, float]] = None,
    ) -> List[Tuple[float, float, float]]:
        """
        Motor başlatıldığı andaki kalkış GPS noktası (home_ned_m) etrafında rastgele 'count' adet
        görev koordinatı üretir ve rotanın EN SONUNA bellekteki kalkış noktasını (HOME) ekler.
        """
        if home_ned_m is not None:
            self.latch_home_position(home_ned_m[0], home_ned_m[1])

        base_n, base_e = self.home_ned_m if self.home_ned_m is not None else (0.0, 0.0)

        wps: List[Tuple[float, float, float]] = []
        for i in range(count):
            angle_rad = random.uniform(0.0, 2.0 * math.pi)
            dist_m = random.uniform(radius_range_m[0], radius_range_m[1])
            alt_m = random.uniform(alt_range_m[0], alt_range_m[1])

            north = round(base_n + dist_m * math.cos(angle_rad), 2)
            east = round(base_e + dist_m * math.sin(angle_rad), 2)
            down = -round(alt_m, 2)
            wps.append((north, east, down))

        # Son nokta: Belleğe alınan kalkış GPS koordinatı (Home: base_n, base_e, -alt)
        home_down = wps[0][2] if wps else -10.0
        wps.append((round(base_n, 2), round(base_e, 2), home_down))

        self.set_waypoint_list(wps, has_rtl_leg=True)
        return wps

    def trigger_rtl_to_home(self, timestamp_ms: float = 0.0) -> Tuple[float, float, float]:
        """
        Kullanıcı veya yer kontrol istasyonu (aikamera) tarafından RTL (Eve Dönüş)
        emri verildiğinde aradaki görev noktalarını atlayıp doğrudan bellekteki
        HOME (Kalkış) koordinatını aktif hedef yapar.
        """
        home_n, home_e = self.home_ned_m if self.home_ned_m is not None else (0.0, 0.0)
        rtl_down = -max(5.0, self.cruise_alt_agl_m)
        home_wp = (round(home_n, 2), round(home_e, 2), round(rtl_down, 2))

        if len(self._waypoint_list) >= 1:
            self._waypoint_list[-1] = home_wp
            self._wp_index = len(self._waypoint_list) - 1
        else:
            self._waypoint_list = [home_wp]
            self._wp_index = 0

        self.target_ned_m = home_wp
        self.all_waypoints_completed = False
        self._has_rtl_leg = True
        self._nav_escape_dir = 0.0

        self.bus.publish(
            Topics.SAFETY_EVENTS,
            SafetyEventMsg(
                timestamp_ms=timestamp_ms,
                severity="INFO",
                event_code="RTL_COMMAND_ACTIVATED",
                description=(
                    f"Eve Geri Donus (RTL) komutu alindi! Hedef dogrudan HOME "
                    f"(N={home_wp[0]:+.1f}m, E={home_wp[1]:+.1f}m, Alt={abs(home_wp[2]):.1f}m) olarak guncellendi."
                ),
            ),
        )
        return home_wp

    def replan_from_current_position(
        self,
        curr_north_m: float,
        curr_east_m: float,
        curr_alt_m: float,
        timestamp_ms: float = 0.0,
    ) -> List[Tuple[float, float, float]]:
        """
        Algoritma çalışırken pilot (manuel kontrol) devreye girip dronu farklı bir konuma/irtifaya
        taşıdıktan sonra kontrolü bıraktığında çağrılır.
        Dronun bırakıldığı anlık (curr_north_m, curr_east_m, curr_alt_m) konumundan itibaren
        kalan görev noktaları için YENİ bir otonom rota hesaplar ve en sona yine bellekteki
        ilk kalkış noktasını (HOME) ekler.
        """
        home_n, home_e = self.home_ned_m if self.home_ned_m is not None else (0.0, 0.0)
        cruise_alt = round(max(5.0, min(25.0, float(curr_alt_m))), 2)
        down_m = -cruise_alt

        # Kalan devriye noktası sayısını koru (en az 2 yeni devriye noktası + 1 HOME dönüş bacağı)
        remaining_patrol = max(2, (len(self._waypoint_list) - 1) - self._wp_index)

        new_wps: List[Tuple[float, float, float]] = []
        anchor_n = float(curr_north_m)
        anchor_e = float(curr_east_m)

        for i in range(remaining_patrol):
            angle_rad = random.uniform(0.0, 2.0 * math.pi)
            step_dist = random.uniform(10.0, 18.0)
            # Dronun bırakıldığı konumun etrafında, operasyon yarıçapı (HOME'a 30m) içinde yeni noktalar üret
            cand_n = anchor_n + step_dist * math.cos(angle_rad)
            cand_e = anchor_e + step_dist * math.sin(angle_rad)

            dist_from_home = math.hypot(cand_n - home_n, cand_e - home_e)
            if dist_from_home > 28.0:
                scale = 25.0 / dist_from_home
                cand_n = home_n + (cand_n - home_n) * scale
                cand_e = home_e + (cand_e - home_e) * scale

            wp = (round(cand_n, 2), round(cand_e, 2), down_m)
            new_wps.append(wp)
            anchor_n, anchor_e = wp[0], wp[1]

        # Son bacak her zaman bellekteki ilk kalkış (HOME) koordinatıdır
        new_wps.append((round(home_n, 2), round(home_e, 2), down_m))
        self.set_waypoint_list(new_wps, has_rtl_leg=True)

        self.bus.publish(
            Topics.SAFETY_EVENTS,
            SafetyEventMsg(
                timestamp_ms=timestamp_ms,
                severity="INFO",
                event_code="PILOT_RELEASE_NEW_ROUTE",
                description=(
                    f"Pilot kontrolu birakti (Konum: N={curr_north_m:+.1f}m, E={curr_east_m:+.1f}m, Alt={cruise_alt:.1f}m). "
                    f"Kaldigi yerden {len(new_wps)-1} yeni gorev noktasi + HOME rotasi olusturuldu."
                ),
            ),
        )
        return new_wps

    @property
    def current_waypoint_index(self) -> int:
        return self._wp_index

    @property
    def total_waypoints(self) -> int:
        return len(self._waypoint_list)

    @property
    def is_returning_home(self) -> bool:
        return len(self._waypoint_list) > 1 and self._wp_index == (len(self._waypoint_list) - 1)

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    def compute_output(self, bundle: SyncedSensorBundle) -> Optional[AlgorithmOutputMsg]:
        curr_n, curr_e, _ = bundle.centroid_ned_m

        # Motor başlatıldığı ilk an (throttle >= %10 ve GPS fix sağlıklıysa) koordinatı HOME belleğine al!
        if (
            not self._home_latched
            and bundle.motors.throttle_pct >= 10.0
            and bundle.gps.rtk_fix_type >= MIN_GPS_FIX_TYPE
            and bundle.gps.hdop <= MAX_GPS_HDOP
        ):
            self.latch_home_position(curr_n, curr_e, timestamp_ms=bundle.sync_timestamp_ms)

        target_n, target_e, target_d = self.target_ned_m
        target_alt = abs(target_d)

        err_n = target_n - curr_n
        err_e = target_e - curr_e
        horiz_dist = math.hypot(err_n, err_e)
        alt_err = target_alt - bundle.centroid_altitude_agl_m

        # Hedefe varış kontrolü (Yatayda 2.0m, dikeyde 1.5m)
        if horiz_dist <= self.arrival_radius_m and abs(alt_err) <= 1.5:
            # Bir sonraki noktaya geç
            if self._wp_index < len(self._waypoint_list) - 1:
                reached_wp = self.target_ned_m
                self._wp_index += 1
                self.target_ned_m = self._waypoint_list[self._wp_index]
                self.cruise_alt_agl_m = abs(self.target_ned_m[2])

                is_home_leg = (self._wp_index == len(self._waypoint_list) - 1)
                event_code = "RETURNING_HOME" if is_home_leg else "WAYPOINT_REACHED"
                desc = (
                    f"Noktaya varildi! Bellege kaydedilen kalkis noktasina (HOME: N={self.target_ned_m[0]:+.1f}m, E={self.target_ned_m[1]:+.1f}m) donus basladi."
                    if is_home_leg
                    else f"Hedefe varildi ({reached_wp[0]:.1f}, {reached_wp[1]:.1f}m). Yeni Hedef [{self._wp_index+1}/{len(self._waypoint_list)}]: N={self.target_ned_m[0]:.1f}m, E={self.target_ned_m[1]:.1f}m"
                )
                self.bus.publish(
                    Topics.SAFETY_EVENTS,
                    SafetyEventMsg(
                        timestamp_ms=bundle.sync_timestamp_ms,
                        severity="INFO",
                        event_code=event_code,
                        description=desc,
                    ),
                )
            else:
                # En son bellekteki kalkış noktasına (HOME) varıldı!
                if not self.all_waypoints_completed:
                    self.all_waypoints_completed = True
                    home_str = (
                        f"N={self.home_ned_m[0]:+.1f}m, E={self.home_ned_m[1]:+.1f}m"
                        if self.home_ned_m is not None
                        else f"N={target_n:+.1f}m, E={target_e:+.1f}m"
                    )
                    self.bus.publish(
                        Topics.SAFETY_EVENTS,
                        SafetyEventMsg(
                            timestamp_ms=bundle.sync_timestamp_ms,
                            severity="INFO",
                            event_code="MISSION_COMPLETED_HOME",
                            description=f"Tum rastgele rotalar tamamlandi ve kaydedilen kalkis noktasina (HOME: {home_str}) donuldu! Inis modu baslatilabilir.",
                        ),
                    )

        # NED hata vektörünü drone'un anlık Yaw açısıyla Gövde (FRD) eksenine çevir
        yaw_rad = math.radians(bundle.motors.yaw_deg)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)

        err_forward_x = err_n * cos_y + err_e * sin_y
        err_right_y = -err_n * sin_y + err_e * cos_y

        vx = self._clamp(self.kp_xy * err_forward_x, self.max_xy_speed_mps)
        vy = self._clamp(self.kp_xy * err_right_y, self.max_xy_speed_mps)

        # Ağaç / Engel Yapay Potansiyel Alan Teğetsel Kaçınma (6.0m içindeki engellerin etrafından kavis çiz)
        obs_dist = bundle.obstacle_distance_from_centroid_m
        near_obstacle = False
        if (
            bundle.centroid_altitude_agl_m > 1.0
            and obs_dist < 6.0
            and bundle.obstacle_from_centroid_m is not None
        ):
            ox, oy, _ = bundle.obstacle_from_centroid_m
            if ox > -0.5 and abs(oy) < 3.2 and abs(oy) > 0.001:
                near_obstacle = True
                if self._nav_escape_dir == 0.0:
                    self._nav_escape_dir = -1.0 if oy > 0.0 else 1.0
                escape_dir = self._nav_escape_dir
                repulse_strength = max(0.25, (6.0 - obs_dist) / 6.0)
                if ox > 0.0 and abs(oy) < 2.25:
                    # On koridor kapaliysa kilitli kacis yonunde kararli yanal hiz uret (vy_wp tarafindan iptal edilmesin)
                    min_escape_vy = 1.6 + 1.2 * repulse_strength
                    if escape_dir > 0.0:
                        vy = max(vy + escape_dir * 1.5 * repulse_strength, min_escape_vy)
                    else:
                        vy = min(vy + escape_dir * 1.5 * repulse_strength, -min_escape_vy)
                    vy = self._clamp(vy, self.max_xy_speed_mps)
                    # 5.20m sinirinda +0.5/-0.5 salinimi yapma; 5.0m altinda sert freni CollisionAvoidance ustlenir
                    vx = min(vx, 0.9 if obs_dist > 5.0 else 0.25)
                else:
                    vy = self._clamp(vy + escape_dir * 2.0 * repulse_strength, self.max_xy_speed_mps)
            else:
                self._nav_escape_dir = 0.0
        else:
            self._nav_escape_dir = 0.0

        # İrtifa kontrolü (FRD +Z aşağı yönlüdür: irtifa düşükse vz negatif -> yüksel)
        if bundle.camera.target_detected or (self.all_waypoints_completed and horiz_dist <= 1.0):
            vz = 0.0
        else:
            vz = self._clamp(-self.kp_z * alt_err, self.max_z_speed_mps)

        # Hedefe doğru yaw burun yönelimi (Engel yakınındayken burun döndürmeyi kilitle ki oy işareti ters dönmesin!)
        if horiz_dist > 1.0 and not near_obstacle:
            desired_yaw_deg = math.degrees(math.atan2(err_e, err_n))
            yaw_diff = (desired_yaw_deg - bundle.motors.yaw_deg + 180.0) % 360.0 - 180.0
            yaw_rate_cmd = self._clamp(0.8 * yaw_diff, 35.0)
        else:
            yaw_rate_cmd = 0.0

        return AlgorithmOutputMsg(
            timestamp_ms=bundle.sync_timestamp_ms,
            source_name=self.source_name,
            base_score=self.base_score,
            dynamic_multiplier=1.0,
            braking_damping_factor=1.0,
            vx_mps=round(vx, 4),
            vy_mps=round(vy, 4),
            vz_mps=round(vz, 4),
            yaw_rate_dps=round(yaw_rate_cmd, 2),
            request_ika_release=False,
        )
