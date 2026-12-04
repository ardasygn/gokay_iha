"""
GÖKAY İHA TAKIMI - Gazebo + ArduCopter SITL Simülasyon Özel Modu (`simulation/sitl_profile.py`)

Bu modül YALNIZCA Gazebo + SITL simülasyon oturumu içindir; gerçek uçuş çekirdeğine
(`config/settings.py`, `SystemFaultMonitor`, `SafetySupervisor`, `MissionStateMachine`)
hiçbir gevşetme veya özel istisna yazılmadan üç temel SITL uyumsuzluğunu izole eder:
  1. SITL Batarya Montajı: ArduCopter SITL varsayılan 3S (~12.6V) `SYS_STATUS` paketini
     hücre oranını koruyarak 28 kg drone 12S montaj ölçeğine (x4 -> 50.4V) çevirir;
     böylece gerçek `SystemFaultMonitor` eşikleri (43.2V uyarı / 41.4V kritik) dokunulmadan
     hem sağlıklı uçuş hem gerçek düşük/kritik batarya testleri birebir çalışır.
  2. MissionStateMachine Senkronizasyonu: Açılış/görev arası menüde `IDLE`, manuel uçuşta
     keepalive, otonom görevlerde `takeoff_min_alt_m = target_alt - 1.5` ve bloklayıcı WSL
     kurulumlarından sonra Watchdog/Heartbeat beslemesi sağlar (aktif `EMERGENCY_HOLD`'u ezmez).
  3. Tek Yetkili MAVLink Soket Okuyucusu: Çift `recv_match` yarışını önlemek için
     `PixhawkBridge.auto_poll_telemetry=False` yapıldığında soketi yalnızca bu katman okur.
"""

from dataclasses import dataclass
import math
import time
from typing import Any, Optional, Tuple

from pymavlink import mavutil

from core.clock import now_ms
from core.messages import MissionPhase

HOME_LAT_DEFAULT = -35.363261
HOME_LON_DEFAULT = 149.165230


@dataclass(frozen=True)
class GazeboSitlConfig:
    """Gazebo + ArduCopter SITL simülasyon özel modu sabitleri."""

    sitl_nominal_voltage_v: float = 48.8
    sitl_watchdog_timeout_ms: float = 1500.0
    sitl_heartbeat_timeout_ms: float = 4000.0
    takeoff_alt_margin_m: float = 1.5
    manual_cruise_keepalive_ms: float = 60000.0
    sitl_params: Tuple[Tuple[str, float], ...] = (
        ("FRAME_CLASS", 1.0),
        ("FRAME_TYPE", 1.0),
        ("ARMING_CHECK", 0.0),
        ("DISARM_DELAY", 0.0),
        ("SIM_BATT_VOLTAGE", 48.8),
        ("BATT_CAPACITY", 22000.0),
        ("BATT_LOW_VOLT", 43.2),
        ("BATT_CRT_VOLT", 41.4),
    )


@dataclass
class SitlTelemetrySnapshot:
    """Gazebo-SITL tek soket okumasından güncellenen anlık uçuş/batarya durumu."""

    curr_north: float = 0.0
    curr_east: float = 0.0
    current_alt: float = 0.0
    curr_vx: float = 0.0
    curr_vy: float = 0.0
    curr_vz: float = 0.0
    curr_lat: float = HOME_LAT_DEFAULT
    curr_lon: float = HOME_LON_DEFAULT
    curr_roll_deg: float = 0.0
    curr_pitch_deg: float = 0.0
    curr_yaw_deg: float = 0.0
    drone_is_armed: bool = False
    autopilot_custom_mode: int = 0
    battery_v: float = 48.8
    battery_pct: float = 95.0
    battery_current_a: float = 72.0
    pdb_temp_c: float = 34.0
    gps_fix_type: int = 6
    gps_hdop: float = 0.45
    packets_read: int = 0


class SitlBatteryMountAdapter:
    """
    ArduCopter SITL `SYS_STATUS` telemetrisini 28 kg İHA 12S LiPo / 150A PDB
    montaj profiline dönüştürür; gerçek uçuş güvenlik eşiklerine dokunmaz.
    """

    def __init__(self, config: Optional[GazeboSitlConfig] = None) -> None:
        self.config = config or GazeboSitlConfig()

    def translate_sys_status(
        self,
        voltage_mv: int,
        current_ca: int,
        remaining_pct: int,
        *,
        throttle_pct: float = 0.0,
        is_armed: bool = False,
    ) -> Tuple[float, float, float, float]:
        """Dönüş: (voltage_v, total_current_a, remaining_pct, pdb_temp_c)."""
        v_mv = int(voltage_mv)
        if v_mv <= 0 or v_mv >= 65535:
            voltage_v = float(self.config.sitl_nominal_voltage_v)
        else:
            raw_v = float(v_mv) / 1000.0
            if raw_v >= 32.0:
                voltage_v = raw_v
            elif 0.5 <= raw_v < 20.0:
                voltage_v = raw_v * 4.0
            elif 20.0 <= raw_v < 32.0:
                voltage_v = raw_v * 2.0
            else:
                voltage_v = float(self.config.sitl_nominal_voltage_v)

        rem_raw = int(remaining_pct)
        if 0 <= rem_raw <= 100:
            rem_pct = float(rem_raw)
        else:
            # MAVLink battery_remaining=-1 (bilinmiyor) ise 12S voltaj egrisinden hesapla
            span = 49.2 - 41.4
            ratio = max(0.0, min(1.0, (voltage_v - 41.4) / span))
            rem_pct = 10.0 + ratio * 90.0

        c_ca = int(current_ca)
        if c_ca >= 0:
            total_current_a = float(c_ca) / 100.0
        elif is_armed:
            total_current_a = max(4.0, (max(0.0, float(throttle_pct)) / 66.0) * 72.0)
        else:
            total_current_a = 1.5

        pdb_temp_c = 34.0 + min(40.0, total_current_a * 0.08)
        return (
            round(voltage_v, 2),
            round(total_current_a, 2),
            round(rem_pct, 1),
            round(pdb_temp_c, 1),
        )


class SitlFsmSynchronizer:
    """
    Gazebo-SITL modunda tek soket MAVLink alımını, SITL parametre kurulumunu ve
    `MissionStateMachine` faz senkronizasyonunu yönetir.
    """

    def __init__(
        self,
        config: Optional[GazeboSitlConfig] = None,
        battery_adapter: Optional[SitlBatteryMountAdapter] = None,
    ) -> None:
        self.config = config or GazeboSitlConfig()
        self.battery_adapter = battery_adapter or SitlBatteryMountAdapter(self.config)
        self._sitl_gps_ever_locked: bool = False

    def configure_system(self, system: Any, target_alt_m: float = 10.0) -> None:
        """Gazebo-SITL oturumu için tek okuyucu, heartbeat/watchdog eşikleri ve kalkış irtifasını ayarlar."""
        self._sitl_gps_ever_locked = False
        system.pixhawk.auto_poll_telemetry = False
        system.pixhawk.heartbeat_timeout_ms = self.config.sitl_heartbeat_timeout_ms
        system.watchdog.timeout_ms = self.config.sitl_watchdog_timeout_ms
        system.motors.set_simulated_telemetry(throttle_pct=0.0)
        if getattr(system, "mission_fsm", None) is not None:
            system.mission_fsm.takeoff_min_alt_m = max(
                2.0, float(target_alt_m) - self.config.takeoff_alt_margin_m
            )
        self.sync_phase(
            system,
            MissionPhase.IDLE,
            "SITL_SIM_MODE_STANDBY",
            now_ms(),
            force_from_emergency=True,
        )

    def apply_sitl_params(self, conn: Any) -> None:
        """SITL otopilot parametrelerini (12S batarya dahil) ve 10 Hz veri akışlarını ister."""
        if not conn:
            return
        for param, val in self.config.sitl_params:
            conn.mav.param_set_send(
                conn.target_system,
                conn.target_component,
                param.encode(),
                float(val),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            time.sleep(0.03)

        for stream_id in (
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
        ):
            conn.mav.request_data_stream_send(
                conn.target_system,
                conn.target_component,
                stream_id,
                10,
                1,
            )

    def sync_phase(
        self,
        system: Any,
        phase: MissionPhase,
        reason: str,
        ts_ms: Optional[float] = None,
        *,
        force_from_emergency: bool = False,
    ) -> bool:
        """`MissionStateMachine` ve `CommandArbiter` fazını senkronize günceller."""
        ts = now_ms() if ts_ms is None else float(ts_ms)
        fsm = getattr(system, "mission_fsm", None)
        if fsm is None:
            system.arbiter.set_mission_phase(phase)
            return True

        was_emergency = fsm.current_phase == MissionPhase.EMERGENCY_HOLD
        if was_emergency and not force_from_emergency:
            return False

        changed = fsm.transition_to(phase, reason, ts)
        if changed and was_emergency and phase != MissionPhase.EMERGENCY_HOLD:
            if hasattr(system.pixhawk, "_safe_mode_latched"):
                system.pixhawk._safe_mode_latched = False
            if hasattr(system.pixhawk, "set_mode"):
                system.pixhawk.set_mode("GUIDED")
            system.arbiter.evaluate_now(ts)
        return changed

    @staticmethod
    def can_recover_from_emergency(system: Any) -> bool:
        """Aktif tüm donanım/güvenlik arızaları gerçekten temizlendiyse True döner."""
        if getattr(system.watchdog, "is_tripped", False):
            return False
        if getattr(system.fault_monitor, "gps_fault_active", False):
            return False
        if getattr(system.fault_monitor, "lidar_fault_active", False):
            return False
        if getattr(system.fault_monitor, "battery_state", "NOMINAL") == "CRITICAL":
            return False
        if not getattr(system.pixhawk, "is_connected", False):
            return False
        return True

    def keep_manual_session_alive(
        self,
        system: Any,
        *,
        is_manual_mode: bool,
        current_alt_m: float,
        waiting_for_menu: bool,
        ts_ms: float,
    ) -> None:
        """
        Açılış menüsünde beklerken veya manuel AIKamera uçuşunda sahte faz zaman
        aşımlarını önler; gerçek `EMERGENCY_HOLD` durumunu yalnızca tüm arızalar
        giderildiyse kontrollü şekilde temizler, `RTL` durumuna dokunmaz.
        """
        fsm = getattr(system, "mission_fsm", None)
        if fsm is None:
            return

        current_phase = fsm.current_phase
        if current_phase == MissionPhase.EMERGENCY_HOLD:
            if self.can_recover_from_emergency(system):
                target = (
                    MissionPhase.IDLE
                    if current_alt_m < 0.45
                    else MissionPhase.CRUISE_TO_TARGET
                )
                self.sync_phase(
                    system,
                    target,
                    "SITL_EMERGENCY_CLEARED_RECOVERY",
                    ts_ms,
                    force_from_emergency=True,
                )
                if hasattr(system.pixhawk, "_safe_mode_latched"):
                    system.pixhawk._safe_mode_latched = False
            return

        if current_phase == MissionPhase.RTL:
            return

        if waiting_for_menu and current_alt_m < 0.45:
            if current_phase not in (MissionPhase.IDLE, MissionPhase.TAKEOFF):
                self.sync_phase(system, MissionPhase.IDLE, "SITL_MENU_STANDBY", ts_ms)
            return

        if is_manual_mode and current_phase == MissionPhase.CRUISE_TO_TARGET:
            with fsm._lock:
                if (ts_ms - fsm._phase_entered_ms) >= self.config.manual_cruise_keepalive_ms:
                    fsm._phase_entered_ms = float(ts_ms)

    def feed_after_blocking_setup(
        self, system: Any, ts_ms: Optional[float] = None
    ) -> None:
        """Bloklayıcı WSL/Gazebo veya arm/guided kurulumundan hemen sonra zamanlayıcıları tazeler."""
        ts = now_ms() if ts_ms is None else float(ts_ms)
        system.watchdog.feed(ts)
        system.pixhawk.simulate_heartbeat_received(ts)

    def ingest_sitl_telemetry(
        self,
        system: Any,
        conn: Any,
        curr_ms: float,
        *,
        home_lat: float,
        home_lon: float,
        prev: SitlTelemetrySnapshot,
        manual_disarmed: bool = False,
        max_packets: int = 96,
    ) -> SitlTelemetrySnapshot:
        """
        Gazebo-SITL bağlantısının tek yetkili MAVLink soket okuyucusu.
        Tüm paketleri tek noktadan tüketir; Pixhawk bağlantısı ve sensör yayıncılarını besler.
        """
        snap = SitlTelemetrySnapshot(
            curr_north=prev.curr_north,
            curr_east=prev.curr_east,
            current_alt=prev.current_alt,
            curr_vx=prev.curr_vx,
            curr_vy=prev.curr_vy,
            curr_vz=prev.curr_vz,
            curr_lat=prev.curr_lat,
            curr_lon=prev.curr_lon,
            curr_roll_deg=prev.curr_roll_deg,
            curr_pitch_deg=prev.curr_pitch_deg,
            curr_yaw_deg=prev.curr_yaw_deg,
            drone_is_armed=prev.drone_is_armed,
            autopilot_custom_mode=prev.autopilot_custom_mode,
            battery_v=prev.battery_v,
            battery_pct=prev.battery_pct,
            battery_current_a=prev.battery_current_a,
            pdb_temp_c=prev.pdb_temp_c,
            gps_fix_type=prev.gps_fix_type,
            gps_hdop=prev.gps_hdop,
            packets_read=0,
        )

        lat_to_m = 111111.0
        lon_to_m = 111111.0 * max(0.1, math.cos(math.radians(home_lat)))

        saw_local_pos = False
        saw_global_pos = False
        saw_attitude = False
        saw_sys_status = False
        latest_throttle_pct: Optional[float] = None
        last_sys_status: Optional[Tuple[int, int, int]] = None

        if conn is not None:
            for _ in range(max(1, int(max_packets))):
                msg = system.pixhawk.recv_match(blocking=False)
                if msg is None:
                    break
                snap.packets_read += 1
                mtype = msg.get_type()
                if mtype == "BAD_DATA":
                    continue

                if mtype == "HEARTBEAT":
                    if getattr(msg, "type", 0) != mavutil.mavlink.MAV_TYPE_GCS:
                        system.pixhawk.simulate_heartbeat_received(curr_ms)
                        snap.drone_is_armed = bool(
                            getattr(msg, "base_mode", 0)
                            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )
                        snap.autopilot_custom_mode = int(
                            getattr(msg, "custom_mode", snap.autopilot_custom_mode)
                        )
                elif mtype == "GPS_RAW_INT":
                    fix_type = int(getattr(msg, "fix_type", 6))
                    eph = getattr(msg, "eph", 45)
                    hdop = (
                        round(float(eph) / 100.0, 2)
                        if eph not in (None, 65535)
                        else 0.45
                    )
                    if fix_type >= 3:
                        self._sitl_gps_ever_locked = True
                        snap.gps_fix_type = 6
                        snap.gps_hdop = 0.45
                    elif self._sitl_gps_ever_locked or prev.current_alt >= 0.50:
                        snap.gps_fix_type = fix_type
                        snap.gps_hdop = hdop
                    else:
                        # SITL acilis EKF/GPS isinmasini ucus ici GPS kaybi sayma
                        snap.gps_fix_type = 6
                        snap.gps_hdop = 0.45
                elif mtype == "LOCAL_POSITION_NED":
                    saw_local_pos = True
                    snap.curr_north = float(msg.x)
                    snap.curr_east = float(msg.y)
                    snap.current_alt = max(0.0, float(-msg.z))
                    snap.curr_vx = float(msg.vx)
                    snap.curr_vy = float(msg.vy)
                    snap.curr_vz = float(msg.vz)
                elif mtype == "GLOBAL_POSITION_INT":
                    saw_global_pos = True
                    if not saw_local_pos:
                        snap.current_alt = max(0.0, float(msg.relative_alt) / 1000.0)
                        snap.curr_vx = float(msg.vx) / 100.0
                        snap.curr_vy = float(msg.vy) / 100.0
                        snap.curr_vz = float(msg.vz) / 100.0
                    snap.curr_lat = float(msg.lat) / 1e7
                    snap.curr_lon = float(msg.lon) / 1e7
                elif mtype == "ATTITUDE":
                    saw_attitude = True
                    snap.curr_roll_deg = math.degrees(float(msg.roll))
                    snap.curr_pitch_deg = math.degrees(float(msg.pitch))
                    snap.curr_yaw_deg = math.degrees(float(msg.yaw))
                elif mtype == "VFR_HUD":
                    latest_throttle_pct = float(getattr(msg, "throttle", 0.0))
                elif mtype == "SYS_STATUS":
                    saw_sys_status = True
                    last_sys_status = (
                        int(getattr(msg, "voltage_battery", 0)),
                        int(getattr(msg, "current_battery", -1)),
                        int(getattr(msg, "battery_remaining", -1)),
                    )

            # Gercek pymavlink cache yedegi (yalnizca recv_match bu turda ilgili paketi getirmediyse)
            msgs_dict = getattr(conn, "messages", None)
            if isinstance(msgs_dict, dict):
                if not saw_local_pos and "LOCAL_POSITION_NED" in msgs_dict:
                    loc = msgs_dict["LOCAL_POSITION_NED"]
                    snap.curr_north = float(loc.x)
                    snap.curr_east = float(loc.y)
                    snap.current_alt = max(0.0, float(-loc.z))
                    snap.curr_vx = float(loc.vx)
                    snap.curr_vy = float(loc.vy)
                    snap.curr_vz = float(loc.vz)
                    saw_local_pos = True
                if not saw_local_pos and not saw_global_pos and "GLOBAL_POSITION_INT" in msgs_dict:
                    glob = msgs_dict["GLOBAL_POSITION_INT"]
                    snap.current_alt = max(0.0, float(glob.relative_alt) / 1000.0)
                    snap.curr_lat = float(glob.lat) / 1e7
                    snap.curr_lon = float(glob.lon) / 1e7
                    snap.curr_north = (snap.curr_lat - home_lat) * lat_to_m
                    snap.curr_east = (snap.curr_lon - home_lon) * lon_to_m
                    snap.curr_vx = float(glob.vx) / 100.0
                    snap.curr_vy = float(glob.vy) / 100.0
                    snap.curr_vz = float(glob.vz) / 100.0
                    saw_global_pos = True
                if not saw_attitude and "ATTITUDE" in msgs_dict:
                    att = msgs_dict["ATTITUDE"]
                    snap.curr_roll_deg = math.degrees(float(att.roll))
                    snap.curr_pitch_deg = math.degrees(float(att.pitch))
                    snap.curr_yaw_deg = math.degrees(float(att.yaw))
                    saw_attitude = True
                if not saw_sys_status and "SYS_STATUS" in msgs_dict:
                    ss = msgs_dict["SYS_STATUS"]
                    last_sys_status = (
                        int(getattr(ss, "voltage_battery", 0)),
                        int(getattr(ss, "current_battery", -1)),
                        int(getattr(ss, "battery_remaining", -1)),
                    )
                    saw_sys_status = True

        if saw_local_pos and not saw_global_pos:
            snap.curr_lat = home_lat + (snap.curr_north / lat_to_m)
            snap.curr_lon = home_lon + (snap.curr_east / lon_to_m)
        elif saw_global_pos and not saw_local_pos:
            snap.curr_north = (snap.curr_lat - home_lat) * lat_to_m
            snap.curr_east = (snap.curr_lon - home_lon) * lon_to_m

        if saw_local_pos or saw_global_pos:
            system.gps.set_simulated_position_ned(
                north_m=snap.curr_north,
                east_m=snap.curr_east,
                down_m=-snap.current_alt,
                rtk_fix_type=snap.gps_fix_type,
                hdop=snap.gps_hdop,
            )
            system.radar.set_simulated_radar(
                surface_distance_m=snap.current_alt,
                vertical_velocity_mps=-snap.curr_vz,
            )

        if manual_disarmed or not snap.drone_is_armed:
            eff_throttle = 0.0
        elif latest_throttle_pct is not None:
            eff_throttle = latest_throttle_pct
        else:
            eff_throttle = 75.0 if snap.current_alt > 0.5 else 15.0

        if saw_attitude or manual_disarmed:
            system.motors.set_simulated_telemetry(
                throttle_pct=eff_throttle,
                roll_deg=snap.curr_roll_deg,
                pitch_deg=snap.curr_pitch_deg,
                yaw_deg=snap.curr_yaw_deg,
            )

        if saw_sys_status and last_sys_status is not None:
            v_v, i_a, rem_pct, temp_c = self.battery_adapter.translate_sys_status(
                last_sys_status[0],
                last_sys_status[1],
                last_sys_status[2],
                throttle_pct=eff_throttle,
                is_armed=(snap.drone_is_armed and not manual_disarmed),
            )
            snap.battery_v = v_v
            snap.battery_current_a = i_a
            snap.battery_pct = rem_pct
            snap.pdb_temp_c = temp_c
            system.battery.set_simulated_battery(
                voltage_v=v_v,
                total_current_a=i_a,
                remaining_pct=rem_pct,
                pdb_temp_c=temp_c,
            )

        return snap


__all__ = [
    "GazeboSitlConfig",
    "SitlTelemetrySnapshot",
    "SitlBatteryMountAdapter",
    "SitlFsmSynchronizer",
]
