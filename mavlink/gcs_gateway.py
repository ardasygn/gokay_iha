"""
GÖKAY İHA TAKIMI - Yer Kontrol İstasyonu (AIKamera) MAVLink 2.0 UDP Ağ Geçidi
(`drivers/aikamera_bridge.py` ayrıştırması -> `mavlink/gcs_gateway.py`)
"""

import math
import os
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Any, List, Optional, Set, Tuple

_ROOT_DIR = str(Path(__file__).resolve().parent.parent)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil
mavutil.set_dialect("ardupilotmega")

from core.clock import now_ms
from core.messages import MissionPhase

MAVLINK_UDP_PORT = 14550
DEFAULT_VDS_HOST = "dronekontrol.ardas.online"
DEFAULT_VDS_DRONE_PORT = 14540


class AiKameraMavlinkUdpBridge:
    """
    DroneControlWindow.xaml.cs sınıfının bağlandığı UDP 14550 MAVLink 2.0 Sunucusu ve Köprüsü.
    - 'aikamera' içindeki Drone Uçuş Kontrol ekranına 127.0.0.1:14550 üzerinden bağlanıldığında:
      * Canlı İrtifa, Hız, Batarya (%), GPS Enlem/Boylam (Google Maps uyumlu) ve ARM durumunu gönderir.
      * 'aikamera' arayüzünden gönderilen WASD / Q-E / Shift-Ctrl / Space (Otomatik İrtifa Sabitleme PD)
        ve ARM / Kalkış / Eve Dön (RTL) / İniş komutlarını doğrudan simülasyondaki drona uygular.
    """

    def __init__(
        self,
        system: Any,
        udp_port: int = MAVLINK_UDP_PORT,
        vds_host: str = DEFAULT_VDS_HOST,
        vds_drone_port: int = DEFAULT_VDS_DRONE_PORT,
    ) -> None:
        self.system = system
        self.udp_port = udp_port
        self.vds_host = vds_host
        self.vds_drone_port = vds_drone_port
        self.vds_endpoint: Optional[Tuple[str, int]] = None
        self.sock: Optional[socket.socket] = None
        self.remote_clients: List[Tuple[str, int]] = []
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Telemetri durumu
        self.lat_deg: float = -35.363261
        self.lon_deg: float = 149.165230
        self.curr_north_m: float = 0.0
        self.curr_east_m: float = 0.0
        self.alt_m: float = 0.0
        self.vx_mps: float = 0.0
        self.vy_mps: float = 0.0
        self.yaw_deg: float = 0.0
        self.groundspeed_mps: float = 0.0
        self.climb_mps: float = 0.0
        self.throttle_pct: int = 0
        self.battery_mv: int = 24600
        self.battery_pct: int = 96
        self.is_armed: bool = False

        # Pilot kontrol durumu (DroneControlWindow / GokayNavControl MANUAL_CONTROL için)
        self.operating_mode: str = "MANUAL"
        self.last_manual_packet_time: float = 0.0
        self.last_gcs_command_time: float = 0.0
        self.pilot_override_active: bool = False
        self.pilot_hover_locked: bool = False
        self.manual_disarmed: bool = False
        self._last_ground_liftoff_time: float = 0.0
        self.rx_packet_count: int = 0
        self.rx_manual_count: int = 0
        self.rx_cmd_count: int = 0
        self._last_vds_dns_retry: float = 0.0
        self._last_rx_err_log: float = 0.0
        self._announced_peers: Set[Any] = set()

    def _can_recover_from_emergency(self) -> bool:
        """Aktif donanım/güvenlik arızası kalmadıysa manuel kurtarmaya izin verir."""
        if getattr(self.system.watchdog, "is_tripped", False):
            return False
        if getattr(self.system.fault_monitor, "gps_fault_active", False):
            return False
        if getattr(self.system.fault_monitor, "lidar_fault_active", False):
            return False
        if getattr(self.system.fault_monitor, "battery_state", "NOMINAL") == "CRITICAL":
            return False
        if not getattr(self.system.pixhawk, "is_connected", False):
            return False
        return True

    def _set_mission_phase(self, phase: MissionPhase, reason: str) -> None:
        """Görev fazını varsa `MissionStateMachine` üzerinden senkronize günceller."""
        fsm = getattr(self.system, "mission_fsm", None)
        if fsm is not None:
            ts = now_ms()
            was_emergency = fsm.current_phase == MissionPhase.EMERGENCY_HOLD
            if phase != MissionPhase.EMERGENCY_HOLD and was_emergency:
                if not self._can_recover_from_emergency():
                    return
                if hasattr(self.system.pixhawk, "_safe_mode_latched"):
                    self.system.pixhawk._safe_mode_latched = False
            changed = fsm.transition_to(phase, reason, ts)
            if changed and was_emergency and phase != MissionPhase.EMERGENCY_HOLD:
                if hasattr(self.system.pixhawk, "set_mode"):
                    self.system.pixhawk.set_mode("GUIDED")
                self.system.arbiter.evaluate_now(ts)
        else:
            self.system.arbiter.mission_phase = phase

    def set_operating_mode(self, mode: str) -> None:
        """
        Çalışma modunu "MANUAL" (AIKamera Kontrolcüsü) veya "AUTONOMOUS" (Kendi Zekası) olarak ayarlar.
        """
        mode_upper = mode.upper()
        self.operating_mode = "MANUAL" if mode_upper == "MANUAL" else "AUTONOMOUS"

        if self.operating_mode == "MANUAL":
            self.pilot_override_active = True
            self.system.nav_algo.enabled = False
            self.system.landing_algo.enabled = False
            with self.system.arbiter._lock:
                self.system.arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
            if not self.manual_disarmed:
                self.system.pilot_algo.set_pilot_input(
                    active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                )
        else:
            self.manual_disarmed = False
            self.pilot_override_active = False
            self.pilot_hover_locked = False
            self.last_manual_packet_time = 0.0
            self.system.pilot_algo.set_pilot_input(active=False)
            with self.system.arbiter._lock:
                self.system.arbiter._active_inputs.pop("PILOT", None)
                self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
            self.system.nav_algo.enabled = True

    def _resolve_vds_endpoint(self, force: bool = False) -> None:
        now = time.time()
        if not force and (self.vds_endpoint is not None or (now - self._last_vds_dns_retry) < 5.0):
            return
        self._last_vds_dns_retry = now
        try:
            vds_ip = socket.gethostbyname(self.vds_host)
            self.vds_endpoint = (vds_ip, self.vds_drone_port)
            if self.vds_endpoint not in self.remote_clients:
                self.remote_clients.append(self.vds_endpoint)
            print(
                f"[+] MAVLink VDS Bulut Koprusu Acildi: {self.vds_host} ({vds_ip}:{self.vds_drone_port})",
                flush=True,
            )
        except Exception as ex:
            if force:
                print(f"[-] VDS DNS cozulemedi ({self.vds_host}): {ex}", flush=True)

    def start(self) -> None:
        if self._running:
            return
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if os.name == "nt":
                try:
                    self.sock.ioctl(0x9800000C, False)  # SIO_UDP_CONNRESET kapat (WinError 10054)
                except Exception:
                    pass
            try:
                self.sock.bind(("0.0.0.0", self.udp_port))
            except Exception:
                self.sock.bind(("0.0.0.0", 0))

            self.sock.setblocking(False)
            self._resolve_vds_endpoint(force=True)

            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True, name="AiKameraMavlinkUDP")
            self._thread.start()
        except Exception as e:
            print(f"[-] AiKameraMavlinkUdpBridge baslatilamadi: {e}", flush=True)
            self.sock = None
            self._running = False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _resume_autonomous_with_new_route(self) -> None:
        """
        OTONOM moddayken pilot araya girip kontrolü bıraktığında yeni görev rotası ile devam ettirir.
        """
        if not self.pilot_override_active or self.operating_mode == "MANUAL":
            return

        self.pilot_override_active = False
        self.pilot_hover_locked = False
        self.last_manual_packet_time = 0.0

        self.system.pilot_algo.set_pilot_input(active=False)
        with self.system.arbiter._lock:
            self.system.arbiter._active_inputs.pop("PILOT", None)

        if self.manual_disarmed:
            return

        self.system.nav_algo.enabled = True
        if self.system.arbiter.mission_phase not in (
            MissionPhase.PRECISION_LANDING,
            MissionPhase.RETURN_TO_HOME,
            MissionPhase.RTL,
        ):
            self._set_mission_phase(MissionPhase.CRUISE_TO_TARGET, "AIK_PILOT_RELEASE_RESUME")
            self.system.pixhawk.set_mode("GUIDED")
            resume_alt = max(5.0, self.alt_m)
            new_wps = self.system.nav_algo.replan_from_current_position(
                curr_north_m=self.curr_north_m,
                curr_east_m=self.curr_east_m,
                curr_alt_m=resume_alt,
                timestamp_ms=now_ms(),
            )
            wp_summary = " -> ".join(
                [f"WP{i+1}({w[0]:+.0f},{w[1]:+.0f}m)" for i, w in enumerate(new_wps[:-1])]
                + [f"HOME({new_wps[-1][0]:+.0f},{new_wps[-1][1]:+.0f}m)"]
            )
            print(
                f"\n[+] PİLOT KONTROLÜ BIRAKTI -> Otonom Algoritma kaldığı yerden "
                f"[Kuzey={self.curr_north_m:+.1f}m, Doğu={self.curr_east_m:+.1f}m, İrtifa={resume_alt:.1f}m] "
                f"YENİ ROTA ({wp_summary}) ile göreve devam ediyor!",
                flush=True,
            )

    def update_telemetry(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        throttle_pct: float,
        battery_v: float = 24.4,
        battery_pct: float = 95.0,
        is_armed: bool = True,
        curr_north_m: float = 0.0,
        curr_east_m: float = 0.0,
        yaw_deg: float = 0.0,
    ) -> None:
        self.lat_deg = lat_deg
        self.lon_deg = lon_deg
        self.curr_north_m = curr_north_m
        self.curr_east_m = curr_east_m
        self.alt_m = alt_m
        self.vx_mps = vx_mps
        self.vy_mps = vy_mps
        self.yaw_deg = yaw_deg
        self.groundspeed_mps = math.hypot(vx_mps, vy_mps)
        self.climb_mps = -vz_mps
        self.throttle_pct = 0 if self.manual_disarmed else int(max(0.0, min(100.0, throttle_pct)))
        self.battery_mv = int(battery_v * 1000)
        self.battery_pct = int(max(0.0, min(100.0, battery_pct)))
        self.is_armed = False if self.manual_disarmed else is_armed

        if self.operating_mode == "MANUAL":
            if (
                not self.manual_disarmed
                and self.system.arbiter.mission_phase
                not in (
                    MissionPhase.TAKEOFF,
                    MissionPhase.PRECISION_LANDING,
                    MissionPhase.RETURN_TO_HOME,
                    MissionPhase.RTL,
                )
                and (time.time() - self.last_manual_packet_time) > 0.25
            ):
                self.system.pilot_algo.set_pilot_input(
                    active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                )
        else:
            if (
                self.pilot_override_active
                and not self.pilot_hover_locked
                and self.last_manual_packet_time > 0
                and (time.time() - self.last_manual_packet_time) > 0.85
            ):
                self._resume_autonomous_with_new_route()

    def _loop(self) -> None:
        mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        mav.robust_parsing = True
        last_tx = 0.0

        while self._running and self.sock is not None:
            self._resolve_vds_endpoint(force=False)

            while True:
                try:
                    data, addr = self.sock.recvfrom(2048)
                except BlockingIOError:
                    break
                except ConnectionResetError:
                    continue
                except OSError:
                    break
                except Exception:
                    break

                if addr not in self.remote_clients and not (
                    addr[0] in ("127.0.0.1", "0.0.0.0") and addr[1] == self.udp_port
                ):
                    self.remote_clients.append(addr)

                for b in data:
                    try:
                        msg = mav.parse_char(bytes([b]))
                    except Exception:
                        msg = None
                    if msg is None:
                        continue

                    self.rx_packet_count += 1
                    mtype = msg.get_type()
                    if addr not in self._announced_peers:
                        self._announced_peers.add(addr)
                        print(f"[+] MAVLink GCS baglantisi aktif: {addr}", flush=True)
                    elif mtype != "HEARTBEAT" and (addr, "cmd") not in self._announced_peers:
                        self._announced_peers.add((addr, "cmd"))
                        print(f"[+] MAVLink GCS komut akisi aktif ({mtype}): {addr}", flush=True)

                    try:
                        self._handle_incoming_mavlink(msg, addr=addr, mav=mav)
                    except Exception as exc:
                        now_err = time.time()
                        if (now_err - self._last_rx_err_log) >= 2.0:
                            self._last_rx_err_log = now_err
                            print(f"[!] MAVLink GCS komut hatasi ({mtype}): {exc}", flush=True)

            now = time.time()
            if now - last_tx >= 0.10:
                last_tx = now
                if self.remote_clients:
                    self._broadcast_telemetry(mav)

            time.sleep(0.02)

    def _trigger_guided_takeoff(
        self,
        target_alt_m: float,
        reason: str,
        *,
        manual_min_alt_m: Optional[float] = None,
    ) -> None:
        self.manual_disarmed = False
        self.pilot_hover_locked = False
        self.last_gcs_command_time = time.time()
        self.system.nav_algo.cruise_alt_agl_m = target_alt_m
        fsm = getattr(self.system, "mission_fsm", None)
        if fsm is not None and manual_min_alt_m is not None:
            fsm.takeoff_min_alt_m = manual_min_alt_m

        self._set_mission_phase(MissionPhase.TAKEOFF, reason)
        if self.operating_mode == "MANUAL":
            self.pilot_override_active = True
            self.system.nav_algo.enabled = False
            self.system.landing_algo.enabled = False
            with self.system.arbiter._lock:
                self.system.arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
            self.system.pilot_algo.set_pilot_input(
                active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
            )
        else:
            self.pilot_override_active = False
            self.system.pilot_algo.set_pilot_input(active=False)
            self.system.nav_algo.enabled = True

        was_armed = bool(self.is_armed)
        self.system.pixhawk.set_mode("GUIDED")
        self.system.pixhawk.arm(force=True)
        if (
            not was_armed
            and not getattr(self.system.pixhawk, "simulation_mode", False)
            and getattr(self.system.pixhawk, "_mav_conn", None) is not None
            and self._running
        ):
            deadline = time.time() + 0.45
            while time.time() < deadline and not self.is_armed and self._running:
                time.sleep(0.05)
        self.system.pixhawk.takeoff(target_alt_m)

    def _activate_rtl(self) -> None:
        self.last_gcs_command_time = time.time()
        self.manual_disarmed = False
        self.pilot_override_active = False
        self.pilot_hover_locked = False
        self.system.pilot_algo.set_pilot_input(active=False)
        with self.system.arbiter._lock:
            self.system.arbiter._active_inputs.pop("PILOT", None)
            self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
        self.system.nav_algo.enabled = True
        home_wp = self.system.nav_algo.trigger_rtl_to_home(timestamp_ms=now_ms())
        self._set_mission_phase(MissionPhase.RETURN_TO_HOME, "AIK_CMD_RTL")
        self.system.pixhawk.set_mode("GUIDED")
        print(
            f"\n[+] AIKAMERA KOMUTU: Eve Geri Dönüş (RTL -> HOME: Kuzey={home_wp[0]:+.1f}m, Doğu={home_wp[1]:+.1f}m) başlatıldı!",
            flush=True,
        )

    def _activate_land(self) -> None:
        self.last_gcs_command_time = time.time()
        self.pilot_override_active = False
        self.pilot_hover_locked = False
        self.system.pilot_algo.set_pilot_input(active=False)
        self.system.nav_algo.enabled = False
        self._set_mission_phase(MissionPhase.PRECISION_LANDING, "AIK_CMD_LAND")
        self.system.pixhawk.set_mode("LAND")
        print("\n[+] AIKAMERA KOMUTU: Dikey İniş (LAND) başlatıldı!", flush=True)

    def _handle_incoming_mavlink(
        self,
        msg: Any,
        addr: Optional[Tuple[str, int]] = None,
        mav: Optional[Any] = None,
    ) -> None:
        mtype = msg.get_type()
        if mtype == "MANUAL_CONTROL":
            self.rx_manual_count += 1
            pitch_norm = float(getattr(msg, "x", 0)) / 600.0
            roll_norm = float(getattr(msg, "y", 0)) / 600.0
            thr_raw = float(getattr(msg, "z", 500))
            yaw_norm = float(getattr(msg, "r", 0)) / 600.0
            buttons = int(getattr(msg, "buttons", 0))

            has_dir = (
                (buttons & 1) != 0
                or abs(pitch_norm) > 0.05
                or abs(roll_norm) > 0.05
                or abs(yaw_norm) > 0.05
            )
            has_climb = (buttons & 2) != 0
            has_descend = (buttons & 4) != 0
            has_hover = (buttons & 8) != 0
            has_slider = (buttons & 16) != 0

            is_controlling = has_dir or has_climb or has_descend or has_hover or has_slider

            if (has_climb or (has_slider and thr_raw > 540.0)) and self.alt_m < 0.80:
                cooldown = 4.5 if self.system.arbiter.mission_phase == MissionPhase.TAKEOFF else 1.8
                if (time.time() - self._last_ground_liftoff_time) > cooldown:
                    self._last_ground_liftoff_time = time.time()
                    self._trigger_guided_takeoff(
                        4.5,
                        "AIK_MANUAL_LIFTOFF",
                        manual_min_alt_m=1.5,
                    )
                    print(
                        "\n[+] AIKAMERA GAZ KOMUTU: Dron yerden manuel gaz ile havalanıyor (GUIDED Liftoff)!",
                        flush=True,
                    )

            if is_controlling and not self.manual_disarmed:
                self.last_manual_packet_time = time.time()
                self.last_gcs_command_time = self.last_manual_packet_time
                self.pilot_hover_locked = has_hover and not (has_dir or has_climb or has_descend or has_slider)

                vx_cmd = pitch_norm * 4.5
                vy_cmd = roll_norm * 4.5
                yaw_rate_cmd = yaw_norm * 45.0

                if has_climb:
                    vz_cmd = -2.5
                elif has_descend:
                    vz_cmd = 2.2
                elif has_slider:
                    vz_cmd = -((thr_raw - 500.0) / 500.0) * 3.0
                else:
                    vz_cmd = 0.0

                if not self.pilot_override_active:
                    self.pilot_override_active = True
                    self.system.nav_algo.enabled = False
                    self.system.landing_algo.enabled = False
                    with self.system.arbiter._lock:
                        self.system.arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                        self.system.arbiter._active_inputs.pop("PRECISION_LANDING", None)
                    if self.alt_m >= 1.2:
                        self._set_mission_phase(MissionPhase.CRUISE_TO_TARGET, "AIK_PILOT_TAKEOVER")
                    self.system.pixhawk.set_mode("GUIDED")
                    if self.operating_mode == "AUTONOMOUS":
                        print(
                            "\n[!] PİLOT KONTROLÜ DEVRALDI (100 Öncelik - AIKamera MAVLink): "
                            "Otonom algoritma beklemeye alındı, kontrol pilotta!",
                            flush=True,
                        )
                elif self.system.arbiter.mission_phase == MissionPhase.TAKEOFF and self.alt_m >= 1.2:
                    self._set_mission_phase(MissionPhase.CRUISE_TO_TARGET, "AIK_TAKEOFF_CLIMB_COMPLETE")
                elif (
                    self.system.arbiter.mission_phase in (MissionPhase.IDLE, MissionPhase.COMPLETED)
                    and self.alt_m >= 0.80
                ):
                    self._set_mission_phase(MissionPhase.CRUISE_TO_TARGET, "AIK_PILOT_AIRBORNE_CONTROL")

                if self.system.arbiter.mission_phase != MissionPhase.TAKEOFF:
                    self.system.nav_algo.cruise_alt_agl_m = max(5.0, self.alt_m)
                self.system.pilot_algo.set_pilot_input(
                    active=True,
                    vx_mps=vx_cmd,
                    vy_mps=vy_cmd,
                    vz_mps=vz_cmd,
                    yaw_rate_dps=yaw_rate_cmd,
                )
            else:
                if self.operating_mode == "MANUAL":
                    if (
                        not self.manual_disarmed
                        and self.system.arbiter.mission_phase
                        not in (
                            MissionPhase.TAKEOFF,
                            MissionPhase.PRECISION_LANDING,
                            MissionPhase.RETURN_TO_HOME,
                            MissionPhase.RTL,
                        )
                    ):
                        self.system.pilot_algo.set_pilot_input(
                            active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                        )
                else:
                    if (
                        self.pilot_override_active
                        and not self.pilot_hover_locked
                        and (time.time() - self.last_manual_packet_time) > 0.70
                    ):
                        self._resume_autonomous_with_new_route()

        elif mtype == "COMMAND_LONG":
            self.rx_cmd_count += 1
            cmd_id = int(getattr(msg, "command", 0))
            p1 = float(getattr(msg, "param1", 0.0))
            p2 = float(getattr(msg, "param2", 0.0))
            p7 = float(getattr(msg, "param7", 10.0))

            if mav is not None and addr is not None and self.sock is not None:
                try:
                    ack_pkt = mav.command_ack_encode(
                        cmd_id,
                        mavutil.mavlink.MAV_RESULT_ACCEPTED,
                    ).pack(mav)
                    self.sock.sendto(ack_pkt, addr)
                except Exception:
                    pass

            if cmd_id == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if p1 > 0.5:
                    self.last_gcs_command_time = time.time()
                    self.manual_disarmed = False
                    self.is_armed = True
                    fsm = getattr(self.system, "mission_fsm", None)
                    if fsm is not None and fsm.current_phase in (
                        MissionPhase.COMPLETED,
                        MissionPhase.PRECISION_LANDING,
                        MissionPhase.EMERGENCY_HOLD,
                    ):
                        self._set_mission_phase(MissionPhase.IDLE, "AIK_CMD_ARM")
                    if self.operating_mode == "MANUAL":
                        self.pilot_override_active = True
                        self.system.nav_algo.enabled = False
                        self.system.landing_algo.enabled = False
                        self.system.pilot_algo.set_pilot_input(
                            active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                        )
                    self.system.pixhawk.set_mode("GUIDED")
                    self.system.pixhawk.arm(force=True)
                    print("\n[+] AIKAMERA KOMUTU: Motorlar Çalıştırıldı (ARM - GUIDED)!", flush=True)
                else:
                    self.manual_disarmed = True
                    self.is_armed = False
                    self.pilot_override_active = (self.operating_mode == "MANUAL")
                    self.pilot_hover_locked = False
                    self.system.pilot_algo.set_pilot_input(active=False)
                    self.system.nav_algo.enabled = False
                    with self.system.arbiter._lock:
                        self.system.arbiter._active_inputs.clear()
                    self.system.pixhawk.disarm(force=True)
                    if self.alt_m < 0.80:
                        self._set_mission_phase(MissionPhase.IDLE, "AIK_CMD_DISARM")
                    print("\n[!] AIKAMERA KOMUTU: Motorlar Acil Durduruldu (FORCE DISARM)!", flush=True)

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                takeoff_alt = max(5.0, p7)
                manual_min = max(1.5, min(2.0, takeoff_alt - 1.5)) if self.operating_mode == "MANUAL" else None
                self._trigger_guided_takeoff(
                    takeoff_alt,
                    "AIK_CMD_TAKEOFF",
                    manual_min_alt_m=manual_min,
                )
                print(
                    f"\n[+] AIKAMERA KOMUTU: Kalkış (TAKEOFF -> {takeoff_alt:.1f}m) başlatıldı! "
                    f"[Mod: {'MANUEL KONTROL' if self.operating_mode == 'MANUAL' else 'OTONOM GÖREV'}]",
                    flush=True,
                )

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                self._activate_rtl()

            elif cmd_id == mavutil.mavlink.MAV_CMD_NAV_LAND:
                self._activate_land()

            elif cmd_id == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                target_custom_mode = int(round(p2))
                self.last_gcs_command_time = time.time()
                if target_custom_mode == 4:  # GUIDED
                    self.pilot_hover_locked = False
                    self.system.pixhawk.set_mode("GUIDED")
                    print("\n[+] AIKAMERA KOMUTU: Uçuş Modu GUIDED olarak ayarlandı!", flush=True)
                elif target_custom_mode in (5, 16):  # LOITER / POSHOLD
                    self.pilot_hover_locked = True
                    self.pilot_override_active = True
                    self.last_manual_packet_time = time.time()
                    self.system.nav_algo.enabled = False
                    self.system.pixhawk.set_mode("GUIDED")
                    self.system.pilot_algo.set_pilot_input(
                        active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                    )
                    print("\n[+] AIKAMERA KOMUTU: Havada Sabit Kalma (HOVER / LOITER) aktif!", flush=True)
                elif target_custom_mode == 6:  # RTL
                    self._activate_rtl()
                elif target_custom_mode == 9:  # LAND
                    self._activate_land()
                else:
                    self.pilot_hover_locked = True
                    self.pilot_override_active = True
                    self.last_manual_packet_time = time.time()
                    self.system.nav_algo.enabled = False
                    self.system.pixhawk.set_mode("GUIDED")
                    self.system.pilot_algo.set_pilot_input(
                        active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0
                    )
                    print(
                        f"\n[+] AIKAMERA KOMUTU: Mod ({target_custom_mode}) -> GUIDED HOVER aktif!",
                        flush=True,
                    )

    def _broadcast_telemetry(self, mav: Any) -> None:
        if not self.sock:
            return
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.is_armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED

        phase = self.system.arbiter.mission_phase
        if phase == MissionPhase.PRECISION_LANDING:
            custom_mode = 9  # LAND
        elif phase in (MissionPhase.RETURN_TO_HOME, MissionPhase.RTL):
            custom_mode = 6  # RTL
        elif self.pilot_hover_locked:
            custom_mode = 5  # LOITER
        else:
            custom_mode = 4  # GUIDED

        hdg_cdeg = int(round((self.yaw_deg % 360.0) * 100.0)) % 36000
        hud_hdg = int(round(self.yaw_deg % 360.0)) % 360
        hud_climb = float(self.climb_mps if abs(self.climb_mps) > 1e-4 else 1e-4)

        boot_ms = int((time.time() * 1000) % 4294967295)
        packets = [
            mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(mav),
            mav.global_position_int_encode(
                boot_ms,
                int(self.lat_deg * 1e7),
                int(self.lon_deg * 1e7),
                int((self.alt_m + 584.0) * 1000),
                int(self.alt_m * 1000),
                int(self.vx_mps * 100),
                int(self.vy_mps * 100),
                int(-self.climb_mps * 100),
                hdg_cdeg,
            ).pack(mav),
            mav.vfr_hud_encode(
                float(self.groundspeed_mps),
                float(self.groundspeed_mps),
                hud_hdg,
                int(self.throttle_pct),
                float(self.alt_m),
                hud_climb,
            ).pack(mav),
            mav.sys_status_encode(
                0, 0, 0, 500,
                int(self.battery_mv),
                1500,
                int(self.battery_pct),
                0, 0, 0, 0, 0, 0,
            ).pack(mav),
        ]

        for client in list(self.remote_clients):
            for pkt in packets:
                try:
                    self.sock.sendto(pkt, client)
                except Exception:
                    pass


GcsMavlinkGateway = AiKameraMavlinkUdpBridge

__all__ = [
    "MAVLINK_UDP_PORT",
    "DEFAULT_VDS_HOST",
    "DEFAULT_VDS_DRONE_PORT",
    "AiKameraMavlinkUdpBridge",
    "GcsMavlinkGateway",
]
