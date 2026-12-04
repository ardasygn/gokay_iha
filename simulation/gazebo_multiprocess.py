"""
GÖKAY İHA TAKIMI - Gazebo Harmonic + ArduPilot SITL 5 Süreçli ZeroMQ Görev Yürütücüsü
====================================================================================
Tüm yeni otonomi mimarisini canlı Gazebo + ArduCopter SITL ortamında çalıştırır:
  1. vision_proc      : Kamera + YOLOv8 ONNX + TargetVerifier + MediaMTX RTSP
  2. mavlink_proc     : PixhawkBridge (tek yazma yetkisi) + SitlFsmSynchronizer + öz-failsafe
  3. flight_core_proc : LatestStore + AdaptiveRateController (5/30/50 Hz) + TimeSynchronizer +
                        CentroidTF + 4 Algoritma (BASE_PRIORITIES) + DensityFilter + CommandArbiter +
                        MissionFSM + SensorHealth + FaultMonitor + SafetySupervisor + SafetyInterlock
  4. watchdog_proc    : 200 ms FlightCore Heartbeat -> EMERGENCY_HOLD (LOITER + 1100 PWM)
  5. gcs_logger_proc  : SQLite Kara Kutu (`gokay_gazebo_flight.db`) + GCS UDP 14550 + RF UDP 14555
"""

import math
import os
import random
import socket
import sqlite3
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

_ROOT_PATH = Path(__file__).resolve().parent.parent
_ROOT_DIR = str(_ROOT_PATH)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from config.settings import STORAGE_LOGS_DIR, Topics  # noqa: E402
from core.clock import now_ms  # noqa: E402
from core.messages import MissionPhase  # noqa: E402
from core.terminal import ensure_utf8_stdio  # noqa: E402
from core.zmq_bus import ZmqBus  # noqa: E402
from drivers.aikamera_bridge import (  # noqa: E402
    DEFAULT_MEDIAMTX_RTSP_URL,
    MAVLINK_UDP_PORT,
    RF_SPECTRUM_UDP_PORT,
    launch_aikamera_exe_if_exists,
)
from runtime.run_multiprocess import MultiprocessOrchestrator  # noqa: E402
from simulation.gokay_random_item import (  # noqa: E402
    generate_random_items,
    spawn_random_items_in_gazebo,
    stop_random_items_animator,
)


def _find_free_port_block(start: int = 5750, width: int = 25, max_attempts: int = 40) -> int:
    """Ardışık ``width`` adet boş TCP portu barındıran başlangıç portu bulur."""
    base = int(start)
    for _ in range(max_attempts):
        ok = True
        socks: List[socket.socket] = []
        try:
            for offset in range(1, width + 1):
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.bind(("127.0.0.1", base + offset))
                socks.append(s)
        except OSError:
            ok = False
        finally:
            for s in socks:
                try:
                    s.close()
                except OSError:
                    pass
        if ok:
            return base
        base += width
    return int(start)


def _build_random_waypoints(
    home_n: float,
    home_e: float,
    count: int = 3,
    radius_range_m: Tuple[float, float] = (12.0, 24.0),
    alt_range_m: Tuple[float, float] = (9.0, 12.0),
) -> List[Tuple[float, float, float]]:
    wps: List[Tuple[float, float, float]] = []
    for _ in range(count):
        ang = random.uniform(0.0, 2.0 * math.pi)
        dist = random.uniform(radius_range_m[0], radius_range_m[1])
        alt = random.uniform(alt_range_m[0], alt_range_m[1])
        wps.append(
            (
                round(home_n + dist * math.cos(ang), 2),
                round(home_e + dist * math.sin(ang), 2),
                -round(alt, 2),
            )
        )
    home_down = wps[0][2] if wps else -10.0
    wps.append((round(home_n, 2), round(home_e, 2), home_down))
    return wps


def _print_mp_telemetry_header() -> None:
    print("\n" + "=" * 133)
    print("         CANLI TELEMETRİ, 5 SÜREÇLİ ZEROMQ MİMARİSİ VE 3B LiDAR AĞAÇTAN KAÇINMA PANELİ (GAZEBO CANLI)         ")
    print("  [CANLI KISAYOLLAR]: [1] = Manuel Mod (AIKamera)  |  [2] = Yeni Otonom Görev Başlat  |  [0] = Sistemi Kapat")
    print("=" * 133)
    print(
        f"{'ZAMAN':<7} | {'İRTİFA':<7} | {'KONUM (N, E)':<15} | {'HEDEF / MOD':<14} | "
        f"{'KALAN':<7} | {'EN YAKIN ENGEL':<17} | {'HAKEM LİDERİ':<19} | {'FAZ (FC_HZ)':<22}"
    )
    print("-" * 133, flush=True)


def _print_sqlite_file_report(db_path: Path, reports: Dict[str, Dict[str, Any]], res_summary: Dict[str, Dict[str, float]]) -> None:
    print("\n" + "=" * 133)
    print("                   GÖREV TAMAMLANDI - 5 SÜREÇLİ ZEROMQ & KARA KUTU SQLITE DOĞRULAMA RAPORU                   ")
    print("=" * 133)
    gl = reports.get("gcs_logger_proc", {})
    fc = reports.get("flight_core_proc", {})
    wd = reports.get("watchdog_proc", {})
    mv = reports.get("mavlink_proc", {})
    print(
        f"[*] Süreç Özeti     : FlightCore tick={fc.get('tick_count', 0)}, avg_hz={fc.get('achieved_hz', 0.0)} Hz, "
        f"jitter_p95={fc.get('jitter_p95_ms', 0.0)} ms | Watchdog trip={wd.get('trip_count', 0)} | "
        f"MAVLink tx={mv.get('sent_packet_count', 0)}"
    )
    if res_summary:
        parts = [f"{k}: CPU=%{v['cpu_avg_pct']:.1f} RAM={v['ram_peak_mb']:.0f}MB" for k, v in sorted(res_summary.items())]
        print(f"[*] Kaynak Kullanımı: {' | '.join(parts)}")
    if db_path.exists():
        try:
            conn = sqlite3.connect(str(db_path))
            cur = conn.cursor()
            total_cnt = cur.execute("SELECT count(*) FROM raw_events").fetchone()[0]
            print(f"[*] Kara Kutu SQLite: {total_cnt} telemetri kaydı ({db_path.name})")
            rows = cur.execute("SELECT severity, event_code, description FROM safety_events ORDER BY id DESC LIMIT 8").fetchall()
            if rows:
                print("[*] Kaydedilen Son Emniyet Olayları:")
                for sev, code, desc in reversed(rows):
                    print(f"    -> [{sev}] {code}: {desc}")
            conn.close()
        except Exception as exc:
            print(f"[*] SQLite rapor okunamadı: {exc}")
    else:
        print(f"[*] SQLite Logged  : {gl.get('logged_count', 0)}")
    print("=" * 133)


def run_live_gazebo_multiprocess_mission(
    camera_source: str = "auto",
    rtsp_url: str = DEFAULT_MEDIAMTX_RTSP_URL,
    num_random_waypoints: int = 3,
    target_alt_m: float = 10.0,
) -> None:
    """Gazebo Harmonic + ArduCopter SITL üzerinde tam 5 süreçli ZeroMQ otonomi görevini yürütür."""
    ensure_utf8_stdio()
    from simulation.gazebo_mission import (
        _check_live_terminal_hotkey,
        _flush_console_keys,
        _restore_windows_console_input,
        print_banner,
    )

    print_banner()
    db_file = "gokay_gazebo_flight.db"
    for suffix in ("", "-wal", "-shm"):
        cand = STORAGE_LOGS_DIR / f"{db_file}{suffix}"
        if cand.exists():
            try:
                cand.unlink()
            except Exception:
                pass

    base_port = _find_free_port_block(start=5750, width=25)
    print(
        f"\n[1/5] 5 Süreçli ZeroMQ Otonomi Mimarisi başlatılıyor "
        f"[Mod: GAZEBO-SITL MULTIPROCESS, ZeroMQ base_port={base_port}]..."
    )
    print(
        "      Süreçler: vision_proc | mavlink_proc | flight_core_proc | watchdog_proc | gcs_logger_proc"
    )

    # Ebeveyn PUB soketini (MISSION_CONTROL) işçi süreçlerden önce bağla
    parent_zbus = ZmqBus(base_port=base_port, namespace="gz_mp", deliver_local=False)
    parent_zbus.ensure_publisher(Topics.MISSION_CONTROL)

    shared_state: Dict[str, Any] = {
        "sitl": {
            "stage": "BOOTING",
            "error": "",
            "connected": False,
            "home_north": 0.0,
            "home_east": 0.0,
            "home_lat": -35.363261,
            "home_lon": 149.165230,
            "curr_north": 0.0,
            "curr_east": 0.0,
            "current_alt": 0.0,
            "drone_is_armed": False,
            "nearest_tree_label": "TEMİZ",
            "in_menu": True,
        },
        "fc": {
            "mission_phase": MissionPhase.IDLE.value,
            "dominant_source": "AUTONOMOUS_NAV",
            "target_ned_m": [0.0, 0.0, -float(target_alt_m)],
            "wp_index": 1,
            "total_waypoints": 1,
            "wp_label": "BEKLEME (MENÜ)",
            "all_waypoints_completed": False,
            "is_returning_home": False,
            "target_hz": 5.0,
            "tick_seq": 0,
            "watchdog_tripped": False,
            "operating_mode": "MANUAL",
            "waiting_for_menu": True,
        },
    }

    parent_zbus.subscribe(
        Topics.SITL_TELEMETRY,
        lambda m: isinstance(m, dict) and shared_state["sitl"].update(m),
    )
    parent_zbus.subscribe(
        Topics.FLIGHT_CORE_STATUS,
        lambda m: isinstance(m, dict) and shared_state["fc"].update(m),
    )

    launch_aikamera_exe_if_exists()
    orch = MultiprocessOrchestrator(
        simulation_mode=False,
        gazebo_sitl_mode=True,
        connection_string="tcp:127.0.0.1:5760",
        baudrate=921600,
        db_filename=db_file,
        log_dir=STORAGE_LOGS_DIR,
        base_port=base_port,
        namespace="gz_mp",
        enable_rtsp=True,
        enable_gcs_udp=True,
        camera_source=camera_source,
        rtsp_url=rtsp_url,
        target_alt_m=target_alt_m,
        watchdog_timeout_ms=200.0,
        mavlink_cmd_timeout_ms=350.0,
        startup_grace_ms=1500.0,
        pixhawk_hb_timeout_ms=4000.0,
    )

    reports: Dict[str, Dict[str, Any]] = {}
    try:
        orch.start(ready_timeout_sec=15.0)
        print("\n[+] 5 SÜREÇLİ ZEROMQ + AIKAMERA MODÜLLERİ AKTİF:")
        print(f"    📹 vision_proc (RTSP+YOLO) : {rtsp_url} (Kaynak: {camera_source.upper()})")
        print(f"    🕹️  gcs_logger_proc (UDP)   : 127.0.0.1:{MAVLINK_UDP_PORT} + RF UDP {RF_SPECTRUM_UDP_PORT} + SQLite")
        print("    🛡️  watchdog_proc          : 200 ms FlightCore kalp atışı izleyici -> EMERGENCY_HOLD")
        print("    ⚙️  flight_core_proc       : LatestStore + AdaptiveRate (5/30/50 Hz) + CentroidTF + Supervisor")
        print("    🔌 mavlink_proc            : Pixhawk 6C SITL (tcp:127.0.0.1:5760) tek yazma yetkili köprü")

        print("\n[2/5] & [3/5] mavlink_proc üzerinden Pixhawk SITL HEARTBEAT ve EKF3 kilidi bekleniyor (maks 65 sn)...")
        wait_deadline = time.monotonic() + 65.0
        last_stage = ""
        last_wait_log = 0.0
        while time.monotonic() < wait_deadline:
            parent_zbus.poll(timeout_ms=0)
            orch.poll_health_and_resources()
            st = shared_state["sitl"]
            stage = str(st.get("stage", "BOOTING"))
            if stage == "FAILED":
                print(f"[-] HATA: {st.get('error', 'SITL bağlantısı kurulamadı')}")
                return
            if stage == "READY":
                break
            now_m = time.monotonic()
            if stage != last_stage or (now_m - last_wait_log) >= 3.0:
                print(f"    [*] SITL Durumu: {stage} (bağlı={st.get('connected', False)})")
                last_stage = stage
                last_wait_log = now_m
            time.sleep(0.1)
        else:
            print("[-] HATA: 65 saniye içinde SITL READY durumu alınamadı!")
            return

        st = shared_state["sitl"]
        home_n = float(st.get("home_north", 0.0))
        home_e = float(st.get("home_east", 0.0))
        home_lat = float(st.get("home_lat", -35.363261))
        home_lon = float(st.get("home_lon", 149.165230))
        print("[+] BAŞARILI: 5 süreçli ZeroMQ hattı, Pixhawk 6C MAVLink bağlantısı ve EKF3 GPS kilidi hazır!")
        print(
            f"[4/5] 📍 Başlangıç (HOME) Noktası: Kuzey= {home_n:+06.2f}m, Doğu= {home_e:+06.2f}m "
            f"| Küresel GPS: ({home_lat:.6f}, {home_lon:.6f})"
        )

        _restore_windows_console_input()
        _flush_console_keys()

        print("\n" + "=" * 133)
        print("            [5/5] BAŞLANGIÇ UÇUŞ MODU SEÇİMİ (5 SÜREÇLİ ZEROMQ + GAZEBO + AIKAMERA HAZIR)            ")
        print("=" * 133)
        print("  Lütfen başlamak istediğiniz kontrol modunu seçin (Klavyeden tek tuşa basmanız yeterlidir):")
        print("    [1] MANUEL KONTROL MODU   -> Tüm kontrol AIKamera (DroneControlWindow) üzerindeki kontrolcüde")
        print("    [2] OTONOM GÖREV MODU     -> 5 Süreçli ZeroMQ otonom kalkış + rastgele rota + 3B kaçınma + Eve Dönüş")
        print("    [0] ÇIKIŞ                 -> Tüm süreçleri kapat")
        print("=" * 133)
        print("Seçiminiz (1 = Manuel Kontrol, 2 = Otonom Görev, 0 = Çıkış): ", end="", flush=True)

        waiting_for_menu = True
        mission_no = 0
        start_time = time.time()
        last_print = 0.0
        last_res_poll = 0.0
        announced_crashes: set = set()

        while True:
            parent_zbus.poll(timeout_ms=0)
            if (time.monotonic() - last_res_poll) >= 0.4:
                orch.poll_health_and_resources()
                last_res_poll = time.monotonic()
                for cname, ccode in orch.crashed_processes:
                    if (cname, ccode) not in announced_crashes:
                        announced_crashes.add((cname, ccode))
                        print(f"\n[!] KRİTİK SÜREÇ UYARISI: '{cname}' çöktü (kod={ccode})! Güvenli mod devrede.")

            st = shared_state["sitl"]
            fc = shared_state["fc"]
            curr_alt = float(st.get("current_alt", 0.0))
            curr_n = float(st.get("curr_north", 0.0))
            curr_e = float(st.get("curr_east", 0.0))
            fc_phase = str(fc.get("mission_phase", MissionPhase.IDLE.value))

            if waiting_for_menu and (curr_alt > 0.85 or not bool(fc.get("waiting_for_menu", True))):
                waiting_for_menu = False
                print("\n[+] AIKamera / MAVLink GCS komutu algılandı -> CANLI TELEMETRİ MODU AKTİF!", flush=True)
                _print_mp_telemetry_header()
                last_print = 0.0

            hk = _check_live_terminal_hotkey()
            if hk == "0":
                if waiting_for_menu:
                    print("0", flush=True)
                print("\n[!] KLAVYE KOMUTU [0]: 5 süreçli sistem güvenli inişe/kapamaya alınıyor...", flush=True)
                if curr_alt > 0.45:
                    parent_zbus.publish(Topics.MISSION_CONTROL, {"type": "MAVLINK_ACTION", "action": "LAND"})
                else:
                    parent_zbus.publish(Topics.MISSION_CONTROL, {"type": "MAVLINK_ACTION", "action": "DISARM", "force": True})
                time.sleep(0.25)
                break

            elif hk == "1":
                if waiting_for_menu:
                    print("1", flush=True)
                waiting_for_menu = False
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {"type": "SET_MANUAL", "waiting_for_menu": False, "manual_disarmed": False, "in_menu": False, "arm": (curr_alt < 0.45)},
                )
                print("\n[+] MOD SEÇİLDİ [1]: MANUEL KONTROL MODU AKTİF (ZeroMQ + AIKamera)!", flush=True)
                _print_mp_telemetry_header()
                last_print = 0.0

            elif hk == "2":
                if waiting_for_menu:
                    print("2", flush=True)
                waiting_for_menu = False
                mission_no += 1
                home_n, home_e = curr_n, curr_e
                wps = _build_random_waypoints(home_n, home_e, count=num_random_waypoints, alt_range_m=(9.0, 12.0))
                print("\n" + "=" * 133)
                print(f">>> [OTONOM GÖREV #{mission_no} — 5 SÜREÇLİ ZEROMQ] HAZIRLANIYOR VE BAŞLATILIYOR...")
                print("=" * 133)
                for i, wp in enumerate(wps):
                    lbl = "[DÖNÜŞ - HOME]" if i == len(wps) - 1 else "[Rastgele Devriye]"
                    print(f"    👉 Hedef {i+1} {lbl}: Kuzey= {wp[0]:+06.2f}m, Doğu= {wp[1]:+06.2f}m, İrtifa= {abs(wp[2]):04.1f}m")

                items = generate_random_items(
                    waypoints=wps,
                    num_route_trees=2,
                    num_random_trees=3,
                    num_humans=4,
                    num_moving_objects=4,
                    num_moving_drones=3,
                    home_ned_m=(home_n, home_e),
                )
                spawn_random_items_in_gazebo(items, home_ned_m=(home_n, home_e), waypoints=wps)
                for it in items:
                    kind = it.item_type_tr
                    if it.category == "MOVING_DRONE":
                        print(f"    🛸 {it.name:<11} [{kind:<16}]: Kuzey={it.north_m:+05.1f}m, Doğu={it.east_m:+05.1f}m, İrtifa={it.base_alt_m:.1f}m, Hız={it.speed_mps:.1f}m/s")
                    elif it.is_dynamic:
                        print(f"    🚶 {it.name:<11} [{kind:<16}]: Kuzey={it.north_m:+05.1f}m, Doğu={it.east_m:+05.1f}m, Boy={it.height_m:.1f}m, Hız={it.speed_mps:.1f}m/s")
                    else:
                        print(f"    🌲 {it.name:<11} [{kind:<16}]: Kuzey={it.north_m:+05.1f}m, Doğu={it.east_m:+05.1f}m, Yarıçap={it.canopy_radius_m:.1f}m, Boy={it.height_m:.1f}m")

                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {
                        "type": "START_AUTONOMOUS",
                        "home_ned_m": [home_n, home_e],
                        "waypoints": [list(w) for w in wps],
                        "target_alt_m": float(target_alt_m),
                        "items": [it.to_dict() for it in items],
                    },
                )
                print("\n[+] START_AUTONOMOUS -> ZeroMQ Topics.MISSION_CONTROL üzerinden tüm süreçlere yayınlandı!")
                _print_mp_telemetry_header()
                last_print = 0.0

            if not waiting_for_menu and (time.time() - last_print) >= 0.30:
                last_print = time.time()
                tgt = fc.get("target_ned_m", [0.0, 0.0, -10.0])
                rem = math.hypot(float(tgt[0]) - curr_n, float(tgt[1]) - curr_e)
                wp_lbl = str(fc.get("wp_label", "WP-1"))
                tree_lbl = str(st.get("nearest_tree_label", "TEMİZ"))
                dom_src = str(fc.get("dominant_source", "AUTONOMOUS_NAV"))
                hz_val = float(fc.get("target_hz", 5.0))
                wd_flag = " [WD!]" if fc.get("watchdog_tripped", False) else ""
                print(
                    f"{time.time() - start_time:05.1f}s  | {curr_alt:05.2f}m  | [{curr_n:+06.1f},{curr_e:+06.1f}]m | "
                    f"{wp_lbl:<14} | {rem:04.1f}m  | {tree_lbl:<17} | {dom_src:<19} | {fc_phase} ({hz_val:.0f}Hz){wd_flag}",
                    flush=True,
                )

            # Görev tamamlanıp yere inildiyse menüye dön
            if (
                not waiting_for_menu
                and str(fc.get("operating_mode", "MANUAL")) == "AUTONOMOUS"
                and bool(fc.get("all_waypoints_completed", False))
                and fc_phase in (MissionPhase.PRECISION_LANDING.value, MissionPhase.RETURN_TO_HOME.value, MissionPhase.COMPLETED.value)
                and curr_alt <= 0.35
            ):
                print("\n\n[+] GÖREV TAMAMLANDI: Dron güvenli şekilde yere indi, motorlar durduruluyor (DISARM)...", flush=True)
                parent_zbus.publish(Topics.MISSION_CONTROL, {"type": "MAVLINK_ACTION", "action": "DISARM", "force": True, "manual_disarmed": True})
                parent_zbus.publish(
                    Topics.MISSION_CONTROL,
                    {"type": "SET_PHASE", "phase": MissionPhase.IDLE.value, "reason": "SITL_MISSION_COMPLETE_MENU", "waiting_for_menu": True, "manual_disarmed": True, "force": True},
                )
                stop_random_items_animator()
                waiting_for_menu = True
                _restore_windows_console_input()
                _flush_console_keys()
                print("\n" + "=" * 133)
                print("      [+] GÖREV TAMAMLANDI -> 'MANUEL BEKLEME MODU'NA GEÇİLDİ (5 SÜREÇLİ ZEROMQ VE KAMERA AÇIK)      ")
                print("=" * 133)
                print("    [1] MANUEL DEVAM ET  |  [2] YENİ OTONOM GÖREV BAŞLAT  |  [0] ÇIKIŞ")
                print("Seçiminiz (1 / 2 / 0): ", end="", flush=True)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n[!] Manuel durduruldu (Ctrl+C). Dron acil inişe alınıyor...")
        parent_zbus.publish(Topics.MISSION_CONTROL, {"type": "MAVLINK_ACTION", "action": "LAND"})
        time.sleep(0.2)
    finally:
        stop_random_items_animator()
        reports = orch.stop(timeout_sec=5.0)
        parent_zbus.close()
        _restore_windows_console_input()

    res_summary = orch.get_resource_summary()
    _print_sqlite_file_report(STORAGE_LOGS_DIR / db_file, reports, res_summary)
