"""
GÖKAY İHA TAKIMI - Gazebo Harmonic + ArduPilot SITL Rastgele Rota & Kalkış Noktasına Dönüş (gazebo_mission.py)
28 kg MTOW Taşıyıcı İHA + 8 kg 4x4 İKA

Görev Akışı:
1. Program açıldığında rastgele 3 adet devriye koordinatı üretir (çevre emniyet yarıçapı: 10-25m).
2. Rotanın EN SONUNA dronun kalktığı noktayı (Home: 0, 0) ekler.
3. GUIDED modunda 10 metreye otonom kalkış (TAKEOFF) yapar.
4. Sırayla tüm rastgele noktalara otonom uçar (AutonomousNavSubscriber: 50 Öncelik).
5. Tüm noktaları tamamlayınca kalktığı noktaya (Home: 0, 0) geri döner (Return To Home).
6. Kalkış noktası üzerine geldiğinde otomatik güvenli iniş (LAND) yapar ve teker koyar.
7. Tüm telemetriyi 'gokay_gazebo_flight.db' SQLite kara kutusuna kaydeder.
"""

import os
import sys
import time
import math
import argparse
from typing import Optional, List, Tuple

try:
    import msvcrt
    import ctypes
    HAS_MSVCRT = True
except ImportError:
    msvcrt = None  # type: ignore
    ctypes = None  # type: ignore
    HAS_MSVCRT = False

from pathlib import Path

# Proje kök dizinini dinamik olarak bul ve sys.path'e ekle
_ROOT_PATH = Path(__file__).resolve().parent.parent
_ROOT_DIR = str(_ROOT_PATH)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from pymavlink import mavutil
from config.settings import Topics
from core.clock import now_ms
from core.messages import GpsRtkMsg, RadarAltimeterMsg, MotorPowerStateMsg, MissionPhase
from core.terminal import ensure_utf8_stdio
from runtime.main import GokayAutonomySystem

ensure_utf8_stdio()

try:
    from simulation.sitl_profile import (
        SitlFsmSynchronizer,
        SitlTelemetrySnapshot,
    )
except ImportError:
    from sitl_profile import (
        SitlFsmSynchronizer,
        SitlTelemetrySnapshot,
    )

try:
    from simulation.gokay_random_item import (
        GokayRandomItem,
        TreeObstacle,
        generate_random_items,
        spawn_random_items_in_gazebo,
        compute_nearest_item_lidar_frd,
        step_dynamic_items,
        stop_random_items_animator,
    )
except ImportError:
    from gokay_random_item import (
        GokayRandomItem,
        TreeObstacle,
        generate_random_items,
        spawn_random_items_in_gazebo,
        compute_nearest_item_lidar_frd,
        step_dynamic_items,
        stop_random_items_animator,
    )

try:
    from drivers.aikamera_bridge import (
        AiKameraIntegrationSuite,
        DEFAULT_MEDIAMTX_RTSP_URL,
        MAVLINK_UDP_PORT,
        RF_SPECTRUM_UDP_PORT,
    )
except ImportError:
    from aikamera_bridge import (
        AiKameraIntegrationSuite,
        DEFAULT_MEDIAMTX_RTSP_URL,
        MAVLINK_UDP_PORT,
        RF_SPECTRUM_UDP_PORT,
    )

# SITL Varsayılan Başlangıç (Pist / Home) Küresel Koordinatları
HOME_LAT = -35.363261
HOME_LON = 149.165230
COPTER_MODE_GUIDED = 4
COPTER_MODE_LAND = 9


def _restore_windows_console_input() -> None:
    """
    WSL2 alt süreçleri (ffmpeg / gz) kapandığında Windows konsolunun girdi modunu
    (ENABLE_PROCESSED_INPUT | ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT) sıfırlaması
    ihtimaline karşı konsol klavye girdisini ve karakter yansıtmayı (Echo) onarır.
    """
    if HAS_MSVCRT and ctypes is not None and os.name == "nt":
        try:
            kernel32 = ctypes.windll.kernel32
            STD_INPUT_HANDLE = -10
            handle = kernel32.GetStdHandle(STD_INPUT_HANDLE)
            # 0x0007 = ENABLE_PROCESSED_INPUT (1) | ENABLE_LINE_INPUT (2) | ENABLE_ECHO_INPUT (4)
            kernel32.SetConsoleMode(handle, 0x0007)
        except Exception:
            pass


def _flush_console_keys() -> None:
    """Bekleyen eski klavye tamponunu temizler."""
    if HAS_MSVCRT and msvcrt is not None:
        try:
            while msvcrt.kbhit():
                msvcrt.getwch()
        except Exception:
            pass


def _check_live_terminal_hotkey() -> Optional[str]:
    """
    Uçuş veya bekleme sırasında terminalde:
      '1' = Manuel Kontrol Modu (AIKamera)
      '2' = Otonom Görev Başlat / Yeni Görev (Kendi Zekası)
      '0' = Çıkış
    tuşuna basılırsa anında algılar (Enter'a basmaya gerek kalmadan).
    """
    if HAS_MSVCRT and msvcrt is not None:
        try:
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch == "\x03":  # Ctrl+C
                    return "0"
                if ch in ("1", "2", "0"):
                    return ch
        except Exception:
            pass
    return None


def _print_sqlite_report(system: GokayAutonomySystem) -> None:
    """Kara Kutu SQLite doğrulama raporunu ekrana basar."""
    print("\n" + "=" * 125)
    print("                         GÖREV TAMAMLANDI - KARA KUTU SQLITE DOĞRULAMA RAPORU                         ")
    print("=" * 125)
    if system.sql_logger:
        rows = system.sql_logger.query_sql("SELECT count(*) as total FROM raw_events")
        total_cnt = rows[0]["total"] if isinstance(rows, list) else rows.iloc[0]["total"]
        print(f"[*] Toplam Kaydedilen Telemetri Paketi : {total_cnt}")
        safety_events = system.sql_logger.query_sql("SELECT severity, event_code, description FROM safety_events")
        print("[*] Kaydedilen Son Emniyet Olayları:")
        if isinstance(safety_events, list):
            for ev in safety_events[-8:]:
                print(f"    -> [{ev['severity']}] {ev['event_code']}: {ev['description']}")
        else:
            for _, ev in safety_events.tail(8).iterrows():
                print(f"    -> [{ev['severity']}] {ev['event_code']}: {ev['description']}")
    print("=" * 125)


def _print_telemetry_header() -> None:
    print("\n" + "=" * 125)
    print("                 CANLI TELEMETRİ, RASTGELE ROTA VE 3B LiDAR AĞAÇTAN KAÇINMA PANELİ (GAZEBO CANLI)                 ")
    print("  [CANLI KISAYOLLAR]: [1] = Manuel Mod (AIKamera)  |  [2] = Yeni Otonom Görev Başlat  |  [0] = Sistemi Kapat")
    print("=" * 125)
    print(f"{'ZAMAN':<7} | {'İRTİFA':<7} | {'KONUM (N, E)':<15} | {'HEDEF / MOD':<14} | {'KALAN':<7} | {'EN YAKIN AĞAÇ':<17} | {'HAKEM LİDERİ':<19} | {'FAZ':<16}")
    print("-" * 125, flush=True)


def print_banner():
    print("=" * 125)
    print("        GÖKAY İHA TAKIMI - RASTGELE AĞAÇLI ORMAN HARİTASI, ROTA & KALKIŞ NOKTASINA DÖNÜŞ (RTL)        ")
    print("         28 kg MTOW Taşıyıcı İHA + 8 kg 4x4 İKA + 3B LiDAR Ağaçtan Kaçınma & AIKamera Kontrol         ")
    print("=" * 125)


def _request_streams_and_params(
    conn, sitl_sync: Optional[SitlFsmSynchronizer] = None
) -> None:
    """Otopilot gövde parametrelerini yazar ve 10 Hz telemetri akışlarını talep eder."""
    if not conn:
        return
    if sitl_sync is not None:
        sitl_sync.apply_sitl_params(conn)
        return
    for param, val in [("FRAME_CLASS", 1), ("FRAME_TYPE", 1), ("ARMING_CHECK", 0)]:
        conn.mav.param_set_send(
            conn.target_system,
            conn.target_component,
            param.encode(),
            float(val),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        time.sleep(0.05)

    for stream_id in [
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
    ]:
        conn.mav.request_data_stream_send(
            conn.target_system,
            conn.target_component,
            stream_id,
            10,
            1,
        )


def _wait_for_ekf_and_gps(
    system: GokayAutonomySystem,
    conn,
    timeout_sec: float = 25.0,
    sitl_sync: Optional[SitlFsmSynchronizer] = None,
) -> bool:
    """
    ArduPilot yeni açıldıysa EKF3 ve GPS kilitlenip LOCAL_POSITION_NED üretene kadar bekler.
    Bu sayede ArduPilot açılır açılmaz betik çalıştırılsa bile komutlar boşa gitmez.
    """
    t0 = time.time()
    last_req = 0.0
    while time.time() - t0 < timeout_sec:
        if time.time() - last_req >= 1.0:
            _request_streams_and_params(conn, sitl_sync=sitl_sync)
            last_req = time.time()

        while True:
            msg = system.pixhawk.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                system.pixhawk.simulate_heartbeat_received(now_ms())
            elif mtype == "LOCAL_POSITION_NED":
                return True

        if conn and "LOCAL_POSITION_NED" in conn.messages:
            return True
        time.sleep(0.05)
    return False


def _ensure_guided_mode(system: GokayAutonomySystem, conn, timeout_sec: float = 15.0) -> bool:
    """Otopilot HEARTBEAT üzerinden gerçekten GUIDED (custom_mode=4) moduna geçene kadar tekrarlar."""
    t0 = time.time()
    last_send = 0.0
    while time.time() - t0 < timeout_sec:
        if time.time() - last_send >= 0.6:
            system.pixhawk.set_mode("GUIDED")
            if conn:
                conn.mav.set_mode_send(
                    conn.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    COPTER_MODE_GUIDED,
                )
            last_send = time.time()

        while True:
            msg = system.pixhawk.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "HEARTBEAT":
                system.pixhawk.simulate_heartbeat_received(now_ms())
                # Sadece otopilottan (GCS olmayan) gelen HEARTBEAT'i kontrol et
                if getattr(msg, "autopilot", 0) != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                    if getattr(msg, "custom_mode", -1) == COPTER_MODE_GUIDED:
                        return True
        time.sleep(0.05)
    return False


def _ensure_armed(
    system: GokayAutonomySystem,
    conn,
    timeout_sec: float = 15.0,
    sitl_sync: Optional[SitlFsmSynchronizer] = None,
) -> bool:
    """Motorlar gerçekten ARM olana kadar (SAFETY_ARMED biti = 1) komutu tekrarlar."""
    t0 = time.time()
    last_send = 0.0
    while time.time() - t0 < timeout_sec:
        if time.time() - last_send >= 0.8:
            _request_streams_and_params(conn, sitl_sync=sitl_sync)
            system.pixhawk.arm(force=True)
            last_send = time.time()

        while True:
            msg = system.pixhawk.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "HEARTBEAT":
                system.pixhawk.simulate_heartbeat_received(now_ms())
                if getattr(msg, "autopilot", 0) != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                    if bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                        return True
        time.sleep(0.05)
    return False


def _read_initial_gps_home(
    system: GokayAutonomySystem, conn, timeout_sec: float = 3.0
) -> Tuple[float, float, float, float]:
    """
    Anlık GPS konumunu okur.
    Dönüş: (home_north_m, home_east_m, home_lat_deg, home_lon_deg)
    """
    lat_to_m = 111111.0
    lon_to_m = 111111.0 * math.cos(math.radians(HOME_LAT))
    home_n = 0.0
    home_e = 0.0
    home_lat = HOME_LAT
    home_lon = HOME_LON

    t0 = time.time()
    while time.time() - t0 < timeout_sec:
        while True:
            msg = system.pixhawk.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "HEARTBEAT":
                system.pixhawk.simulate_heartbeat_received(now_ms())

        if conn:
            glob = conn.messages.get("GLOBAL_POSITION_INT")
            if glob is not None:
                home_lat = glob.lat / 1e7
                home_lon = glob.lon / 1e7

            loc = conn.messages.get("LOCAL_POSITION_NED")
            if loc is not None:
                home_n = round(float(loc.x), 2)
                home_e = round(float(loc.y), 2)
                if glob is None:
                    home_lat = HOME_LAT + (home_n / lat_to_m)
                    home_lon = HOME_LON + (home_e / lon_to_m)
                return home_n, home_e, home_lat, home_lon

            if glob is not None:
                home_n = round((home_lat - HOME_LAT) * lat_to_m, 2)
                home_e = round((home_lon - HOME_LON) * lon_to_m, 2)
                return home_n, home_e, home_lat, home_lon

        time.sleep(0.05)

    return home_n, home_e, home_lat, home_lon


def _prepare_autonomous_mission(
    system: GokayAutonomySystem,
    conn,
    aikamera: AiKameraIntegrationSuite,
    mission_no: int,
    num_random_waypoints: int,
    target_alt_m: float,
    current_alt: float,
    curr_north: float,
    curr_east: float,
    home_north: float,
    home_east: float,
    home_lat: float,
    home_lon: float,
    sitl_sync: Optional[SitlFsmSynchronizer] = None,
) -> Tuple[List[Tuple[float, float, float]], List[TreeObstacle], float, float, float, float, float]:
    """
    Yeni bir Otonom Görev (Rastgele Rota + 3B Ağaçlar + GUIDED/ARM/Takeoff) hazırlar ve başlatır.
    Dönüş: (waypoints, trees, home_north, home_east, home_lat, home_lon, last_takeoff_cmd_time)
    """
    print("\n" + "=" * 125)
    print(f">>> [OTONOM GÖREV #{mission_no}] KENDİ ZEKASI İLE HAZIRLANIYOR VE BAŞLATILIYOR...")
    print("=" * 125)

    # Eğer dron yerdeyse o anki GPS noktasını yeni kalkış (HOME) noktası olarak belleğe kaydet
    if current_alt < 0.80:
        home_north, home_east, home_lat, home_lon = _read_initial_gps_home(system, conn, timeout_sec=1.5)
        system.nav_algo.latch_home_position(home_north, home_east, timestamp_ms=now_ms())
        print(
            f"[+] KALKIŞ (HOME) GPS KOORDİNATI BELLEĞE ALINDI: "
            f"Kuzey= {home_north:+06.2f}m, Doğu= {home_east:+06.2f}m | Küresel GPS: ({home_lat:.6f}, {home_lon:.6f})"
        )

    print(f"\n[*] Kalkış noktası etrafında rastgele {num_random_waypoints} hedef ve Eve Dönüş (RTL) rotası hesaplanıyor...")
    waypoints: List[Tuple[float, float, float]] = system.nav_algo.generate_random_mission(
        count=num_random_waypoints,
        radius_range_m=(12.0, 24.0),
        alt_range_m=(9.0, 12.0),
        home_ned_m=(home_north, home_east),
    )

    print("[+] ÜRETİLEN OTONOM GÖREV PLANI:")
    for i, wp in enumerate(waypoints):
        if i == len(waypoints) - 1:
            print(
                f"    👉 Hedef {i+1} [DÖNÜŞ - HOME]: Kuzey= {wp[0]:+06.2f}m, Doğu= {wp[1]:+06.2f}m, "
                f"İrtifa= {abs(wp[2]):04.1f}m (Bellekteki Kalkış GPS Koordinatı)"
            )
        else:
            print(f"    👉 Hedef {i+1} [Rastgele Devriye]: Kuzey= {wp[0]:+06.2f}m, Doğu= {wp[1]:+06.2f}m, İrtifa= {abs(wp[2]):04.1f}m")

    print("\n[*] Gazebo haritası için canlı şehir öğeleri ('gokay_random_item': Ağaçlar, İnsanlar, Hareketli Cisimler, Hareketli Dronelar) üretiliyor ve sahneye ekleniyor...")
    trees: List[GokayRandomItem] = generate_random_items(
        waypoints=waypoints,
        num_route_trees=2,
        num_random_trees=3,
        num_humans=4,
        num_moving_objects=4,
        num_moving_drones=3,
        home_ned_m=(home_north, home_east),
    )
    spawn_ok = spawn_random_items_in_gazebo(trees, home_ned_m=(home_north, home_east), waypoints=waypoints)
    for it in trees:
        icon = "🌲" if it.category == "TREE" else ("🚶" if it.category == "HUMAN" else ("🚜" if it.category == "MOVING_OBJECT" else "🛸"))
        alt_str = f"İrtifa={it.base_alt_m:.1f}m" if it.category == "MOVING_DRONE" else f"Boy={it.height_m:.1f}m"
        spd_str = f", Hız={it.speed_mps:.1f}m/s" if it.is_dynamic else ""
        print(f"    {icon} {it.name:<11} [{it.item_type_tr:<16}]: Kuzey={it.north_m:+05.1f}m, Doğu={it.east_m:+05.1f}m, Yarıçap={it.canopy_radius_m:.1f}m, {alt_str}{spd_str}")
    if spawn_ok:
        print("[+] BAŞARILI: Eski modeller silindi ve 'gokay_random_item' canlı şehir öğeleri Gazebo haritasına eklendi!")
    else:
        print("[!] BİLGİ: Öğeler sanal LiDAR haritasına ve 3B kameraya yüklendi.")

    # Otonom çalışma modunu etkinleştir (Pilot müdahale ederse devralır, bırakınca kaldığı yerden yeni rota ile devam eder)
    aikamera.mavlink_udp.set_operating_mode("AUTONOMOUS")

    print("\n[*] Dron 'GUIDED' moduna alınıyor ve motorlar ARM ediliyor...")
    _ensure_guided_mode(system, conn, timeout_sec=6.0)
    _ensure_armed(system, conn, timeout_sec=8.0, sitl_sync=sitl_sync)

    if sitl_sync is not None and getattr(system, "mission_fsm", None) is not None:
        system.mission_fsm.takeoff_min_alt_m = max(
            2.0, float(target_alt_m) - sitl_sync.config.takeoff_alt_margin_m
        )

    if current_alt < (target_alt_m - 1.5):
        print(f"[*] Otonom kalkış (Takeoff: {target_alt_m} m) başlatılıyor...")
        system.pixhawk.takeoff(target_alt_m)
        if sitl_sync is not None:
            sitl_sync.sync_phase(
                system,
                MissionPhase.TAKEOFF,
                f"SITL_MISSION_{mission_no}_TAKEOFF",
                now_ms(),
                force_from_emergency=True,
            )
        else:
            system.arbiter.mission_phase = MissionPhase.TAKEOFF
    else:
        if sitl_sync is not None:
            sitl_sync.sync_phase(
                system,
                MissionPhase.CRUISE_TO_TARGET,
                f"SITL_MISSION_{mission_no}_AIRBORNE_CRUISE",
                now_ms(),
                force_from_emergency=True,
            )
        else:
            system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET

    if sitl_sync is not None:
        sitl_sync.feed_after_blocking_setup(system, now_ms())

    last_takeoff_cmd_time = time.time()
    _restore_windows_console_input()
    _flush_console_keys()
    _print_telemetry_header()
    return waypoints, trees, home_north, home_east, home_lat, home_lon, last_takeoff_cmd_time


def run_live_gazebo_mission(
    num_random_waypoints: int = 3,
    target_alt_m: float = 10.0,
    camera_source: str = "auto",
    rtsp_url: str = DEFAULT_MEDIAMTX_RTSP_URL,
    mode: str = "gazebo-sitl",
):
    print_banner()
    is_sitl_mode = mode.lower() == "gazebo-sitl"
    sitl_sync: Optional[SitlFsmSynchronizer] = (
        SitlFsmSynchronizer() if is_sitl_mode else None
    )

    # Önceki uçuşlardan kalan veritabanını sıfırla (proje kök dizinine göre dinamik)
    db_file = "gokay_gazebo_flight.db"
    for candidate_path in (_ROOT_PATH / db_file, _ROOT_PATH / "storage" / "logs" / db_file):
        if candidate_path.exists():
            try:
                candidate_path.unlink()
            except Exception:
                pass

    print(
        f"\n[1/5] Otonomi sistemi ve Pub/Sub veri yolu başlatılıyor "
        f"[Mod: {'GAZEBO-SITL ÖZEL SİMÜLASYON' if is_sitl_mode else 'STANDART'}]..."
    )
    system = GokayAutonomySystem(
        simulation_mode=False,
        enable_lidar=True,
        enable_sql_logger=True,
        db_filename=db_file,
        verbose_terminal=False,
        gazebo_sitl_mode=is_sitl_mode,
    )
    system.camera.simulation_mode = camera_source.lower() != "webcam"
    system.pixhawk.connection_string = "tcp:127.0.0.1:5760"
    if sitl_sync is not None:
        sitl_sync.configure_system(system, target_alt_m=target_alt_m)
    else:
        system.watchdog.timeout_ms = 500.0

    # AIKAMERA ENTEGRASYON PAKETİNİ BAŞLAT (RTSP Publisher + YOLOv8 Plaka/Mesafe + UDP 14550 + UDP 14555)
    aikamera = AiKameraIntegrationSuite(
        system=system,
        rtsp_url=rtsp_url,
        camera_source=camera_source,
    )
    aikamera.start_all()
    print("\n[+] AIKAMERA İSTASYONU ENTEGRASYON MODÜLLERİ AKTİF:")
    print(f"    📹 MediaMTX RTSP Publisher : {rtsp_url} (Kaynak Modu: {camera_source.upper()})")
    print(f"    🧠 YOLOv8 Araç & Plaka AI  : {'AKTİF (ONNX Yüklendi)' if aikamera.vision_engine.vehicle_net is not None else 'AKTİF (Simülasyon Takip Modu)'} + Canlı Mesafe Ölçer")
    print(f"    🕹️  Uçuş Kontrol (MAVLink)  : UDP 127.0.0.1:{MAVLINK_UDP_PORT} (WASD/Shift/Ctrl/Hover + GPS/Batarya/Hız)")
    print(f"    📡 RF Spektrum & Jammer    : UDP 127.0.0.1:{RF_SPECTRUM_UDP_PORT} (2.4G / 5.8G / GPS L1 / 868M)")

    print("\n[2/5] Pixhawk 6C SITL (tcp:127.0.0.1:5760) bağlantısı kuruluyor...")
    system.start()

    print("[3/5] Otopilottan HEARTBEAT ve EKF/GPS konum kilidi bekleniyor (Soğuk açılışta en fazla 45 sn)...")
    hb_deadline = time.time() + 45.0
    hb_wait_start = time.time()
    hb_ok = False
    last_hb_status_print = 0.0
    while time.time() < hb_deadline:
        if not system.pixhawk.is_connected:
            system.pixhawk.connect()
        if system.pixhawk.is_connected and system.pixhawk.wait_for_heartbeat(timeout_sec=3.0):
            hb_ok = True
            break
        now_w = time.time()
        if (now_w - last_hb_status_print) >= 3.0:
            elapsed_w = int(now_w - hb_wait_start)
            print(f"    [*] Gazebo/SITL acilisi bekleniyor... ({elapsed_w}/45 sn)")
            last_hb_status_print = now_w
        time.sleep(0.5)

    if not hb_ok:
        print("[-] HATA: 45 saniye içinde Pixhawk SITL bağlantısı/HEARTBEAT alınamadı! Gazebo veya ArduCopter pencerelerini kontrol edin.")
        aikamera.stop_all()
        system.stop()
        return

    if sitl_sync is not None:
        sitl_sync.feed_after_blocking_setup(system, now_ms())
    else:
        system.watchdog.feed(now_ms())

    conn = system.pixhawk._mav_conn
    if not _wait_for_ekf_and_gps(system, conn, timeout_sec=25.0, sitl_sync=sitl_sync):
        print("[-] HATA: Otopilot EKF/GPS konumu (LOCAL_POSITION_NED) hazır olmadı! Gazebo'nun çalıştığından emin olun.")
        aikamera.stop_all()
        system.stop()
        return
    print("[+] BAŞARILI: Pixhawk 6C MAVLink bağlantısı ve EKF3 GPS kilidi hazır!")

    print("[4/5] Dron 'GUIDED' moduna hazırlanıyor ve Başlangıç (HOME) GPS koordinatı okunuyor...")
    _ensure_guided_mode(system, conn, timeout_sec=10.0)
    home_north, home_east, home_lat, home_lon = _read_initial_gps_home(system, conn)
    system.nav_algo.latch_home_position(home_north, home_east, timestamp_ms=now_ms())
    print(
        f"    📍 Kaydedilen Başlangıç (HOME) Noktası: Kuzey= {home_north:+06.2f}m, Doğu= {home_east:+06.2f}m "
        f"| Küresel GPS: ({home_lat:.6f}, {home_lon:.6f})"
    )

    # Başlangıçta sahnede canlı şehir öğeleri ('gokay_random_item') bulunsun (Manuel uçuşta da hazır olsun)
    waypoints: List[Tuple[float, float, float]] = system.nav_algo.generate_random_mission(
        count=num_random_waypoints,
        radius_range_m=(12.0, 24.0),
        alt_range_m=(9.0, 12.0),
        home_ned_m=(home_north, home_east),
    )
    trees: List[GokayRandomItem] = generate_random_items(
        waypoints=waypoints,
        num_route_trees=2,
        num_random_trees=3,
        num_humans=4,
        num_moving_objects=4,
        num_moving_drones=3,
        home_ned_m=(home_north, home_east),
    )
    spawn_random_items_in_gazebo(trees, home_ned_m=(home_north, home_east), waypoints=waypoints)

    # Başlangıçta dronu yerde MANUEL BEKLEME modunda tut (Otonom hemen kalkmasın, kullanıcıya sorsun!)
    aikamera.mavlink_udp.set_operating_mode("MANUAL")
    if sitl_sync is not None:
        sitl_sync.sync_phase(
            system,
            MissionPhase.IDLE,
            "SITL_MENU_STANDBY",
            now_ms(),
            force_from_emergency=True,
        )
    else:
        system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET

    _restore_windows_console_input()
    _flush_console_keys()

    print("\n" + "=" * 125)
    print("                        [5/5] BAŞLANGIÇ UÇUŞ MODU SEÇİMİ (PANEL HAZIR - KAMERA & MAVLINK AÇIK)                        ")
    print("=" * 125)
    print("  Lütfen başlamak istediğiniz kontrol modunu seçin (Klavyeden tek tuşa basmanız yeterlidir):")
    print("    [1] MANUEL KONTROL MODU   -> Tüm kontrol AIKamera (DroneControlWindow) üzerindeki kontrolcüde")
    print("    [2] OTONOM GÖREV MODU     -> Kendi zekası ile otonom kalkış + rastgele rota + 3B ağaçtan kaçınma + Eve Dönüş")
    print("    [0] ÇIKIŞ                 -> Sistemi kapat")
    print("=" * 125)
    print("Seçiminiz (1 = Manuel Kontrol, 2 = Otonom Görev, 0 = Çıkış): ", end="", flush=True)

    start_time = time.time()
    mission_start_time = time.time()
    menu_entered_time = time.time()
    last_print = 0.0
    last_takeoff_cmd_time = time.time()
    last_guided_sync_time = 0.0
    last_arm_retry_time = 0.0
    last_step_time = time.time()
    telem = SitlTelemetrySnapshot(
        curr_north=home_north,
        curr_east=home_east,
        current_alt=0.0,
        curr_lat=home_lat,
        curr_lon=home_lon,
    )
    current_alt = telem.current_alt
    curr_north = telem.curr_north
    curr_east = telem.curr_east
    curr_roll_deg = telem.curr_roll_deg
    curr_pitch_deg = telem.curr_pitch_deg
    curr_yaw_deg = telem.curr_yaw_deg
    curr_vx = telem.curr_vx
    curr_vy = telem.curr_vy
    curr_vz = telem.curr_vz
    curr_lat = telem.curr_lat
    curr_lon = telem.curr_lon
    drone_is_armed = telem.drone_is_armed
    mission_no = 0
    lat_to_m = 111111.0
    lon_to_m = 111111.0 * math.cos(math.radians(HOME_LAT))

    # Başlangıçta veya görev bittiğinde terminalde seçim beklenirken arka planda kamera/telemetri akmaya devam eder
    waiting_for_mode_selection = True

    if sitl_sync is not None:
        sitl_sync.feed_after_blocking_setup(system, now_ms())
    else:
        init_ms = now_ms()
        system.watchdog.feed(init_ms)
        system.pixhawk.simulate_heartbeat_received(init_ms)

    try:
        while True:
            now_sec = time.time() - start_time
            mission_elapsed_sec = time.time() - mission_start_time
            curr_ms = now_ms()

            step_now = time.time()
            step_dt = step_now - last_step_time
            last_step_time = step_now
            step_dynamic_items(trees, dt_sec=step_dt, home_ned_m=(home_north, home_east), waypoints=waypoints)

            # 0. Terminal klavye kısayollarını ([1] Manuel, [2] Otonom Görev, [0] Çıkış) anında algıla!
            hk = _check_live_terminal_hotkey()
            if hk == "0":
                if waiting_for_mode_selection:
                    print("0", flush=True)
                print("\n[!] KLAVYE KOMUTU [0]: Sistem güvenli inişe alınıp kapatılıyor...", flush=True)
                if current_alt > 0.45:
                    system.pixhawk.set_mode("LAND")
                else:
                    system.pixhawk.disarm(force=True)
                break

            elif hk == "1":
                if waiting_for_mode_selection:
                    print("1", flush=True)
                waiting_for_mode_selection = False
                aikamera.mavlink_udp.set_operating_mode("MANUAL")
                _ensure_guided_mode(system, conn, timeout_sec=3.0)
                if current_alt < 0.45 and not drone_is_armed:
                    # Yerde manuel moda geçildiğinde motorları ARM hazır duruma getir (AIKamera'dan gaz/kalkış bekliyor)
                    _ensure_armed(system, conn, timeout_sec=4.0, sitl_sync=sitl_sync)
                if sitl_sync is not None:
                    target_manual_phase = (
                        MissionPhase.IDLE if current_alt < 0.45 else MissionPhase.CRUISE_TO_TARGET
                    )
                    sitl_sync.sync_phase(
                        system,
                        target_manual_phase,
                        "SITL_MANUAL_MODE_SELECTED",
                        now_ms(),
                        force_from_emergency=True,
                    )
                    sitl_sync.feed_after_blocking_setup(system, now_ms())
                else:
                    system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET
                print(
                    "\n[+] MOD SEÇİLDİ [1]: MANUEL KONTROL MODU AKTİF! "
                    "Tüm kontrol AIKamera (DroneControlWindow) üzerindeki kontrolcüde.",
                    flush=True,
                )
                print(
                    "    💡 İpucu: AIKamera'dan 'KALKIŞ (10m)' butonuna veya 'Shift / Gaz Çubuğu'na basarak havalanabilirsiniz.",
                    flush=True,
                )
                _print_telemetry_header()
                last_print = 0.0

            elif hk == "2":
                if waiting_for_mode_selection:
                    print("2", flush=True)
                waiting_for_mode_selection = False
                mission_no += 1
                mission_start_time = time.time()
                (
                    waypoints,
                    trees,
                    home_north,
                    home_east,
                    home_lat,
                    home_lon,
                    last_takeoff_cmd_time,
                ) = _prepare_autonomous_mission(
                    system=system,
                    conn=conn,
                    aikamera=aikamera,
                    mission_no=mission_no,
                    num_random_waypoints=num_random_waypoints,
                    target_alt_m=target_alt_m,
                    current_alt=current_alt,
                    curr_north=curr_north,
                    curr_east=curr_east,
                    home_north=home_north,
                    home_east=home_east,
                    home_lat=home_lat,
                    home_lon=home_lon,
                    sitl_sync=sitl_sync,
                )
                last_print = 0.0

            # Eğer bekleme menüsündeyken kullanıcı doğrudan AIKamera / MAVLink GCS üzerinden komut/kalkış verdiyse aktif ekrana geç
            gcs_took_control = (
                aikamera.mavlink_udp.last_gcs_command_time > menu_entered_time
                or system.arbiter.mission_phase == MissionPhase.TAKEOFF
            )
            if waiting_for_mode_selection and (current_alt > 0.85 or gcs_took_control):
                waiting_for_mode_selection = False
                if (
                    sitl_sync is not None
                    and current_alt > 0.85
                    and system.arbiter.mission_phase != MissionPhase.TAKEOFF
                ):
                    sitl_sync.sync_phase(
                        system,
                        MissionPhase.CRUISE_TO_TARGET,
                        "SITL_AIKAMERA_MANUAL_AIRBORNE",
                        curr_ms,
                    )
                print("\n[+] AIKamera / MAVLink GCS komutu algılandı -> MANUEL KONTROL MODU AKTİF!", flush=True)
                _print_telemetry_header()
                last_print = 0.0

            # 1. ArduPilot'tan gelen tüm MAVLink paketlerini oku ve işle
            if sitl_sync is not None:
                telem = sitl_sync.ingest_sitl_telemetry(
                    system=system,
                    conn=conn,
                    curr_ms=curr_ms,
                    home_lat=HOME_LAT,
                    home_lon=HOME_LON,
                    prev=telem,
                    manual_disarmed=aikamera.mavlink_udp.manual_disarmed,
                )
                curr_north = telem.curr_north
                curr_east = telem.curr_east
                current_alt = telem.current_alt
                curr_vx = telem.curr_vx
                curr_vy = telem.curr_vy
                curr_vz = telem.curr_vz
                curr_lat = telem.curr_lat
                curr_lon = telem.curr_lon
                curr_roll_deg = telem.curr_roll_deg
                curr_pitch_deg = telem.curr_pitch_deg
                curr_yaw_deg = telem.curr_yaw_deg
                drone_is_armed = telem.drone_is_armed
            elif conn:
                while True:
                    msg = system.pixhawk.recv_match(blocking=False)
                    if msg is None:
                        break
                    mtype = msg.get_type()
                    if mtype == "HEARTBEAT" and getattr(msg, "type", 0) != mavutil.mavlink.MAV_TYPE_GCS:
                        system.pixhawk.simulate_heartbeat_received(curr_ms)
                        drone_is_armed = bool(
                            getattr(msg, "base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )

                # Yerel NED konumu (En hızlı ve doğrudan metre cinsinden koordinat)
                loc = conn.messages.get("LOCAL_POSITION_NED")
                if loc is not None:
                    curr_north = float(loc.x)
                    curr_east = float(loc.y)
                    current_alt = max(0.0, float(-loc.z))
                    curr_vx = float(loc.vx)
                    curr_vy = float(loc.vy)
                    curr_vz = float(loc.vz)
                    curr_lat = HOME_LAT + (curr_north / lat_to_m)
                    curr_lon = HOME_LON + (curr_east / lon_to_m)

                    system.gps.set_simulated_position_ned(
                        north_m=curr_north,
                        east_m=curr_east,
                        down_m=-current_alt,
                    )
                    system.radar.set_simulated_radar(
                        surface_distance_m=current_alt,
                        vertical_velocity_mps=-curr_vz,
                    )
                else:
                    # Küresel GPS yedeği
                    glob = conn.messages.get("GLOBAL_POSITION_INT")
                    if glob is not None:
                        current_alt = max(0.0, glob.relative_alt / 1000.0)
                        curr_lat = glob.lat / 1e7
                        curr_lon = glob.lon / 1e7
                        curr_north = (curr_lat - HOME_LAT) * lat_to_m
                        curr_east = (curr_lon - HOME_LON) * lon_to_m
                        curr_vx = glob.vx / 100.0
                        curr_vy = glob.vy / 100.0
                        curr_vz = glob.vz / 100.0
                        system.gps.set_simulated_position_ned(
                            north_m=curr_north,
                            east_m=curr_east,
                            down_m=-current_alt,
                        )
                        system.radar.set_simulated_radar(
                            surface_distance_m=current_alt,
                            vertical_velocity_mps=-curr_vz,
                        )

                att = conn.messages.get("ATTITUDE")
                if att is not None:
                    curr_roll_deg = math.degrees(att.roll)
                    curr_pitch_deg = math.degrees(att.pitch)
                    curr_yaw_deg = math.degrees(att.yaw)
                    system.motors.set_simulated_telemetry(
                        throttle_pct=0.0 if (aikamera.mavlink_udp.manual_disarmed or not drone_is_armed) else (75.0 if current_alt > 0.3 else 15.0),
                        roll_deg=curr_roll_deg,
                        pitch_deg=curr_pitch_deg,
                        yaw_deg=curr_yaw_deg,
                    )

            # 1B. Haritadaki canlı şehir öğelerine göre anlık 3B LiDAR engel vektörünü (FRD) hesapla ve besle
            vec_frd, nearest_item, nearest_item_dist = compute_nearest_item_lidar_frd(
                curr_north_m=curr_north,
                curr_east_m=curr_east,
                curr_alt_m=current_alt,
                yaw_deg=curr_yaw_deg,
                items=trees,
            )
            system.lidar.set_simulated_obstacle(vec_frd)

            # Adaptif Frekans Kontrolcüsünün hedef noktasını güncel tut
            system.rate_controller.target_waypoint_ned_m = system.nav_algo.target_ned_m

            # 2. Görev Fazı Yönetimi
            is_manual_mode = aikamera.mavlink_udp.operating_mode == "MANUAL"

            # A) Kalkış tamamlandı mı? Yoksa TAKEOFF komutu kaçırıldı mı (Auto-Retry)?
            if system.arbiter.mission_phase == MissionPhase.TAKEOFF and not aikamera.mavlink_udp.manual_disarmed:
                if current_alt >= (system.nav_algo.cruise_alt_agl_m - 1.5):
                    if sitl_sync is not None:
                        sitl_sync.sync_phase(
                            system,
                            MissionPhase.CRUISE_TO_TARGET,
                            f"SITL_CRUISE_ALT_REACHED({current_alt:.2f}m)",
                            curr_ms,
                        )
                    else:
                        system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET
                elif not waiting_for_mode_selection and current_alt < 0.50:
                    now_loop = time.time()
                    if (
                        sitl_sync is not None
                        and telem.autopilot_custom_mode != COPTER_MODE_GUIDED
                        and (now_loop - last_guided_sync_time) >= 1.0
                    ):
                        system.pixhawk.set_mode("GUIDED")
                        last_guided_sync_time = now_loop
                    if not drone_is_armed:
                        if (now_loop - last_arm_retry_time) >= 1.2:
                            system.pixhawk.set_mode("GUIDED")
                            system.pixhawk.arm(force=True)
                            last_arm_retry_time = now_loop
                    elif (now_loop - last_takeoff_cmd_time) >= 1.5:
                        # Motorlar ARM iken 1.5 saniye içinde dron yerden kesilmediyse TAKEOFF'u yenile
                        system.pixhawk.takeoff(system.nav_algo.cruise_alt_agl_m)
                        last_takeoff_cmd_time = now_loop

            # B) Tüm noktalar gezilip bellekteki kalkış noktasına (HOME) dönüldü mü?
            if (
                system.nav_algo.enabled
                and system.nav_algo.all_waypoints_completed
                and not aikamera.mavlink_udp.pilot_override_active
            ):
                if system.arbiter.mission_phase != MissionPhase.PRECISION_LANDING:
                    if sitl_sync is not None:
                        sitl_sync.sync_phase(
                            system,
                            MissionPhase.PRECISION_LANDING,
                            "SITL_HOME_ARRIVED_LAND",
                            curr_ms,
                        )
                    else:
                        system.arbiter.mission_phase = MissionPhase.PRECISION_LANDING
                    print(
                        f"\n[+] BELLEKTEKİ KALKIŞ NOKTASINA (HOME: Kuzey={home_north:+.2f}m, Doğu={home_east:+.2f}m) "
                        f"GERİ DÖNÜLDÜ! Otonom iniş başlatılıyor...",
                        flush=True,
                    )
                    system.pixhawk.set_mode("LAND")

            if sitl_sync is not None:
                sitl_sync.keep_manual_session_alive(
                    system,
                    is_manual_mode=is_manual_mode,
                    current_alt_m=current_alt,
                    waiting_for_menu=waiting_for_mode_selection,
                    ts_ms=curr_ms,
                )
                if (
                    not waiting_for_mode_selection
                    and not aikamera.mavlink_udp.manual_disarmed
                    and drone_is_armed
                    and system.arbiter.mission_phase in (MissionPhase.CRUISE_TO_TARGET, MissionPhase.RETURN_TO_HOME)
                    and telem.autopilot_custom_mode != COPTER_MODE_GUIDED
                    and (time.time() - last_guided_sync_time) >= 1.0
                ):
                    system.pixhawk.set_mode("GUIDED")
                    last_guided_sync_time = time.time()

            # 3. Kontrol döngüsünü işlet (Centroid TF -> Synchronizer -> Hakem -> MAVLink)
            system.step_once(curr_ms)

            # 3B. AIKAMERA Canlı Yayın (MediaMTX RTSP), MAVLink UDP (14550) ve RF Spektrum (14555) Güncellemesi
            wp_idx = system.nav_algo.current_waypoint_index + 1
            total_wps = system.nav_algo.total_waypoints
            if is_manual_mode and system.arbiter.mission_phase != MissionPhase.RETURN_TO_HOME:
                wp_label = "MANUEL (AIK)"
            else:
                wp_label = (
                    f"HOME ({wp_idx}/{total_wps})"
                    if system.nav_algo.is_returning_home
                    else f"WP-{wp_idx} ({wp_idx}/{total_wps})"
                )
            tree_label = (
                f"{nearest_item.name} ({nearest_item_dist:04.1f}m)"
                if nearest_item is not None and nearest_item_dist < 50.0
                else "TEMİZ"
            )
            last_cmd = system.arbiter.last_command
            if aikamera.mavlink_udp.manual_disarmed:
                src = "DISARMED (KAPALI)"
                phase_txt = "MOTOR_KAPALI"
            elif waiting_for_mode_selection:
                src = "BEKLEME (MENÜ)"
                phase_txt = "MANUEL_BEKLEME"
            else:
                src = last_cmd.dominant_source if last_cmd else "OTOPİLOT (TAKEOFF)"
                phase_txt = "MANUEL_UÇUŞ" if (is_manual_mode and system.arbiter.mission_phase == MissionPhase.CRUISE_TO_TARGET) else system.arbiter.mission_phase.name

            aikamera.update_live_state(
                curr_north_m=curr_north,
                curr_east_m=curr_east,
                curr_alt_m=current_alt,
                roll_deg=curr_roll_deg,
                pitch_deg=curr_pitch_deg,
                yaw_deg=curr_yaw_deg,
                lat_deg=curr_lat,
                lon_deg=curr_lon,
                vx_mps=curr_vx,
                vy_mps=curr_vy,
                vz_mps=curr_vz,
                home_ned_m=(home_north, home_east),
                wp_label=wp_label,
                dominant_source=src,
                mission_phase=phase_txt,
                nearest_tree_label=tree_label,
                trees=trees,
                is_armed=(drone_is_armed and not aikamera.mavlink_udp.manual_disarmed),
                battery_v=telem.battery_v,
                battery_pct=telem.battery_pct,
            )

            # 4. Ekrana canlı durumu bas (Seçim menüsü açık değilken 0.3 saniyede bir)
            if not waiting_for_mode_selection and (now_sec - last_print >= 0.3):
                last_print = now_sec
                target_n, target_e, _ = system.nav_algo.target_ned_m
                dist_to_target = 0.0 if (is_manual_mode and system.arbiter.mission_phase != MissionPhase.RETURN_TO_HOME) else math.hypot(target_n - curr_north, target_e - curr_east)

                print(
                    f"{now_sec:05.1f}s  | "
                    f"{current_alt:05.2f}m  | "
                    f"[{curr_north:+05.1f},{curr_east:+05.1f}]m  | "
                    f"{wp_label:<14} | "
                    f"{dist_to_target:04.1f}m  | "
                    f"{tree_label:<17} | "
                    f"{src:<19} | "
                    f"{phase_txt:<16}",
                    flush=True,
                )

            # 5. Otonom Görev (veya RTL / İniş) tamamlanıp yere teker koyulduğunda:
            #    Sistemi ve kamerayı KAPATMA! Manuel Bekleme Moduna geç ve kullanıcıya sor!
            if (
                not waiting_for_mode_selection
                and (
                    system.arbiter.mission_phase == MissionPhase.PRECISION_LANDING
                    or (not is_manual_mode and system.nav_algo.all_waypoints_completed)
                )
                and current_alt <= 0.35
                and mission_elapsed_sec > 8.0
            ):
                print("\n[+] GÖREV TAMAMLANDI: Dron güvenli şekilde yere indi, motorlar durduruluyor (DISARM)...", flush=True)
                system.pixhawk.disarm(force=True)
                system.pixhawk.set_mode("GUIDED")
                aikamera.mavlink_udp.set_operating_mode("MANUAL")
                if sitl_sync is not None:
                    sitl_sync.sync_phase(
                        system,
                        MissionPhase.IDLE,
                        "SITL_MISSION_COMPLETE_MENU",
                        curr_ms,
                        force_from_emergency=True,
                    )
                else:
                    system.arbiter.mission_phase = MissionPhase.CRUISE_TO_TARGET
                waiting_for_mode_selection = True
                menu_entered_time = time.time()

                _print_sqlite_report(system)
                _restore_windows_console_input()
                _flush_console_keys()

                print("\n" + "=" * 125)
                print("      [+] GÖREV TAMAMLANDI -> 'MANUEL BEKLEME MODU'NA GEÇİLDİ (SİSTEM, KAMERA VE MAVLINK BAĞLANTISI AÇIK)      ")
                print("=" * 125)
                print("  Ne yapmak istersiniz? (Klavyeden tek tuşa basabilir veya doğrudan AIKamera'dan uçabilirsiniz):")
                print("    [1] MANUEL DEVAM ET          -> Tüm kontrol AIKamera (DroneControlWindow) üzerinde devam etsin")
                print("    [2] YENİ OTONOM GÖREV BAŞLAT -> Yeni Rastgele Rota + Yeni 3B Ağaçlar + Otonom Kalkış")
                print("    [0] ÇIKIŞ                    -> Sistemi ve bağlantıları tamamen kapat")
                print("=" * 125)
                print("Seçiminiz (1 = Manuel Devam, 2 = Yeni Otonom Görev, 0 = Çıkış): ", end="", flush=True)

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n[!] Manuel durduruldu (Ctrl+C). Dron acil inişe alınıyor...")
        system.pixhawk.set_mode("LAND")
    finally:
        aikamera.stop_all()
        stop_random_items_animator()
        system.stop()
        _restore_windows_console_input()

    _print_sqlite_report(system)


def cli_main(argv: Optional[List[str]] = None) -> None:
    """Komut satırı giriş noktası (kök `gazebo_mission.py` tarafından da kullanılır)."""
    parser = argparse.ArgumentParser(description="Gökay İHA Gazebo + AIKamera Tam Entegrasyon Uçuş Görevi")
    parser.add_argument(
        "--camera-source",
        type=str,
        default="auto",
        choices=["auto", "gazebo", "webcam"],
        help="Kamera kaynağı: 'auto'/'gazebo' (Simülasyon 3B FPV + AI Kamera) veya 'webcam' (Gerçek USB/CSI Kamera)",
    )
    parser.add_argument(
        "--rtsp-url",
        type=str,
        default=DEFAULT_MEDIAMTX_RTSP_URL,
        help="MediaMTX RTSP Yayın (Publisher) Adresi",
    )
    parser.add_argument(
        "--mode",
        type=str,
        default="gazebo-sitl",
        choices=["gazebo-sitl", "standard"],
        help="Çalışma modu: 'gazebo-sitl' (Simülasyon özel modu) veya 'standard'",
    )
    parser.add_argument(
        "--arch",
        type=str,
        default="multiprocess",
        choices=["multiprocess", "inproc"],
        help="Mimari modu: 'multiprocess' (5 süreçli ZeroMQ, varsayılan) veya 'inproc' (eski tek süreç)",
    )
    args = parser.parse_args(argv)

    if args.arch == "multiprocess" and args.mode == "gazebo-sitl":
        from simulation.gazebo_multiprocess import run_live_gazebo_multiprocess_mission

        run_live_gazebo_multiprocess_mission(
            camera_source=args.camera_source,
            rtsp_url=args.rtsp_url,
        )
    else:
        run_live_gazebo_mission(
            camera_source=args.camera_source,
            rtsp_url=args.rtsp_url,
            mode=args.mode,
        )
    print("\n[*] Gökay Otonomi Sistemi kapatılıyor. İyi uçuşlar!")


if __name__ == "__main__":
    cli_main()




