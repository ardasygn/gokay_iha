"""
GÖKAY İHA TAKIMI - Fiziksel Donanım ve MAVLink 2.0 Soket HIL Doğrulama Aracı
Pixhawk 6C, Here4 RTK GPS, 24GHz Radar, 3B LiDAR, Hobbywing X8 ESC, 150A PDB
ve WGM46-A kepçe düzeneği için:
  - Seri port keşfi (discover_pixhawk_ports)
  - MAVLink 2.0 TIMESYNC RTT gecikme ölçümü (Ort / P95 / Max ms)
  - Alt sistem canlı telemetri alım kontrolü
  - EMERGENCY_HOLD -> MAV_CMD_NAV_LOITER_UNLIM + 1100 PWM güvenli mod kanıtı
  - Bağlantı kopması (PIXHAWK_LINK_LOST) ve kurtarma (PIXHAWK_LINK_RESTORED) testi

Kullanım:
  python scripts/hardware_bench_verify.py --hil-loopback
  python scripts/hardware_bench_verify.py --port auto --report-out storage/logs/physical_bench_report.md
"""

import argparse
import json
from pathlib import Path
import socket
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import Topics  # noqa: E402
from control.pixhawk_bridge import PixhawkBridge, discover_pixhawk_ports  # noqa: E402
from core.messages import FinalFlightCommandMsg, MissionPhase, SafetyEventMsg  # noqa: E402
from core.pubsub import PubSubBus  # noqa: E402
from runtime.run_multiprocess import MultiprocessOrchestrator  # noqa: E402
from sensors import (  # noqa: E402
    BatteryPdbPublisher,
    GpsRtkPublisher,
    LidarPublisher,
    MotorPowerPublisher,
    RadarAltimeterPublisher,
)
from tests.test_hardware_mavlink_hil import LoopbackPixhawk6CFirmware  # noqa: E402


def _select_serial_port(port_arg: str, ports: List[Dict[str, Any]]) -> Optional[str]:
    if port_arg.lower() != "auto":
        return port_arg
    for p in ports:
        if p.get("is_likely_pixhawk"):
            return str(p["device"])
    return None


def _find_free_port_block(start: int = 5920, width: int = 25, max_attempts: int = 40) -> int:
    """Ardışık ``width`` adet boş TCP portu içeren bir başlangıç portu döndürür."""
    base = int(start)
    for _ in range(max_attempts):
        ok = True
        sockets: List[socket.socket] = []
        try:
            for offset in range(1, width + 1):
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.bind(("127.0.0.1", base + offset))
                sockets.append(s)
        except OSError:
            ok = False
        finally:
            for s in sockets:
                try:
                    s.close()
                except OSError:
                    pass
        if ok:
            return base
        base += width
    return int(start)


def _run_multiprocess_verification(
    *,
    port: str = "auto",
    baud: int = 921600,
    duration_sec: float = 2.0,
    hil_loopback: bool = False,
    test_cable_pull: bool = False,
    base_port: Optional[int] = None,
) -> Dict[str, Any]:
    """Çok süreçli ZeroMQ mimarisi üzerinde HIL veya fiziksel MAVLink doğrulaması yürütür."""
    if base_port is None:
        base_port = _find_free_port_block(start=5920, width=25)
    ports = discover_pixhawk_ports()
    fw: Optional[LoopbackPixhawk6CFirmware] = None

    if hil_loopback:
        mode_label = "MULTIPROCESS MAVLINK 2.0 SOKET HIL — Fiziksel Kart Bağlı Değil"
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        conn_str = fw.bridge_conn_str
    else:
        selected = _select_serial_port(port, ports)
        if not selected:
            return {
                "mode": "MULTIPROCESS FİZİKSEL DONANIM",
                "ports_found": ports,
                "error": (
                    "Pixhawk uyumlu fiziksel seri port bulunamadi. "
                    "Fiziksel baglanti olmadan test icin '--hil-loopback --mode multiprocess' kullanin."
                ),
                "passed": False,
            }
        mode_label = f"MULTIPROCESS FİZİKSEL DONANIM ({selected} @ {baud})"
        conn_str = selected

    hb_timeout_ms = 240.0 if hil_loopback else 1000.0
    with tempfile.TemporaryDirectory() as tmpdir:
        orch = MultiprocessOrchestrator(
            simulation_mode=False,
            vision_simulation_mode=True if hil_loopback else False,
            connection_string=conn_str,
            baudrate=baud,
            db_filename="hw_bench_mp.db",
            log_dir=Path(tmpdir),
            base_port=base_port,
            namespace="hw_bench_mp",
            sim_target_detected=True,
            pixhawk_hb_timeout_ms=hb_timeout_ms,
            watchdog_timeout_ms=200.0,
            mavlink_cmd_timeout_ms=200.0,
            startup_grace_ms=1200.0,
        )
        orch.start()
        try:
            # 1. TIMESYNC ve normal telemetri akışı
            time.sleep(max(0.8, float(duration_sec) * 0.6))

            # 2. Kablo çekme / bağlantı kopması testi
            if fw is not None:
                fw.heartbeat_enabled = False
                time.sleep((hb_timeout_ms + 150.0) / 1000.0)
                fw.heartbeat_enabled = True
                time.sleep(0.45)
            elif test_cable_pull:
                print("[!] Kabloyu/telemetriyi 2 sn kesip yeniden takin (8 sn bekleniyor)...")
                time.sleep(8.0)

            # 3. flight_core_proc sonlandırma / donma -> watchdog_proc & mavlink_proc güvenli mod testi
            fc_proc = orch._procs.get("flight_core_proc")
            if fc_proc is not None and fc_proc.is_alive():
                fc_proc.terminate()
                fc_proc.join(timeout=1.5)
            time.sleep(0.45)
        finally:
            reports = orch.stop()
            if fw is not None:
                loiter_cmds = len(fw.received_loiter_cmds)
                servo_pwm_after = fw.servo9_raw
                fw.stop()
            else:
                loiter_cmds = 0
                servo_pwm_after = None

    mv = reports.get("mavlink_proc", {})
    wd = reports.get("watchdog_proc", {})
    gl = reports.get("gcs_logger_proc", {})
    hw = mv.get("hardware_telemetry_summary", {})
    rtt = hw.get("rtt_stats", {"avg_ms": 0.0, "p95_ms": 0.0, "max_ms": 0.0, "count": 0})
    rx = hw.get(
        "rx_counts",
        {"heartbeat": 0, "gps": 0, "radar": 0, "lidar": 0, "motors": 0, "battery": 0},
    )
    all_codes = set(gl.get("safety_codes", [])) | set(mv.get("local_safety_codes", []))
    link_lost_ok = "PIXHAWK_LINK_LOST" in all_codes
    link_restored_ok = "PIXHAWK_LINK_RESTORED" in all_codes
    wd_safe_ok = (wd.get("trip_count", 0) >= 1) and (mv.get("override_count", 0) >= 1)
    mav_safe_ok = (mv.get("self_failsafe_count", 0) >= 1) or (mv.get("override_count", 0) >= 1)
    safe_mode_engaged = wd_safe_ok and mav_safe_ok and (
        not hil_loopback or loiter_cmds >= 1
    )
    readback_pwm = servo_pwm_after if servo_pwm_after is not None else hw.get("last_claw_servo_readback_pwm")

    passed = (
        rtt.get("count", 0) >= 1
        and rx.get("heartbeat", 0) >= 1
        and safe_mode_engaged
        and (readback_pwm == PixhawkBridge.CLAW_PWM_LOCKED)
        and (not hil_loopback or (link_lost_ok and link_restored_ok))
    )
    return {
        "mode": mode_label,
        "ports_found": ports,
        "connection_string": conn_str,
        "rtt_stats": rtt,
        "rx_counts": rx,
        "last_claw_servo_readback_pwm": readback_pwm,
        "safe_mode_engaged": safe_mode_engaged,
        "safe_mode_count": hw.get("safe_mode_count", mv.get("override_count", 0)),
        "watchdog_proc_trips": wd.get("trip_count", 0),
        "mavlink_proc_overrides": mv.get("override_count", 0),
        "mavlink_proc_self_failsafes": mv.get("self_failsafe_count", 0),
        "loiter_cmds_received": loiter_cmds,
        "link_lost_verified": link_lost_ok,
        "link_restored_verified": link_restored_ok,
        "safety_events": [{"code": c} for c in sorted(all_codes)],
        "passed": passed,
    }


def run_hardware_verification(
    *,
    port: str = "auto",
    baud: int = 921600,
    duration_sec: float = 2.0,
    hil_loopback: bool = False,
    test_cable_pull: bool = False,
    mode: str = "inproc",
) -> Dict[str, Any]:
    """Gerçek seri port veya MAVLink 2.0 HIL soketi üzerinden donanım doğrulamasını koşturur."""
    if mode == "multiprocess":
        return _run_multiprocess_verification(
            port=port,
            baud=baud,
            duration_sec=duration_sec,
            hil_loopback=hil_loopback,
            test_cable_pull=test_cable_pull,
        )
    ports = discover_pixhawk_ports()
    fw: Optional[LoopbackPixhawk6CFirmware] = None

    if hil_loopback:
        mode_label = "MAVLINK 2.0 SOKET HIL DÖNGÜSÜ — Fiziksel Kart Bağlı Değil"
        fw = LoopbackPixhawk6CFirmware()
        fw.start()
        conn_str = fw.bridge_conn_str
    else:
        selected = _select_serial_port(port, ports)
        if not selected:
            return {
                "mode": "FİZİKSEL DONANIM",
                "ports_found": ports,
                "error": (
                    "Pixhawk uyumlu fiziksel seri port bulunamadi. "
                    "Fiziksel baglanti olmadan MAVLink 2.0 soket HIL testi icin '--hil-loopback' kullanin."
                ),
                "passed": False,
            }
        mode_label = f"FİZİKSEL DONANIM ({selected} @ {baud})"
        conn_str = selected

    bus = PubSubBus()
    safety_events: List[SafetyEventMsg] = []
    bus.subscribe(Topics.SAFETY_EVENTS, safety_events.append)

    gps = GpsRtkPublisher(bus, simulation_mode=True)
    radar = RadarAltimeterPublisher(bus, simulation_mode=True)
    lidar = LidarPublisher(bus, simulation_mode=True)
    motors = MotorPowerPublisher(bus, simulation_mode=True)
    battery = BatteryPdbPublisher(bus, simulation_mode=True)

    hb_timeout_ms = 220.0 if hil_loopback else 1000.0
    bridge = PixhawkBridge(
        bus,
        connection_string=conn_str,
        baudrate=baud,
        heartbeat_timeout_ms=hb_timeout_ms,
        simulation_mode=False,
    )
    bridge.attach_hardware_publishers(
        gps=gps, radar=radar, lidar=lidar, motors=motors, battery=battery
    )

    try:
        if not bridge.connect():
            return {
                "mode": mode_label,
                "ports_found": ports,
                "error": f"Baglanti basarisiz: {conn_str}",
                "passed": False,
            }

        if not bridge.wait_for_heartbeat(timeout_sec=3.0):
            return {
                "mode": mode_label,
                "ports_found": ports,
                "error": "Otopilottan HEARTBEAT alinamadi (timeout).",
                "passed": False,
            }

        # 1. TIMESYNC RTT ölçümü ve canlı telemetri toplama
        end_t = time.monotonic() + max(0.5, float(duration_sec))
        next_ping_t = 0.0
        pings_sent = 0
        while time.monotonic() < end_t or pings_sent < 10:
            now_s = time.monotonic()
            if pings_sent < 10 and now_s >= next_ping_t:
                if bridge.send_timesync_ping():
                    pings_sent += 1
                next_ping_t = now_s + 0.05
            bridge.poll_telemetry()
            if pings_sent >= 10 and time.monotonic() >= end_t:
                break
            time.sleep(0.008)

        # 2. Güvenli Mod Geçişi (EMERGENCY_HOLD -> LOITER + 1100 PWM Kilit)
        bus.publish(
            Topics.FINAL_PIXHAWK_CMD,
            FinalFlightCommandMsg(
                dominant_source="HARDWARE_BENCH_VERIFY",
                vx_mps=2.0,
                vy_mps=0.5,
                vz_mps=0.0,
                ika_claw_open_approved=True,
                watchdog_tripped=True,
                mission_phase=MissionPhase.EMERGENCY_HOLD.value,
            ),
        )
        time.sleep(0.08)
        bridge.poll_telemetry()

        safe_mode_engaged = any(
            e.event_code == "PIXHAWK_SAFE_MODE_ENGAGED" for e in safety_events
        )

        # 3. Bağlantı Kopması & Yeniden Bağlanma Testi
        link_lost_verified = False
        link_restored_verified = False
        if fw is not None:
            fw.heartbeat_enabled = False
            time.sleep(0.05)
            bridge.poll_telemetry()
            time.sleep((hb_timeout_ms + 60.0) / 1000.0)
            bridge.check_link_health()
            link_lost_verified = any(
                e.event_code == "PIXHAWK_LINK_LOST" for e in safety_events
            )

            fw.heartbeat_enabled = True
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                bridge.poll_telemetry()
                if any(e.event_code == "PIXHAWK_LINK_RESTORED" for e in safety_events):
                    link_restored_verified = True
                    break
                time.sleep(0.01)
        elif test_cable_pull:
            print("[!] Kabloyu/telemetriyi 2 sn kesip yeniden takin (12 sn bekleniyor)...")
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                bridge.check_link_health()
                if any(e.event_code == "PIXHAWK_LINK_LOST" for e in safety_events):
                    link_lost_verified = True
                if any(e.event_code == "PIXHAWK_LINK_RESTORED" for e in safety_events):
                    link_restored_verified = True
                    break
                time.sleep(0.05)

        summary = bridge.hardware_telemetry_summary
        rx = summary["rx_counts"]
        all_checks_ok = (
            summary["rtt_stats"]["count"] >= 1
            and rx["heartbeat"] >= 1
            and safe_mode_engaged
            and (not hil_loopback or (link_lost_verified and link_restored_verified))
        )
        return {
            "mode": mode_label,
            "ports_found": ports,
            "connection_string": conn_str,
            "rtt_stats": summary["rtt_stats"],
            "rx_counts": rx,
            "last_claw_servo_readback_pwm": summary["last_claw_servo_readback_pwm"],
            "safe_mode_engaged": safe_mode_engaged,
            "safe_mode_count": summary["safe_mode_count"],
            "link_lost_verified": link_lost_verified,
            "link_restored_verified": link_restored_verified,
            "safety_events": [
                {"severity": e.severity, "code": e.event_code, "desc": e.description}
                for e in safety_events
            ],
            "passed": all_checks_ok,
        }
    finally:
        bridge.close()
        if fw is not None:
            fw.stop()


def format_bench_report_markdown(result: Dict[str, Any]) -> str:
    ports = result.get("ports_found", [])
    ports_str = (
        ", ".join(
            f"{p['device']} ({p['description']}; pixhawk={p['is_likely_pixhawk']})"
            for p in ports
        )
        if ports
        else "(Seri port bulunamadi)"
    )
    if result.get("error"):
        return (
            f"### GÖKAY İHA Donanım Doğrulama Raporu\n"
            f"- **Mod:** `{result.get('mode')}`\n"
            f"- **Bulunan Seri Portlar:** {ports_str}\n"
            f"- **Durum:** `BLOCKED / FAIL` — {result['error']}\n"
        )

    rtt = result["rtt_stats"]
    rx = result["rx_counts"]
    lines = [
        "### GÖKAY İHA Donanım Doğrulama Raporu",
        f"- **Doğrulama Modu:** `{result['mode']}`",
        f"- **Bulunan Seri Portlar:** {ports_str}",
        f"- **Bağlantı Noktası:** `{result['connection_string']}`",
        "",
        "| Doğrulama Kalemi | Ölçülen Değer | Sonuç |",
        "| :--- | :--- | :---: |",
        f"| MAVLink `TIMESYNC` RTT (Ort / P95 / Max) | `{rtt['avg_ms']:.3f} / {rtt['p95_ms']:.3f} / {rtt['max_ms']:.3f} ms` ({rtt['count']} örnek) | **{'PASS' if rtt['count'] >= 1 else 'FAIL'}** |",
        f"| Alt Sistem Telemetri Alımı (`HEARTBEAT/GPS/Radar/LiDAR/Motor/Bat`) | `hb={rx['heartbeat']}, gps={rx['gps']}, rad={rx['radar']}, lid={rx['lidar']}, mot={rx['motors']}, bat={rx['battery']}` | **{'PASS' if rx['heartbeat'] >= 1 else 'FAIL'}** |",
        f"| WGM46-A Kepçe Servo-9 PWM Geri Okuması | `{result['last_claw_servo_readback_pwm']} PWM` | **{'PASS' if result['last_claw_servo_readback_pwm'] == PixhawkBridge.CLAW_PWM_LOCKED else 'INFO'}** |",
        f"| Güvenli Mod Geçişi (`EMERGENCY_HOLD` -> `LOITER` + 1100 PWM) | `engaged={result['safe_mode_engaged']} (count={result['safe_mode_count']})` | **{'PASS' if result['safe_mode_engaged'] else 'FAIL'}** |",
        f"| Bağlantı Kopması & Kurtarma (`PIXHAWK_LINK_LOST -> RESTORED`) | `lost={result['link_lost_verified']}, restored={result['link_restored_verified']}` | **{'PASS' if (result['link_lost_verified'] and result['link_restored_verified']) else 'SKIP/MANUAL'}** |",
        "",
        f"- **Genel Sonuç:** `{'PASS' if result['passed'] else 'FAIL'}`",
    ]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Gökay İHA Donanım ve MAVLink 2.0 HIL Doğrulama Betiği")
    parser.add_argument("--port", type=str, default="auto", help="Seri port (/dev/ttyAMA0, COM3, auto)")
    parser.add_argument("--baud", type=int, default=921600, help="UART baudrate")
    parser.add_argument("--mode", choices=["inproc", "multiprocess"], default="inproc", help="Doğrulama mimari modu")
    parser.add_argument("--duration-sec", type=float, default=1.5, help="Telemetri ölçüm süresi (sn)")
    parser.add_argument("--hil-loopback", action="store_true", help="Gerçek MAVLink 2.0 UDP HIL döngüsü ile doğrular")
    parser.add_argument("--test-cable-pull", action="store_true", help="Fiziksel portta kablo çekme/takma testi bekler")
    parser.add_argument("--json-out", type=str, default="", help="JSON rapor çıktı yolu")
    parser.add_argument("--report-out", type=str, default="", help="Markdown rapor çıktı yolu")
    args = parser.parse_args()

    res = run_hardware_verification(
        port=args.port,
        baud=args.baud,
        duration_sec=args.duration_sec,
        hil_loopback=args.hil_loopback,
        test_cable_pull=args.test_cable_pull,
        mode=args.mode,
    )
    md = format_bench_report_markdown(res)
    print(md)

    if args.json_out:
        p = Path(args.json_out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    if args.report_out:
        p = Path(args.report_out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(md + "\n", encoding="utf-8")

    if not res.get("passed"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
