"""
GÖKAY İHA TAKIMI - Tek Süreçli (inproc) & Çok Süreçli (ZeroMQ multiprocess)
Performans, Tick Jitter (P50/P95/P99), E2E Komut Gecikmesi ve Süreç Başına CPU/RAM Kıyaslayıcı

Kullanım:
  python scripts/benchmark_performance.py --mode inproc --mode-duration-sec 2.0 --realistic-vision
  python scripts/benchmark_performance.py --mode multiprocess --mode-duration-sec 2.0 --realistic-vision
  python scripts/benchmark_performance.py --mode both --mode-duration-sec 2.0 --realistic-vision
"""

import argparse
from collections import deque
import json
import os
from pathlib import Path
import platform
import sys
import tempfile
import time
from typing import Any, Deque, Dict, List, Optional

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import Topics  # noqa: E402
from core.messages import FinalFlightCommandMsg  # noqa: E402
from runtime.main import GokayAutonomySystem  # noqa: E402
from runtime.run_multiprocess import MultiprocessOrchestrator  # noqa: E402

try:
    import psutil  # type: ignore
    HAS_PSUTIL = True
except ImportError:
    psutil = None  # type: ignore
    HAS_PSUTIL = False


def _percentiles(values: List[float]) -> Dict[str, float]:
    if not values:
        return {"avg": 0.0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0, "count": 0}
    s = sorted(float(v) for v in values)
    n = len(s)

    def _q(q: float) -> float:
        idx = min(n - 1, max(0, int(q * (n - 1))))
        return round(s[idx], 4)

    return {
        "avg": round(sum(s) / n, 4),
        "p50": _q(0.50),
        "p95": _q(0.95),
        "p99": _q(0.99),
        "max": round(s[-1], 4),
        "count": n,
    }


def _collect_inproc_e2e_samples(system: GokayAutonomySystem, out_list: Deque[float]) -> None:
    def _on_cmd(cmd: FinalFlightCommandMsg) -> None:
        if cmd.source_capture_ns is not None:
            out_list.append(max(0.0, (time.perf_counter_ns() - cmd.source_capture_ns) / 1e6))

    system.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, _on_cmd)


def _run_inproc_single_phase(
    *,
    duration_sec: float,
    realistic_vision: bool,
    active_mode: bool,
) -> Dict[str, Any]:
    e2e_samples: Deque[float] = deque(maxlen=2048)
    with tempfile.TemporaryDirectory() as tmpdir:
        system = GokayAutonomySystem(
            simulation_mode=True,
            enable_lidar=True,
            enable_sql_logger=True,
            db_filename=f"bench_inproc_{'active' if active_mode else 'standby'}.db",
            log_dir=Path(tmpdir),
            verbose_terminal=False,
            synthetic_cv_workload=realistic_vision,
            profiler_sample_interval_ms=300.0,
            manual_tick=False,
        )
        system.watchdog.timeout_ms = 600.0

        def _on_cmd(cmd: FinalFlightCommandMsg) -> None:
            if cmd.source_capture_ns is not None:
                e2e_samples.append(max(0.0, (time.perf_counter_ns() - cmd.source_capture_ns) / 1e6))

        system.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, _on_cmd)
        proc = psutil.Process(os.getpid()) if (HAS_PSUTIL and psutil is not None) else None
        if proc is not None:
            proc.cpu_percent(interval=None)
        cpu_samples: List[float] = []
        ram_samples: List[float] = []

        if active_mode:
            system.gps.set_simulated_position_ned(19.2, 0.2, -3.2)
            system.radar.set_simulated_radar(surface_distance_m=3.2, vertical_velocity_mps=0.25)
            system.motors.set_simulated_motor_and_imu(throttle_pct=63.0, roll_deg=1.0, pitch_deg=-1.5)
            system.camera.set_simulated_target(
                detected=True, pixel_u=332.0, pixel_v=230.0, confidence=0.95, thermal_max_temp_c=38.5
            )
            system.lidar.set_simulated_obstacle((3.4, 0.0, 0.0))
        else:
            system.gps.set_simulated_position_ned(-30.0, 0.0, -12.0)
            system.radar.set_simulated_radar(surface_distance_m=12.0, vertical_velocity_mps=0.0)
            system.motors.set_simulated_motor_and_imu(throttle_pct=68.0)
            system.camera.set_simulated_target(detected=False, thermal_max_temp_c=24.0)
            system.lidar.set_simulated_obstacle((99.0, 0.0, 0.0))

        system.start()
        try:
            if active_mode:
                deadline_warm = time.monotonic() + 1.0
                while not system.rate_controller.is_active_mode and time.monotonic() < deadline_warm:
                    time.sleep(0.01)
                time.sleep(0.15)
                with system.flight_core._lock:
                    system.flight_core._tick_dt_ms.clear()
                    system.flight_core._tick_jitter_ms.clear()
                    system.flight_core._tick_proc_ms.clear()
                e2e_samples.clear()

            dur = max(0.5, float(duration_sec))
            end_t = time.monotonic() + dur
            while time.monotonic() < end_t:
                if proc is not None:
                    cpu_samples.append(
                        float(proc.cpu_percent(interval=None)) / max(1, psutil.cpu_count(logical=True) or 1)
                    )
                    ram_samples.append(float(proc.memory_info().rss) / (1024.0 * 1024.0))
                time.sleep(0.1)

            with system.flight_core._lock:
                jitters = list(system.flight_core._tick_jitter_ms)
            timing = system.flight_core.get_timing_stats()
            jitter_pct = _percentiles(jitters)
            system.profiler.publish_once()
            prof = system.profiler.get_summary(sql_logger=system.sql_logger)
        finally:
            system.stop()

        return {
            "achieved_hz": timing["achieved_hz"],
            "achieved_motor_hz": prof["active_30_50hz"]["achieved_motor_hz"] if active_mode else prof["standby_5hz"]["achieved_motor_hz"],
            "jitter_ms": jitter_pct,
            "e2e_cmd_ms": _percentiles(list(e2e_samples)),
            "tick_proc_p95_ms": timing.get("tick_proc_p95_ms", 0.0),
            "cpu_avg_pct": round(sum(cpu_samples) / len(cpu_samples), 2) if cpu_samples else prof["cpu_process_pct"],
            "cpu_max_pct": round(max(cpu_samples), 2) if cpu_samples else prof["cpu_process_pct"],
            "ram_avg_mb": round(sum(ram_samples) / len(ram_samples), 2) if ram_samples else prof["ram_rss_mb"],
            "ram_peak_mb": round(max(ram_samples), 2) if ram_samples else prof["peak_ram_rss_mb"],
            "logged_rows": system.sql_logger.logged_count if system.sql_logger else 0,
            "is_raspberry_pi": bool(prof["is_raspberry_pi"]),
        }


def run_inproc_benchmark(
    mode_duration_sec: float = 2.0,
    realistic_vision: bool = False,
) -> Dict[str, Any]:
    """Tek süreçli deterministik `FlightCore` + `VisionWorker` + `ControlWatchdog` ölçümü."""
    st = _run_inproc_single_phase(
        duration_sec=mode_duration_sec, realistic_vision=realistic_vision, active_mode=False
    )
    ac = _run_inproc_single_phase(
        duration_sec=mode_duration_sec, realistic_vision=realistic_vision, active_mode=True
    )
    proc_stats = {
        "gokay_inproc": {
            "cpu_avg_pct": round((st["cpu_avg_pct"] + ac["cpu_avg_pct"]) / 2.0, 2),
            "cpu_max_pct": max(st["cpu_max_pct"], ac["cpu_max_pct"]),
            "ram_avg_mb": round((st["ram_avg_mb"] + ac["ram_avg_mb"]) / 2.0, 2),
            "ram_peak_mb": max(st["ram_peak_mb"], ac["ram_peak_mb"]),
        }
    }
    budget_ok = (
        (ac["achieved_hz"] >= 27.0)
        and (ac["jitter_ms"]["p95"] < 5.0)
        and (ac["tick_proc_p95_ms"] < 15.0)
    )
    return {
        "mode": "inproc",
        "platform": f"{platform.system()} {platform.machine()} ({platform.processor()})",
        "python_version": platform.python_version(),
        "is_raspberry_pi": bool(ac["is_raspberry_pi"]),
        "realistic_vision": bool(realistic_vision),
        "mode_duration_sec": float(mode_duration_sec),
        "standby_5hz": {
            "achieved_hz": st["achieved_hz"],
            "jitter_ms": st["jitter_ms"],
            "e2e_cmd_ms": st["e2e_cmd_ms"],
        },
        "active_30hz": {
            "achieved_hz": ac["achieved_hz"],
            "achieved_motor_hz": ac["achieved_motor_hz"],
            "jitter_ms": ac["jitter_ms"],
            "e2e_cmd_ms": ac["e2e_cmd_ms"],
        },
        "per_process": proc_stats,
        "total_cpu_avg_pct": proc_stats["gokay_inproc"]["cpu_avg_pct"],
        "total_ram_peak_mb": proc_stats["gokay_inproc"]["ram_peak_mb"],
        "logged_sqlite_rows": st["logged_rows"] + ac["logged_rows"],
        "budget_passed": budget_ok,
    }


def run_multiprocess_benchmark(
    mode_duration_sec: float = 2.0,
    realistic_vision: bool = False,
    base_port: int = 5860,
) -> Dict[str, Any]:
    """5 süreçli ZeroMQ mimarisinde 5 Hz Nöbet & 30 Hz Aktif mod benchmark ölçümü."""
    dur = max(0.8, float(mode_duration_sec))
    results_phase: Dict[str, Dict[str, Any]] = {}

    for phase_name, sim_target, port_off in (
        ("standby_5hz", False, 0),
        ("active_30hz", True, 30),
    ):
        with tempfile.TemporaryDirectory() as tmpdir:
            orch = MultiprocessOrchestrator(
                simulation_mode=True,
                db_filename=f"bench_mp_{phase_name}.db",
                log_dir=Path(tmpdir),
                base_port=base_port + port_off,
                namespace=f"bench_{phase_name}",
                realistic_vision=realistic_vision,
                sim_target_detected=sim_target,
                vision_hz=30.0 if sim_target else 5.0,
            )
            reports = orch.run_for(dur)
            res_summary = orch.get_resource_summary()
            fc = reports.get("flight_core_proc", {})
            gl = reports.get("gcs_logger_proc", {})
            results_phase[phase_name] = {
                "fc": fc,
                "resources": res_summary,
                "logged_rows": gl.get("logged_count", 0),
                "crashed": list(orch.crashed_processes),
            }

    st_fc = results_phase["standby_5hz"]["fc"]
    ac_fc = results_phase["active_30hz"]["fc"]
    ac_res = results_phase["active_30hz"]["resources"]
    total_cpu = round(sum(v["cpu_avg_pct"] for v in ac_res.values()), 2)
    total_ram = round(sum(v["ram_peak_mb"] for v in ac_res.values()), 2)
    ac_j_p95 = float(ac_fc.get("jitter_p95_ms", 0.0))
    ac_hz = float(ac_fc.get("active_achieved_hz", 0.0) or ac_fc.get("achieved_hz", 0.0))
    tick_proc_p95 = float(ac_fc.get("tick_proc_p95_ms", 0.0))
    budget_ok = (
        (ac_hz >= 27.0)
        and (ac_j_p95 < 5.0)
        and (tick_proc_p95 < 15.0)
        and (not results_phase["active_30hz"]["crashed"])
    )

    return {
        "mode": "multiprocess",
        "platform": f"{platform.system()} {platform.machine()} ({platform.processor()})",
        "python_version": platform.python_version(),
        "realistic_vision": bool(realistic_vision),
        "mode_duration_sec": dur,
        "standby_5hz": {
            "achieved_hz": st_fc.get("standby_achieved_hz") or st_fc.get("achieved_hz", 0.0),
            "jitter_ms": {
                "p50": st_fc.get("jitter_p50_ms", 0.0),
                "p95": st_fc.get("jitter_p95_ms", 0.0),
                "p99": st_fc.get("jitter_p99_ms", 0.0),
                "max": st_fc.get("jitter_max_ms", 0.0),
            },
            "e2e_cmd_ms": {
                "avg": st_fc.get("e2e_avg_ms", 0.0),
                "p50": st_fc.get("e2e_p50_ms", 0.0),
                "p95": st_fc.get("e2e_p95_ms", 0.0),
                "p99": st_fc.get("e2e_p99_ms", 0.0),
                "max": st_fc.get("e2e_max_ms", 0.0),
            },
        },
        "active_30hz": {
            "achieved_hz": ac_hz,
            "jitter_ms": {
                "p50": ac_fc.get("jitter_p50_ms", 0.0),
                "p95": ac_fc.get("jitter_p95_ms", 0.0),
                "p99": ac_fc.get("jitter_p99_ms", 0.0),
                "max": ac_fc.get("jitter_max_ms", 0.0),
            },
            "e2e_cmd_ms": {
                "avg": ac_fc.get("e2e_avg_ms", 0.0),
                "p50": ac_fc.get("e2e_p50_ms", 0.0),
                "p95": ac_fc.get("e2e_p95_ms", 0.0),
                "p99": ac_fc.get("e2e_p99_ms", 0.0),
                "max": ac_fc.get("e2e_max_ms", 0.0),
            },
        },
        "per_process": ac_res,
        "total_cpu_avg_pct": total_cpu,
        "total_ram_peak_mb": total_ram,
        "logged_sqlite_rows": results_phase["active_30hz"]["logged_rows"],
        "budget_passed": budget_ok,
    }


def format_benchmark_markdown(summary: Dict[str, Any]) -> str:
    """Tek veya çift mod benchmark sonucunu Markdown tabloya dönüştürür."""
    if "inproc" in summary and "multiprocess" in summary:
        return (
            format_benchmark_markdown(summary["inproc"])
            + "\n\n---\n\n"
            + format_benchmark_markdown(summary["multiprocess"])
        )

    st = summary["standby_5hz"]
    ac = summary["active_30hz"]
    st_j = st["jitter_ms"]
    ac_j = ac["jitter_ms"]
    st_e = st["e2e_cmd_ms"]
    ac_e = ac["e2e_cmd_ms"]

    lines = [
        f"### GÖKAY İHA Benchmark Raporu — Mod: `{summary['mode']}`",
        f"- **Platform:** `{summary['platform']}` | **Python:** `{summary['python_version']}`",
        f"- **Kamera İş Yükü:** `{'640x480 OpenCV Gray+Blur+MinMaxLoc' if summary['realistic_vision'] else 'Hafif Simülasyon'}` | **SQLite Satır:** `{summary['logged_sqlite_rows']}`",
        f"- **Toplam Ortalama CPU:** `%{summary['total_cpu_avg_pct']:.2f}` | **Toplam Tepe RAM:** `{summary['total_ram_peak_mb']:.1f} MB`",
        "",
        "| Metrik | Nöbet Modu (Hedef 5 Hz) | Aktif Mod (Hedef 30 Hz) |",
        "| :--- | :---: | :---: |",
        f"| Gerçekleşen Tick Frekansı | {st['achieved_hz']:.2f} Hz | {ac['achieved_hz']:.2f} Hz |",
        f"| Tick Jitter P50 / P95 / P99 (ms) | {st_j['p50']:.3f} / {st_j['p95']:.3f} / {st_j['p99']:.3f} | {ac_j['p50']:.3f} / {ac_j['p95']:.3f} / {ac_j['p99']:.3f} |",
        f"| Uçtan Uca Gecikme Ort / P95 / P99 / Max (ms) | {st_e['avg']:.3f} / {st_e['p95']:.3f} / {st_e['p99']:.3f} / {st_e['max']:.3f} | {ac_e['avg']:.3f} / {ac_e['p95']:.3f} / {ac_e['p99']:.3f} / {ac_e['max']:.3f} |",
        "",
        "#### Süreç Başına Kaynak Kullanımı",
        "| Süreç | Ort CPU (%) | Tepe CPU (%) | Ort RAM (MB) | Tepe RAM (MB) |",
        "| :--- | :---: | :---: | :---: | :---: |",
    ]
    for pname, pstats in summary.get("per_process", {}).items():
        lines.append(
            f"| `{pname}` | %{pstats['cpu_avg_pct']:.2f} | %{pstats['cpu_max_pct']:.2f} | {pstats['ram_avg_mb']:.1f} | {pstats['ram_peak_mb']:.1f} |"
        )
    lines.append("")
    lines.append(f"- **Bütçe Kontrolü (`Aktif Hz >= 27.0`, `Jitter P95 < 5.0 ms`):** `{'PASS' if summary['budget_passed'] else 'FAIL'}`")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Gökay İHA Performans ve Kaynak Kullanımı Kıyaslayıcı")
    parser.add_argument(
        "--mode",
        choices=["inproc", "multiprocess", "both"],
        default="inproc",
        help="Ölçüm modu (inproc, multiprocess, both)",
    )
    parser.add_argument("--mode-duration-sec", type=float, default=2.0, help="Her faz için ölçüm süresi (sn)")
    parser.add_argument(
        "--realistic-vision",
        action="store_true",
        help="640x480 OpenCV görüntü işleme (Gray+Blur+MinMaxLoc) yükünü aktif eder",
    )
    parser.add_argument("--base-port", type=int, default=5860, help="Multiprocess ZeroMQ başlangıç portu")
    parser.add_argument("--json-out", type=str, default="", help="Sonuçları JSON dosyasına yazar")
    parser.add_argument("--markdown-out", type=str, default="", help="Markdown tablosunu dosyaya yazar")
    args = parser.parse_args()

    if args.mode == "inproc":
        summary: Dict[str, Any] = run_inproc_benchmark(
            mode_duration_sec=args.mode_duration_sec,
            realistic_vision=args.realistic_vision,
        )
        passed = bool(summary["budget_passed"])
    elif args.mode == "multiprocess":
        summary = run_multiprocess_benchmark(
            mode_duration_sec=args.mode_duration_sec,
            realistic_vision=args.realistic_vision,
            base_port=args.base_port,
        )
        passed = bool(summary["budget_passed"])
    else:
        inproc_res = run_inproc_benchmark(
            mode_duration_sec=args.mode_duration_sec,
            realistic_vision=args.realistic_vision,
        )
        mp_res = run_multiprocess_benchmark(
            mode_duration_sec=args.mode_duration_sec,
            realistic_vision=args.realistic_vision,
            base_port=args.base_port,
        )
        summary = {"inproc": inproc_res, "multiprocess": mp_res}
        passed = bool(inproc_res["budget_passed"] and mp_res["budget_passed"])

    md = format_benchmark_markdown(summary)
    print(md)

    if args.json_out:
        out_path = Path(args.json_out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    if args.markdown_out:
        md_path = Path(args.markdown_out)
        md_path.parent.mkdir(parents=True, exist_ok=True)
        md_path.write_text(md + "\n", encoding="utf-8")

    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
