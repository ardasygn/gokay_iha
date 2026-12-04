"""
GÖKAY İHA TAKIMI - SQLite Kara Kutu Uçuş Sonu Otomatik Özet Raporu (`scripts/flight_report.py`)

Verilen SQLite kara kutu veritabanını (`storage/logs/*.db`) salt-okunur okuyarak:
  - Uçuş süresi, toplam kayıt sayısı, tepe irtifa ve batarya özeti
  - Görev fazı geçiş zaman çizelgesi (MissionPhase transitions)
  - Güvenlik olayları özeti (önem derecesine ve event_code'a göre)
  - Zaman kayması (skew), uçtan uca gecikme ve CPU/RAM istatistikleri (Ort / P95 / Max)
  - Watchdog ve WGM46-A kepçe bırakma özeti
raporlarını Markdown ve isteğe bağlı JSON olarak üretir.

Kullanım:
  python scripts/flight_report.py --db storage/logs/gokay_demo_run.db
  python scripts/flight_report.py --db storage/logs/gokay_demo_run.db --out storage/logs/flight_report.md
"""

import argparse
import json
from pathlib import Path
import sqlite3
import sys
from typing import Any, Dict, List, Optional, Tuple

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from core.terminal import ensure_utf8_stdio  # noqa: E402


def _open_readonly(db_path: Path) -> sqlite3.Connection:
    ro_uri = f"file:{db_path.resolve().as_posix()}?mode=ro"
    conn = sqlite3.connect(ro_uri, uri=True)
    conn.row_factory = sqlite3.Row
    return conn


def _table_names(conn: sqlite3.Connection) -> set[str]:
    rows = conn.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()
    return {str(r[0]) for r in rows}


def _stats(values: List[float]) -> Dict[str, float]:
    if not values:
        return {"avg": 0.0, "p95": 0.0, "max": 0.0, "min": 0.0, "count": 0}
    s = sorted(float(v) for v in values)
    n = len(s)
    p95 = s[min(n - 1, max(0, int(0.95 * (n - 1))))]
    return {
        "avg": round(sum(s) / n, 3),
        "p95": round(p95, 3),
        "max": round(s[-1], 3),
        "min": round(s[0], 3),
        "count": n,
    }


def generate_flight_report(db_path: Path) -> Dict[str, Any]:
    """SQLite kara kutu veritabanından yapılandırılmış uçuş özeti üretir."""
    src = Path(db_path).resolve()
    if not src.exists():
        raise FileNotFoundError(f"SQLite kara kutu dosyasi bulunamadi: {src}")

    conn = _open_readonly(src)
    try:
        tables = _table_names(conn)
        raw_count = int(conn.execute("SELECT COUNT(*) FROM raw_events").fetchone()[0]) if "raw_events" in tables else 0
        raw_ts = (
            conn.execute("SELECT MIN(timestamp_ms), MAX(timestamp_ms) FROM raw_events").fetchone()
            if "raw_events" in tables
            else (None, None)
        )
        bundles = (
            [dict(r) for r in conn.execute("SELECT * FROM synced_bundles ORDER BY bundle_id ASC").fetchall()]
            if "synced_bundles" in tables
            else []
        )
        cmds = (
            [dict(r) for r in conn.execute("SELECT * FROM final_commands ORDER BY id ASC").fetchall()]
            if "final_commands" in tables
            else []
        )
        bats = (
            [dict(r) for r in conn.execute("SELECT * FROM battery_telemetry ORDER BY id ASC").fetchall()]
            if "battery_telemetry" in tables
            else []
        )
        events = (
            [dict(r) for r in conn.execute("SELECT * FROM safety_events ORDER BY id ASC").fetchall()]
            if "safety_events" in tables
            else []
        )
        health_rows = (
            [dict(r) for r in conn.execute("SELECT * FROM system_health ORDER BY id ASC").fetchall()]
            if "system_health" in tables
            else []
        )
        audits = (
            [dict(r) for r in conn.execute("SELECT * FROM decision_audit ORDER BY id ASC").fetchall()]
            if "decision_audit" in tables
            else []
        )
    finally:
        conn.close()

    t_min = float(raw_ts[0]) if raw_ts and raw_ts[0] is not None else 0.0
    t_max = float(raw_ts[1]) if raw_ts and raw_ts[1] is not None else 0.0
    duration_sec = round(max(0.0, (t_max - t_min) / 1000.0), 3)

    # Faz geçiş zaman çizelgesi
    phase_timeline: List[Dict[str, Any]] = []
    source_rows = audits if audits else cmds
    for row in source_rows:
        ph = str(row.get("mission_phase") or "")
        ts = float(row.get("timestamp_ms") or 0.0)
        if ph and (not phase_timeline or phase_timeline[-1]["phase"] != ph):
            if phase_timeline:
                phase_timeline[-1]["end_ms"] = ts
                phase_timeline[-1]["duration_ms"] = round(ts - phase_timeline[-1]["start_ms"], 2)
            phase_timeline.append({"phase": ph, "start_ms": ts, "end_ms": ts, "duration_ms": 0.0})
    if phase_timeline:
        end_ref = max(t_max, phase_timeline[-1]["start_ms"])
        phase_timeline[-1]["end_ms"] = end_ref
        phase_timeline[-1]["duration_ms"] = round(end_ref - phase_timeline[-1]["start_ms"], 2)

    # Güvenlik olayları sayımı
    severity_counts: Dict[str, int] = {}
    code_counts: Dict[str, int] = {}
    critical_or_warn: List[Dict[str, Any]] = []
    for ev in events:
        sev = str(ev.get("severity") or "INFO")
        code = str(ev.get("event_code") or "")
        severity_counts[sev] = severity_counts.get(sev, 0) + 1
        code_counts[code] = code_counts.get(code, 0) + 1
        if sev in ("CRITICAL", "WARNING"):
            critical_or_warn.append(
                {
                    "timestamp_ms": round(float(ev.get("timestamp_ms") or 0.0), 2),
                    "severity": sev,
                    "event_code": code,
                    "description": str(ev.get("description") or ""),
                }
            )

    # İstatistikler
    alts = [float(b["centroid_altitude_agl_m"]) for b in bundles if b.get("centroid_altitude_agl_m") is not None]
    skews = [float(b["max_time_skew_ms"]) for b in bundles if b.get("max_time_skew_ms") is not None]
    volts = [float(b["voltage_v"]) for b in bats if b.get("voltage_v") is not None]
    currs = [float(b["total_current_a"]) for b in bats if b.get("total_current_a") is not None]
    e2e_p95s = [float(h["e2e_cmd_p95_ms"]) for h in health_rows if h.get("e2e_cmd_p95_ms") is not None]
    e2e_avgs = [float(h["e2e_cmd_avg_ms"]) for h in health_rows if h.get("e2e_cmd_avg_ms") is not None]
    e2e_maxs = [float(h["e2e_cmd_max_ms"]) for h in health_rows if h.get("e2e_cmd_max_ms") is not None]
    cpus = [float(h["cpu_process_pct"]) for h in health_rows if h.get("cpu_process_pct") is not None]
    rams = [float(h["ram_rss_mb"]) for h in health_rows if h.get("ram_rss_mb") is not None]

    wd_trips = sum(1 for c in cmds if c.get("watchdog_tripped"))
    claw_opens = sum(1 for c in cmds if c.get("ika_claw_open_approved"))

    return {
        "db_path": str(src),
        "duration_sec": duration_sec,
        "counts": {
            "raw_events": raw_count,
            "synced_bundles": len(bundles),
            "final_commands": len(cmds),
            "safety_events": len(events),
            "decision_audits": len(audits),
            "watchdog_tripped_cmds": wd_trips,
            "claw_open_approved_cmds": claw_opens,
        },
        "altitude_agl_m": _stats(alts),
        "battery_voltage_v": _stats(volts),
        "battery_current_a": _stats(currs),
        "time_skew_ms": _stats(skews),
        "latency_e2e_ms": {
            "avg_of_samples": round(sum(e2e_avgs) / len(e2e_avgs), 3) if e2e_avgs else 0.0,
            "p95_max": round(max(e2e_p95s), 3) if e2e_p95s else 0.0,
            "max": round(max(e2e_maxs), 3) if e2e_maxs else 0.0,
        },
        "system_resources": {
            "cpu_process_pct": _stats(cpus),
            "ram_rss_mb": _stats(rams),
        },
        "phase_timeline": phase_timeline,
        "severity_counts": severity_counts,
        "event_code_counts": code_counts,
        "notable_events": critical_or_warn[:50],
    }


def format_flight_report_markdown(report: Dict[str, Any]) -> str:
    cnt = report["counts"]
    alt = report["altitude_agl_m"]
    volt = report["battery_voltage_v"]
    curr = report["battery_current_a"]
    skew = report["time_skew_ms"]
    e2e = report["latency_e2e_ms"]
    cpu = report["system_resources"]["cpu_process_pct"]
    ram = report["system_resources"]["ram_rss_mb"]

    lines = [
        "# GÖKAY İHA — Uçuş Sonu Otomatik Kara Kutu Raporu",
        f"- **Veritabanı:** `{report['db_path']}`",
        f"- **Kayıt Süresi:** `{report['duration_sec']:.3f} s` | **Toplam Olay:** `{cnt['raw_events']}` | **Senkron Paket:** `{cnt['synced_bundles']}` | **Komut:** `{cnt['final_commands']}`",
        f"- **Watchdog Tripped Komutlar:** `{cnt['watchdog_tripped_cmds']}` | **Kepçe Açılış Onayı:** `{cnt['claw_open_approved_cmds']}`",
        "",
        "## 1. Telemetri, Gecikme ve Kaynak İstatistikleri",
        "| Metrik | Ort | P95 | Min / Max | Örnek |",
        "| :--- | :---: | :---: | :---: | :---: |",
        f"| İrtifa AGL (m) | {alt['avg']:.2f} | {alt['p95']:.2f} | {alt['min']:.2f} / {alt['max']:.2f} | {alt['count']} |",
        f"| Batarya Voltajı (V) | {volt['avg']:.2f} | {volt['p95']:.2f} | {volt['min']:.2f} / {volt['max']:.2f} | {volt['count']} |",
        f"| Batarya Akımı (A) | {curr['avg']:.1f} | {curr['p95']:.1f} | {curr['min']:.1f} / {curr['max']:.1f} | {curr['count']} |",
        f"| Sensör Zaman Kayması (ms) | {skew['avg']:.3f} | {skew['p95']:.3f} | {skew['min']:.3f} / {skew['max']:.3f} | {skew['count']} |",
        f"| E2E Komut Gecikmesi (ms) | {e2e['avg_of_samples']:.3f} | {e2e['p95_max']:.3f} | — / {e2e['max']:.3f} | {len(report['phase_timeline'])} faz |",
        f"| Süreç CPU (%) / RAM (MB) | %{cpu['avg']:.2f} / {ram['avg']:.1f} MB | — | Max %{cpu['max']:.2f} / {ram['max']:.1f} MB | {cpu['count']} |",
        "",
        "## 2. Görev Fazı Geçişleri",
        "| # | Faz | Başlangıç (ms) | Bitiş (ms) | Süre (ms) |",
        "| :---: | :--- | :---: | :---: | :---: |",
    ]
    for idx, ph in enumerate(report["phase_timeline"], start=1):
        lines.append(
            f"| {idx} | `{ph['phase']}` | {ph['start_ms']:.1f} | {ph['end_ms']:.1f} | {ph['duration_ms']:.1f} |"
        )
    if not report["phase_timeline"]:
        lines.append("| — | (Faz kaydi bulunamadi) | — | — | — |")

    lines.extend(["", "## 3. Güvenlik Olayları Özeti"])
    if report["severity_counts"]:
        sev_str = ", ".join(f"`{k}={v}`" for k, v in sorted(report["severity_counts"].items()))
        lines.append(f"- **Önem Dağılımı:** {sev_str}")
    if report["notable_events"]:
        lines.append("")
        lines.append("| Zaman (ms) | Önem | Kod | Açıklama |")
        lines.append("| :---: | :---: | :--- | :--- |")
        for ev in report["notable_events"]:
            lines.append(
                f"| {ev['timestamp_ms']:.1f} | **{ev['severity']}** | `{ev['event_code']}` | {ev['description']} |"
            )
    else:
        lines.append("- CRITICAL veya WARNING seviyesinde güvenlik olayı kaydedilmedi.")

    return "\n".join(lines)


def main() -> None:
    ensure_utf8_stdio()
    parser = argparse.ArgumentParser(description="Gökay İHA SQLite Kara Kutu Uçuş Sonu Rapor Üreticisi")
    parser.add_argument("--db", type=str, required=True, help="SQLite kara kutu dosya yolu (.db)")
    parser.add_argument("--out", type=str, default="", help="Markdown rapor çıktı yolu")
    parser.add_argument("--json-out", type=str, default="", help="JSON rapor çıktı yolu")
    args = parser.parse_args()

    rep = generate_flight_report(Path(args.db))
    md = format_flight_report_markdown(rep)
    print(md)

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(md + "\n", encoding="utf-8")
    if args.json_out:
        p = Path(args.json_out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(rep, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
