"""
GÖKAY İHA TAKIMI - Tek Komutlu Uçuş Kararı Açıklama ve Replay Doğrulama Aracı

SQLite kara kutu veritabanını (`storage/logs/*.db`) salt-okunur inceleyerek:
  "Bu karar neden verildi?" sorusunu yanıtlayan nedensel raporu üretir:
  sensör verisi + sağlık skoru, aktif görev fazı, komut kaynağı, güvenlik amiri kararı ve sonuç.
Opsiyonel `--replay-verify` ile ham sensör akışını `BlackBoxSqlLogger.replay()` üzerinden
yeniden oynatarak deterministik zaman eşlemesini doğrular.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple, Union

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import SYNC_TOLERANCE_MS, Topics
from core.centroid_tf import CentroidTransformEngine
from core.messages import SyncedSensorBundle
from core.pubsub import PubSubBus
from core.terminal import ensure_utf8_stdio
from core.time_synchronizer import TimeSynchronizer
from storage.sql_logger import BlackBoxSqlLogger


def _open_readonly(db_path: Path) -> sqlite3.Connection:
    ro_uri = f"file:{db_path.resolve().as_posix()}?mode=ro"
    conn = sqlite3.connect(ro_uri, uri=True)
    conn.row_factory = sqlite3.Row
    return conn


def _table_names(conn: sqlite3.Connection) -> set:
    rows = conn.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()
    return {str(r[0]) for r in rows}


def build_flight_explanation(
    db_path: Union[str, Path],
    *,
    max_rows: int = 25,
) -> Dict[str, Any]:
    src = Path(db_path).resolve()
    if not src.exists():
        raise FileNotFoundError(f"SQLite kara kutu dosyasi bulunamadi: {src}")

    conn = _open_readonly(src)
    try:
        tables = _table_names(conn)

        raw_count = int(conn.execute("SELECT COUNT(*) FROM raw_events").fetchone()[0]) if "raw_events" in tables else 0
        bundles = (
            [dict(r) for r in conn.execute("SELECT * FROM synced_bundles ORDER BY bundle_id ASC").fetchall()]
            if "synced_bundles" in tables
            else []
        )
        commands = (
            [dict(r) for r in conn.execute("SELECT * FROM final_commands ORDER BY id ASC").fetchall()]
            if "final_commands" in tables
            else []
        )
        safety_events = (
            [dict(r) for r in conn.execute("SELECT * FROM safety_events ORDER BY id ASC").fetchall()]
            if "safety_events" in tables
            else []
        )
        audits = (
            [dict(r) for r in conn.execute("SELECT * FROM decision_audit ORDER BY id ASC").fetchall()]
            if "decision_audit" in tables
            else []
        )
    finally:
        conn.close()

    visited_phases: List[str] = []
    for row in (audits or commands):
        ph = str(row.get("mission_phase") or "")
        if ph and (not visited_phases or visited_phases[-1] != ph):
            visited_phases.append(ph)

    decisions: List[Dict[str, Any]] = []
    if audits:
        selected_audits = audits
        if len(selected_audits) > max_rows and max_rows > 2:
            # Faz geçişlerini, müdahaleleri ve kepçe değişimlerini mutlaka koru
            pinned: List[Dict[str, Any]] = []
            for idx, r in enumerate(selected_audits):
                if (
                    idx == 0
                    or idx == len(selected_audits) - 1
                    or str(r.get("safety_action", "PASS")) != "PASS"
                    or bool(r.get("claw_open_approved"))
                    or (selected_audits[idx - 1].get("mission_phase") != r.get("mission_phase"))
                ):
                    pinned.append(r)
            selected_audits = pinned[:max_rows]
        for r in selected_audits:
            reasons_raw = r.get("reason_codes_json") or "[]"
            try:
                reasons_list = json.loads(reasons_raw)
            except Exception:
                reasons_list = [str(reasons_raw)]
            decisions.append(
                {
                    "timestamp_ms": round(float(r["timestamp_ms"]), 1),
                    "mission_phase": r["mission_phase"],
                    "dominant_source": r["dominant_source"],
                    "raw_request": (
                        f"v=({r['raw_vx_mps']:+.2f},{r['raw_vy_mps']:+.2f},{r['raw_vz_mps']:+.2f}), "
                        f"rel={bool(r['raw_release_req'])}"
                    ),
                    "sensor_state": (
                        f"alt={r['altitude_agl_m']:.2f}m, N={r['north_m']:.1f}m, "
                        f"obs={r['obstacle_dist_m']:.2f}m, V={r['battery_v']:.1f}V, {r['sensor_health_summary']}"
                    ),
                    "safety_action": r["safety_action"],
                    "reason_codes": reasons_list,
                    "final_output": (
                        f"v=({r['final_vx_mps']:+.2f},{r['final_vy_mps']:+.2f},{r['final_vz_mps']:+.2f}), "
                        f"PWM={r['claw_pwm']}"
                    ),
                }
            )
    elif commands:
        # Eski kayıtlarla geriye dönük uyumluluk (ör. gokay_gazebo_flight.db)
        step = max(1, len(commands) // max(1, max_rows))
        b_idx = 0
        for idx, cmd in enumerate(commands):
            if (
                idx % step != 0
                and idx != 0
                and idx != len(commands) - 1
                and not cmd.get("watchdog_tripped")
                and not cmd.get("ika_claw_open_approved")
            ):
                continue
            ts = float(cmd["timestamp_ms"])
            while b_idx + 1 < len(bundles) and float(bundles[b_idx + 1]["sync_timestamp_ms"]) <= ts:
                b_idx += 1
            b = bundles[b_idx] if bundles else {}
            alt_val = float(b.get("centroid_altitude_agl_m", 0.0) or 0.0)
            n_val = float(b.get("centroid_north_m", 0.0) or 0.0)
            obs_val = float(b.get("obstacle_dist_m", 99.0) or 99.0)
            action = "WATCHDOG_EMERGENCY_HOLD" if cmd.get("watchdog_tripped") else (
                "INTERLOCK_APPROVED" if cmd.get("ika_claw_open_approved") else "PASS"
            )
            decisions.append(
                {
                    "timestamp_ms": round(ts, 1),
                    "mission_phase": cmd["mission_phase"],
                    "dominant_source": cmd["dominant_source"],
                    "raw_request": f"score={cmd['combined_effective_score']:.1f}, brake={cmd['applied_braking_factor']:.2f}",
                    "sensor_state": f"alt={alt_val:.2f}m, N={n_val:.1f}m, obs={obs_val:.2f}m",
                    "safety_action": action,
                    "reason_codes": [action] if action != "PASS" else [],
                    "final_output": (
                        f"v=({cmd['vx_mps']:+.2f},{cmd['vy_mps']:+.2f},{cmd['vz_mps']:+.2f}), "
                        f"PWM={1900 if cmd['ika_claw_open_approved'] else 1100}"
                    ),
                }
            )
            if len(decisions) >= max_rows:
                break

    release_approved = sum(1 for c in commands if c.get("ika_claw_open_approved"))
    watchdog_trips = sum(1 for e in safety_events if e.get("event_code") == "WATCHDOG_TIMEOUT")
    interlock_denials = sum(1 for e in safety_events if e.get("event_code") == "INTERLOCK_CLAW_DENIED")
    release_lockouts = sum(1 for e in safety_events if "LOCKOUT" in str(e.get("event_code", "")))

    return {
        "db_path": str(src),
        "raw_event_count": raw_count,
        "synced_bundle_count": len(bundles),
        "final_command_count": len(commands),
        "decision_audit_count": len(audits),
        "safety_event_count": len(safety_events),
        "visited_phases": visited_phases,
        "release_approved_commands": release_approved,
        "interlock_denials": interlock_denials,
        "release_lockouts": release_lockouts,
        "watchdog_trips": watchdog_trips,
        "safety_events": [
            {
                "timestamp_ms": round(float(e["timestamp_ms"]), 1),
                "severity": e["severity"],
                "event_code": e["event_code"],
                "description": e["description"],
            }
            for e in safety_events[:30]
        ],
        "decisions": decisions,
    }


def verify_sqlite_replay(db_path: Union[str, Path]) -> Dict[str, Any]:
    """
    Orijinal veritabanını salt-okunur (.backup ile geçici kopya) koruyarak
    `BlackBoxSqlLogger.replay()` ile ham sensör akışını tekrar oynatır.
    """
    src = Path(db_path).resolve()
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_db = Path(tmpdir) / src.name
        ro_uri = f"file:{src.as_posix()}?mode=ro"
        src_conn = sqlite3.connect(ro_uri, uri=True)
        try:
            dst_conn = sqlite3.connect(str(tmp_db))
            try:
                src_conn.backup(dst_conn)
            finally:
                dst_conn.close()
        finally:
            src_conn.close()

        replay_bus = PubSubBus()
        tf_engine = CentroidTransformEngine()
        sync_engine = TimeSynchronizer(replay_bus, tf_engine=tf_engine)
        replayed_bundles: List[SyncedSensorBundle] = []
        replay_bus.subscribe(Topics.SYNCED_BUNDLE, replayed_bundles.append)

        reader = BlackBoxSqlLogger(
            bus=PubSubBus(),
            db_filename=tmp_db.name,
            log_dir=str(tmp_db.parent),
            auto_start=False,
        )
        replayed_events = reader.replay(replay_bus, realtime=False)

    stats = sync_engine.stats
    passed = (
        replayed_events > 0
        and stats["synced_bundles_published"] > 0
        and stats["skew_max_ms"] <= SYNC_TOLERANCE_MS
    )
    return {
        "replayed_sensor_events": replayed_events,
        "replayed_synced_bundles": len(replayed_bundles),
        "skew_avg_ms": stats["skew_avg_ms"],
        "skew_p95_ms": stats["skew_p95_ms"],
        "skew_max_ms": stats["skew_max_ms"],
        "passed": passed,
    }


def format_explanation_markdown(
    summary: Dict[str, Any],
    replay: Optional[Dict[str, Any]] = None,
) -> str:
    lines = [
        "# GOKAY IHA - Ucus Sonu Nedensel Karar Raporu ('Bu Karar Neden Verildi?')",
        "",
        f"- **Veritabani:** `{summary['db_path']}`",
        f"- **Gezilen Gorev Fazlari:** `{' -> '.join(summary['visited_phases']) if summary['visited_phases'] else 'YOK'}`",
        (
            f"- **Kayit Hacmi:** ham=`{summary['raw_event_count']}`, paket=`{summary['synced_bundle_count']}`, "
            f"komut=`{summary['final_command_count']}`, karar_denetimi=`{summary['decision_audit_count']}`"
        ),
        (
            f"- **Guvenlik Sayaclari:** kepce_onay=`{summary['release_approved_commands']}`, "
            f"interlock_red=`{summary['interlock_denials']}`, ayirma_kilit=`{summary['release_lockouts']}`, "
            f"watchdog=`{summary['watchdog_trips']}`"
        ),
        "",
        "## 1. Kronolojik Guvenlik ve Faz Olaylari",
        "",
    ]
    if summary["safety_events"]:
        for ev in summary["safety_events"]:
            lines.append(f"- `[t={ev['timestamp_ms']:.1f} ms]` **[{ev['severity']}] {ev['event_code']}**: {ev['description']}")
    else:
        lines.append("- (Guvenlik olayi kaydedilmedi)")

    lines.extend(
        [
            "",
            "## 2. 'Bu Karar Neden Verildi?' Nedensel Karar Tablosu",
            "",
            "| Zaman (ms) | Faz | Sensor Durumu | Kaynak & Ham Istek | Guvenlik Amiri | Nihai Sonuc |",
            "|---:|---|---|---|---|---|",
        ]
    )
    for d in summary["decisions"]:
        lines.append(
            f"| {d['timestamp_ms']:.1f} | {d['mission_phase']} | {d['sensor_state']} | "
            f"{d['dominant_source']} ({d['raw_request']}) | {d['safety_action']} | {d['final_output']} |"
        )

    if replay is not None:
        lines.extend(
            [
                "",
                "## 3. BlackBox Replay Dogrulama Sonucu",
                "",
                f"- **Tekrar Oynatilan Ham Olay:** `{replay['replayed_sensor_events']}`",
                f"- **Yeniden Uretilen Senkron Paket:** `{replay['replayed_synced_bundles']}`",
                f"- **Skew (ms):** avg=`{replay['skew_avg_ms']}`, p95=`{replay['skew_p95_ms']}`, max=`{replay['skew_max_ms']}`",
                f"- **Replay Durumu:** `{'PASS' if replay['passed'] else 'FAIL'}`",
            ]
        )
    return "\n".join(lines)


def main() -> int:
    ensure_utf8_stdio()
    parser = argparse.ArgumentParser(
        description="GOKAY IHA kara kutu SQLite kaydindan 'Bu karar neden verildi?' raporu uretir."
    )
    parser.add_argument("--db", type=Path, required=True, help="SQLite kara kutu veritabani (.db) yolu.")
    parser.add_argument("--replay-verify", action="store_true", help="Ham sensor olaylarini tekrar oynatarak dogrular.")
    parser.add_argument("--max-rows", type=int, default=25, help="Tabloda gosterilecek en fazla karar satiri.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Markdown rapor cikti dosyasi.")
    parser.add_argument("--json-out", type=Path, default=None, help="JSON cikti dosyasi.")
    args = parser.parse_args()

    summary = build_flight_explanation(args.db, max_rows=max(5, int(args.max_rows)))
    replay = verify_sqlite_replay(args.db) if args.replay_verify else None
    md_text = format_explanation_markdown(summary, replay)
    print(md_text)

    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(md_text, encoding="utf-8")

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(
            json.dumps({"summary": summary, "replay": replay}, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )

    ok = summary["synced_bundle_count"] > 0 and (replay is None or bool(replay["passed"]))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
