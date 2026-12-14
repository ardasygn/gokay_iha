#!/usr/bin/env python3
"""Verify 1-to-1 parity between config/ardupilot/gokay_failsafe.param,
docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md, and docs/SARTNAME_UYUM_TABLOSU.md.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path
from typing import Dict, List


ROOT = Path(__file__).resolve().parent.parent
PARAM_FILE = ROOT / "config" / "ardupilot" / "gokay_failsafe.param"
FAILSAFE_DOC = ROOT / "docs" / "ARDUPILOT_FAILSAFE_PARAMETRELERI.md"
COMPLIANCE_DOC = ROOT / "docs" / "SARTNAME_UYUM_TABLOSU.md"


def parse_param_file(path: Path) -> Dict[str, float]:
    params: Dict[str, float] = {}
    for line_no, raw_line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if "," not in line:
            raise ValueError(f"{path}:{line_no}: expected NAME,VALUE, got {line!r}")
        name, val_str = [part.strip() for part in line.split(",", 1)]
        if not re.fullmatch(r"[A-Z0-9_]+", name):
            raise ValueError(f"{path}:{line_no}: invalid parameter name {name!r}")
        if name in params:
            raise ValueError(f"{path}:{line_no}: duplicate parameter {name!r}")
        params[name] = float(val_str)
    return params


def parse_doc_param_tables(path: Path) -> Dict[str, float]:
    params: Dict[str, float] = {}
    pattern = re.compile(r"^\|\s*`([A-Z][A-Z0-9_]+)`\s*\|\s*`([^`]+)`\s*\|")
    for line_no, raw_line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        match = pattern.match(raw_line.strip())
        if not match:
            continue
        name, val_str = match.group(1), match.group(2).strip()
        val = float(val_str)
        if name in params:
            raise ValueError(f"{path}:{line_no}: duplicate documented parameter {name!r}")
        params[name] = val
    return params


def verify_all() -> List[str]:
    errors: List[str] = []

    if not PARAM_FILE.is_file():
        return [f"Missing param file: {PARAM_FILE}"]
    if not FAILSAFE_DOC.is_file():
        return [f"Missing failsafe doc: {FAILSAFE_DOC}"]
    if not COMPLIANCE_DOC.is_file():
        return [f"Missing compliance doc: {COMPLIANCE_DOC}"]

    file_params = parse_param_file(PARAM_FILE)
    doc_params = parse_doc_param_tables(FAILSAFE_DOC)

    if not file_params:
        errors.append("gokay_failsafe.param contains zero parameters")

    missing_in_doc = sorted(set(file_params) - set(doc_params))
    extra_in_doc = sorted(set(doc_params) - set(file_params))
    if missing_in_doc:
        errors.append(f"Parameters missing in failsafe doc: {missing_in_doc}")
    if extra_in_doc:
        errors.append(f"Extra parameters in failsafe doc missing from .param: {extra_in_doc}")

    for name in sorted(set(file_params) & set(doc_params)):
        if not math.isclose(file_params[name], doc_params[name], rel_tol=0.0, abs_tol=1e-6):
            errors.append(
                f"Value mismatch for {name}: .param={file_params[name]} vs doc={doc_params[name]}"
            )

    param_text = PARAM_FILE.read_text(encoding="utf-8")
    failsafe_text = FAILSAFE_DOC.read_text(encoding="utf-8")
    for forbidden in ("wgm46", "herelink", "kepce", "kepçe"):
        if re.search(rf"\b{re.escape(forbidden)}\b", param_text, flags=re.IGNORECASE):
            errors.append(f"Forbidden legacy term {forbidden!r} found in {PARAM_FILE}")
        if re.search(rf"\b{re.escape(forbidden)}\b", failsafe_text, flags=re.IGNORECASE):
            errors.append(f"Forbidden legacy term {forbidden!r} found in {FAILSAFE_DOC}")

    if "XR 6S 30A" not in failsafe_text:
        errors.append("Failsafe doc must warn about XR 6S 30A BMS current limit")

    compliance_text = COMPLIANCE_DOC.read_text(encoding="utf-8")
    if "TODO(takım): Şartname madde no" in compliance_text:
        errors.append("Found unresolved TODO(takım): Şartname madde no in compliance doc")
    for idx in range(1, 14):
        req_id = f"GK-REQ-{idx:02d}"
        if req_id not in compliance_text:
            errors.append(f"Missing requirement ID {req_id} in compliance doc")

    return errors


def main() -> int:
    errors = verify_all()
    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1
    params = parse_param_file(PARAM_FILE)
    print(f"OK: {len(params)} ArduPilot parameters and 13 GK-REQ rows verified.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
