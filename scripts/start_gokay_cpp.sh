#!/usr/bin/env bash
set -euo pipefail

BIN_DIR="${GOKAY_BIN_DIR:-/opt/gokay/bin}"
RUN_DIR="${GOKAY_RUN_DIR:-/run/gokay}"
SHM_PREFIX="${GOKAY_SHM_PREFIX:-gokay_}"

if [[ "${1:-}" == "--check" ]]; then
    echo "=== GOKAY Native Runtime Hierarchy Check ==="
    "${BIN_DIR}/gokay_launcher" --bin-dir "${BIN_DIR}" --verify-plan
    py_flight_cnt=$(ps -ef | grep -E 'python3?.*(main\.py|run_multiprocess\.py|gokay)' | grep -v grep | wc -l || true)
    echo "Active Python flight processes: ${py_flight_cnt}"
    for proc in gokay_safetyd gokay_pixhawk_mavlink gokay_flight_core gokay_vision_proc gokay_camd gokay_core0_services; do
        pid=$(pgrep -x "${proc}" || true)
        if [[ -n "${pid}" ]]; then
            taskset -p "${pid}" || true
            chrt -p "${pid}" || true
        fi
    done
    exit 0
fi

"${BIN_DIR}/gokay_preinit" --shm-prefix "${SHM_PREFIX}" --run-dir "${RUN_DIR}"
exec "${BIN_DIR}/gokay_launcher" --bin-dir "${BIN_DIR}" --run-dir "${RUN_DIR}" --shm-prefix "${SHM_PREFIX}"
