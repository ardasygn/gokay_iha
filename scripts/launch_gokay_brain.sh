#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-mode1}"
ALGO="${2:-waypoint}"
ALT_M="${3:-10.0}"

WIN_IP="$(ip route show default | awk '{print $3; exit}' 2>/dev/null || true)"
if [ -z "${WIN_IP}" ]; then
  WIN_IP="127.0.0.1"
fi

mkdir -p "${REPO_DIR}/storage/logs"

exec /var/tmp/gokay_clean_build/gokay_gazebo_sitl \
  --mavlink-port 14540 \
  --gcs-ip "" \
  --gcs-port 14550 \
  --vds-host "dronekontrol.ardas.online" \
  --vds-port 14540 \
  --rf-ip "${WIN_IP}" \
  --rf-port 14555 \
  --mode "${MODE}" \
  --algo "${ALGO}" \
  --alt "${ALT_M}" \
  --timeout-sec 0 \
  --db "${REPO_DIR}/storage/logs/gokay_gazebo_native.db"
