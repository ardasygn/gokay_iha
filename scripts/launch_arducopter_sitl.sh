#!/usr/bin/env bash
set -uo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE_PARM="${HOME}/ardupilot_gazebo/config/gazebo-iris-gimbal.parm"
GOKAY_PARM="${REPO_DIR}/gazebo/gokay_sitl.parm"

if [ ! -f "${BASE_PARM}" ]; then
  echo "[!] HATA: ${BASE_PARM} bulunamadi!"
  exec bash
fi
if [ ! -f "${GOKAY_PARM}" ]; then
  echo "[!] HATA: ${GOKAY_PARM} bulunamadi!"
  exec bash
fi

mkdir -p /var/tmp/gokay_sitl_run
cd /var/tmp/gokay_sitl_run

echo "[2/4] ArduCopter SITL baslatiliyor..."
echo "      Defaults: ${BASE_PARM},${GOKAY_PARM}"
"${HOME}/arducopter" \
  --model JSON \
  --home -35.363261,149.165230,584,0 \
  --defaults "${BASE_PARM},${GOKAY_PARM}" \
  --serial0 udpclient:127.0.0.1:14540

echo "[!] ArduCopter SITL sonlandi."
exec bash
