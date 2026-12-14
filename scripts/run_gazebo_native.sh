#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-/var/tmp/gokay_clean_build}"
SITL_RUN_DIR="/var/tmp/gokay_sitl_run"

HEADLESS=0
AUTO_START=0
MODE="mode1"
ALGO="waypoint"
ALT_M="10.0"
TIMEOUT_SEC="0"
GCS_IP=""
GCS_PORT="14550"
RF_PORT="14555"
MAV_PORT="14540"

while [ $# -gt 0 ]; do
  case "$1" in
    --headless)
      HEADLESS=1
      AUTO_START=1
      shift
      ;;
    --auto)
      AUTO_START=1
      shift
      ;;
    --mode)
      MODE="$2"
      shift 2
      ;;
    --algo)
      ALGO="$2"
      shift 2
      ;;
    --alt)
      ALT_M="$2"
      shift 2
      ;;
    --timeout)
      TIMEOUT_SEC="$2"
      shift 2
      ;;
    --gcs-ip)
      GCS_IP="$2"
      shift 2
      ;;
    --gcs-port)
      GCS_PORT="$2"
      shift 2
      ;;
    --rf-port)
      RF_PORT="$2"
      shift 2
      ;;
    --mav-port)
      MAV_PORT="$2"
      shift 2
      ;;
    *)
      echo "Unknown option: $1"
      exit 2
      ;;
  esac
done

if [ -z "${GCS_IP}" ]; then
  GCS_IP="$(awk '/^nameserver /{print $2; exit}' /etc/resolv.conf || true)"
  if [ -z "${GCS_IP}" ]; then
    GCS_IP="127.0.0.1"
  fi
fi

if [ ! -x "${BUILD_DIR}/gokay_gazebo_sitl" ]; then
  echo "[*] gokay_gazebo_sitl binary not found, building first..."
  bash "${ROOT_DIR}/scripts/build_native_wsl.sh" --no-tests
fi

ARDUPILOT_GZ_DIR="${HOME}/ardupilot_gazebo"
ARDUCOPTER_BIN="${HOME}/arducopter"
WORLD_FILE="${ROOT_DIR}/gazebo/gokay_mission_world.sdf"
BASE_PARM="${ARDUPILOT_GZ_DIR}/config/gazebo-iris-gimbal.parm"
GOKAY_PARM="${ROOT_DIR}/gazebo/gokay_sitl.parm"
DB_OUT="${ROOT_DIR}/storage/logs/gokay_gazebo_native.db"

if [ ! -x "${ARDUCOPTER_BIN}" ]; then
  echo "ERROR: ${ARDUCOPTER_BIN} not found!"
  exit 1
fi
if [ ! -f "${BASE_PARM}" ]; then
  echo "ERROR: ${BASE_PARM} not found!"
  exit 1
fi

export GZ_SIM_SYSTEM_PLUGIN_PATH="${ARDUPILOT_GZ_DIR}/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${ARDUPILOT_GZ_DIR}/models:${ARDUPILOT_GZ_DIR}/worlds:${ROOT_DIR}/gazebo:${GZ_SIM_RESOURCE_PATH:-}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"

GZ_PID=""
SITL_PID=""
CTRL_PID=""

cleanup() {
  local rc=$?
  set +e
  if [ -n "${CTRL_PID}" ]; then kill -TERM "${CTRL_PID}" 2>/dev/null || true; fi
  if [ -n "${SITL_PID}" ]; then kill -TERM "${SITL_PID}" 2>/dev/null || true; fi
  if [ -n "${GZ_PID}" ]; then kill -TERM "${GZ_PID}" 2>/dev/null || true; fi
  sleep 1
  if [ -n "${CTRL_PID}" ]; then kill -KILL "${CTRL_PID}" 2>/dev/null || true; fi
  if [ -n "${SITL_PID}" ]; then kill -KILL "${SITL_PID}" 2>/dev/null || true; fi
  if [ -n "${GZ_PID}" ]; then kill -KILL "${GZ_PID}" 2>/dev/null || true; fi
  rm -f /dev/shm/gokay_gz_* 2>/dev/null || true
  exit "${rc}"
}
trap cleanup EXIT INT TERM

mkdir -p "${SITL_RUN_DIR}" "${ROOT_DIR}/storage/logs"

echo "=== [GOKAY New System] Gazebo Harmonic + ArduPilot SITL + Native C11/C++20 ==="
echo "World     : ${WORLD_FILE}"
echo "Algo/Mode : ${ALGO} / ${MODE} / ${ALT_M}m | Timeout: ${TIMEOUT_SEC}s | Headless: ${HEADLESS}"
echo "MAVLink   : UDP ${MAV_PORT} | GCS YKI -> ${GCS_IP}:${GCS_PORT} | RF -> ${GCS_IP}:${RF_PORT}"
echo "Blackbox  : ${DB_OUT}"

if [ "${HEADLESS}" -eq 1 ]; then
  gz sim -s -r "${WORLD_FILE}" >"${SITL_RUN_DIR}/gazebo.log" 2>&1 &
else
  gz sim -r "${WORLD_FILE}" >"${SITL_RUN_DIR}/gazebo.log" 2>&1 &
fi
GZ_PID=$!
sleep 4

if ! kill -0 "${GZ_PID}" 2>/dev/null; then
  echo "ERROR: Gazebo failed to start. Log:"
  cat "${SITL_RUN_DIR}/gazebo.log" || true
  exit 1
fi

(
  cd "${SITL_RUN_DIR}"
  exec "${ARDUCOPTER_BIN}" \
    --model JSON \
    --home -35.363261,149.165230,584,0 \
    --defaults "${BASE_PARM},${GOKAY_PARM}" \
    --serial0 "udpclient:127.0.0.1:${MAV_PORT}" \
    >"${SITL_RUN_DIR}/arducopter.log" 2>&1
) &
SITL_PID=$!
sleep 2

if ! kill -0 "${SITL_PID}" 2>/dev/null; then
  echo "ERROR: ArduCopter SITL failed to start. Log:"
  cat "${SITL_RUN_DIR}/arducopter.log" || true
  exit 1
fi

EXTRA_FLAGS=""
if [ "${AUTO_START}" -eq 1 ]; then
  EXTRA_FLAGS="--auto"
fi

if [ "${AUTO_START}" -eq 1 ]; then
  "${BUILD_DIR}/gokay_gazebo_sitl" \
    --mavlink-port "${MAV_PORT}" \
    --gcs-ip "${GCS_IP}" \
    --gcs-port "${GCS_PORT}" \
    --rf-port "${RF_PORT}" \
    --mode "${MODE}" \
    --algo "${ALGO}" \
    --alt "${ALT_M}" \
    --timeout-sec "${TIMEOUT_SEC}" \
    ${EXTRA_FLAGS} \
    --db "${DB_OUT}" &
  CTRL_PID=$!
  wait "${CTRL_PID}"
  CTRL_PID=""
else
  "${BUILD_DIR}/gokay_gazebo_sitl" \
    --mavlink-port "${MAV_PORT}" \
    --gcs-ip "${GCS_IP}" \
    --gcs-port "${GCS_PORT}" \
    --rf-port "${RF_PORT}" \
    --mode "${MODE}" \
    --algo "${ALGO}" \
    --alt "${ALT_M}" \
    --timeout-sec "${TIMEOUT_SEC}" \
    --db "${DB_OUT}"
fi
