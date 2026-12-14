#!/usr/bin/env bash
set -uo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${HOME}/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${HOME}/ardupilot_gazebo/models:${HOME}/ardupilot_gazebo/worlds:${REPO_DIR}/gazebo:${GZ_SIM_RESOURCE_PATH:-}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"

echo "[1/4] Gazebo Harmonic baslatiliyor: ${REPO_DIR}/gazebo/gokay_mission_world.sdf"
gz sim -v3 -r "${REPO_DIR}/gazebo/gokay_mission_world.sdf"
echo "[!] Gazebo sonlandi. Terminali kapatmak icin Enter/Ctrl+C kullanin."
exec bash
