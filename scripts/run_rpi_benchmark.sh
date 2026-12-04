#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

mkdir -p storage/logs
REPORT_TXT="storage/logs/rpi_hardware_info.txt"

{
  echo "=== GOKAY IHA RASPBERRY PI SAHA PERFORMANS RAPORU ==="
  echo "Tarih: $(date -Is)"
  if [ -r /proc/device-tree/model ]; then
    echo "Model: $(tr -d '\0' < /proc/device-tree/model)"
  fi
  echo "Kernel: $(uname -a)"
  if [ -r /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor ]; then
    echo "CPU Governor: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor)"
  fi
  if command -v vcgencmd >/dev/null 2>&1; then
    echo "SoC Temp: $(vcgencmd measure_temp)"
    echo "Throttled: $(vcgencmd get_throttled)"
    echo "GPU Mem: $(vcgencmd get_mem gpu)"
  fi
} | tee "$REPORT_TXT"

echo "[1/2] inproc modu olculuyor..."
python3 scripts/benchmark_performance.py \
  --mode inproc \
  --mode-duration-sec 3.0 \
  --realistic-vision \
  --json-out storage/logs/rpi_benchmark_inproc.json \
  --markdown-out storage/logs/rpi_benchmark_inproc.md

echo "[2/2] multiprocess (ZeroMQ IPC) modu olculuyor..."
python3 scripts/benchmark_performance.py \
  --mode multiprocess \
  --mode-duration-sec 3.0 \
  --realistic-vision \
  --json-out storage/logs/rpi_benchmark_multiprocess.json \
  --markdown-out storage/logs/rpi_benchmark_multiprocess.md

echo ""
echo "[+] Raspberry Pi raporlari kaydedildi: storage/logs/rpi_benchmark_inproc.md & rpi_benchmark_multiprocess.md"
