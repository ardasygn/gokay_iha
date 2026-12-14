#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

# ==============================================================================
# GOKAY UAV - Issue #19 Native C11/C++20 Raspberry Pi 4 Benchmark & Gate Runner
# Outputs:
#   storage/logs/rpi_native_benchmark_report.md
#   storage/logs/rpi_native_benchmark_report.json
# ==============================================================================

BUILD_DIR="${BUILD_DIR:-}"
if [[ -z "${BUILD_DIR}" ]]; then
  for cand in "build-rpi4" "build" "cmake-build-release"; do
    if [[ -d "${cand}" ]]; then
      BUILD_DIR="${cand}"
      break
    fi
  done
fi
BIN_DIR="${BIN_DIR:-/opt/gokay/bin}"
BENCH_DURATION_SEC="${BENCH_DURATION_SEC:-600}"
NCNN_BENCH_BIN="${NCNN_BENCH_BIN:-}"
NCNN_MODEL_DIR="${NCNN_MODEL_DIR:-storage/models/ncnn}"
LOG_DIR="${LOG_DIR:-storage/logs}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --build-dir)
      BUILD_DIR="${2:-}"
      shift 2
      ;;
    --bin-dir)
      BIN_DIR="${2:-}"
      shift 2
      ;;
    --duration-sec)
      BENCH_DURATION_SEC="${2:-600}"
      shift 2
      ;;
    --ncnn-bench)
      NCNN_BENCH_BIN="${2:-}"
      shift 2
      ;;
    --model-dir)
      NCNN_MODEL_DIR="${2:-}"
      shift 2
      ;;
    -h|--help)
      cat <<'EOF'
Usage: scripts/run_rpi_benchmark.sh [OPTIONS]
  --build-dir DIR      CMake build directory for CTest/binaries (env: BUILD_DIR)
  --bin-dir DIR        Installed native binaries dir (default: /opt/gokay/bin)
  --duration-sec SEC   cyclictest Core 3 duration in seconds (default: 600)
  --ncnn-bench BIN     Optional NCNN bench binary (env: NCNN_BENCH_BIN)
  --model-dir DIR      Optional NCNN .param/.bin directory (env: NCNN_MODEL_DIR)
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

mkdir -p "$LOG_DIR"
REPORT_MD="${LOG_DIR}/rpi_native_benchmark_report.md"
REPORT_JSON="${LOG_DIR}/rpi_native_benchmark_report.json"
HW_TXT="${LOG_DIR}/rpi_hardware_info.txt"

TIMESTAMP_ISO="$(date -Is)"
KERNEL_UNAME="$(uname -a)"
HOST_ARCH="$(uname -m)"

HW_MODEL="unknown"
if [[ -r /proc/device-tree/model ]]; then
  HW_MODEL="$(tr -d '\0' < /proc/device-tree/model)"
fi

CPU_GOVERNOR="unavailable"
if [[ -r /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor ]]; then
  CPU_GOVERNOR="$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor)"
fi

CMDLINE_PATH="not_found"
CMDLINE_CONTENT="unavailable"
ISOLCPUS_OK="false"
NOHZ_FULL_OK="false"
RCU_NOCBS_OK="false"
IRQAFFINITY_OK="false"
for p in /boot/firmware/cmdline.txt /boot/cmdline.txt /proc/cmdline; do
  if [[ -r "$p" ]]; then
    CMDLINE_PATH="$p"
    CMDLINE_CONTENT="$(tr '\n' ' ' < "$p" | sed 's/[[:space:]]\+$//')"
    break
  fi
done
if [[ "$CMDLINE_CONTENT" == *"isolcpus="* ]]; then ISOLCPUS_OK="true"; fi
if [[ "$CMDLINE_CONTENT" == *"nohz_full="* ]]; then NOHZ_FULL_OK="true"; fi
if [[ "$CMDLINE_CONTENT" == *"rcu_nocbs="* ]]; then RCU_NOCBS_OK="true"; fi
if [[ "$CMDLINE_CONTENT" == *"irqaffinity="* ]]; then IRQAFFINITY_OK="true"; fi

BOOT_CONFIG_PATH="not_found"
ENABLE_TVOUT_STATE="not_configured"
for cfg in /boot/firmware/config.txt /boot/config.txt; do
  if [[ -r "$cfg" ]]; then
    BOOT_CONFIG_PATH="$cfg"
    tv_line="$(grep -E '^[[:space:]]*enable_tvout=' "$cfg" | tail -n 1 || true)"
    if [[ -n "$tv_line" ]]; then
      ENABLE_TVOUT_STATE="${tv_line// /}"
    else
      ENABLE_TVOUT_STATE="unset (default=0)"
    fi
    break
  fi
done

VCGENCMD_AVAILABLE="false"
SOC_TEMP_PRE="unavailable"
THROTTLED_PRE="unavailable"
GPU_MEM="unavailable"
if command -v vcgencmd >/dev/null 2>&1; then
  VCGENCMD_AVAILABLE="true"
  SOC_TEMP_PRE="$(vcgencmd measure_temp 2>/dev/null || echo "error")"
  THROTTLED_PRE="$(vcgencmd get_throttled 2>/dev/null || echo "error")"
  GPU_MEM="$(vcgencmd get_mem gpu 2>/dev/null || echo "error")"
fi

# ------------------------------------------------------------------------------
# 1. gokay_launcher --verify-plan & Zero Python Flight Check
# ------------------------------------------------------------------------------
LAUNCHER_BIN=""
for cand in "${BIN_DIR}/gokay_launcher" "${BUILD_DIR:+${BUILD_DIR}/gokay_launcher}"; do
  if [[ -n "$cand" && -x "$cand" ]]; then
    LAUNCHER_BIN="$cand"
    break
  fi
done

LAUNCHER_VERIFY_STATUS="SKIPPED"
LAUNCHER_VERIFY_OUTPUT="gokay_launcher binary not found"
if [[ -n "$LAUNCHER_BIN" ]]; then
  set +e
  LAUNCHER_VERIFY_OUTPUT="$("$LAUNCHER_BIN" --bin-dir "$BIN_DIR" --verify-plan 2>&1)"
  launcher_rc=$?
  set -e
  if [[ $launcher_rc -eq 0 ]]; then
    LAUNCHER_VERIFY_STATUS="PASS"
  else
    LAUNCHER_VERIFY_STATUS="FAIL (exit=$launcher_rc)"
  fi
fi

PYTHON_FLIGHT_PROCS="$(ps -ef | grep -E 'python3?.*(runtime/main\.py|run_multiprocess\.py|gokay)' | grep -v grep | wc -l | tr -d '[:space:]' || true)"
[[ -z "${PYTHON_FLIGHT_PROCS}" ]] && PYTHON_FLIGHT_PROCS="0"

# ------------------------------------------------------------------------------
# 2. Native CTest Subset (if BUILD_DIR exists)
# ------------------------------------------------------------------------------
CTEST_STATUS="SKIPPED"
CTEST_SUMMARY="BUILD_DIR not set or does not exist"
CTEST_REGEX='^(test_shm_abi_c|test_shm_abi_cpp|test_clock|test_shm_bus|test_safety_daemon|test_flight_core|test_vision_tracker_ncnn|test_launcher)$'
if [[ -n "$BUILD_DIR" && -d "$BUILD_DIR" ]] && command -v ctest >/dev/null 2>&1; then
  set +e
  CTEST_RAW="$({ ctest --test-dir "$BUILD_DIR" --output-on-failure -R "$CTEST_REGEX"; } 2>&1)"
  ctest_rc=$?
  set -e
  CTEST_SUMMARY="$(printf '%s\n' "$CTEST_RAW" | grep -E 'tests passed|Total Test time' | tr '\n' ';' | sed 's/;$/ /')"
  if [[ -z "$CTEST_SUMMARY" ]]; then
    CTEST_SUMMARY="$(printf '%s\n' "$CTEST_RAW" | tail -n 5 | tr '\n' ' ')"
  fi
  if [[ $ctest_rc -eq 0 ]]; then
    CTEST_STATUS="PASS"
  else
    CTEST_STATUS="FAIL (exit=$ctest_rc)"
  fi
fi

# ------------------------------------------------------------------------------
# 3. Core 3 RT Latency Benchmark (cyclictest Core 3 SCHED_FIFO prio 80)
# ------------------------------------------------------------------------------
CYCLICTEST_STATUS="SKIPPED"
CYCLICTEST_CMD="cyclictest -m -a 3 -t 1 -p 80 -i 1000 -D ${BENCH_DURATION_SEC}"
CYCLICTEST_MIN_US="null"
CYCLICTEST_AVG_US="null"
CYCLICTEST_MAX_US="null"
CYCLICTEST_RAW="cyclictest not installed"

if command -v cyclictest >/dev/null 2>&1; then
  set +e
  CYCLICTEST_RAW="$(cyclictest -m -a 3 -t 1 -p 80 -i 1000 -D "${BENCH_DURATION_SEC}" 2>&1)"
  cyc_rc=$?
  set -e
  if [[ $cyc_rc -eq 0 ]]; then
    # Parse line like: T: 0 (1234) P:80 I:1000 C: 600000 Min: 4 Act: 11 Avg: 9 Max: 42
    cyc_line="$(printf '%s\n' "$CYCLICTEST_RAW" | grep -E 'Min:.*Avg:.*Max:' | tail -n 1 || true)"
    if [[ -n "$cyc_line" ]]; then
      CYCLICTEST_MIN_US="$(printf '%s' "$cyc_line" | sed -n 's/.*Min:[[:space:]]*\([0-9]\+\).*/\1/p')"
      CYCLICTEST_AVG_US="$(printf '%s' "$cyc_line" | sed -n 's/.*Avg:[[:space:]]*\([0-9]\+\).*/\1/p')"
      CYCLICTEST_MAX_US="$(printf '%s' "$cyc_line" | sed -n 's/.*Max:[[:space:]]*\([0-9]\+\).*/\1/p')"
      [[ -z "$CYCLICTEST_MIN_US" ]] && CYCLICTEST_MIN_US="null"
      [[ -z "$CYCLICTEST_AVG_US" ]] && CYCLICTEST_AVG_US="null"
      [[ -z "$CYCLICTEST_MAX_US" ]] && CYCLICTEST_MAX_US="null"
      CYCLICTEST_STATUS="PASS"
    else
      CYCLICTEST_STATUS="COMPLETED_NO_PARSE"
    fi
  else
    CYCLICTEST_STATUS="FAIL_OR_EPERM (exit=$cyc_rc)"
  fi
fi

# ------------------------------------------------------------------------------
# 4. NCNN INT8 vs FP32 and 320 vs 416 Benchmark Slots (Core 1-2, num_threads=2)
# ------------------------------------------------------------------------------
if [[ -z "$NCNN_BENCH_BIN" ]]; then
  for cand in "$(command -v benchncnn 2>/dev/null || true)" "/opt/gokay/bin/benchncnn" "${BUILD_DIR:+${BUILD_DIR}/benchncnn}"; do
    if [[ -n "$cand" && -x "$cand" ]]; then
      NCNN_BENCH_BIN="$cand"
      break
    fi
  done
fi

run_ncnn_slot() {
  local slot_name="$1"
  local input_size="$2"
  local precision="$3"
  local param_file="${NCNN_MODEL_DIR}/${slot_name}.param"
  local status="SKIPPED"
  local avg_ms="null"
  local note="benchncnn or model param missing"

  if [[ -n "$NCNN_BENCH_BIN" && -x "$NCNN_BENCH_BIN" && -r "$param_file" ]]; then
    set +e
    local out
    out="$(taskset -c 1,2 "$NCNN_BENCH_BIN" 16 2 0 -1 0 "$param_file" "[${input_size},${input_size},3]" 2>&1)"
    local rc=$?
    set -e
    if [[ $rc -eq 0 ]]; then
      local parsed
      parsed="$(printf '%s\n' "$out" | grep -Eo 'avg[[:space:]]*=[[:space:]]*[0-9]+(\.[0-9]+)?' | tail -n 1 | grep -Eo '[0-9]+(\.[0-9]+)?' || true)"
      if [[ -n "$parsed" ]]; then
        avg_ms="$parsed"
        status="PASS"
        note="measured on Core 1-2 (threads=2)"
      else
        status="COMPLETED_NO_PARSE"
        note="ran benchncnn but avg_ms pattern not matched"
      fi
    else
      status="FAIL (exit=$rc)"
      note="benchncnn failed"
    fi
  elif [[ ! -r "$param_file" ]]; then
    note="missing ${param_file} (expected ${precision} ${input_size}x${input_size} model)"
  fi

  printf '%s|%s|%s|%s|%s|%s\n' "$slot_name" "$input_size" "$precision" "$status" "$avg_ms" "$note"
}

NCNN_SLOT_FP32_320="$(run_ncnn_slot "yolov8n_fp32_320" "320" "FP32")"
NCNN_SLOT_INT8_320="$(run_ncnn_slot "yolov8n_int8_320" "320" "INT8")"
NCNN_SLOT_FP32_416="$(run_ncnn_slot "yolov8n_fp32_416" "416" "FP32")"
NCNN_SLOT_INT8_416="$(run_ncnn_slot "yolov8n_int8_416" "416" "INT8")"

# ------------------------------------------------------------------------------
# 5. GStreamer libcamerasrc + Hardware Encoder Pipeline Check
# ------------------------------------------------------------------------------
GST_INSPECT_STATUS="SKIPPED"
LIBCAMERASRC_OK="false"
LIBCAMERA_MANUAL_AF_PROP="false"
V4L2H264ENC_OK="false"
SHMSINK_OK="false"
SHMSRC_OK="false"
RTSPCLIENTSINK_OK="false"

if command -v gst-inspect-1.0 >/dev/null 2>&1; then
  GST_INSPECT_STATUS="CHECKED"
  if gst_libcam_out="$(gst-inspect-1.0 libcamerasrc 2>/dev/null)"; then
    LIBCAMERASRC_OK="true"
    if printf '%s\n' "$gst_libcam_out" | grep -q 'af-mode' && printf '%s\n' "$gst_libcam_out" | grep -q 'lens-position'; then
      LIBCAMERA_MANUAL_AF_PROP="true"
    fi
  fi
  if gst-inspect-1.0 v4l2h264enc >/dev/null 2>&1; then V4L2H264ENC_OK="true"; fi
  if gst-inspect-1.0 shmsink >/dev/null 2>&1; then SHMSINK_OK="true"; fi
  if gst-inspect-1.0 shmsrc >/dev/null 2>&1; then SHMSRC_OK="true"; fi
  if gst-inspect-1.0 rtspclientsink >/dev/null 2>&1; then RTSPCLIENTSINK_OK="true"; fi
fi

SOC_TEMP_POST="$SOC_TEMP_PRE"
THROTTLED_POST="$THROTTLED_PRE"
if [[ "$VCGENCMD_AVAILABLE" == "true" ]]; then
  SOC_TEMP_POST="$(vcgencmd measure_temp 2>/dev/null || echo "error")"
  THROTTLED_POST="$(vcgencmd get_throttled 2>/dev/null || echo "error")"
fi

# Write legacy hardware info text summary alongside the primary MD/JSON reports
{
  echo "=== GOKAY UAV RASPBERRY PI 4 HARDWARE & NATIVE BENCHMARK INFO ==="
  echo "Timestamp: $TIMESTAMP_ISO"
  echo "Model: $HW_MODEL"
  echo "Arch: $HOST_ARCH"
  echo "Kernel: $KERNEL_UNAME"
  echo "CPU Governor: $CPU_GOVERNOR"
  echo "Cmdline ($CMDLINE_PATH): $CMDLINE_CONTENT"
  echo "Config ($BOOT_CONFIG_PATH) enable_tvout: $ENABLE_TVOUT_STATE"
  echo "Pre SoC Temp: $SOC_TEMP_PRE | Post SoC Temp: $SOC_TEMP_POST"
  echo "Pre Throttled: $THROTTLED_PRE | Post Throttled: $THROTTLED_POST"
  echo "GPU Mem: $GPU_MEM"
  echo "Python flight processes: $PYTHON_FLIGHT_PROCS"
} > "$HW_TXT"

# ------------------------------------------------------------------------------
# 6. Emit Markdown Report
# ------------------------------------------------------------------------------
{
  echo "# GÖKAY İHA — Raspberry Pi 4 Native C11/C++20 Benchmark Raporu (Issue #19)"
  echo ""
  echo "- **Tarih:** \`${TIMESTAMP_ISO}\`"
  echo "- **Platform Modeli:** \`${HW_MODEL}\` (\`${HOST_ARCH}\`)"
  echo "- **Çekirdek (Kernel):** \`${KERNEL_UNAME}\`"
  echo "- **CPU Governor:** \`${CPU_GOVERNOR}\`"
  echo "- **RT Cmdline (\`${CMDLINE_PATH}\`):** \`${CMDLINE_CONTENT}\`"
  echo "  - \`isolcpus\`: \`${ISOLCPUS_OK}\`, \`nohz_full\`: \`${NOHZ_FULL_OK}\`, \`rcu_nocbs\`: \`${RCU_NOCBS_OK}\`, \`irqaffinity\`: \`${IRQAFFINITY_OK}\`"
  echo "- **Boot Config (\`${BOOT_CONFIG_PATH}\`):** \`enable_tvout=${ENABLE_TVOUT_STATE}\`"
  echo "- **Termal / Güç (\`vcgencmd\`):**"
  echo "  - Başlangıç: Temp \`${SOC_TEMP_PRE}\`, Throttled \`${THROTTLED_PRE}\`, GPU Mem \`${GPU_MEM}\`"
  echo "  - Bitiş: Temp \`${SOC_TEMP_POST}\`, Throttled \`${THROTTLED_POST}\`"
  echo "- **Aktif Python Uçuş Süreci:** \`${PYTHON_FLIGHT_PROCS}\` (Hedef: \`0\`)"
  echo ""
  echo "## 1. Native Plan & Birim Test Kapısı"
  echo ""
  echo "| Kontrol | Durum | Özet |"
  echo "| :--- | :---: | :--- |"
  echo "| \`gokay_launcher --verify-plan\` | \`${LAUNCHER_VERIFY_STATUS}\` | \`${LAUNCHER_BIN:-not_found}\` |"
  echo "| Native CTest Alt Kümesi (\`${BUILD_DIR:-none}\`) | \`${CTEST_STATUS}\` | \`${CTEST_SUMMARY}\` |"
  echo ""
  echo "## 2. Core 3 RT Zamanlama (\`cyclictest\` SCHED_FIFO=80, ${BENCH_DURATION_SEC}s)"
  echo ""
  echo "- **Komut:** \`${CYCLICTEST_CMD}\`"
  echo "- **Durum:** \`${CYCLICTEST_STATUS}\`"
  echo "- **Ölçüm (us):** Min=\`${CYCLICTEST_MIN_US}\`, Avg=\`${CYCLICTEST_AVG_US}\`, Max=\`${CYCLICTEST_MAX_US}\`"
  echo ""
  echo "## 3. NCNN Çıkarım Slotları (Core 1–2, \`num_threads=2\`)"
  echo ""
  echo "| Slot | Giriş | Hassasiyet | Durum | Ort (ms) | Not |"
  echo "| :--- | :---: | :---: | :---: | :---: | :--- |"
  for slot_rec in "$NCNN_SLOT_FP32_320" "$NCNN_SLOT_INT8_320" "$NCNN_SLOT_FP32_416" "$NCNN_SLOT_INT8_416"; do
    IFS='|' read -r s_name s_sz s_prec s_st s_avg s_note <<< "$slot_rec"
    echo "| \`${s_name}\` | \`${s_sz}x${s_sz}\` | \`${s_prec}\` | \`${s_st}\` | \`${s_avg}\` | ${s_note} |"
  done
  echo ""
  echo "## 4. GStreamer & \`libcamerasrc\` Kontrolü (\`${GST_INSPECT_STATUS}\`)"
  echo ""
  echo "| Eleman | Mevcut |"
  echo "| :--- | :---: |"
  echo "| \`libcamerasrc\` | \`${LIBCAMERASRC_OK}\` |"
  echo "| \`libcamerasrc\` (\`af-mode\` & \`lens-position\`) | \`${LIBCAMERA_MANUAL_AF_PROP}\` |"
  echo "| \`v4l2h264enc\` | \`${V4L2H264ENC_OK}\` |"
  echo "| \`shmsink\` / \`shmsrc\` | \`${SHMSINK_OK}\` / \`${SHMSRC_OK}\` |"
  echo "| \`rtspclientsink\` | \`${RTSPCLIENTSINK_OK}\` |"
} > "$REPORT_MD"

# ------------------------------------------------------------------------------
# 7. Emit JSON Report (safe escaping via python3 if present, fallback printf)
# ------------------------------------------------------------------------------
json_escape() {
  local s="$1"
  s="${s//\\/\\\\}"
  s="${s//\"/\\\"}"
  s="${s//$'\n'/\\n}"
  s="${s//$'\r'/}"
  s="${s//$'\t'/\\t}"
  printf '%s' "$s"
}

emit_ncnn_json_obj() {
  local rec="$1"
  IFS='|' read -r s_name s_sz s_prec s_st s_avg s_note <<< "$rec"
  printf '{"slot":"%s","input_size":%s,"precision":"%s","status":"%s","avg_ms":%s,"note":"%s"}' \
    "$(json_escape "$s_name")" "$s_sz" "$(json_escape "$s_prec")" \
    "$(json_escape "$s_st")" "$s_avg" "$(json_escape "$s_note")"
}

cat > "$REPORT_JSON" <<EOF
{
  "schema_version": 1,
  "issue": 19,
  "timestamp": "$(json_escape "$TIMESTAMP_ISO")",
  "hardware": {
    "model": "$(json_escape "$HW_MODEL")",
    "arch": "$(json_escape "$HOST_ARCH")",
    "kernel": "$(json_escape "$KERNEL_UNAME")",
    "cpu_governor": "$(json_escape "$CPU_GOVERNOR")",
    "cmdline_path": "$(json_escape "$CMDLINE_PATH")",
    "cmdline": "$(json_escape "$CMDLINE_CONTENT")",
    "rt_flags": {
      "isolcpus": ${ISOLCPUS_OK},
      "nohz_full": ${NOHZ_FULL_OK},
      "rcu_nocbs": ${RCU_NOCBS_OK},
      "irqaffinity": ${IRQAFFINITY_OK}
    },
    "boot_config_path": "$(json_escape "$BOOT_CONFIG_PATH")",
    "enable_tvout": "$(json_escape "$ENABLE_TVOUT_STATE")",
    "vcgencmd_available": ${VCGENCMD_AVAILABLE},
    "soc_temp_pre": "$(json_escape "$SOC_TEMP_PRE")",
    "soc_temp_post": "$(json_escape "$SOC_TEMP_POST")",
    "throttled_pre": "$(json_escape "$THROTTLED_PRE")",
    "throttled_post": "$(json_escape "$THROTTLED_POST")",
    "gpu_mem": "$(json_escape "$GPU_MEM")"
  },
  "checks": {
    "active_python_flight_processes": ${PYTHON_FLIGHT_PROCS},
    "gokay_launcher_verify_plan": {
      "status": "$(json_escape "$LAUNCHER_VERIFY_STATUS")",
      "binary": "$(json_escape "$LAUNCHER_BIN")"
    },
    "ctest_subset": {
      "build_dir": "$(json_escape "$BUILD_DIR")",
      "status": "$(json_escape "$CTEST_STATUS")",
      "summary": "$(json_escape "$CTEST_SUMMARY")"
    },
    "cyclictest_core3_fifo80": {
      "duration_sec": ${BENCH_DURATION_SEC},
      "status": "$(json_escape "$CYCLICTEST_STATUS")",
      "min_us": ${CYCLICTEST_MIN_US},
      "avg_us": ${CYCLICTEST_AVG_US},
      "max_us": ${CYCLICTEST_MAX_US}
    },
    "ncnn_slots": [
      $(emit_ncnn_json_obj "$NCNN_SLOT_FP32_320"),
      $(emit_ncnn_json_obj "$NCNN_SLOT_INT8_320"),
      $(emit_ncnn_json_obj "$NCNN_SLOT_FP32_416"),
      $(emit_ncnn_json_obj "$NCNN_SLOT_INT8_416")
    ],
    "gstreamer": {
      "status": "$(json_escape "$GST_INSPECT_STATUS")",
      "libcamerasrc": ${LIBCAMERASRC_OK},
      "libcamerasrc_manual_af_props": ${LIBCAMERA_MANUAL_AF_PROP},
      "v4l2h264enc": ${V4L2H264ENC_OK},
      "shmsink": ${SHMSINK_OK},
      "shmsrc": ${SHMSRC_OK},
      "rtspclientsink": ${RTSPCLIENTSINK_OK}
    }
  }
}
EOF

echo "[+] RPi 4 native benchmark reports saved:"
echo "    - ${REPORT_MD}"
echo "    - ${REPORT_JSON}"
echo "    - ${HW_TXT}"
