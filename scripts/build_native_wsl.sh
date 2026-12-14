#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-/var/tmp/gokay_clean_build}"
RUN_TESTS=1

if [ "${1:-}" = "--no-tests" ]; then
  RUN_TESTS=0
fi

echo "=== [GOKAY Native C11/C++20] Configure & Build ==="
echo "Source : ${ROOT_DIR}"
echo "Build  : ${BUILD_DIR}"

cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -DGOKAY_BUILD_TESTS=ON
cmake --build "${BUILD_DIR}" --parallel

if [ "${RUN_TESTS}" -eq 1 ]; then
  echo "=== [GOKAY Native C11/C++20] Running CTest Suite ==="
  ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

echo "=== [GOKAY Native C11/C++20] Verifying Pure C11 Audit ==="
if nm -u "${BUILD_DIR}/libgokay_c_abi.a" "${BUILD_DIR}/gokay_safetyd" | grep -E '\b(malloc|calloc|realloc|free)\b|zmq_'; then
  echo "ERROR: Forbidden heap or ZeroMQ symbol found in pure C11 core!"
  exit 1
fi
if ldd "${BUILD_DIR}/gokay_safetyd" | grep -E 'libstdc\+\+|libzmq|libsqlite3|libopencv|libgstreamer|libncnn'; then
  echo "ERROR: Forbidden C++/heavy shared library linked to gokay_safetyd!"
  exit 1
fi
"${BUILD_DIR}/gokay_launcher" --verify-plan
echo "[+] Build & verification passed cleanly."
