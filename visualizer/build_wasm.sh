#!/usr/bin/env bash
# Build OpenADIRU C23 + Multi-Aircraft Simulator to WebAssembly (zero Emscripten needed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
CLANG="${CLANG:-clang}"

if ! command -v "${CLANG}" >/dev/null 2>&1; then
  echo "Error: ${CLANG} not found (need Clang 18+ with wasm32 target and wasm-ld)" >&2
  exit 1
fi

OUT_DIR="${SCRIPT_DIR}/public"
mkdir -p "${OUT_DIR}"
OUT_WASM="${OUT_DIR}/openadiru_sim.wasm"

SOURCES=(
  "${REPO_ROOT}/src/adc/adc_math.c"
  "${REPO_ROOT}/src/adc/adc.c"
  "${REPO_ROOT}/src/converter.c"
  "${REPO_ROOT}/src/geo.c"
  "${REPO_ROOT}/src/vincenty.c"
  "${REPO_ROOT}/src/wmm/wmm.c"
  "${REPO_ROOT}/src/iru/iru.c"
  "${REPO_ROOT}/src/iru/iru_mech.c"
  "${REPO_ROOT}/src/iru/iru_eskf.c"
  "${REPO_ROOT}/src/iru/iru_align.c"
  "${REPO_ROOT}/src/wind.c"
  "${REPO_ROOT}/visualizer/wasm/wasm_shim.c"
  "${REPO_ROOT}/visualizer/wasm/sim_engine.c"
)

echo "Building ${OUT_WASM} with $("${CLANG}" --version | head -n 1)..."
"${CLANG}" \
  --target=wasm32 \
  -std=c23 \
  -O3 \
  -flto \
  -nostdlib \
  -Wall -Wextra -Wpedantic \
  -I"${REPO_ROOT}/visualizer/wasm/compat" \
  -I"${REPO_ROOT}/include" \
  -Wl,--no-entry \
  -Wl,--export-dynamic \
  -Wl,--allow-undefined \
  -Wl,-z,stack-size=1048576 \
  -o "${OUT_WASM}" \
  "${SOURCES[@]}"

SIZE_BYTES="$(wc -c < "${OUT_WASM}" | tr -d ' ')"
echo "Built $(basename "${OUT_WASM}") (${SIZE_BYTES} bytes)"
