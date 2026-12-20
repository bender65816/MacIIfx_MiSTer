#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
    BUILD_ONLY=1
fi

cd "$SCRIPT_DIR"

verilator \
    --cc \
    --exe \
    --build \
    -j 0 \
    -Wall \
    --top-module tb_iop_adv_top \
    -I"$ROOT_DIR/rtl/iop" \
    "$SCRIPT_DIR/tb_iop_adv_top.sv" \
    "$ROOT_DIR/rtl/iop/cpu65c02_cmos.sv" \
    "$ROOT_DIR/rtl/iop/iifx_iop_344s1021.sv" \
    "$ROOT_DIR/rtl/iop/iifx_adb_devices.sv" \
    "$SCRIPT_DIR/tb_iop_adv.cpp" \
    -CFLAGS "-std=c++17 -O2 -Wall -Wextra -Werror"

if [[ "$BUILD_ONLY" -eq 1 ]]; then
    echo "BUILD OK (0 warnings)"
    exit 0
fi

./obj_dir/Vtb_iop_adv_top
