#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
    BUILD_ONLY=1
fi

mkdir -p "$BUILD_DIR"

verilator --cc -Wall --Mdir "$BUILD_DIR/obj_scc" \
    "$ROOT/tb/common/verilator_vendor.vlt" -I"$ROOT/rtl/io" "$ROOT/rtl/io/iifx_scc_wrap.sv"

verilator --cc -Wall --Mdir "$BUILD_DIR/obj_asc" \
    -I"$ROOT/rtl/io" "$ROOT/rtl/io/asc_344s0063.sv"

make -j"$(nproc)" -C "$BUILD_DIR/obj_scc" -f Viifx_scc_wrap.mk Viifx_scc_wrap__ALL.a
make -j"$(nproc)" -C "$BUILD_DIR/obj_asc" -f Vasc_344s0063.mk Vasc_344s0063__ALL.a

verilator --cc --exe --build -Wall \
    --Mdir "$BUILD_DIR/obj_via" \
    -I"$ROOT/rtl/io" \
    -CFLAGS "-O2 -std=c++17 -I$BUILD_DIR/obj_scc -I$BUILD_DIR/obj_asc" \
    -LDFLAGS "$BUILD_DIR/obj_scc/Viifx_scc_wrap__ALL.a $BUILD_DIR/obj_asc/Vasc_344s0063__ALL.a" \
    "$ROOT/rtl/io/iifx_via1_rtc.sv" \
    "$SCRIPT_DIR/tb_io_adv.cpp"

if [[ $BUILD_ONLY -eq 1 ]]; then
    echo "BUILD_OK"
    exit 0
fi

"$BUILD_DIR/obj_via/Viifx_via1_rtc"
