#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"
BUILD_ONLY=0

for arg in "$@"; do
	case "$arg" in
		--build-only) BUILD_ONLY=1 ;;
		*)
			echo "Usage: $0 [--build-only]" >&2
			exit 2
			;;
	esac
done

OBJ_DIR="$SCRIPT_DIR/obj_dir"
mkdir -p "$OBJ_DIR"

VFLAGS=(
	--cc
	-Wall
	--Wno-DECLFILENAME
	--Wno-UNUSEDPARAM
	--Mdir "$OBJ_DIR"
)

verilator "${VFLAGS[@]}" --prefix Viifx_clocks --top-module iifx_clocks \
	"$ROOT_DIR/rtl/pkg/iifx_pkg.sv" \
	"$ROOT_DIR/rtl/bus/iifx_clocks.sv"

verilator "${VFLAGS[@]}" --prefix Viifx_biu30 --top-module iifx_biu30 \
	"$ROOT_DIR/rtl/pkg/iifx_pkg.sv" \
	"$ROOT_DIR/rtl/bus/iifx_biu30.sv"

verilator "${VFLAGS[@]}" --prefix Vnubus_jmfb_824 --top-module nubus_jmfb_824 \
	"$ROOT_DIR/rtl/pkg/iifx_pkg.sv" \
	"$ROOT_DIR/rtl/nubus/nubus_jmfb_824.sv" \
	--exe "$SCRIPT_DIR/tb_nubus_adv.cpp"

make -C "$OBJ_DIR" -j "$(nproc)" -f Viifx_clocks.mk Viifx_clocks__ALL.a
make -C "$OBJ_DIR" -j "$(nproc)" -f Viifx_biu30.mk Viifx_biu30__ALL.a
make -C "$OBJ_DIR" -j "$(nproc)" -f Vnubus_jmfb_824.mk Vnubus_jmfb_824__ALL.a

make -C "$OBJ_DIR" -j "$(nproc)" -f Vnubus_jmfb_824.mk \
	VM_USER_LDLIBS="$OBJ_DIR/Viifx_clocks__ALL.a $OBJ_DIR/Viifx_biu30__ALL.a" \
	Vnubus_jmfb_824

if [ "$BUILD_ONLY" -eq 0 ]; then
	"$OBJ_DIR/Vnubus_jmfb_824"
fi
