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

verilator --cc --exe --build -j "$(nproc)" \
	-Wall --Wno-DECLFILENAME --Wno-UNUSEDPARAM \
	--top-module nubus_jmfb_824 \
	--Mdir "$SCRIPT_DIR/obj_dir" \
	"$ROOT_DIR/rtl/pkg/iifx_pkg.sv" \
	"$ROOT_DIR/rtl/nubus/nubus_jmfb_824.sv" \
	"$SCRIPT_DIR/tb_nubus_adv.cpp"

if [ "$BUILD_ONLY" -eq 0 ]; then
	"$SCRIPT_DIR/obj_dir/Vnubus_jmfb_824"
fi
