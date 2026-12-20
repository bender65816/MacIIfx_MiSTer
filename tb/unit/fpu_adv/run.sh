#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
OBJ_DIR="${SCRIPT_DIR}/obj_dir"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
	BUILD_ONLY=1
fi

verilator --cc --exe --build -j "$(nproc)" \
	-Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-TIMESCALEMOD \
	-Wno-WIDTHEXPAND -Wno-BLKSEQ -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	--Mdir "${OBJ_DIR}" \
	--top-module fpu_adv_top \
	"${ROOT_DIR}/tb/common/verilator_vendor.vlt" \
	-I"${ROOT_DIR}/rtl/cpu/ap68030" \
	-I"${ROOT_DIR}/rtl/cpu/ap68030/core" \
	-I"${ROOT_DIR}/rtl/fpu" \
	"${SCRIPT_DIR}/fpu_adv_top.sv" \
	"${ROOT_DIR}/rtl/fpu/ap040_fpu.v" \
	"${ROOT_DIR}/rtl/fpu/mc68882_top.sv" \
	"${ROOT_DIR}/rtl/cpu/ap68030/ap030_top.v" \
	"${SCRIPT_DIR}/tb_fpu_adv.cpp"

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
	echo "fpu_adv: build-only OK"
	exit 0
fi

"${OBJ_DIR}/Vfpu_adv_top"
