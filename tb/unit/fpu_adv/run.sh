#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
OBJ_DIR="${SCRIPT_DIR}/obj_dir"
USE_ORACLE_CPU="${USE_ORACLE_CPU:-0}"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
	BUILD_ONLY=1
fi

CPU_FLAGS=()
if [[ "${USE_ORACLE_CPU}" == "1" ]]; then
	CPU_FLAGS+=("-DUSE_ORACLE_CPU" -CFLAGS "-DUSE_ORACLE_CPU")
	CPU_SRCS=("${ROOT_DIR}/tb/oracle/ap68030/ap030_top.v")
else
	CPU_SRCS=(
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_pkg.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_ucode_rom.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_pipe_au.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_regfile.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_eu.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_pmmu.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_cache_biu.sv"
		"${ROOT_DIR}/rtl/cpu/mc68030/mc68030_top.sv"
	)
fi

FPU_SRCS=(
	"${ROOT_DIR}/rtl/fpu/mc68882/mc68882_pkg.sv"
	"${ROOT_DIR}/rtl/fpu/mc68882/mc68882_reg_rom.sv"
	"${ROOT_DIR}/rtl/fpu/mc68882/mc68882_apu.sv"
	"${ROOT_DIR}/rtl/fpu/mc68882/mc68882_cir_biu.sv"
	"${ROOT_DIR}/rtl/fpu/mc68882/mc68882_top.sv"
)
FPU_ROMS=(
	"${ROOT_DIR}/rtl/fpu/mc68882/rom/mc68882_ucode.memh"
	"${ROOT_DIR}/rtl/fpu/mc68882/rom/mc68882_const.memh"
)
for rom in "${FPU_ROMS[@]}"; do
	if [[ ! -f "${rom}" ]]; then
		echo "Missing FPU ROM image: ${rom}" >&2
		exit 1
	fi
done

verilator --cc --exe --build -j "$(nproc)" \
	-Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-TIMESCALEMOD \
	-Wno-WIDTHEXPAND -Wno-BLKSEQ -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	"${CPU_FLAGS[@]}" \
	--Mdir "${OBJ_DIR}" \
	--top-module fpu_adv_top \
	"${ROOT_DIR}/tb/common/verilator_vendor.vlt" \
	-I"${ROOT_DIR}/tb/oracle/ap68030" \
	-I"${ROOT_DIR}/tb/oracle/ap68030/core" \
	-I"${ROOT_DIR}/rtl/cpu/mc68030" \
	-I"${ROOT_DIR}/rtl/fpu/mc68882" \
	"${CPU_SRCS[@]}" \
	"${SCRIPT_DIR}/fpu_adv_top.sv" \
	"${FPU_SRCS[@]}" \
	"${SCRIPT_DIR}/tb_fpu_adv.cpp"

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
	echo "fpu_adv: build-only OK"
	exit 0
fi

"${OBJ_DIR}/Vfpu_adv_top"
