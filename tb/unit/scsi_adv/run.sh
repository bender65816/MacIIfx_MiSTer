#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
BUILD_DIR="${SCRIPT_DIR}/obj_dir"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
	BUILD_ONLY=1
fi

verilator \
	--cc --exe --build -j 0 \
	-Wall \
	-CFLAGS "-O2 -std=c++17" \
	--Mdir "${BUILD_DIR}" \
	--top-module tb_top \
	"${SCRIPT_DIR}/tb_top.sv" \
	"${ROOT_DIR}/rtl/scsi/scsi_dma_344s0064.sv" \
	"${ROOT_DIR}/rtl/scsi/scsi_targets.sv" \
	"${SCRIPT_DIR}/tb_scsi_adv.cpp"

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
	exit 0
fi

exec "${BUILD_DIR}/Vtb_top"
