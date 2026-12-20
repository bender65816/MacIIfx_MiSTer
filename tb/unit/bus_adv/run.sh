#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
OBJ_DIR="${SCRIPT_DIR}/obj_dir"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
    BUILD_ONLY=1
    shift
fi

mkdir -p "${OBJ_DIR}"

VFLAGS=(
    --cc
    -Wall
    --Wno-DECLFILENAME
    --Wno-UNUSEDPARAM
    --Mdir "${OBJ_DIR}"
    -I"${ROOT_DIR}/rtl/pkg"
    -I"${ROOT_DIR}/rtl/bus"
)

verilator "${VFLAGS[@]}" --prefix Viifx_clocks --top-module iifx_clocks \
    "${ROOT_DIR}/rtl/pkg/iifx_pkg.sv" "${ROOT_DIR}/rtl/bus/iifx_clocks.sv"

verilator "${VFLAGS[@]}" --prefix Viifx_oss --top-module iifx_oss \
    "${ROOT_DIR}/rtl/pkg/iifx_pkg.sv" "${ROOT_DIR}/rtl/bus/iifx_oss.sv"

verilator "${VFLAGS[@]}" --prefix Viifx_biu30 --top-module iifx_biu30 \
    "${ROOT_DIR}/rtl/pkg/iifx_pkg.sv" "${ROOT_DIR}/rtl/bus/iifx_biu30.sv" \
    --exe "${SCRIPT_DIR}/tb_bus_adv.cpp"

make -C "${OBJ_DIR}" -f Viifx_clocks.mk Viifx_clocks__ALL.a
make -C "${OBJ_DIR}" -f Viifx_oss.mk Viifx_oss__ALL.a
make -C "${OBJ_DIR}" -f Viifx_biu30.mk Viifx_biu30__ALL.a

# Link all three Verilated models with tb_bus_adv.cpp
make -C "${OBJ_DIR}" -f Viifx_biu30.mk \
    VM_USER_LDLIBS="${OBJ_DIR}/Viifx_clocks__ALL.a ${OBJ_DIR}/Viifx_oss__ALL.a" \
    Viifx_biu30

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
    echo "BUILD_OK"
    exit 0
fi

exec "${OBJ_DIR}/Viifx_biu30" "$@"
