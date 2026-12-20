#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
BUILD_DIR="${SCRIPT_DIR}/obj_dir"

BUILD_ONLY=0
if [[ "${1:-}" == "--build-only" ]]; then
    BUILD_ONLY=1
fi

verilator --cc --exe --build -j 0 \
    -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
    --top-module iifx_floppy_subsys \
    --Mdir "${BUILD_DIR}" \
    -CFLAGS "-std=c++17 -O2 -Wall -Wextra" \
    -I"${REPO_ROOT}/rtl/pkg" \
    "${REPO_ROOT}/rtl/pkg/iifx_pkg.sv" \
    "${REPO_ROOT}/rtl/floppy/iifx_floppy_subsys.sv" \
    "${SCRIPT_DIR}/tb_floppy_adv.cpp"

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
    echo "BUILD_OK"
    exit 0
fi

"${BUILD_DIR}/Viifx_floppy_subsys"
