#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [[ "${1:-}" == "--build-only" ]]; then
    make build
    exit 0
fi

make build
./obj_dir/tb_mem_adv
