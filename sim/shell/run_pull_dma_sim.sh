#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"
rm -rf obj_dir_pull_dma

PY_BIN="$(command -v python3 || command -v python || true)"
MAKE_ARGS=()
if [ -n "$PY_BIN" ]; then
  MAKE_ARGS=(-MAKEFLAGS "PYTHON3=$PY_BIN")
fi

verilator --cc --exe --build -j 4 --Mdir obj_dir_pull_dma \
  -CFLAGS "-std=c++17 -O2" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_pull_dma \
  "${MAKE_ARGS[@]}" \
  "$REPO/rtl/shell/nicodc_pull_dma.sv" \
  "$HERE/tb_pull_dma.cpp"

./obj_dir_pull_dma/Vnicodc_pull_dma.exe
