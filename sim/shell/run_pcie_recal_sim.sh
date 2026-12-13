#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"
rm -rf obj_dir_pcie_recal

verilator --cc --exe --build -j 4 --Mdir obj_dir_pcie_recal \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_pcie_recal \
  -GBOOT_WAIT_TICKS=100 \
  -GPERST_FAST_TICKS=40 \
  -GPERST_SLOW_TICKS=120 \
  -GRESET_HOLD_TICKS=20 \
  -GCAL_TIMEOUT_TICKS=200 \
  -GFREQ_GATE_TICKS=50 \
  -GCORECLK_MIN_KHZ=50 \
  -GCORECLK_MAX_KHZ=200 \
  "$REPO/rtl/shell/nicodc_pcie_recal.sv" \
  "$HERE/tb_pcie_recal.cpp"

./obj_dir_pcie_recal/Vnicodc_pcie_recal.exe
