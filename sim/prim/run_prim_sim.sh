#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"

PRIM_SRCS=(
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_1p.sv"
  "$REPO/rtl/prim/nicodc_prim_icg.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_mcp.sv"
  "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_clk_mux.sv"
  "$REPO/rtl/prim/nicodc_prim_fifo_async.sv"
  "$HERE/nicodc_prim_tb_wrap.sv"
)

echo "=== [1/4] Verilator -Wall build & run (Default SIM backend) ==="
rm -rf obj_dir_prim_default
verilator --cc --exe --build -j 4 --Mdir obj_dir_prim_default \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_prim_tb_wrap \
  "${PRIM_SRCS[@]}" \
  tb_prim.cpp
./obj_dir_prim_default/Vnicodc_prim_tb_wrap.exe

echo ""
echo "=== [2/4] Verilator -Wall build & run (NICODC_SIM_RAND_SRAM enabled) ==="
rm -rf obj_dir_prim_rand
verilator --cc --exe --build -j 4 --Mdir obj_dir_prim_rand \
  -DNICODC_SIM_RAND_SRAM \
  -CFLAGS "-std=c++17 -DNICODC_SIM_RAND_SRAM" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_prim_tb_wrap \
  "${PRIM_SRCS[@]}" \
  tb_prim.cpp
./obj_dir_prim_rand/Vnicodc_prim_tb_wrap.exe

echo ""
echo "=== [3/4] Verilator --lint-only -Wall (NICODC_TARGET_FPGA backend) ==="
verilator --lint-only -Wall -DNICODC_TARGET_FPGA \
  --top-module nicodc_prim_tb_wrap \
  "${PRIM_SRCS[@]}"
echo "FPGA backend lint: PASS (0 warnings)"

echo ""
echo "=== [4/4] Verilator --lint-only -Wall (NICODC_TARGET_ICS55 backend) ==="
verilator --lint-only -Wall -DNICODC_TARGET_ICS55 \
  --top-module nicodc_prim_tb_wrap \
  "${PRIM_SRCS[@]}"
echo "ICS55 backend lint: PASS (0 warnings)"
