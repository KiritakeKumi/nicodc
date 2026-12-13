#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"
rm -rf obj_dir_dpi
verilator --cc --exe --build -j 4 --Mdir obj_dir_dpi \
  -MAKEFLAGS "VM_PARALLEL_BUILDS=1" \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -DNICODC_SIM_RAND_SRAM \
  -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
  --top-module nicodc_dpi_tb_wrap \
  ../../rtl/prim/nicodc_prim_ram_2p.sv \
  ../../rtl/prim/nicodc_prim_sync.sv \
  ../../rtl/prim/nicodc_prim_mcp.sv \
  ../../rtl/prim/nicodc_prim_fifo_async.sv \
  ../../rtl/phy/nicodc_i2c_master.sv \
  ../../rtl/phy/nicodc_timing_gen_1p.sv \
  ../../rtl/phy/nicodc_timing_gen_4p.sv \
  ../../rtl/phy/nicodc_dpi_out.sv \
  ../../rtl/phy/nicodc_dpi_bridge_1p.sv \
  ../../rtl/shell/nicodc_disp_bridge.sv \
  nicodc_dpi_tb_wrap.sv \
  tb_dpi_out.cpp
./obj_dir_dpi/Vnicodc_dpi_tb_wrap.exe
