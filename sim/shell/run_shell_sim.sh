#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"
rm -rf obj_dir

verilator --cc --exe --build -j 4 --Mdir obj_dir \
  -CFLAGS "-std=c++17 -I$REPO/model/include -I$REPO/model/generated" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
  --top-module nicodc_shell_tb_wrap \
  "$REPO/rtl/generated/nicodc_regs_pkg.sv" \
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv" \
  "$REPO/rtl/prim/nicodc_prim_icg.sv" \
  "$REPO/rtl/prim/nicodc_prim_sync.sv" \
  "$REPO/rtl/prim/nicodc_prim_mcp.sv" \
  "$REPO/rtl/core/nicodc_pkg.sv" \
  "$REPO/rtl/core/nicodc_unpack.sv" \
  "$REPO/rtl/core/nicodc_csc.sv" \
  "$REPO/rtl/core/nicodc_lut1d.sv" \
  "$REPO/rtl/core/nicodc_ctm3x3.sv" \
  "$REPO/rtl/core/nicodc_compositor.sv" \
  "$REPO/rtl/core/nicodc_dither.sv" \
  "$REPO/rtl/core/nicodc_crc32.sv" \
  "$REPO/rtl/core/nicodc_pattern_gen.sv" \
  "$REPO/rtl/core/nicodc_t64k_addr.sv" \
  "$REPO/rtl/core/nicodc_plane_fetch.sv" \
  "$REPO/rtl/core/nicodc_axi_rd_arb.sv" \
  "$REPO/rtl/core/nicodc_scaler.sv" \
  "$REPO/rtl/core/nicodc_wb_dma.sv" \
  "$REPO/rtl/core/nicodc_regfile.sv" \
  "$REPO/rtl/core/nicodc_core.sv" \
  "$REPO/rtl/phy/nicodc_timing_gen_4p.sv" \
  "$REPO/rtl/phy/nicodc_tmds_enc_4p.sv" \
  "$REPO/rtl/phy/nicodc_tmds_4pix_phy.sv" \
  "$REPO/rtl/shell/nicodc_avmm_to_axil.sv" \
  "$REPO/rtl/shell/nicodc_axi4_rd_to_avmm.sv" \
  "$REPO/rtl/shell/nicodc_axi4_wr_to_avmm.sv" \
  "$REPO/rtl/shell/nicodc_disp_bridge.sv" \
  "$HERE/nicodc_shell_tb_wrap.sv" \
  "$REPO/model/src/pipeline.cpp" \
  "$HERE/tb_nicodc_shell.cpp"

./obj_dir/Vnicodc_shell_tb_wrap.exe
