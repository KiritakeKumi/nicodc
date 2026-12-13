#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"

SOC_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/soc/nicodc_apb_to_axil.sv"
  "$REPO/rtl/soc/nicodc_axi_bus_guard.sv"
  "$REPO/rtl/soc/nicodc_soc_csr_mux.sv"
  "$HERE/nicodc_soc_intf_tb_wrap.sv"
)

echo "=== [1/3] Verilator -Wall build & run (SoC Interface Subsystem) ==="
rm -rf obj_dir_soc_intf
verilator --cc --exe --build -j 4 --Mdir obj_dir_soc_intf \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  "$HERE/waivers.vlt" \
  --top-module nicodc_soc_intf_tb_wrap \
  "${SOC_SRCS[@]}" \
  tb_soc_intf.cpp

./obj_dir_soc_intf/Vnicodc_soc_intf_tb_wrap.exe

echo ""
echo "=== [2/3] Verilator --lint-only -Wall (HAS_WRITE_CH=0 & EXT_SYS_SLAVE=1 checks) ==="
verilator --lint-only -Wall \
  -GHAS_WRITE_CH=0 \
  --top-module nicodc_axi_bus_guard \
  "$REPO/rtl/soc/nicodc_axi_bus_guard.sv"

verilator --lint-only -Wall \
  "$HERE/waivers.vlt" \
  -GEXT_SYS_SLAVE=1 \
  --top-module nicodc_soc_csr_mux \
  "$REPO/rtl/generated/nicodc_regs_pkg.sv" \
  "$REPO/rtl/soc/nicodc_soc_csr_mux.sv"

echo ""
echo "=== [3/3] Verilator --lint-only -Wall (nicodc_soc_macro & nicodc_soc_macro_apb) ==="
if [ -f "$REPO/rtl/phy/nicodc_dpi_bridge_1p.sv" ]; then
  MACRO_SRCS=(
    "$REPO/rtl/generated/nicodc_regs_pkg.sv"
    "$REPO/rtl/core/nicodc_pkg.sv"
    "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
    "$REPO/rtl/prim/nicodc_prim_ram_1p.sv"
    "$REPO/rtl/prim/nicodc_prim_icg.sv"
    "$REPO/rtl/prim/nicodc_prim_sync.sv"
    "$REPO/rtl/prim/nicodc_prim_mcp.sv"
    "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
    "$REPO/rtl/prim/nicodc_prim_fifo_async.sv"
    "$REPO/rtl/core/nicodc_unpack.sv"
    "$REPO/rtl/core/nicodc_csc.sv"
    "$REPO/rtl/core/nicodc_lut1d.sv"
    "$REPO/rtl/core/nicodc_ctm3x3.sv"
    "$REPO/rtl/core/nicodc_compositor.sv"
    "$REPO/rtl/core/nicodc_dither.sv"
    "$REPO/rtl/core/nicodc_crc32.sv"
    "$REPO/rtl/core/nicodc_pattern_gen.sv"
    "$REPO/rtl/core/nicodc_t64k_addr.sv"
    "$REPO/rtl/core/nicodc_plane_fetch.sv"
    "$REPO/rtl/core/nicodc_axi_rd_arb.sv"
    "$REPO/rtl/core/nicodc_scaler.sv"
    "$REPO/rtl/core/nicodc_wb_dma.sv"
    "$REPO/rtl/core/nicodc_regfile.sv"
    "$REPO/rtl/core/nicodc_core.sv"
    "$REPO/rtl/phy/nicodc_timing_gen_1p.sv"
    "$REPO/rtl/phy/nicodc_dpi_out.sv"
    "$REPO/rtl/phy/nicodc_dpi_bridge_1p.sv"
    "$REPO/rtl/phy/nicodc_i2c_master.sv"
    "$REPO/rtl/soc/nicodc_apb_to_axil.sv"
    "$REPO/rtl/soc/nicodc_axi_bus_guard.sv"
    "$REPO/rtl/soc/nicodc_soc_csr_mux.sv"
    "$REPO/rtl/soc/nicodc_soc_macro.sv"
    "$REPO/rtl/soc/nicodc_soc_macro_apb.sv"
  )
  verilator --lint-only -Wall -Wno-DECLFILENAME "$HERE/waivers.vlt" \
    --top-module nicodc_soc_macro "${MACRO_SRCS[@]}"
  verilator --lint-only -Wall -Wno-DECLFILENAME "$HERE/waivers.vlt" \
    -GPROFILE_ID=1 -GHAS_WRITEBACK=0 \
    --top-module nicodc_soc_macro_apb "${MACRO_SRCS[@]}"
  verilator --lint-only -Wall -Wno-DECLFILENAME "$HERE/waivers.vlt" \
    -GPROFILE_ID=0 \
    --top-module nicodc_soc_macro "${MACRO_SRCS[@]}"
  echo "Macro MPW_BASIC / APB(NO_WB) / FULL lint: ALL PASS (0 warnings)"
else
  echo "Skipped full macro lint (rtl/phy/nicodc_dpi_bridge_1p.sv not present yet)"
fi

echo "SoC Interface lint & sim: ALL PASS (0 warnings)"
