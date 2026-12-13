#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"

PY_BIN="$(command -v python3 || command -v python || true)"
MAKE_ARGS=()
if [ -n "$PY_BIN" ]; then
  MAKE_ARGS=(-MAKEFLAGS "PYTHON3=$PY_BIN")
fi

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
  "$REPO/rtl/soc/nicodc_axi_bus_guard.sv"
  "$REPO/rtl/soc/nicodc_soc_csr_mux.sv"
  "$REPO/rtl/soc/nicodc_soc_macro.sv"
)

run_soc_case() {
  local tag="$1"
  local extra_cflags="$2"
  shift 2
  local mdir="obj_dir_soc_${tag}"
  echo ""
  echo "========================================================================"
  echo "  Building & running nicodc_soc_macro E2E [${tag}]"
  echo "========================================================================"
  rm -rf "$mdir"
  verilator --cc --exe --build -j 4 --Mdir "$mdir" \
    -CFLAGS "-std=c++17 -O2 -I$REPO/model/include -I$REPO/model/generated ${extra_cflags}" \
    -LDFLAGS "-static-libstdc++ -static-libgcc" \
    -Wall -Wno-DECLFILENAME \
    "$@" \
    "${MAKE_ARGS[@]}" \
    "$HERE/waivers.vlt" \
    --top-module nicodc_soc_macro \
    "${MACRO_SRCS[@]}" \
    "$REPO/model/src/pipeline.cpp" \
    "$HERE/tb_soc_full_e2e.cpp"
  "./${mdir}/Vnicodc_soc_macro.exe"
}

# 1. MPW_BASIC Profile — Default SIM
run_soc_case "mpw_basic_default" "-DNICODC_TB_MPW_BASIC" \
  -GPROFILE_ID=1 -GI2C_CLK_DIV=4 -GHPD_DEBOUNCE_CYC=8

# 2. MPW_BASIC Profile — ASIC X-Prop + Uninitialized Random SRAM Sign-off
run_soc_case "mpw_basic_xprop_rand" "-DNICODC_TB_MPW_BASIC" \
  -GPROFILE_ID=1 -GI2C_CLK_DIV=4 -GHPD_DEBOUNCE_CYC=8 \
  -DNICODC_SIM_RAND_SRAM --x-initial unique --x-assign unique

# 3. FULL Profile — Default SIM
run_soc_case "full_default" "" \
  -GPROFILE_ID=0 -GI2C_CLK_DIV=4 -GHPD_DEBOUNCE_CYC=8

# 4. FULL Profile — ASIC X-Prop + Uninitialized Random SRAM Sign-off
run_soc_case "full_xprop_rand" "" \
  -GPROFILE_ID=0 -GI2C_CLK_DIV=4 -GHPD_DEBOUNCE_CYC=8 \
  -DNICODC_SIM_RAND_SRAM --x-initial unique --x-assign unique

echo ""
echo "ALL 4 ASIC SoC MACRO END-TO-END SIGN-OFF RUNS (MPW_BASIC + FULL x DEFAULT + X-PROP/RAND_SRAM) PASSED!"
