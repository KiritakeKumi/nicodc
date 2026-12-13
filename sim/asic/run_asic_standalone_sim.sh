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

STANDALONE_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/core/nicodc_pkg.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_1p.sv"
  "$REPO/rtl/prim/nicodc_prim_icg.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_mcp.sv"
  "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_clk_mux.sv"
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
  "$REPO/rtl/subsys/nicodc_sg_dma_axi.sv"
  "$REPO/rtl/subsys/nicodc_chip_xbar.sv"
  "$REPO/rtl/subsys/nicodc_host_par_bridge.sv"
  "$REPO/rtl/subsys/nicodc_host_pcie_adapt.sv"
  "$REPO/rtl/subsys/nicodc_vram_stub_ctrl.sv"
  "$REPO/rtl/chip/cru/nicodc_ics55_pll_wrap.sv"
  "$REPO/rtl/chip/cru/nicodc_cru.sv"
  "$REPO/rtl/chip/boot/nicodc_boot_otp.sv"
  "$REPO/rtl/chip/dft/nicodc_dft_ctrl.sv"
  "$REPO/rtl/chip/debug/nicodc_jtag_debug.sv"
  "$REPO/rtl/chip/nicodc_standalone_top.sv"
  "$REPO/sim/subsys/nicodc_ext_vram_model.sv"
  "$HERE/nicodc_standalone_tb_wrap.sv"
)

run_standalone_case() {
  local tag="$1"
  shift
  local mdir="obj_dir_standalone_${tag}"
  echo ""
  echo "========================================================================"
  echo "  Building & running nicodc_standalone_top E2E [${tag}]"
  echo "========================================================================"
  rm -rf "$mdir"
  verilator --cc --exe --build -j 4 --Mdir "$mdir" \
    -CFLAGS "-std=c++17 -O2 -I$REPO/model/include -I$REPO/model/generated" \
    -LDFLAGS "-static-libstdc++ -static-libgcc" \
    -Wall -Wno-DECLFILENAME \
    "$@" \
    "${MAKE_ARGS[@]}" \
    "$HERE/waivers.vlt" \
    --top-module nicodc_standalone_tb_wrap \
    "${STANDALONE_SRCS[@]}" \
    "$REPO/model/src/pipeline.cpp" \
    "$HERE/tb_standalone_e2e.cpp"
  "./${mdir}/Vnicodc_standalone_tb_wrap.exe"
}

run_standalone_case "default"
run_standalone_case "xprop_rand" -DNICODC_SIM_RAND_SRAM --x-initial unique --x-assign unique

echo ""
echo "ALL STANDALONE ASIC TOP END-TO-END SIGN-OFF RUNS (DEFAULT + X-PROP/RAND_SRAM) PASSED!"
