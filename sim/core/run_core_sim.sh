#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"

CORE_SRCS=(
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_1p.sv"
  "$REPO/rtl/prim/nicodc_prim_icg.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_mcp.sv"
  "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_clk_mux.sv"
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/core/nicodc_pkg.sv"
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
)

run_sim() {
  local tag="$1"
  local extra_cflags="$2"
  shift 2
  local mdir="obj_dir_core_${tag}"
  echo "=== Building & running nicodc_core (${tag}) ==="
  rm -rf "$mdir"
  mkdir -p "$mdir"
  cat > "$mdir/prim_waiver.vlt" << 'EOF'
`verilator_config
lint_off -rule UNUSEDSIGNAL -file "*nicodc_prim_ram_2p.sv" -match "*idx*"
EOF
  verilator --cc --exe --build -j 4 --Mdir "$mdir" \
    -CFLAGS "-std=c++17 -I$REPO/model/include -I$REPO/model/generated ${extra_cflags}" \
    -LDFLAGS "-static-libstdc++ -static-libgcc" \
    -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
    "$@" \
    "$mdir/prim_waiver.vlt" \
    --top-module nicodc_core \
    "${CORE_SRCS[@]}" \
    "$REPO/model/src/pipeline.cpp" \
    tb_nicodc_core.cpp
  "./${mdir}/Vnicodc_core.exe"
}

run_sim "default" ""
run_sim "rand_sram" "" -DNICODC_SIM_RAND_SRAM
run_sim "mpw_basic_rand" "-DNICODC_TB_MPW_BASIC" \
  -DNICODC_SIM_RAND_SRAM \
  -GNUM_PLANES=2 -GHAS_PLANE_LUT=0 -GHAS_SCALER=0 -GHAS_WRITEBACK=1 \
  -GHAS_T64K_LINEBUF=0 -GPREFETCH_DEPTH=512 -GPROFILE_ID=1

LINT_WAIVER="obj_dir_core_default/prim_waiver.vlt"

echo "=== Verilator strict -Wall lint: MPW_BASIC profile (HAS_WRITEBACK=1) ==="
verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
  -GNUM_PLANES=2 -GHAS_PLANE_LUT=0 -GHAS_SCALER=0 -GHAS_WRITEBACK=1 \
  -GHAS_T64K_LINEBUF=0 -GPREFETCH_DEPTH=512 -GPROFILE_ID=1 \
  "$LINT_WAIVER" \
  --top-module nicodc_core \
  "${CORE_SRCS[@]}"

echo "=== Verilator strict -Wall lint: MPW_BASIC profile (HAS_WRITEBACK=0) ==="
verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
  -GNUM_PLANES=2 -GHAS_PLANE_LUT=0 -GHAS_SCALER=0 -GHAS_WRITEBACK=0 \
  -GHAS_T64K_LINEBUF=0 -GPREFETCH_DEPTH=512 -GPROFILE_ID=1 \
  "$LINT_WAIVER" \
  --top-module nicodc_core \
  "${CORE_SRCS[@]}"

echo "=== Verilator strict -Wall lint: FULL ASIC profile (ICS55 + PREFETCH_DEPTH=512) ==="
verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM \
  -DNICODC_TARGET_ICS55 -GNUM_PLANES=4 -GHAS_PLANE_LUT=1 -GHAS_SCALER=1 \
  -GHAS_WRITEBACK=1 -GHAS_T64K_LINEBUF=1 -GPREFETCH_DEPTH=512 -GPROFILE_ID=0 \
  "$LINT_WAIVER" \
  --top-module nicodc_core \
  "${CORE_SRCS[@]}"
echo "ALL LINT & SIM CHECKS PASSED!"
