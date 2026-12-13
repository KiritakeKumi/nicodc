#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

PY_ARGS=()
if ! command -v python3 >/dev/null 2>&1; then
  if command -v python >/dev/null 2>&1; then
    PY_ARGS=(-MAKEFLAGS "PYTHON3=$(command -v python)")
  elif [ -x "/c/ProgramData/Anaconda3/python.exe" ]; then
    PY_ARGS=(-MAKEFLAGS "PYTHON3=/c/ProgramData/Anaconda3/python.exe")
  fi
fi

run_build() {
  local mdir="$1"
  local wrap_sv="$2"
  local v_def="$3"
  local cpp_def="$4"
  local label="$5"

  echo "========================================================================"
  echo "Building & running: ${label}"
  echo "========================================================================"
  rm -rf "$mdir"
  mkdir -p "$mdir"

  local v_flags=()
  if [ -n "$v_def" ]; then
    v_flags+=("$v_def")
  fi

  local cflags="-std=c++17 -I../../../model/include"
  if [ -n "$cpp_def" ]; then
    cflags="${cflags} ${cpp_def}"
  fi

  local wrap_use="$wrap_sv"
  if [ "$wrap_sv" = "ASIC_GEN" ]; then
    wrap_use="${mdir}/nicodc_dma_tb_wrap.sv"
    sed "s/nicodc_plane_fetch u_pf (/nicodc_plane_fetch #(.PREFETCH_DEPTH(512), .HAS_T64K_LINEBUF(1'b1)) u_pf (/" \
      nicodc_dma_tb_wrap.sv > "$wrap_use"
  fi

  verilator --cc --exe --build -j 4 \
    --Mdir "$mdir" \
    "${PY_ARGS[@]}" \
    "${v_flags[@]}" \
    -CFLAGS "$cflags" \
    -LDFLAGS "-static-libstdc++ -static-libgcc" \
    -Wall \
    --top-module nicodc_dma_tb_wrap \
    ../../rtl/prim/nicodc_prim_ram_2p.sv \
    ../../rtl/core/nicodc_t64k_addr.sv \
    ../../rtl/core/nicodc_plane_fetch.sv \
    ../../rtl/core/nicodc_axi_rd_arb.sv \
    ../../rtl/core/nicodc_scaler.sv \
    ../../rtl/core/nicodc_wb_dma.sv \
    "$wrap_use" \
    tb_dma_scaler.cpp \
    ../../model/src/pipeline.cpp

  "./${mdir}/Vnicodc_dma_tb_wrap.exe"
}

# 1. Default profile (PREFETCH_DEPTH=256, HAS_T64K_LINEBUF=0) - Normal SRAM
run_build "obj_dir_dma"           "nicodc_dma_tb_wrap.sv" ""                         ""                     "Default Profile (256, LINEBUF=0) - Normal SRAM"

# 2. Default profile (PREFETCH_DEPTH=256, HAS_T64K_LINEBUF=0) - Randomized SRAM
run_build "obj_dir_dma_rand"      "nicodc_dma_tb_wrap.sv" "-DNICODC_SIM_RAND_SRAM"   ""                     "Default Profile (256, LINEBUF=0) - NICODC_SIM_RAND_SRAM"

# 3. ASIC profile (PREFETCH_DEPTH=512, HAS_T64K_LINEBUF=1) - Normal SRAM
run_build "obj_dir_dma_asic"      "ASIC_GEN"              ""                         "-DTEST_ASIC_PROFILE"  "ASIC Profile (512, LINEBUF=1) - Normal SRAM"

# 4. ASIC profile (PREFETCH_DEPTH=512, HAS_T64K_LINEBUF=1) - Randomized SRAM
run_build "obj_dir_dma_asic_rand" "ASIC_GEN"              "-DNICODC_SIM_RAND_SRAM"   "-DTEST_ASIC_PROFILE"  "ASIC Profile (512, LINEBUF=1) - NICODC_SIM_RAND_SRAM"

echo "========================================================================"
echo "ALL 4 DMA / MEM / ARBITER / SCALER / WRITEBACK CONFIGURATIONS PASSED!"
echo "========================================================================"
