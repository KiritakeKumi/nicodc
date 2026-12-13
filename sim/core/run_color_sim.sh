#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

PY="${PYTHON3:-}"
if [ -z "$PY" ]; then
  if command -v python3 >/dev/null 2>&1; then
    PY="python3"
  elif command -v python >/dev/null 2>&1; then
    PY="python"
  elif [ -x "/c/ProgramData/Anaconda3/python.exe" ]; then
    PY="/c/ProgramData/Anaconda3/python.exe"
  elif [ -x "/c/Program Files/python/python.exe" ]; then
    PY="/c/Program Files/python/python.exe"
  else
    PY="python3"
  fi
fi

run_mode() {
  local tag="$1"
  shift
  local mdir="obj_dir_${tag}"
  echo "=== Building & running color units (${tag}) ==="
  rm -rf "$mdir"
  mkdir -p "$mdir"
  cat > "$mdir/prim_waiver.vlt" << 'EOF'
`verilator_config
lint_off -rule UNUSEDSIGNAL -file "*nicodc_prim_ram_2p.sv" -match "*idx*"
EOF
  verilator --cc --exe --Mdir "$mdir" \
    -CFLAGS "-std=c++17 -I../../../model/include" \
    -LDFLAGS "-static-libstdc++ -static-libgcc" \
    -Wall \
    "$@" \
    "$mdir/prim_waiver.vlt" \
    --top-module nicodc_color_tb_wrap \
    ../../rtl/prim/nicodc_prim_ram_2p.sv \
    ../../rtl/prim/nicodc_prim_icg.sv \
    ../../rtl/prim/nicodc_prim_rst_sync.sv \
    ../../rtl/core/nicodc_pkg.sv \
    ../../rtl/core/nicodc_unpack.sv \
    ../../rtl/core/nicodc_csc.sv \
    ../../rtl/core/nicodc_lut1d.sv \
    ../../rtl/core/nicodc_ctm3x3.sv \
    ../../rtl/core/nicodc_compositor.sv \
    ../../rtl/core/nicodc_dither.sv \
    ../../rtl/core/nicodc_crc32.sv \
    ../../rtl/core/nicodc_pattern_gen.sv \
    nicodc_color_tb_wrap.sv \
    tb_color_units.cpp \
    ../../model/src/pipeline.cpp

  make -C "$mdir" -f Vnicodc_color_tb_wrap.mk -j 4 "PYTHON3=$PY"
  "./${mdir}/Vnicodc_color_tb_wrap.exe"
}

run_mode "default"
run_mode "rand_sram" -DNICODC_SIM_RAND_SRAM
