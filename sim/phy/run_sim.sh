#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"
rm -rf obj_dir
verilator --cc --exe --build -j 4 \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall -Wno-UNUSED -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
  --top-module nicodc_phy_tb_wrap \
  ../../rtl/prim/nicodc_prim_sync.sv \
  ../../rtl/phy/nicodc_tmds_enc_4p.sv \
  ../../rtl/phy/nicodc_tmds_4pix_phy.sv \
  ../../rtl/phy/nicodc_timing_gen_4p.sv \
  ../../rtl/phy/nicodc_i2c_master.sv \
  ../../rtl/phy/nicodc_qsfp_hdmi_init.sv \
  nicodc_phy_tb_wrap.sv \
  tb_nicodc_phy.cpp
./obj_dir/Vnicodc_phy_tb_wrap.exe
