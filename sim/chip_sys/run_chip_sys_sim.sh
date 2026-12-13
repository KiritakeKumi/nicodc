#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$HERE"

CHIP_SYS_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_mcp.sv"
  "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_clk_mux.sv"
  "$REPO/rtl/prim/nicodc_prim_icg.sv"
  "$REPO/rtl/chip/cru/nicodc_ics55_pll_wrap.sv"
  "$REPO/rtl/chip/cru/nicodc_cru.sv"
  "$REPO/rtl/chip/boot/nicodc_boot_otp.sv"
  "$REPO/rtl/chip/dft/nicodc_dft_ctrl.sv"
  "$REPO/rtl/chip/debug/nicodc_jtag_debug.sv"
  "$HERE/nicodc_chip_sys_tb_wrap.sv"
)

echo "=== [1/2] Verilator -Wall build & run (Default SIM backend) ==="
rm -rf obj_dir_chip_sys
verilator --cc --exe --build -j 4 --Mdir obj_dir_chip_sys \
  -CFLAGS "-std=c++17" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  "$HERE/regs_pkg_waiver.vlt" \
  --top-module nicodc_chip_sys_tb_wrap \
  "${CHIP_SYS_SRCS[@]}" \
  tb_chip_sys.cpp
./obj_dir_chip_sys/Vnicodc_chip_sys_tb_wrap.exe

echo ""
echo "=== [2/2] Verilator --lint-only -Wall (NICODC_TARGET_ICS55 backend) ==="
verilator --lint-only -Wall -DNICODC_TARGET_ICS55 \
  "$HERE/regs_pkg_waiver.vlt" \
  --top-module nicodc_chip_sys_tb_wrap \
  "${CHIP_SYS_SRCS[@]}"
echo "ICS55 backend lint: PASS (0 warnings)"
