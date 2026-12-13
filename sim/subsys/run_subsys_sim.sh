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

SUBSYS_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_fifo_async.sv"
  "$REPO/rtl/subsys/nicodc_sg_dma_axi.sv"
  "$REPO/rtl/subsys/nicodc_chip_xbar.sv"
  "$REPO/rtl/subsys/nicodc_host_par_bridge.sv"
  "$REPO/rtl/subsys/nicodc_host_pcie_adapt.sv"
  "$REPO/rtl/subsys/nicodc_vram_stub_ctrl.sv"
  "$HERE/nicodc_ext_vram_model.sv"
  "$HERE/nicodc_subsys_tb_wrap.sv"
)

WAIVER_FILE="$HERE/obj_dir_subsys_waiver.vlt"
cat > "$WAIVER_FILE" << 'EOF'
`verilator_config
lint_off -rule UNUSEDPARAM -file "*nicodc_regs_pkg.sv"
EOF

echo "=== [1/4] Verilator -Wall build & run (Default SIM backend) ==="
rm -rf obj_dir_subsys_default
verilator --cc --exe --build -j 4 --Mdir obj_dir_subsys_default \
  -CFLAGS "-std=c++17 -O2" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_subsys_tb_wrap \
  "${MAKE_ARGS[@]}" \
  "$WAIVER_FILE" \
  "${SUBSYS_SRCS[@]}" \
  "$HERE/tb_subsys.cpp"
./obj_dir_subsys_default/Vnicodc_subsys_tb_wrap.exe

echo ""
echo "=== [2/4] Verilator -Wall build & run (NICODC_SIM_RAND_SRAM enabled) ==="
rm -rf obj_dir_subsys_rand
verilator --cc --exe --build -j 4 --Mdir obj_dir_subsys_rand \
  -DNICODC_SIM_RAND_SRAM \
  -CFLAGS "-std=c++17 -O2 -DNICODC_SIM_RAND_SRAM" \
  -LDFLAGS "-static-libstdc++ -static-libgcc" \
  -Wall \
  --top-module nicodc_subsys_tb_wrap \
  "${MAKE_ARGS[@]}" \
  "$WAIVER_FILE" \
  "${SUBSYS_SRCS[@]}" \
  "$HERE/tb_subsys.cpp"
./obj_dir_subsys_rand/Vnicodc_subsys_tb_wrap.exe

echo ""
echo "=== [3/4] Verilator --lint-only -Wall (NICODC_TARGET_FPGA backend) ==="
verilator --lint-only -Wall -DNICODC_TARGET_FPGA \
  --top-module nicodc_subsys_tb_wrap \
  "$WAIVER_FILE" \
  "${SUBSYS_SRCS[@]}"
echo "FPGA backend lint: PASS (0 warnings)"

echo ""
echo "=== [4/4] Verilator --lint-only -Wall (NICODC_TARGET_ICS55 backend) ==="
verilator --lint-only -Wall -DNICODC_TARGET_ICS55 \
  --top-module nicodc_subsys_tb_wrap \
  "$WAIVER_FILE" \
  "${SUBSYS_SRCS[@]}"
echo "ICS55 backend lint: PASS (0 warnings)"
