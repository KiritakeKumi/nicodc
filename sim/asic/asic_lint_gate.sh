#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

set -euo pipefail
export PATH="/ucrt64/bin:/mingw64/bin:/usr/bin:$PATH"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cd "$REPO"

PY_BIN="$(command -v python3 || command -v python)"

echo "========================================================================"
echo "  ICS55 (55nm) ASIC Static Sign-Off Gate"
echo "========================================================================"

echo ""
echo "=== [1/2] Static RTL Hygiene Scan (initial / altera_attribute / ramstyle) ==="
"$PY_BIN" - "$REPO" << 'PYEOF'
import os
import re
import sys

repo = sys.argv[1]
scan_dirs = [
    "rtl/prim",
    "rtl/core",
    "rtl/phy",
    "rtl/soc",
    "rtl/subsys",
    "rtl/chip",
]

# Legacy MS1768 FPGA-only PHY files that are not instantiated in ASIC targets
fpga_only_rel = {
    "rtl/phy/nicodc_qsfp_hdmi_init.sv",
    "rtl/phy/nicodc_timing_gen_4p.sv",
    "rtl/phy/nicodc_tmds_4pix_phy.sv",
    "rtl/phy/nicodc_tmds_enc_4p.sv",
}

files = []
for d in scan_dirs:
    full_d = os.path.join(repo, d)
    if not os.path.isdir(full_d):
        continue
    for root, _, fnames in os.walk(full_d):
        for f in sorted(fnames):
            if f.endswith((".sv", ".v")):
                rel = os.path.relpath(os.path.join(root, f), repo).replace("\\", "/")
                files.append(rel)

files.sort()
print(f"Scanning {len(files)} RTL files across {', '.join(scan_dirs)}...")

re_ifdef  = re.compile(r'^\s*`ifdef\s+(\w+)')
re_ifndef = re.compile(r'^\s*`ifndef\s+(\w+)')
re_elsif  = re.compile(r'^\s*`elsif\s+(\w+)')
re_else   = re.compile(r'^\s*`else\b')
re_endif  = re.compile(r'^\s*`endif\b')

re_initial = re.compile(r'\binitial\b')
re_altera  = re.compile(r'\b(altera_attribute|ramstyle)\b')

def strip_comments_preserve_lines(text):
    # Replace block comments with spaces/newlines preserving line numbers
    def repl_block(m):
        return "\n" * m.group(0).count("\n")
    text = re.sub(r'/\*.*?\*/', repl_block, text, flags=re.S)
    lines = text.splitlines()
    out = []
    for ln in lines:
        # Remove // line comments (unless inside string, simple heuristic sufficient for SV RTL)
        idx = ln.find("//")
        if idx >= 0:
            ln = ln[:idx]
        out.append(ln)
    return out

violations = []
waived_fpga_only = 0

for rel in files:
    path = os.path.join(repo, rel)
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        raw = fh.read()
    lines = strip_comments_preserve_lines(raw)

    # Track preprocessor condition stack: list of tuples (kind, macro_name, inverted)
    # kind in ('ifdef', 'ifndef')
    stack = []

    def in_ifndef_synthesis():
        for kind, mac, inv in stack:
            if (kind == 'ifndef' and mac == 'SYNTHESIS' and not inv) or \
               (kind == 'ifdef'  and mac == 'SYNTHESIS' and inv):
                return True
        return False

    def in_ifdef_fpga():
        for kind, mac, inv in stack:
            if kind == 'ifdef' and mac == 'NICODC_TARGET_FPGA' and not inv:
                return True
        return False

    for lineno, ln in enumerate(lines, start=1):
        m = re_ifdef.match(ln)
        if m:
            stack.append(('ifdef', m.group(1), False))
            continue
        m = re_ifndef.match(ln)
        if m:
            stack.append(('ifndef', m.group(1), False))
            continue
        m = re_elsif.match(ln)
        if m:
            if stack:
                stack[-1] = ('ifdef', m.group(1), False)
            continue
        if re_else.match(ln):
            if stack:
                k, mac, inv = stack[-1]
                stack[-1] = (k, mac, not inv)
            continue
        if re_endif.match(ln):
            if stack:
                stack.pop()
            continue

        # Check 1: initial block outside `ifndef SYNTHESIS
        if re_initial.search(ln):
            if not in_ifndef_synthesis():
                if rel in fpga_only_rel:
                    waived_fpga_only += 1
                else:
                    violations.append(f"  [INITIAL-OUTSIDE-IFNDEF-SYNTHESIS] {rel}:{lineno}: {ln.strip()}")

        # Check 2: altera_attribute or ramstyle outside `ifdef NICODC_TARGET_FPGA
        # Ignore parameter declaration names like `parameter string FPGA_RAMSTYLE = "M20K"` (uppercase)
        if re_altera.search(ln):
            if not in_ifdef_fpga():
                if rel in fpga_only_rel:
                    waived_fpga_only += 1
                else:
                    violations.append(f"  [FPGA-ATTR-OUTSIDE-TARGET-FPGA]   {rel}:{lineno}: {ln.strip()}")

if violations:
    print("FAIL: ASIC RTL hygiene violations found:")
    for v in violations:
        print(v)
    sys.exit(1)

print(f"PASS: 0 ASIC hygiene violations across {len(files)} RTL files! (FPGA-only legacy PHY files skipped: {waived_fpga_only})")
PYEOF

echo ""
echo "=== [2/2] Verilator --lint-only -Wall -DNICODC_TARGET_ICS55 Sign-Off Sweep ==="

WAIVER="$HERE/waivers.vlt"

PRIM_SRCS=(
  "$REPO/rtl/prim/nicodc_prim_ram_2p.sv"
  "$REPO/rtl/prim/nicodc_prim_ram_1p.sv"
  "$REPO/rtl/prim/nicodc_prim_icg.sv"
  "$REPO/rtl/prim/nicodc_prim_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_mcp.sv"
  "$REPO/rtl/prim/nicodc_prim_rst_sync.sv"
  "$REPO/rtl/prim/nicodc_prim_clk_mux.sv"
  "$REPO/rtl/prim/nicodc_prim_fifo_async.sv"
)

CORE_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "$REPO/rtl/core/nicodc_pkg.sv"
  "${PRIM_SRCS[@]}"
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

PHY_ASIC_SRCS=(
  "$REPO/rtl/phy/nicodc_timing_gen_1p.sv"
  "$REPO/rtl/phy/nicodc_dpi_out.sv"
  "$REPO/rtl/phy/nicodc_dpi_bridge_1p.sv"
  "$REPO/rtl/phy/nicodc_i2c_master.sv"
)

SOC_SRCS=(
  "$REPO/rtl/soc/nicodc_apb_to_axil.sv"
  "$REPO/rtl/soc/nicodc_axi_bus_guard.sv"
  "$REPO/rtl/soc/nicodc_soc_csr_mux.sv"
  "$REPO/rtl/soc/nicodc_soc_macro.sv"
  "$REPO/rtl/soc/nicodc_soc_macro_apb.sv"
)

SUBSYS_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "${PRIM_SRCS[@]}"
  "$REPO/rtl/subsys/nicodc_sg_dma_axi.sv"
  "$REPO/rtl/subsys/nicodc_chip_xbar.sv"
  "$REPO/rtl/subsys/nicodc_host_par_bridge.sv"
  "$REPO/rtl/subsys/nicodc_host_pcie_adapt.sv"
  "$REPO/rtl/subsys/nicodc_vram_stub_ctrl.sv"
)

CHIP_SYS_SRCS=(
  "$REPO/rtl/generated/nicodc_regs_pkg.sv"
  "${PRIM_SRCS[@]}"
  "$REPO/rtl/chip/cru/nicodc_ics55_pll_wrap.sv"
  "$REPO/rtl/chip/cru/nicodc_cru.sv"
  "$REPO/rtl/chip/boot/nicodc_boot_otp.sv"
  "$REPO/rtl/chip/dft/nicodc_dft_ctrl.sv"
  "$REPO/rtl/chip/debug/nicodc_jtag_debug.sv"
)

run_lint() {
  local label="$1"
  local top="$2"
  shift 2
  printf "  [LINT] %-52s ... " "$label"
  verilator --lint-only -Wall -Wno-DECLFILENAME -DNICODC_TARGET_ICS55 \
    "$WAIVER" --top-module "$top" "$@"
  echo "PASS"
}

# Primitives
for pmod in nicodc_prim_ram_2p nicodc_prim_ram_1p nicodc_prim_icg nicodc_prim_sync \
            nicodc_prim_mcp nicodc_prim_rst_sync nicodc_prim_clk_mux nicodc_prim_fifo_async; do
  run_lint "rtl/prim/${pmod}" "$pmod" "${PRIM_SRCS[@]}"
done
run_lint "rtl/prim/nicodc_prim_ram_1p [HAS_WBE=1]" nicodc_prim_ram_1p -GHAS_WBE=1 -GDATA_W=32 "${PRIM_SRCS[@]}"
run_lint "rtl/prim/nicodc_prim_fifo_async [USE_REGFILE=1]" nicodc_prim_fifo_async -GDEPTH=32 -GDATA_W=32 -GUSE_REGFILE=1 "${PRIM_SRCS[@]}"

# Core profiles
run_lint "nicodc_core [MPW_BASIC, HAS_WB=1]" nicodc_core \
  -GNUM_PLANES=2 -GHAS_PLANE_LUT=0 -GHAS_SCALER=0 -GHAS_WRITEBACK=1 \
  -GHAS_T64K_LINEBUF=0 -GPREFETCH_DEPTH=512 -GPROFILE_ID=1 "${CORE_SRCS[@]}"

run_lint "nicodc_core [MPW_BASIC, HAS_WB=0]" nicodc_core \
  -GNUM_PLANES=2 -GHAS_PLANE_LUT=0 -GHAS_SCALER=0 -GHAS_WRITEBACK=0 \
  -GHAS_T64K_LINEBUF=0 -GPREFETCH_DEPTH=512 -GPROFILE_ID=1 "${CORE_SRCS[@]}"

run_lint "nicodc_core [FULL, T64K_LINEBUF=1, PREFETCH=512]" nicodc_core \
  -GNUM_PLANES=4 -GHAS_PLANE_LUT=1 -GHAS_SCALER=1 -GHAS_WRITEBACK=1 \
  -GHAS_T64K_LINEBUF=1 -GPREFETCH_DEPTH=512 -GPROFILE_ID=0 "${CORE_SRCS[@]}"

# ASIC PHY / DPI / I2C
run_lint "nicodc_dpi_bridge_1p" nicodc_dpi_bridge_1p "${PRIM_SRCS[@]}" "${PHY_ASIC_SRCS[@]}"
run_lint "nicodc_i2c_master"    nicodc_i2c_master    "${PRIM_SRCS[@]}" "${PHY_ASIC_SRCS[@]}"

# SoC Macros (AXI4-Lite & APB3/4, MPW_BASIC & FULL, WB=1 & WB=0)
run_lint "nicodc_soc_macro [MPW_BASIC, WB=1]" nicodc_soc_macro \
  -GPROFILE_ID=1 -GHAS_WRITEBACK=1 "${CORE_SRCS[@]}" "${PHY_ASIC_SRCS[@]}" "${SOC_SRCS[@]}"

run_lint "nicodc_soc_macro [MPW_BASIC, WB=0]" nicodc_soc_macro \
  -GPROFILE_ID=1 -GHAS_WRITEBACK=0 "${CORE_SRCS[@]}" "${PHY_ASIC_SRCS[@]}" "${SOC_SRCS[@]}"

run_lint "nicodc_soc_macro [FULL, WB=1]" nicodc_soc_macro \
  -GPROFILE_ID=0 -GHAS_WRITEBACK=1 "${CORE_SRCS[@]}" "${PHY_ASIC_SRCS[@]}" "${SOC_SRCS[@]}"

run_lint "nicodc_soc_macro_apb [MPW_BASIC, WB=0]" nicodc_soc_macro_apb \
  -GPROFILE_ID=1 -GHAS_WRITEBACK=0 "${CORE_SRCS[@]}" "${PHY_ASIC_SRCS[@]}" "${SOC_SRCS[@]}"

run_lint "nicodc_soc_macro_apb [FULL, WB=1]" nicodc_soc_macro_apb \
  -GPROFILE_ID=0 -GHAS_WRITEBACK=1 "${CORE_SRCS[@]}" "${PHY_ASIC_SRCS[@]}" "${SOC_SRCS[@]}"

# Host / Memory Subsystems
for smod in nicodc_sg_dma_axi nicodc_chip_xbar nicodc_host_par_bridge nicodc_host_pcie_adapt nicodc_vram_stub_ctrl; do
  run_lint "rtl/subsys/${smod}" "$smod" "${SUBSYS_SRCS[@]}"
done
run_lint "nicodc_chip_xbar [EXT_GPU=1, NO_DMA, 48b]" nicodc_chip_xbar \
  -GHAS_EXT_GPU_MST=1 -GHAS_SG_DMA=0 -GGPU_ADDR_W=48 -GGPU_ID_W=4 "${SUBSYS_SRCS[@]}"
run_lint "nicodc_host_par_bridge [CDC_USE_REGFILE=1]" nicodc_host_par_bridge \
  -GCDC_USE_REGFILE=1 "${SUBSYS_SRCS[@]}"
run_lint "nicodc_vram_stub_ctrl [EXT_DATA_W=32]" nicodc_vram_stub_ctrl \
  -GEXT_DATA_W=32 "${SUBSYS_SRCS[@]}"

# Chip System (CRU, Boot/OTP, DFT, JTAG Debug)
for cmod in nicodc_ics55_pll_wrap nicodc_cru nicodc_boot_otp nicodc_dft_ctrl nicodc_jtag_debug; do
  run_lint "rtl/chip/${cmod}" "$cmod" "${CHIP_SYS_SRCS[@]}"
done
run_lint "nicodc_dft_ctrl [MBIST_ADDR_DEPTH=1024]" nicodc_dft_ctrl \
  -GMBIST_ADDR_DEPTH=1024 "${CHIP_SYS_SRCS[@]}"

# Standalone ASIC Top (if present from T8)
if [ -f "$REPO/rtl/chip/nicodc_standalone_top.sv" ]; then
  STANDALONE_SRCS=(
    "${CORE_SRCS[@]}"
    "${PHY_ASIC_SRCS[@]}"
    "${SOC_SRCS[@]}"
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
  )
  run_lint "nicodc_standalone_top [FULL]" nicodc_standalone_top "${STANDALONE_SRCS[@]}"
  run_lint "nicodc_standalone_top [MPW_BASIC + FUSED_GPU, 32b]" nicodc_standalone_top \
    -GPROFILE_ID=1 -GHOST_IF_MODE=0 -GEXT_VRAM_DATA_W=32 -GHAS_SG_DMA=0 \
    -GHAS_EXT_GPU=1 -GEXT_GPU_ADDR_W=48 -GCDC_USE_REGFILE=1 "${STANDALONE_SRCS[@]}"
  if [ -f "$REPO/rtl/chip/nicodc_padring.sv" ]; then
    run_lint "nicodc_padring [FULL, 16b]" nicodc_padring "${STANDALONE_SRCS[@]}" "$REPO/rtl/chip/nicodc_padring.sv"
    run_lint "nicodc_padring [MPW_BASIC, 32b, NO_DMA]" nicodc_padring \
      -GPROFILE_ID=1 -GEXT_VRAM_DATA_W=32 -GHAS_SG_DMA=0 -GCDC_USE_REGFILE=1 \
      "${STANDALONE_SRCS[@]}" "$REPO/rtl/chip/nicodc_padring.sv"
  fi
else
  echo "  [INFO] rtl/chip/nicodc_standalone_top.sv not present yet (will be linted once T8 lands)."
fi

echo ""
echo "========================================================================"
echo "  ICS55 ASIC STATIC SIGN-OFF GATE: ALL CHECKS PASSED (0 WARNINGS)!"
echo "========================================================================"
