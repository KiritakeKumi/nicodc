#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

# Generate Quartus Prime Pro 26.3 IP cores and Platform Designer subsystem for nicodc MS1768 full shell
# Target: Microsoft 1768 (Catapult v3 Longs Peak, Arria 10 10AXF40AA)
#   - PCIe#1 Gen3 x8/x4 (1172:DC01, 48-bit TXS, BAR2 64KiB CSR, BAR4 256MiB DDR4 VRAM, BAR0 DMA)
#   - TOP DDR4-2133 EMIF (72-bit ECC, 2 GiB, 266.667 MHz Y4 refclk)
#   - IOPLL (100 MHz clk_u59 -> 100 MHz sys_clk + 150 MHz dc_clk)
#   - QSFP-HDMI fPLL (644.53125 MHz Y5 -> 742.5 MHz / 1485 Mbps) + 4x40-bit Native PHY + Reset + ISSP
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
B="$HERE/build"
OUT="$B/ip"
mkdir -p "$OUT"

# Quartus Prime Pro 26.3 Platform Designer toolchain resolution:
# Set QSYS_BIN (e.g. /opt/altera_pro/26.3/qsys/bin or /c/altera_pro/26.3/qsys/bin)
# or ensure ip-deploy / qsys-script / qsys-generate are on PATH.
find_tool() {
  local name="$1"
  if [ -n "${QSYS_BIN:-}" ]; then
    if [ -x "$QSYS_BIN/${name}.exe" ]; then
      echo "$QSYS_BIN/${name}.exe"
      return 0
    elif [ -x "$QSYS_BIN/$name" ]; then
      echo "$QSYS_BIN/$name"
      return 0
    fi
  fi
  local found
  found="$(command -v "$name" || command -v "${name}.exe" || true)"
  if [ -z "$found" ]; then
    echo "ERROR: $name not found. Set QSYS_BIN or add Quartus qsys/bin to PATH." >&2
    exit 1
  fi
  echo "$found"
}

IPD="$(find_tool ip-deploy)"
QSYS_SCRIPT="$(find_tool qsys-script)"
QSYS_GEN="$(find_tool qsys-generate)"

PART="10AXF40AA"
DATA_RATE="${NICODC_DATA_RATE:-1485.0}"
FPLL_OUT="${NICODC_FPLL_OUT:-742.5}"
REFCLK="644.53125"

dep() {
  local name="$1"; shift
  if [ -f "$OUT/$name.ip" ]; then
    echo "  [cached] $name.ip"
    return 0
  fi
  echo "  -> $name"
  "$IPD" --family="Arria 10" --part="$PART" --output-directory="$OUT" --output-name="$name" "$@"
}

echo "=== 1. Deploying standalone Arria 10 IPs (IOPLL, QSFP-HDMI XCVR, ISSP) ==="

# 1. System + DC IOPLL: 100 MHz (clk_u59 AP20) -> outclk_0 = 100 MHz (sys_clk), outclk_1 = 150 MHz (dc_clk)
dep nicodc_iopll \
  --component-name=altera_iopll \
  -cp=gui_reference_clock_frequency=100.0 \
  -cp=gui_use_locked=true \
  -cp=gui_number_of_clocks=2 \
  -cp=gui_output_clock_frequency0=100.0 \
  -cp=gui_output_clock_frequency1=150.0

# 2. QSFP-HDMI Transceiver Fractional PLL (Y5 644.53125 MHz -> 742.5 MHz / 1485 Mbps, reconfig enabled)
dep nicodc_xcvr_fpll \
  --component-name=altera_xcvr_fpll_a10 \
  -cp=gui_fpll_mode=2 \
  -cp=gui_hssi_prot_mode=0 \
  -cp=gui_hssi_output_clock_frequency="$FPLL_OUT" \
  -cp=gui_reference_clock_frequency="$REFCLK" \
  -cp=gui_desired_refclk_frequency="$REFCLK" \
  -cp=gui_enable_fractional=true \
  -cp=gui_bw_sel=low \
  -cp=gui_enable_pld_cal_busy_port=true \
  -cp=enable_mcgb=1 \
  -cp=enable_hfreq_clk=1 \
  -cp=enable_pll_reconfig=1

# 3. QSFP-HDMI Native PHY: 4x TX-only, Standard PCS 20-bit PMA + Serialize x2 = 40-bit/lane, not_bonded
dep nicodc_xcvr_phy \
  --component-name=altera_xcvr_native_a10 \
  -cp=protocol_mode=basic_std \
  -cp=duplex_mode=tx \
  -cp=channels=4 \
  -cp=bonded_mode=not_bonded \
  -cp=set_data_rate="$DATA_RATE" \
  -cp=enable_simple_interface=1 \
  -cp=std_pcs_pma_width=20 \
  "-cp=std_tx_byte_ser_mode=Serialize x2" \
  -cp=rcfg_enable=1 \
  -cp=rcfg_shared=1

# 4. QSFP-HDMI Reset Controller: 4 TX channels, 1 TX PLL, 100 MHz sys_clk
dep nicodc_xcvr_rst \
  --component-name=altera_xcvr_reset_control \
  -cp=CHANNELS=4 \
  -cp=PLLS=1 \
  -cp=SYS_CLK_IN_MHZ=100 \
  -cp=SYNCHRONIZE_RESET=1 \
  -cp=TX_PLL_ENABLE=1 \
  -cp=T_PLL_POWERDOWN=1000 \
  -cp=TX_ENABLE=1 \
  -cp=T_TX_ANALOGRESET=70000 \
  -cp=T_TX_DIGITALRESET=70000 \
  -cp=RX_ENABLE=0 \
  -cp=gui_split_interfaces=0

# 5. ISSP ("NDCS") for JTAG live bring-up telemetry & fallback override
dep nicodc_issp \
  --component-name=altera_in_system_sources_probes \
  -cp=instance_id=NDCS \
  -cp=probe_width=256 \
  -cp=source_width=128 \
  -cp=source_initial_value=0

echo "=== 2. Building Platform Designer system: nicodc_sys.qsys (PCIe1 + TOP DDR4-2133) ==="
cd "$B"
if [ ! -f "$B/nicodc_sys.qsys" ]; then
  rm -f "$B/nicodc_sys_tmp.qpf" "$B/nicodc_sys_tmp.qsf"
  "$QSYS_SCRIPT" --new-quartus-project="$B/nicodc_sys_tmp.qpf" --script="$HERE/scripts/make_nicodc_sys.tcl"
fi

echo "=== 3. Generating synthesis HDL for nicodc_sys.qsys ==="
if [ ! -f "$B/nicodc_sys/synth/nicodc_sys.v" ]; then
  "$QSYS_GEN" "$B/nicodc_sys.qsys" --synthesis=VERILOG --family="Arria 10" --part="$PART"
fi

echo "=== IP & Platform Designer generation complete ==="
ls -lh "$OUT"/*.ip "$B/nicodc_sys.qsys" "$B/nicodc_sys/synth/nicodc_sys.v"
