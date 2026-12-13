#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

# Build nicodc full MS1768 PCIe + TOP DDR4-2133 + nicodc_core + QSFP-HDMI bitstream
# Target: Microsoft 1768 (Catapult v3 Longs Peak, Arria 10 10AXF40AA), Quartus Prime Pro 26.3
# Usage: bash scripts/build.sh [--no-compile]
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
B="$HERE/build"
mkdir -p "$B"

# Quartus Prime Pro 26.3 toolchain resolution:
# Set QUARTUS_BIN (e.g. /opt/altera_pro/26.3/quartus/bin or /c/altera_pro/26.3/quartus/bin64)
# or ensure quartus_sh is on PATH. Configure LM_LICENSE_FILE in your environment if needed.
if [ -n "${QUARTUS_BIN:-}" ]; then
  QUARTUS_SH="$QUARTUS_BIN/quartus_sh"
  [ -x "${QUARTUS_SH}.exe" ] && QUARTUS_SH="${QUARTUS_SH}.exe"
else
  QUARTUS_SH="$(command -v quartus_sh || command -v quartus_sh.exe || true)"
  if [ -z "$QUARTUS_SH" ]; then
    echo "ERROR: quartus_sh not found. Set QUARTUS_BIN or add Quartus bin directory to PATH." >&2
    exit 1
  fi
fi

# Ensure IPs and Platform Designer system are generated
if [ ! -f "$B/nicodc_sys/synth/nicodc_sys.v" ] || [ ! -f "$B/ip/nicodc_xcvr_phy.ip" ]; then
  bash "$HERE/scripts/gen_ip.sh"
fi

cat > "$B/nicodc_ms1768.qpf" <<'EOF'
PROJECT_REVISION = "nicodc_ms1768"
EOF

cat > "$B/nicodc_ms1768.qsf" <<'EOF'
set_global_assignment -name FAMILY "Arria 10"
set_global_assignment -name DEVICE 10AXF40AA
set_global_assignment -name TOP_LEVEL_ENTITY nicodc_ms1768_top
set_global_assignment -name PROJECT_OUTPUT_DIRECTORY output_files
set_global_assignment -name NUM_PARALLEL_PROCESSORS 8
set_global_assignment -name MIN_CORE_JUNCTION_TEMP 0
set_global_assignment -name MAX_CORE_JUNCTION_TEMP 100
set_global_assignment -name AUTO_RESERVE_CLKUSR_FOR_CALIBRATION OFF
set_global_assignment -name ENABLE_OCT_DONE OFF
set_global_assignment -name STRATIXV_CONFIGURATION_SCHEME "ACTIVE SERIAL X4"
set_global_assignment -name USE_CONFIGURATION_DEVICE ON
set_global_assignment -name CRC_ERROR_OPEN_DRAIN ON
set_global_assignment -name RESERVE_DATA0_AFTER_CONFIGURATION "USE AS REGULAR IO"
set_global_assignment -name ACTIVE_SERIAL_CLOCK FREQ_100MHZ
set_global_assignment -name RESERVE_ALL_UNUSED_PINS_WEAK_PULLUP "AS INPUT TRI-STATED"
set_global_assignment -name ENABLE_CONFIGURATION_PINS OFF
set_global_assignment -name ENABLE_BOOT_SEL_PIN OFF
set_global_assignment -name POWER_PRESET_COOLING_SOLUTION "23 MM HEAT SINK WITH 200 LFPM AIRFLOW"
set_global_assignment -name POWER_BOARD_THERMAL_MODEL "NONE (CONSERVATIVE)"
set_global_assignment -name OPTIMIZATION_MODE "AGGRESSIVE PERFORMANCE"

# ---- Packages & Generated Regmap ----
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/generated/nicodc_regs_pkg.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_pkg.sv

# ---- nicodc_core RTL ----
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_unpack.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_csc.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_lut1d.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_ctm3x3.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_compositor.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_dither.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_crc32.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_pattern_gen.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_t64k_addr.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_plane_fetch.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_axi_rd_arb.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_scaler.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_wb_dma.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_regfile.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/core/nicodc_core.sv

# ---- QSFP-HDMI PHY RTL ----
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/phy/nicodc_tmds_enc_4p.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/phy/nicodc_tmds_4pix_phy.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/phy/nicodc_timing_gen_4p.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/phy/nicodc_i2c_master.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/phy/nicodc_qsfp_hdmi_init.sv

# ---- Shell Bridges RTL ----
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_avmm_to_axil.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_axi4_rd_to_avmm.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_axi4_wr_to_avmm.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_disp_bridge.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_pcie_recal.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/shell/nicodc_pull_dma.sv

# ---- Board Top ----
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/nicodc_ms1768_top.sv

# ---- Platform Designer System & Arria 10 IPs ----
set_global_assignment -name QSYS_FILE nicodc_sys.qsys
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_pcie.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_emif.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_emif_pipe.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_bar4_win.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_bar4_pipe.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_rd_pipe.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_wb_pipe.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dma_wr_pipe.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_pcie_coreclk_bridge.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_pcie_nreset_bridge.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_clk_in.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_rst_in.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_sys_clk_in.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_sys_rst_in.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_csr_cc.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_bar4_cc.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_rd_cc.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dc_wb_cc.ip
set_global_assignment -name IP_FILE ip/nicodc_sys/nicodc_sys_dma_wr_cc.ip
set_global_assignment -name IP_FILE ip/nicodc_iopll.ip
set_global_assignment -name IP_FILE ip/nicodc_xcvr_fpll.ip
set_global_assignment -name IP_FILE ip/nicodc_xcvr_phy.ip
set_global_assignment -name IP_FILE ip/nicodc_xcvr_rst.ip
set_global_assignment -name IP_FILE ip/nicodc_issp.ip

# ---- Top SDC MUST be listed AFTER all QSYS/IP files so set_clock_groups sees all IP clocks ----
set_global_assignment -name SDC_FILE ../rtl/nicodc_ms1768.sdc

# ---- System & Refclocks ----
set_location_assignment PIN_AP20 -to clk_u59
set_instance_assignment -name IO_STANDARD "1.8 V" -to clk_u59
set_instance_assignment -name GLOBAL_SIGNAL GLOBAL_CLOCK -to clk_u59

set_location_assignment PIN_J3 -to clk_y4
set_location_assignment PIN_K3 -to "clk_y4(n)"
set_instance_assignment -name IO_STANDARD LVDS -to clk_y4

set_location_assignment PIN_U29 -to clk_y5
set_location_assignment PIN_U28 -to "clk_y5(n)"
set_instance_assignment -name IO_STANDARD LVDS -to clk_y5

set_location_assignment PIN_AN29 -to clk_pcie1
set_instance_assignment -name IO_STANDARD LVDS -to clk_pcie1

# ---- PCIe#1 (Gen3 x4 edge lanes 0-3, PERST# AW16) ----
set_location_assignment PIN_AW16 -to pcie1_perstn
set_instance_assignment -name IO_STANDARD "1.8 V" -to pcie1_perstn
set_location_assignment PIN_AN33 -to pcie1_rx[0]
set_location_assignment PIN_AU37 -to pcie1_tx[0]
set_location_assignment PIN_AM31 -to pcie1_rx[1]
set_location_assignment PIN_AT35 -to pcie1_tx[1]
set_location_assignment PIN_AM35 -to pcie1_rx[2]
set_location_assignment PIN_AT39 -to pcie1_tx[2]
set_location_assignment PIN_AL33 -to pcie1_rx[3]
set_location_assignment PIN_AR37 -to pcie1_tx[3]
set_instance_assignment -name IO_STANDARD "HIGH SPEED DIFFERENTIAL I/O" -to pcie1_rx[*]
set_instance_assignment -name IO_STANDARD "HIGH SPEED DIFFERENTIAL I/O" -to pcie1_tx[*]

# ---- QSFP-HDMI TX Lanes (R37=CK, T39=D0/B, U37=D1/G, V39=D2/R) ----
set_location_assignment PIN_R37 -to qsfp_tx[0]
set_location_assignment PIN_T39 -to qsfp_tx[1]
set_location_assignment PIN_U37 -to qsfp_tx[2]
set_location_assignment PIN_V39 -to qsfp_tx[3]
set_instance_assignment -name IO_STANDARD "HIGH SPEED DIFFERENTIAL I/O" -to qsfp_tx[*]
set_instance_assignment -name XCVR_VCCR_VCCT_VOLTAGE 1_0V -to qsfp_tx[*]

# ---- QSFP ModPrsL & I2C Bus 1 ----
set_location_assignment PIN_AG15 -to modprsl
set_location_assignment PIN_K20  -to scl_ch1
set_location_assignment PIN_L20  -to sda_ch1
set_instance_assignment -name IO_STANDARD "1.8 V" -to modprsl
set_instance_assignment -name IO_STANDARD "1.8 V" -to scl_ch1
set_instance_assignment -name IO_STANDARD "1.8 V" -to sda_ch1
set_instance_assignment -name SLEW_RATE 0 -to scl_ch1
set_instance_assignment -name SLEW_RATE 0 -to sda_ch1

# ---- TOP DDR4-2133 EMIF (72-bit ECC, verified MS1768 pinout) ----
set_location_assignment PIN_L5  -to emif_top_mem_mem_a[0]
set_location_assignment PIN_M5  -to emif_top_mem_mem_a[1]
set_location_assignment PIN_L4  -to emif_top_mem_mem_a[2]
set_location_assignment PIN_M4  -to emif_top_mem_mem_a[3]
set_location_assignment PIN_M6  -to emif_top_mem_mem_a[4]
set_location_assignment PIN_M7  -to emif_top_mem_mem_a[5]
set_location_assignment PIN_K7  -to emif_top_mem_mem_a[6]
set_location_assignment PIN_L7  -to emif_top_mem_mem_a[7]
set_location_assignment PIN_K5  -to emif_top_mem_mem_a[8]
set_location_assignment PIN_K6  -to emif_top_mem_mem_a[9]
set_location_assignment PIN_N6  -to emif_top_mem_mem_a[10]
set_location_assignment PIN_N7  -to emif_top_mem_mem_a[11]
set_location_assignment PIN_L3  -to emif_top_mem_mem_a[12]
set_location_assignment PIN_K1  -to emif_top_mem_mem_a[13]
set_location_assignment PIN_K2  -to emif_top_mem_mem_a[14]
set_location_assignment PIN_H3  -to emif_top_mem_mem_a[15]
set_location_assignment PIN_H4  -to emif_top_mem_mem_a[16]
set_location_assignment PIN_R11 -to emif_top_mem_mem_act_n[0]
set_location_assignment PIN_E5  -to emif_top_mem_mem_alert_n[0]
set_location_assignment PIN_P11 -to emif_top_mem_mem_cs_n[0]
set_location_assignment PIN_J1  -to emif_top_mem_mem_ba[0]
set_location_assignment PIN_J4  -to emif_top_mem_mem_ba[1]
set_location_assignment PIN_J5  -to emif_top_mem_mem_bg[0]
set_location_assignment PIN_N8  -to emif_top_mem_mem_ck[0]
set_location_assignment PIN_M9  -to emif_top_mem_mem_ck_n[0]
set_location_assignment PIN_P9  -to emif_top_mem_mem_cke[0]
set_location_assignment PIN_E6  -to emif_top_mem_mem_dbi_n[0]
set_location_assignment PIN_C8  -to emif_top_mem_mem_dbi_n[1]
set_location_assignment PIN_E2  -to emif_top_mem_mem_dbi_n[2]
set_location_assignment PIN_J8  -to emif_top_mem_mem_dbi_n[3]
set_location_assignment PIN_J10 -to emif_top_mem_mem_dbi_n[4]
set_location_assignment PIN_M1  -to emif_top_mem_mem_dbi_n[5]
set_location_assignment PIN_V7  -to emif_top_mem_mem_dbi_n[6]
set_location_assignment PIN_T4  -to emif_top_mem_mem_dbi_n[7]
set_location_assignment PIN_V11 -to emif_top_mem_mem_dbi_n[8]
set_location_assignment PIN_F5  -to emif_top_mem_mem_dq[0]
set_location_assignment PIN_C4  -to emif_top_mem_mem_dq[1]
set_location_assignment PIN_C3  -to emif_top_mem_mem_dq[2]
set_location_assignment PIN_D3  -to emif_top_mem_mem_dq[3]
set_location_assignment PIN_C2  -to emif_top_mem_mem_dq[4]
set_location_assignment PIN_F7  -to emif_top_mem_mem_dq[5]
set_location_assignment PIN_E7  -to emif_top_mem_mem_dq[6]
set_location_assignment PIN_D6  -to emif_top_mem_mem_dq[7]
set_location_assignment PIN_C7  -to emif_top_mem_mem_dq[8]
set_location_assignment PIN_D8  -to emif_top_mem_mem_dq[9]
set_location_assignment PIN_B7  -to emif_top_mem_mem_dq[10]
set_location_assignment PIN_B5  -to emif_top_mem_mem_dq[11]
set_location_assignment PIN_F8  -to emif_top_mem_mem_dq[12]
set_location_assignment PIN_B4  -to emif_top_mem_mem_dq[13]
set_location_assignment PIN_A5  -to emif_top_mem_mem_dq[14]
set_location_assignment PIN_E8  -to emif_top_mem_mem_dq[15]
set_location_assignment PIN_D1  -to emif_top_mem_mem_dq[16]
set_location_assignment PIN_G1  -to emif_top_mem_mem_dq[17]
set_location_assignment PIN_C1  -to emif_top_mem_mem_dq[18]
set_location_assignment PIN_G2  -to emif_top_mem_mem_dq[19]
set_location_assignment PIN_E1  -to emif_top_mem_mem_dq[20]
set_location_assignment PIN_F4  -to emif_top_mem_mem_dq[21]
set_location_assignment PIN_F2  -to emif_top_mem_mem_dq[22]
set_location_assignment PIN_H2  -to emif_top_mem_mem_dq[23]
set_location_assignment PIN_K8  -to emif_top_mem_mem_dq[24]
set_location_assignment PIN_G7  -to emif_top_mem_mem_dq[25]
set_location_assignment PIN_G9  -to emif_top_mem_mem_dq[26]
set_location_assignment PIN_J6  -to emif_top_mem_mem_dq[27]
set_location_assignment PIN_H8  -to emif_top_mem_mem_dq[28]
set_location_assignment PIN_F9  -to emif_top_mem_mem_dq[29]
set_location_assignment PIN_H7  -to emif_top_mem_mem_dq[30]
set_location_assignment PIN_H6  -to emif_top_mem_mem_dq[31]
set_location_assignment PIN_J9  -to emif_top_mem_mem_dq[32]
set_location_assignment PIN_K11 -to emif_top_mem_mem_dq[33]
set_location_assignment PIN_J11 -to emif_top_mem_mem_dq[34]
set_location_assignment PIN_N13 -to emif_top_mem_mem_dq[35]
set_location_assignment PIN_M12 -to emif_top_mem_mem_dq[36]
set_location_assignment PIN_K10 -to emif_top_mem_mem_dq[37]
set_location_assignment PIN_N12 -to emif_top_mem_mem_dq[38]
set_location_assignment PIN_M11 -to emif_top_mem_mem_dq[39]
set_location_assignment PIN_P4  -to emif_top_mem_mem_dq[40]
set_location_assignment PIN_P1  -to emif_top_mem_mem_dq[41]
set_location_assignment PIN_N3  -to emif_top_mem_mem_dq[42]
set_location_assignment PIN_R3  -to emif_top_mem_mem_dq[43]
set_location_assignment PIN_N4  -to emif_top_mem_mem_dq[44]
set_location_assignment PIN_R2  -to emif_top_mem_mem_dq[45]
set_location_assignment PIN_M2  -to emif_top_mem_mem_dq[46]
set_location_assignment PIN_R1  -to emif_top_mem_mem_dq[47]
set_location_assignment PIN_R5  -to emif_top_mem_mem_dq[48]
set_location_assignment PIN_U7  -to emif_top_mem_mem_dq[49]
set_location_assignment PIN_T5  -to emif_top_mem_mem_dq[50]
set_location_assignment PIN_T7  -to emif_top_mem_mem_dq[51]
set_location_assignment PIN_P5  -to emif_top_mem_mem_dq[52]
set_location_assignment PIN_W6  -to emif_top_mem_mem_dq[53]
set_location_assignment PIN_P6  -to emif_top_mem_mem_dq[54]
set_location_assignment PIN_W5  -to emif_top_mem_mem_dq[55]
set_location_assignment PIN_U4  -to emif_top_mem_mem_dq[56]
set_location_assignment PIN_W4  -to emif_top_mem_mem_dq[57]
set_location_assignment PIN_T2  -to emif_top_mem_mem_dq[58]
set_location_assignment PIN_V4  -to emif_top_mem_mem_dq[59]
set_location_assignment PIN_U2  -to emif_top_mem_mem_dq[60]
set_location_assignment PIN_U1  -to emif_top_mem_mem_dq[61]
set_location_assignment PIN_T3  -to emif_top_mem_mem_dq[62]
set_location_assignment PIN_W3  -to emif_top_mem_mem_dq[63]
set_location_assignment PIN_R7  -to emif_top_mem_mem_dq[64]
set_location_assignment PIN_V8  -to emif_top_mem_mem_dq[65]
set_location_assignment PIN_T8  -to emif_top_mem_mem_dq[66]
set_location_assignment PIN_U9  -to emif_top_mem_mem_dq[67]
set_location_assignment PIN_T9  -to emif_top_mem_mem_dq[68]
set_location_assignment PIN_V9  -to emif_top_mem_mem_dq[69]
set_location_assignment PIN_U11 -to emif_top_mem_mem_dq[70]
set_location_assignment PIN_R6  -to emif_top_mem_mem_dq[71]
set_location_assignment PIN_D4  -to emif_top_mem_mem_dqs[0]
set_location_assignment PIN_D5  -to emif_top_mem_mem_dqs_n[0]
set_location_assignment PIN_B6  -to emif_top_mem_mem_dqs[1]
set_location_assignment PIN_C6  -to emif_top_mem_mem_dqs_n[1]
set_location_assignment PIN_E3  -to emif_top_mem_mem_dqs[2]
set_location_assignment PIN_F3  -to emif_top_mem_mem_dqs_n[2]
set_location_assignment PIN_G5  -to emif_top_mem_mem_dqs[3]
set_location_assignment PIN_G6  -to emif_top_mem_mem_dqs_n[3]
set_location_assignment PIN_M10 -to emif_top_mem_mem_dqs[4]
set_location_assignment PIN_N11 -to emif_top_mem_mem_dqs_n[4]
set_location_assignment PIN_N1  -to emif_top_mem_mem_dqs[5]
set_location_assignment PIN_N2  -to emif_top_mem_mem_dqs_n[5]
set_location_assignment PIN_U5  -to emif_top_mem_mem_dqs[6]
set_location_assignment PIN_U6  -to emif_top_mem_mem_dqs_n[6]
set_location_assignment PIN_V1  -to emif_top_mem_mem_dqs[7]
set_location_assignment PIN_V2  -to emif_top_mem_mem_dqs_n[7]
set_location_assignment PIN_W9  -to emif_top_mem_mem_dqs[8]
set_location_assignment PIN_W10 -to emif_top_mem_mem_dqs_n[8]
set_location_assignment PIN_P8  -to emif_top_mem_mem_odt[0]
set_location_assignment PIN_P10 -to emif_top_mem_mem_par[0]
set_location_assignment PIN_L9  -to emif_top_mem_mem_reset_n[0]
set_location_assignment PIN_L2  -to emif_top_oct_oct_rzqin

# ---- Onboard 1.8 V LEDs ----
set_location_assignment PIN_AM17 -to leds[0]
set_location_assignment PIN_AH18 -to leds[1]
set_location_assignment PIN_AJ18 -to leds[2]
set_location_assignment PIN_AH17 -to leds[3]
set_location_assignment PIN_AJ16 -to leds[4]
set_location_assignment PIN_AK17 -to leds[5]
set_location_assignment PIN_AK16 -to leds[6]
set_location_assignment PIN_AK18 -to leds[7]
set_location_assignment PIN_AL18 -to leds[8]
set_instance_assignment -name IO_STANDARD "1.8 V" -to leds[*]
set_instance_assignment -name OUTPUT_IO_TIMING_NEAR_END_VMEAS "HALF VCCIO" -rise -to leds[*]
set_instance_assignment -name OUTPUT_IO_TIMING_NEAR_END_VMEAS "HALF VCCIO" -fall -to leds[*]
set_instance_assignment -name OUTPUT_IO_TIMING_FAR_END_VMEAS "HALF SIGNAL SWING" -rise -to leds[*]
set_instance_assignment -name OUTPUT_IO_TIMING_FAR_END_VMEAS "HALF SIGNAL SWING" -fall -to leds[*]
EOF

if [ "${1:-}" = "--no-compile" ]; then
  echo "Generated $B/nicodc_ms1768.qpf and .qsf (--no-compile)."
  exit 0
fi

cd "$B"
echo "Running Quartus Prime Pro 26.3 full compile (nicodc_ms1768)..."
"$QUARTUS_SH" --flow compile nicodc_ms1768 2>&1 | tee compile.log
echo "=== Build Summary ==="
ls -lh output_files/nicodc_ms1768.sof
cat output_files/nicodc_ms1768.sta.summary
