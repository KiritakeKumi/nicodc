# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

# nicodc_ms1768.sdc
# Timing constraints for nicodc full MS1768 PCIe + DDR4-2133 + DC + QSFP-HDMI shell (Arria 10 10AXF40AA)
# NOTE: Must be loaded AFTER all QSYS_FILE / IP_FILE SDCs so IP-generated clocks exist when set_clock_groups runs.

# Board reference clocks
create_clock -name clk_u59   -period 10.000 [get_ports clk_u59]
create_clock -name clk_y4    -period  3.750 [get_ports clk_y4]
create_clock -name clk_y5    -period  1.551516 [get_ports clk_y5]
create_clock -name clk_pcie1 -period 10.000 [get_ports clk_pcie1]

derive_clock_uncertainty

# Asynchronous clock groups across independent clock domains (all crossings use 2-FF / Gray-coded async FIFOs):
#   1. clk_u59 / sys_clk (100 MHz) & XCVR reconfig avmmclk
#   2. dc_clk (150 MHz, u_iopll outclk1)
#   3. clk_y5 / fPLL / QSFP-HDMI TX (37.125 MHz tx_clkout)
#   4. clk_pcie1 / PCIe HIP (250 MHz coreclkout_hip / pld_clk)
#   5. clk_y4 / TOP DDR4 EMIF (266.67 MHz emif_usr_clk / 1066.67 MHz DDR4)
set_clock_groups -asynchronous \
    -group [get_clocks -nowarn {clk_u59 *u_iopll*outclk0* *u_phy*avmmclk*}] \
    -group [get_clocks -nowarn {*u_iopll*outclk1*}] \
    -group [get_clocks -nowarn {clk_y5 *u_fpll* *u_phy*tx_*}] \
    -group [get_clocks -nowarn {clk_pcie1 *pcie*}] \
    -group [get_clocks -nowarn {clk_y4 *emif*}]

# Explicit false paths on slow/async board I/O & reset synchronizers
set_false_path -from [get_ports {modprsl scl_ch1 sda_ch1 pcie1_perstn}]
set_false_path -to   [get_ports {scl_ch1 sda_ch1 leds[*]}]
set_false_path -from [get_registers {por_cnt*}]
set_false_path -to   [get_registers {sys_rst_pipe[*] dc_rst_pipe[*] tx_rst_pipe[*]}]
# False-path only crossings between user logic and ISSP (NEVER -from/-to {*u_issp*} globally,
# which would disable Hold analysis inside u_issp's own JTAG TCK shift chain!)
set_false_path -from [get_registers {issp_prb[*]}] -to [get_registers {*u_issp*}]
set_false_path -from [get_registers {*u_issp*}]    -to [get_registers {recal_jtag_s[*] jtag_*_s*}]
