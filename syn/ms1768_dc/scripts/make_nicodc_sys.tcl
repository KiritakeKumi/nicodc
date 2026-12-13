# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

# make_nicodc_sys.tcl
# Quartus Prime Pro 26.3 Platform Designer generator for nicodc MS1768 v4 shell.
# Connects:
#   - altera_pcie_a10_hip (PCIe#1 Gen3 x8/x4, Avalon-MM 256-bit bursting, 1172:DC01, class 0x038000)
#       * BAR0 (16 KiB 32-bit non-pref): PCIe HIP CRA (MSI IRQ enable at offset 0x0050)
#       * BAR2 (64 KiB 32-bit non-pref): nicodc_core + shell CSR @ dc_clk (150 MHz)
#       * BAR4 (256 MiB 64-bit pref): 256-bit BURSTING direct VRAM window into TOP DDR4-2133
#   - altera_emif (TOP DDR4-2133, 72-bit ECC, 2 GiB, 266.667 MHz Y4 refclk, no debug ISSP)
#   - Arbitration on emif_pipe.s0: dc_rd_pipe=16, dc_wb_pipe=2, bar4_pipe=1 (display scanout priority)
#   - Clock-crossing Avalon-MM bridges exposing:
#       * nicodc_csr (32-bit, 16-bit byte addr @ dc_clk 150 MHz) -> nicodc_core + shell CSR
#       * dc_rd_avmm (64-bit burst<=64, 31-bit byte addr @ dc_clk 150 MHz) -> TOP DDR4
#       * dc_wb_avmm (64-bit burst<=64, 31-bit byte addr @ dc_clk 150 MHz) -> TOP DDR4
#       * pcie_rxm_irq (16-bit interrupt receiver @ coreclkout_hip 250 MHz) -> PCIe MSI

package require qsys

create_system nicodc_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AXF40AA

# =============================================================================
# 1. External Clock & Reset Inputs for dc_clk (150 MHz) & sys_clk (100 MHz)
# =============================================================================
add_instance dc_clk_in altera_clock_bridge
set_instance_parameter_value dc_clk_in EXPLICIT_CLOCK_RATE 150000000

add_instance dc_rst_in altera_reset_bridge
set_instance_parameter_value dc_rst_in ACTIVE_LOW_RESET 1
set_instance_parameter_value dc_rst_in SYNCHRONOUS_EDGES deassert
set_instance_parameter_value dc_rst_in USE_RESET_REQUEST 0
add_connection dc_clk_in.out_clk dc_rst_in.clk

add_instance sys_clk_in altera_clock_bridge
set_instance_parameter_value sys_clk_in EXPLICIT_CLOCK_RATE 100000000

add_instance sys_rst_in altera_reset_bridge
set_instance_parameter_value sys_rst_in ACTIVE_LOW_RESET 0
set_instance_parameter_value sys_rst_in SYNCHRONOUS_EDGES deassert
set_instance_parameter_value sys_rst_in USE_RESET_REQUEST 0
add_connection sys_clk_in.out_clk sys_rst_in.clk

# =============================================================================
# 2. PCIe#1 Hard IP (Gen3 x4, Avalon-MM 128-bit Bursting @ 250 MHz, CRA+MSI, XCVR Reconfig)
# =============================================================================
add_instance pcie altera_pcie_a10_hip
foreach {k v} [list \
  wrala_hwtcl 2 \
  interface_type_hwtcl "Avalon-MM" \
  avmm_addr_width_hwtcl 64 \
  cb_pcie_mode_hwtcl 0 \
  cb_pcie_rx_lite_hwtcl 0 \
  cg_impl_cra_av_slave_port_hwtcl 1 \
  xcvr_reconfig_hwtcl 1 \
  pll_refclk_freq_hwtcl "100 MHz" \
  port_type_hwtcl "Native endpoint" \
  vendor_id_hwtcl 4466 \
  device_id_hwtcl 56321 \
  revision_id_hwtcl 4 \
  class_code_hwtcl 229376 \
  subsystem_vendor_id_hwtcl 4466 \
  subsystem_device_id_hwtcl 56321 \
  bar0_type_hwtcl "32-bit non-prefetchable memory" \
  bar2_type_hwtcl "32-bit non-prefetchable memory" \
  bar4_type_hwtcl "64-bit prefetchable memory" \
  maximum_payload_size_hwtcl 256 \
  rx_buffer_credit_alloc_hwtcl "Balanced" \
  enable_hip_status_for_avmm_hwtcl 1 \
  user_txs_addr_width_hwtcl 48 \
  enable_example_design_sim_hwtcl 0 \
  enable_example_design_tb_hwtcl 0 \
] {
  set_instance_parameter_value pcie $k $v
}

# Connect free-running 100 MHz sys_clk/sys_rst to PCIe XCVR/PLL reconfig interfaces
# so PreSICE user recalibration runs even when clk_pcie1 / coreclkout_hip is 0 Hz or npor=0.
add_connection sys_clk_in.out_clk   pcie.xcvr_reconfig_clk
add_connection sys_rst_in.out_reset pcie.xcvr_reconfig_reset
add_connection sys_clk_in.out_clk   pcie.reconfig_pll0_clk
add_connection sys_rst_in.out_reset pcie.reconfig_pll0_reset
add_connection sys_clk_in.out_clk   pcie.reconfig_pll1_clk
add_connection sys_rst_in.out_reset pcie.reconfig_pll1_reset

add_instance pcie_coreclk_bridge altera_clock_bridge
set_instance_parameter_value pcie_coreclk_bridge EXPLICIT_CLOCK_RATE 250000000
add_connection pcie.coreclkout_hip pcie_coreclk_bridge.in_clk

add_instance pcie_nreset_bridge altera_reset_bridge
set_instance_parameter_value pcie_nreset_bridge ACTIVE_LOW_RESET 1
set_instance_parameter_value pcie_nreset_bridge SYNCHRONOUS_EDGES deassert
set_instance_parameter_value pcie_nreset_bridge USE_RESET_REQUEST 0
add_connection pcie.coreclkout_hip pcie_nreset_bridge.clk
add_connection pcie.app_nreset_status pcie_nreset_bridge.in_reset

# =============================================================================
# 3. TOP DDR4-2133 EMIF (72-bit ECC, 2 GiB, 266.667 MHz Y4 refclk, no debug ISSP)
# =============================================================================
add_instance emif altera_emif
foreach {k v} [list \
  PROTOCOL_ENUM PROTOCOL_DDR4 \
  PHY_DDR4_CONFIG_ENUM CONFIG_PHY_AND_HARD_CTRL \
  PHY_DDR4_MEM_CLK_FREQ_MHZ 1066.667 \
  PHY_DDR4_DEFAULT_REF_CLK_FREQ false \
  PHY_DDR4_USER_REF_CLK_FREQ_MHZ 266.667 \
  PHY_DDR4_REF_CLK_JITTER_PS 10.0 \
  PHY_DDR4_RATE_ENUM RATE_QUARTER \
  PHY_DDR4_CORE_CLKS_SHARING_ENUM CORE_CLKS_SHARING_DISABLED \
  PHY_DDR4_IO_VOLTAGE 1.2 \
  PHY_DDR4_DEFAULT_IO true \
  PHY_DDR4_USER_AC_SLEW_RATE_ENUM SLEW_RATE_FAST \
  PHY_DDR4_USER_CK_SLEW_RATE_ENUM SLEW_RATE_FAST \
  PHY_DDR4_USER_AUTO_STARTING_VREFIN_EN true \
  PHY_DDR4_USER_STARTING_VREFIN 70.0 \
  PHY_DDR4_USER_DLL_CORE_UPDN_EN true \
  PHY_DDR4_HPS_ENABLE_EARLY_RELEASE false \
  PHY_DDR4_USER_PING_PONG_EN false \
  MEM_DDR4_FORMAT_ENUM MEM_FORMAT_DISCRETE \
  MEM_DDR4_SPEEDBIN_ENUM DDR4_SPEEDBIN_2133 \
  MEM_DDR4_DQ_WIDTH 72 \
  MEM_DDR4_DQ_PER_DQS 8 \
  MEM_DDR4_ROW_ADDR_WIDTH 15 \
  MEM_DDR4_COL_ADDR_WIDTH 10 \
  MEM_DDR4_BANK_ADDR_WIDTH 2 \
  MEM_DDR4_BANK_GROUP_WIDTH 1 \
  MEM_DDR4_DISCRETE_CS_WIDTH 1 \
  MEM_DDR4_NUM_OF_DIMMS 1 \
  MEM_DDR4_RANKS_PER_DIMM 1 \
  MEM_DDR4_CK_WIDTH 1 \
  MEM_DDR4_CKE_PER_DIMM 1 \
  MEM_DDR4_CHIP_ID_WIDTH 0 \
  MEM_DDR4_BL_ENUM DDR4_BL_BL8 \
  MEM_DDR4_BT_ENUM DDR4_BT_SEQUENTIAL \
  MEM_DDR4_DLL_EN true \
  MEM_DDR4_DM_EN true \
  MEM_DDR4_READ_DBI true \
  MEM_DDR4_WRITE_DBI false \
  MEM_DDR4_WRITE_CRC false \
  MEM_DDR4_ALERT_PAR_EN true \
  MEM_DDR4_ALERT_N_AC_LANE 0 \
  MEM_DDR4_ALERT_N_AC_PIN 0 \
  MEM_DDR4_ALERT_N_DQS_GROUP 0 \
  MEM_DDR4_AC_PERSISTENT_ERROR false \
  MEM_DDR4_ATCL_ENUM DDR4_ATCL_DISABLED \
  MEM_DDR4_CAL_MODE 0 \
  MEM_DDR4_DRV_STR_ENUM DDR4_DRV_STR_RZQ_7 \
  MEM_DDR4_RTT_NOM_ENUM DDR4_RTT_NOM_RZQ_4 \
  MEM_DDR4_USE_DEFAULT_ODT true \
  MEM_DDR4_ODT_IN_POWERDOWN true \
  MEM_DDR4_DEFAULT_VREFOUT true \
  MEM_DDR4_USER_VREFDQ_TRAINING_VALUE 56.0 \
  MEM_DDR4_DISCRETE_MIRROR_ADDRESSING_EN false \
  MEM_DDR4_MIRROR_ADDRESSING_EN true \
  MEM_DDR4_GEARDOWN DDR4_GEARDOWN_HR \
  MEM_DDR4_HIDE_ADV_MR_SETTINGS true \
  MEM_DDR4_INTERNAL_VREFDQ_MONITOR false \
  MEM_DDR4_MAX_POWERDOWN false \
  MEM_DDR4_PER_DRAM_ADDR false \
  MEM_DDR4_SELF_RFSH_ABORT false \
  MEM_DDR4_TEMP_CONTROLLED_RFSH_ENA false \
  MEM_DDR4_TEMP_SENSOR_READOUT false \
  MEM_DDR4_READ_PREAMBLE 2 \
  MEM_DDR4_READ_PREAMBLE_TRAINING false \
  MEM_DDR4_WRITE_PREAMBLE 1 \
  MEM_DDR4_TCL 15 \
  MEM_DDR4_WTCL 11 \
  MEM_DDR4_TCCD_L_CYC 6 \
  MEM_DDR4_TCCD_S_CYC 4 \
  MEM_DDR4_TDIVW_DJ_CYC 0.1 \
  MEM_DDR4_TDIVW_TOTAL_UI 0.2 \
  MEM_DDR4_TDQSCK_PS 180 \
  MEM_DDR4_TDQSQ_PS 66 \
  MEM_DDR4_TDQSQ_UI 0.16 \
  MEM_DDR4_TDQSS_CYC 0.27 \
  MEM_DDR4_TDSH_CYC 0.18 \
  MEM_DDR4_TDSS_CYC 0.18 \
  MEM_DDR4_TDVWP_UI 0.69 \
  MEM_DDR4_TFAW_NS 30.0 \
  MEM_DDR4_TIH_DC_MV 75 \
  MEM_DDR4_TIH_PS 95 \
  MEM_DDR4_TINIT_US 500 \
  MEM_DDR4_TIS_AC_MV 100 \
  MEM_DDR4_TIS_PS 60 \
  MEM_DDR4_TMRD_CK_CYC 8 \
  MEM_DDR4_TQH_CYC 0.38 \
  MEM_DDR4_TQH_UI 0.76 \
  MEM_DDR4_TQSH_CYC 0.38 \
  MEM_DDR4_TRAS_NS 33.0 \
  MEM_DDR4_TRCD_NS 14.06 \
  MEM_DDR4_TREFI_US 7.8 \
  MEM_DDR4_TRFC_NS 260.0 \
  MEM_DDR4_TRP_NS 14.06 \
  MEM_DDR4_TRRD_L_CYC 7 \
  MEM_DDR4_TRRD_S_CYC 6 \
  MEM_DDR4_TWLH_PS 125.0 \
  MEM_DDR4_TWLS_PS 125.0 \
  MEM_DDR4_TWR_NS 15.0 \
  MEM_DDR4_TWTR_L_CYC 8 \
  MEM_DDR4_TWTR_S_CYC 3 \
  MEM_DDR4_VDIVW_TOTAL 136 \
  CTRL_DDR4_ECC_EN true \
  CTRL_DDR4_ECC_AUTO_CORRECTION_EN true \
  CTRL_DDR4_REORDER_EN true \
  CTRL_DDR4_STARVE_LIMIT 10 \
  CTRL_DDR4_AUTO_POWER_DOWN_EN false \
  CTRL_DDR4_AUTO_PRECHARGE_EN false \
  CTRL_DDR4_MMR_EN false \
  CTRL_DDR4_SELF_REFRESH_EN false \
  CTRL_DDR4_USER_PRIORITY_EN false \
  CTRL_DDR4_USER_REFRESH_EN false \
  BOARD_DDR4_USE_DEFAULT_ISI_VALUES true \
  BOARD_DDR4_USE_DEFAULT_SLEW_RATES true \
  BOARD_DDR4_AC_TO_CK_SKEW_NS 0.0 \
  BOARD_DDR4_BRD_SKEW_WITHIN_AC_NS 0.02 \
  BOARD_DDR4_BRD_SKEW_WITHIN_DQS_NS 0.02 \
  BOARD_DDR4_DQS_TO_CK_SKEW_NS 0.02 \
  BOARD_DDR4_IS_SKEW_WITHIN_AC_DESKEWED false \
  BOARD_DDR4_IS_SKEW_WITHIN_DQS_DESKEWED true \
  BOARD_DDR4_MAX_CK_DELAY_NS 0.6 \
  BOARD_DDR4_MAX_DQS_DELAY_NS 0.6 \
  BOARD_DDR4_PKG_BRD_SKEW_WITHIN_AC_NS 0.02 \
  BOARD_DDR4_PKG_BRD_SKEW_WITHIN_DQS_NS 0.02 \
  BOARD_DDR4_SKEW_BETWEEN_DIMMS_NS 0.05 \
  BOARD_DDR4_SKEW_BETWEEN_DQS_NS 0.02 \
  DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE CAL_DEBUG_EXPORT_MODE_DISABLED \
  DIAG_DDR4_EX_DESIGN_ISSP_EN false \
  DIAG_DDR4_EFFICIENCY_MONITOR EFFMON_MODE_DISABLED \
] {
  set_instance_parameter_value emif $k $v
}

# =============================================================================
# 4. Bridges & Interconnect
# =============================================================================

# 4a0. PCIe BAR0 (16 KiB 32-bit non-pref) -> PCIe HIP CRA (MSI IRQ control @ 0x0050)
add_connection pcie.rxm_bar0 pcie.cra
set_connection_parameter_value pcie.rxm_bar0/pcie.cra baseAddress 0x0

# 4a. PCIe BAR2 (250 MHz -> 150 MHz, 32-bit, 64 KiB) -> nicodc_csr exported @ dc_clk
add_instance csr_cc altera_avalon_mm_clock_crossing_bridge
foreach {k v} {DATA_WIDTH 32 SYMBOL_WIDTH 8 ADDRESS_WIDTH 16 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 1 COMMAND_FIFO_DEPTH 4 RESPONSE_FIFO_DEPTH 4} {
  set_instance_parameter_value csr_cc $k $v
}
add_connection pcie.coreclkout_hip    csr_cc.s0_clk
add_connection pcie.app_nreset_status csr_cc.s0_reset
add_connection dc_clk_in.out_clk      csr_cc.m0_clk
add_connection dc_rst_in.out_reset    csr_cc.m0_reset
add_connection pcie.rxm_bar2          csr_cc.s0
set_connection_parameter_value pcie.rxm_bar2/csr_cc.s0 baseAddress 0x0

# 4a-EMIF. Registered 512-bit Pipeline Bridge right in front of TOP DDR4 EMIF (266.67 MHz)
add_instance emif_pipe altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 512 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 16 MAX_PENDING_RESPONSES 32
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1 LINEWRAPBURSTS 0} {
  set_instance_parameter_value emif_pipe $k $v
}
add_connection emif.emif_usr_clk_clock_source   emif_pipe.clk
add_connection emif.emif_usr_reset_reset_source emif_pipe.reset
add_connection emif_pipe.m0                     emif.ctrl_amm_avalon_slave_0
set_connection_parameter_value emif_pipe.m0/emif.ctrl_amm_avalon_slave_0 baseAddress 0x0

# 4b. PCIe BAR4 (250 MHz -> 266.67 MHz, 128-bit BURSTING, EXACTLY 256 MiB direct VRAM window)
# bar4_cc has ADDRESS_WIDTH=28 (256 MiB byte span) so PCIe HIP auto-sizes BAR4 to 256 MiB.
# bar4_win maps that 256 MiB window (2^24 x 16B words) into lower 256 MiB of 2 GiB EMIF.
add_instance bar4_cc altera_avalon_mm_clock_crossing_bridge
foreach {k v} {DATA_WIDTH 128 SYMBOL_WIDTH 8 ADDRESS_WIDTH 28 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 32 COMMAND_FIFO_DEPTH 16 RESPONSE_FIFO_DEPTH 64} {
  set_instance_parameter_value bar4_cc $k $v
}
add_connection pcie.coreclkout_hip             bar4_cc.s0_clk
add_connection pcie.app_nreset_status          bar4_cc.s0_reset
add_connection emif.emif_usr_clk_clock_source  bar4_cc.m0_clk
add_connection emif.emif_usr_reset_reset_source bar4_cc.m0_reset
add_connection pcie.rxm_bar4                   bar4_cc.s0
set_connection_parameter_value pcie.rxm_bar4/bar4_cc.s0 baseAddress 0x0

add_instance bar4_win altera_address_span_extender
foreach {k v} {DATA_WIDTH 128 BURSTCOUNT_WIDTH 6 MASTER_ADDRESS_WIDTH 31
               SLAVE_ADDRESS_WIDTH 24 ENABLE_SLAVE_PORT false
               MAX_PENDING_READS 16} {
  set_instance_parameter_value bar4_win $k $v
}
add_connection emif.emif_usr_clk_clock_source   bar4_win.clock
add_connection emif.emif_usr_reset_reset_source bar4_win.reset
add_connection bar4_cc.m0                       bar4_win.windowed_slave
set_connection_parameter_value bar4_cc.m0/bar4_win.windowed_slave baseAddress 0x0

add_instance bar4_pipe altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 128 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 32 MAX_PENDING_RESPONSES 16
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1 LINEWRAPBURSTS 0} {
  set_instance_parameter_value bar4_pipe $k $v
}
add_connection emif.emif_usr_clk_clock_source   bar4_pipe.clk
add_connection emif.emif_usr_reset_reset_source bar4_pipe.reset
add_connection bar4_win.expanded_master         bar4_pipe.s0
set_connection_parameter_value bar4_win.expanded_master/bar4_pipe.s0 baseAddress 0x0
add_connection bar4_pipe.m0                     emif_pipe.s0
set_connection_parameter_value bar4_pipe.m0/emif_pipe.s0 baseAddress 0x0
set_connection_parameter_value bar4_pipe.m0/emif_pipe.s0 arbitrationPriority 1

# 4d. nicodc_core Read DMA (dc_clk 150 MHz, 64-bit burst<=64) -> dc_rd_pipe -> emif_pipe -> TOP DDR4
# Priority arbitrationShares=16 so live 1080p60 scanout always wins DDR4 over PCIe BAR4 writes.
add_instance dc_rd_cc altera_avalon_mm_clock_crossing_bridge
foreach {k v} {DATA_WIDTH 64 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 64 COMMAND_FIFO_DEPTH 32 RESPONSE_FIFO_DEPTH 256} {
  set_instance_parameter_value dc_rd_cc $k $v
}
add_connection dc_clk_in.out_clk                dc_rd_cc.s0_clk
add_connection dc_rst_in.out_reset              dc_rd_cc.s0_reset
add_connection emif.emif_usr_clk_clock_source   dc_rd_cc.m0_clk
add_connection emif.emif_usr_reset_reset_source dc_rd_cc.m0_reset

add_instance dc_rd_pipe altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 64 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 64 MAX_PENDING_RESPONSES 32
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1 LINEWRAPBURSTS 0} {
  set_instance_parameter_value dc_rd_pipe $k $v
}
add_connection emif.emif_usr_clk_clock_source   dc_rd_pipe.clk
add_connection emif.emif_usr_reset_reset_source dc_rd_pipe.reset
add_connection dc_rd_cc.m0                      dc_rd_pipe.s0
set_connection_parameter_value dc_rd_cc.m0/dc_rd_pipe.s0 baseAddress 0x0
add_connection dc_rd_pipe.m0                    emif_pipe.s0
set_connection_parameter_value dc_rd_pipe.m0/emif_pipe.s0 baseAddress 0x0
set_connection_parameter_value dc_rd_pipe.m0/emif_pipe.s0 arbitrationPriority 16

# 4e. nicodc_core Writeback DMA (dc_clk 150 MHz, 64-bit burst<=64) -> dc_wb_pipe -> emif_pipe -> TOP DDR4
add_instance dc_wb_cc altera_avalon_mm_clock_crossing_bridge
foreach {k v} {DATA_WIDTH 64 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 64 COMMAND_FIFO_DEPTH 64 RESPONSE_FIFO_DEPTH 128} {
  set_instance_parameter_value dc_wb_cc $k $v
}
add_connection dc_clk_in.out_clk                dc_wb_cc.s0_clk
add_connection dc_rst_in.out_reset              dc_wb_cc.s0_reset
add_connection emif.emif_usr_clk_clock_source   dc_wb_cc.m0_clk
add_connection emif.emif_usr_reset_reset_source dc_wb_cc.m0_reset

add_instance dc_wb_pipe altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 64 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 64 MAX_PENDING_RESPONSES 32
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1 LINEWRAPBURSTS 0} {
  set_instance_parameter_value dc_wb_pipe $k $v
}
add_connection emif.emif_usr_clk_clock_source   dc_wb_pipe.clk
add_connection emif.emif_usr_reset_reset_source dc_wb_pipe.reset
add_connection dc_wb_cc.m0                      dc_wb_pipe.s0
set_connection_parameter_value dc_wb_cc.m0/dc_wb_pipe.s0 baseAddress 0x0
add_connection dc_wb_pipe.m0                    emif_pipe.s0
set_connection_parameter_value dc_wb_pipe.m0/emif_pipe.s0 baseAddress 0x0
set_connection_parameter_value dc_wb_pipe.m0/emif_pipe.s0 arbitrationPriority 2

# 4f. PCIe Bus-Master Pull DMA Write Path (pcie_coreclk 250 MHz, 128-bit burst<=32) -> TOP DDR4
# Priority=2 (below dc_rd_pipe=16 so live 1080p60 display scanout always wins DDR4 arbitration).
add_instance dma_wr_cc altera_avalon_mm_clock_crossing_bridge
foreach {k v} {DATA_WIDTH 128 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 32 COMMAND_FIFO_DEPTH 64 RESPONSE_FIFO_DEPTH 64} {
  set_instance_parameter_value dma_wr_cc $k $v
}
add_connection pcie.coreclkout_hip             dma_wr_cc.s0_clk
add_connection pcie.app_nreset_status          dma_wr_cc.s0_reset
add_connection emif.emif_usr_clk_clock_source  dma_wr_cc.m0_clk
add_connection emif.emif_usr_reset_reset_source dma_wr_cc.m0_reset

add_instance dma_wr_pipe altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 128 SYMBOL_WIDTH 8 ADDRESS_WIDTH 31 USE_AUTO_ADDRESS_WIDTH 0
               ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 32 MAX_PENDING_RESPONSES 4
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1 LINEWRAPBURSTS 0} {
  set_instance_parameter_value dma_wr_pipe $k $v
}
add_connection emif.emif_usr_clk_clock_source   dma_wr_pipe.clk
add_connection emif.emif_usr_reset_reset_source dma_wr_pipe.reset
add_connection dma_wr_cc.m0                     dma_wr_pipe.s0
set_connection_parameter_value dma_wr_cc.m0/dma_wr_pipe.s0 baseAddress 0x0
add_connection dma_wr_pipe.m0                   emif_pipe.s0
set_connection_parameter_value dma_wr_pipe.m0/emif_pipe.s0 baseAddress 0x0
set_connection_parameter_value dma_wr_pipe.m0/emif_pipe.s0 arbitrationPriority 2

# =============================================================================
# 5. Exports
# =============================================================================
foreach {n t d i} {
  dc_clk            clock     end   dc_clk_in.in_clk
  dc_rst_n          reset     end   dc_rst_in.in_reset
  sys_clk           clock     end   sys_clk_in.in_clk
  sys_rst           reset     end   sys_rst_in.in_reset
  pcie_refclk       clock     end   pcie.refclk
  pcie_npor         conduit   end   pcie.npor
  pcie_hip_serial   conduit   end   pcie.hip_serial
  pcie_hip_ctrl     conduit   end   pcie.hip_ctrl
  pcie_hip_pipe     conduit   end   pcie.hip_pipe
  pcie_hip_status   conduit   end   pcie.hip_status
  pcie_currentspeed conduit   end   pcie.currentspeed
  pcie_rxm_irq      interrupt end   pcie.rxm_irq
  pcie_txs          avalon    end   pcie.txs
  pcie_xcvr_rcfg    avalon    end   pcie.xcvr_reconfig
  pcie_pll0_rcfg    avalon    end   pcie.reconfig_pll0
  pcie_pll1_rcfg    avalon    end   pcie.reconfig_pll1
  pcie_coreclk      clock     start pcie_coreclk_bridge.out_clk
  pcie_app_nreset   reset     start pcie_nreset_bridge.out_reset
  emif_pll_ref_clk  clock     end   emif.pll_ref_clk_clock_sink
  emif_global_reset reset     end   emif.global_reset_reset_sink
  emif_oct          conduit   end   emif.oct_conduit_end
  emif_mem          conduit   end   emif.mem_conduit_end
  emif_status       conduit   end   emif.status_conduit_end
  nicodc_csr        avalon    start csr_cc.m0
  dc_rd_avmm        avalon    end   dc_rd_cc.s0
  dc_wb_avmm        avalon    end   dc_wb_cc.s0
  dma_wr_avmm       avalon    end   dma_wr_cc.s0
} {
  add_interface $n $t $d
  set_interface_property $n EXPORT_OF $i
}

foreach m [validate_system] {
  if {[string match Error* $m] || [string match Warning* $m]} {
    puts "VALIDATE: $m"
  }
}
save_system nicodc_sys.qsys
