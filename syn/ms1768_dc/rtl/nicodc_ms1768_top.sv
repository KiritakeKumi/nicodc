// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_ms1768_top.sv
// Full integrated MS1768 (Catapult v3 Longs Peak, Arria 10 10AXF40AA) PCIe KMS display card top.
// Integrates:
//   - nicodc_sys (Platform Designer):
//       * PCIe#1 Gen3 x8/x4 (1172:DC01, class 0x038000, 48-bit TXS, BAR0 DMA, BAR2 64KiB CSR, BAR4 256MiB VRAM)
//       * TOP DDR4-2133 EMIF (72-bit ECC, 2 GiB, 266.667 MHz Y4 refclk)
//       * Clock-crossing bridges to dc_clk (150 MHz): nicodc_csr, dc_rd_avmm, dc_wb_avmm
//   - nicodc_avmm_to_axil + Shell CSR (0x4000..0x4018)
//   - nicodc_core (150 MHz: 4-plane t64k/linear/NV12/P010, 8x4 scaler, full color, CRC32, Writeback)
//   - nicodc_axi4_rd_to_avmm + nicodc_axi4_wr_to_avmm (64-bit bursting -> DDR4-2133)
//   - nicodc_disp_bridge (150 MHz 1-pix -> 37.125 MHz 4-pix async M20K FIFO + Phase 0 fallback bars)
//   - nicodc_tmds_4pix_phy + Arria 10 fPLL + 4x40-bit Native PHY + DS250DF810/NB7NQ621M I2C sequencer
//   - ISSP ("NDCS") for JTAG live bring-up telemetry

module nicodc_ms1768_top (
    // Board oscillators & PCIe refclk
    input  wire        clk_u59,         // PIN_AP20, 100 MHz 1.8V
    input  wire        clk_y4,          // PIN_J3/K3, 266.667 MHz LVDS TOP DDR4 refclk
    input  wire        clk_y5,          // PIN_U29/U28, 644.53125 MHz LVDS QSFP refclk
    input  wire        clk_pcie1,       // PIN_AN29/AN28, 100 MHz LVDS PCIe#1 refclk

    // PCIe#1 (edge connector Gen3 x4 lanes 0..3)
    input  wire        pcie1_perstn,    // PIN_AW16, 1.8V
    input  wire [3:0]  pcie1_rx,
    output wire [3:0]  pcie1_tx,

    // TOP DDR4-2133 EMIF (72-bit ECC)
    output wire [0:0]  emif_top_mem_mem_ck,
    output wire [0:0]  emif_top_mem_mem_ck_n,
    output wire [16:0] emif_top_mem_mem_a,
    output wire [0:0]  emif_top_mem_mem_act_n,
    output wire [1:0]  emif_top_mem_mem_ba,
    output wire [0:0]  emif_top_mem_mem_bg,
    output wire [0:0]  emif_top_mem_mem_cke,
    output wire [0:0]  emif_top_mem_mem_cs_n,
    output wire [0:0]  emif_top_mem_mem_odt,
    output wire [0:0]  emif_top_mem_mem_reset_n,
    output wire [0:0]  emif_top_mem_mem_par,
    input  wire [0:0]  emif_top_mem_mem_alert_n,
    inout  wire [8:0]  emif_top_mem_mem_dqs,
    inout  wire [8:0]  emif_top_mem_mem_dqs_n,
    inout  wire [71:0] emif_top_mem_mem_dq,
    inout  wire [8:0]  emif_top_mem_mem_dbi_n,
    input  wire        emif_top_oct_oct_rzqin,

    // QSFP-HDMI output & I2C Bus 1
    output wire [3:0]  qsfp_tx,         // R37(CK), T39(D0/B), U37(D1/G), V39(D2/R)
    input  wire        modprsl,         // PIN_AG15, 1.8V (0 = HDMI cable/sink active)
    inout  wire        scl_ch1,         // PIN_K20,  1.8V open-drain
    inout  wire        sda_ch1,         // PIN_L20,  1.8V open-drain

    // Onboard 1.8V LEDs
    output wire [8:0]  leds
);
    // =========================================================================
    // 1. Power-on Reset & Dual-Clock IOPLL (sys_clk=100 MHz, dc_clk=150 MHz)
    // =========================================================================
    reg [20:0] por_cnt = 21'd0;
    wire       por_pll_rst = (por_cnt < 21'd32768); // ~0.33 ms high at POR, then permanently 0
    wire       por_emif_ok =  por_cnt[20];          // ~10.5 ms @ 100 MHz
    always @(posedge clk_u59) if (!por_emif_ok) por_cnt <= por_cnt + 21'd1;

    wire sys_clk;
    wire dc_clk;
    wire iopll_locked;

    nicodc_iopll u_iopll (
        .refclk   (clk_u59),
        .rst      (por_pll_rst),
        .outclk_0 (sys_clk),
        .outclk_1 (dc_clk),
        .locked   (iopll_locked)
    );

    reg [3:0] sys_rst_pipe = 4'hF;
    always @(posedge sys_clk or negedge iopll_locked) begin
        if (!iopll_locked) sys_rst_pipe <= 4'hF;
        else               sys_rst_pipe <= {1'b0, sys_rst_pipe[3:1]};
    end
    wire sys_rst   = sys_rst_pipe[0];
    wire sys_rst_n = ~sys_rst;

    reg [3:0] dc_rst_pipe = 4'hF;
    always @(posedge dc_clk or negedge iopll_locked) begin
        if (!iopll_locked) dc_rst_pipe <= 4'hF;
        else               dc_rst_pipe <= {1'b0, dc_rst_pipe[3:1]};
    end
    wire dc_rst_n = ~dc_rst_pipe[0];

    // =========================================================================
    // 2. ISSP ("NDCS") for JTAG Telemetry & Bring-up Overrides
    // =========================================================================
    wire [127:0] issp_src;
    reg  [255:0] issp_prb;
    nicodc_issp u_issp (
        .source (issp_src),
        .probe  (issp_prb)
    );

    wire       jtag_force_fallback = issp_src[0];
    wire [1:0] jtag_fallback_mode  = issp_src[2:1];
    wire [2:0] jtag_fallback_pat   = issp_src[5:3];
    wire       jtag_i2c_reinit_tog = issp_src[6];
    wire       jtag_emif_rst       = issp_src[7];
    wire       jtag_xcvr_rst       = issp_src[8];
    wire       jtag_pcie_recal_tog = issp_src[9];
    wire       jtag_pcie_recal_dis = issp_src[10];

    wire emif_global_reset_n = por_emif_ok & ~jtag_emif_rst;

    // =========================================================================
    // 3. Platform Designer Subsystem: PCIe#1 + TOP DDR4-2133 + Bridges
    // =========================================================================
    wire        csr_waitrequest;
    wire [31:0] csr_readdata;
    wire        csr_readdatavalid;
    wire [31:0] csr_writedata;
    wire [15:0] csr_address;
    wire        csr_write;
    wire        csr_read;
    wire [3:0]  csr_byteenable;

    wire        dc_rd_waitrequest;
    wire [63:0] dc_rd_readdata;
    wire        dc_rd_readdatavalid;
    wire [6:0]  dc_rd_burstcount;
    wire [31:0] dc_rd_address_32;
    wire        dc_rd_read;

    wire        dc_wb_waitrequest;
    wire [6:0]  dc_wb_burstcount;
    wire [63:0] dc_wb_writedata;
    wire [31:0] dc_wb_address_32;
    wire        dc_wb_write;
    wire [7:0]  dc_wb_byteenable;

    // PCIe Bus-Master Pull DMA <-> nicodc_sys (pcie_coreclk 250 MHz, 128-bit)
    wire [47:0]  pcie_txs_address;
    wire         pcie_txs_chipselect;
    wire [15:0]  pcie_txs_byteenable;
    wire [127:0] pcie_txs_readdata;
    wire [127:0] pcie_txs_writedata;
    wire         pcie_txs_read;
    wire         pcie_txs_write;
    wire [5:0]   pcie_txs_burstcount;
    wire         pcie_txs_readdatavalid;
    wire         pcie_txs_waitrequest;

    wire [30:0]  dma_wr_address;
    wire         dma_wr_write;
    wire [127:0] dma_wr_writedata;
    wire [15:0]  dma_wr_byteenable;
    wire [5:0]   dma_wr_burstcount;
    wire         dma_wr_waitrequest;

    wire         dma_busy_p, dma_done_p, dma_err_p, dma_irq_p;
    wire [3:0]   dma_fsm_state_p;
    wire [15:0]  dma_descs_done_p;
    wire [31:0]  dma_bytes_done_p;
    wire [31:0]  dma_cycles_last_p;

    wire        ddr4_cal_success;
    wire        ddr4_cal_fail;
    wire        pcie_dlup;
    wire [3:0]  pcie_lane_act;
    wire [4:0]  pcie_ltssm;
    wire [1:0]  pcie_speed;
    wire        pcie_coreclk;
    wire        pcie_app_nreset;
    wire        pcie_npor_out;
    wire        dc_irq;

    // PCIe XCVR/PLL Reconfiguration Avalon-MM buses (sys_clk 100 MHz domain)
    wire [9:0]  pcie_pll0_addr, pcie_pll1_addr;
    wire        pcie_pll0_rd,   pcie_pll0_wr,   pcie_pll0_wait;
    wire        pcie_pll1_rd,   pcie_pll1_wr,   pcie_pll1_wait;
    wire [31:0] pcie_pll0_wdata, pcie_pll0_rdata;
    wire [31:0] pcie_pll1_wdata, pcie_pll1_rdata;
    wire [11:0] pcie_xcvr_addr;
    wire        pcie_xcvr_rd,   pcie_xcvr_wr,   pcie_xcvr_wait;
    wire [31:0] pcie_xcvr_wdata, pcie_xcvr_rdata;

    wire [19:0] pcie_coreclk_khz;
    wire [3:0]  pcie_recal_state;
    wire [5:0]  pcie_cal_done_mask;
    wire [3:0]  pcie_recal_runs;
    wire        pcie_recal_busy;
    wire        pcie_recal_timeout;
    wire        pcie_recal_need;
    wire        pcie_cal_ok_ever;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] recal_jtag_s = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] recal_csr_s  = 3'd0;
    always @(posedge sys_clk) begin
        recal_jtag_s <= {recal_jtag_s[1:0], jtag_pcie_recal_tog};
        recal_csr_s  <= {recal_csr_s[1:0],  shell_pcie_recal_t};
    end
    wire jtag_pcie_recal_pulse = recal_jtag_s[2] ^ recal_jtag_s[1];
    wire csr_pcie_recal_pulse  = recal_csr_s[2]  ^ recal_csr_s[1];

    nicodc_pcie_recal u_pcie_recal (
        .clk                (sys_clk),
        .rst_n              (sys_rst_n),
        .auto_en            (~jtag_pcie_recal_dis),
        .force_recal_pulse  (jtag_pcie_recal_pulse | csr_pcie_recal_pulse),
        .perst_n_raw        (pcie1_perstn),
        .pcie_dlup_raw      (pcie_dlup),
        .pcie_coreclk       (pcie_coreclk),
        .pcie_npor          (pcie_npor_out),
        .pll0_address       (pcie_pll0_addr),
        .pll0_read          (pcie_pll0_rd),
        .pll0_write         (pcie_pll0_wr),
        .pll0_writedata     (pcie_pll0_wdata),
        .pll0_readdata      (pcie_pll0_rdata),
        .pll0_waitrequest   (pcie_pll0_wait),
        .pll1_address       (pcie_pll1_addr),
        .pll1_read          (pcie_pll1_rd),
        .pll1_write         (pcie_pll1_wr),
        .pll1_writedata     (pcie_pll1_wdata),
        .pll1_readdata      (pcie_pll1_rdata),
        .pll1_waitrequest   (pcie_pll1_wait),
        .xcvr_address       (pcie_xcvr_addr),
        .xcvr_read          (pcie_xcvr_rd),
        .xcvr_write         (pcie_xcvr_wr),
        .xcvr_writedata     (pcie_xcvr_wdata),
        .xcvr_readdata      (pcie_xcvr_rdata),
        .xcvr_waitrequest   (pcie_xcvr_wait),
        .coreclk_khz        (pcie_coreclk_khz),
        .recal_state        (pcie_recal_state),
        .cal_done_mask      (pcie_cal_done_mask),
        .recal_runs         (pcie_recal_runs),
        .recal_busy         (pcie_recal_busy),
        .recal_timeout_seen (pcie_recal_timeout),
        .recal_need         (pcie_recal_need),
        .cal_ok_ever        (pcie_cal_ok_ever)
    );

    // Synchronize level-high dc_irq (dc_clk 150 MHz) into pcie_coreclk (250 MHz) for PCIe MSI
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg dc_irq_pcie_s0 = 1'b0, dc_irq_pcie_s1 = 1'b0;
    always @(posedge pcie_coreclk or negedge pcie_app_nreset) begin
        if (!pcie_app_nreset) begin
            dc_irq_pcie_s0 <= 1'b0;
            dc_irq_pcie_s1 <= 1'b0;
        end else begin
            dc_irq_pcie_s0 <= dc_irq;
            dc_irq_pcie_s1 <= dc_irq_pcie_s0;
        end
    end

    nicodc_sys u_sys (
        .dc_clk_clk                     (dc_clk),
        .dc_rst_n_reset_n               (dc_rst_n),
        .sys_clk_clk                    (sys_clk),
        .sys_rst_reset                  (sys_rst),

        // BAR2 CSR (dc_clk 150 MHz, 16-bit byte addr)
        .nicodc_csr_waitrequest         (csr_waitrequest),
        .nicodc_csr_readdata            (csr_readdata),
        .nicodc_csr_readdatavalid       (csr_readdatavalid),
        .nicodc_csr_burstcount          (),
        .nicodc_csr_writedata           (csr_writedata),
        .nicodc_csr_address             (csr_address),
        .nicodc_csr_write               (csr_write),
        .nicodc_csr_read                (csr_read),
        .nicodc_csr_byteenable          (csr_byteenable),
        .nicodc_csr_debugaccess         (),

        // nicodc_core Read DMA (dc_clk 150 MHz -> TOP DDR4 2 GiB)
        .dc_rd_avmm_waitrequest         (dc_rd_waitrequest),
        .dc_rd_avmm_readdata            (dc_rd_readdata),
        .dc_rd_avmm_readdatavalid       (dc_rd_readdatavalid),
        .dc_rd_avmm_burstcount          (dc_rd_burstcount),
        .dc_rd_avmm_writedata           (64'd0),
        .dc_rd_avmm_address             (dc_rd_address_32[30:0]),
        .dc_rd_avmm_write               (1'b0),
        .dc_rd_avmm_read                (dc_rd_read),
        .dc_rd_avmm_byteenable          (8'hFF),
        .dc_rd_avmm_debugaccess         (1'b0),

        // nicodc_core Writeback DMA (dc_clk 150 MHz -> TOP DDR4 2 GiB)
        .dc_wb_avmm_waitrequest         (dc_wb_waitrequest),
        .dc_wb_avmm_readdata            (),
        .dc_wb_avmm_readdatavalid       (),
        .dc_wb_avmm_burstcount          (dc_wb_burstcount),
        .dc_wb_avmm_writedata           (dc_wb_writedata),
        .dc_wb_avmm_address             (dc_wb_address_32[30:0]),
        .dc_wb_avmm_write               (dc_wb_write),
        .dc_wb_avmm_read                (1'b0),
        .dc_wb_avmm_byteenable          (dc_wb_byteenable),
        .dc_wb_avmm_debugaccess         (1'b0),

        // PCIe Bus-Master Pull DMA Write Path (pcie_coreclk 250 MHz, 128-bit -> TOP DDR4 2 GiB)
        .dma_wr_avmm_waitrequest        (dma_wr_waitrequest),
        .dma_wr_avmm_readdata           (),
        .dma_wr_avmm_readdatavalid      (),
        .dma_wr_avmm_burstcount         (dma_wr_burstcount),
        .dma_wr_avmm_writedata          (dma_wr_writedata),
        .dma_wr_avmm_address            (dma_wr_address),
        .dma_wr_avmm_write              (dma_wr_write),
        .dma_wr_avmm_read               (1'b0),
        .dma_wr_avmm_byteenable         (dma_wr_byteenable),
        .dma_wr_avmm_debugaccess        (1'b0),

        // TOP DDR4-2133 EMIF
        .emif_global_reset_reset_n      (emif_global_reset_n),
        .emif_pll_ref_clk_clk           (clk_y4),
        .emif_oct_oct_rzqin             (emif_top_oct_oct_rzqin),
        .emif_mem_mem_ck                (emif_top_mem_mem_ck),
        .emif_mem_mem_ck_n              (emif_top_mem_mem_ck_n),
        .emif_mem_mem_a                 (emif_top_mem_mem_a),
        .emif_mem_mem_act_n             (emif_top_mem_mem_act_n),
        .emif_mem_mem_ba                (emif_top_mem_mem_ba),
        .emif_mem_mem_bg                (emif_top_mem_mem_bg),
        .emif_mem_mem_cke               (emif_top_mem_mem_cke),
        .emif_mem_mem_cs_n              (emif_top_mem_mem_cs_n),
        .emif_mem_mem_odt               (emif_top_mem_mem_odt),
        .emif_mem_mem_reset_n           (emif_top_mem_mem_reset_n),
        .emif_mem_mem_par               (emif_top_mem_mem_par),
        .emif_mem_mem_alert_n           (emif_top_mem_mem_alert_n),
        .emif_mem_mem_dqs               (emif_top_mem_mem_dqs),
        .emif_mem_mem_dqs_n             (emif_top_mem_mem_dqs_n),
        .emif_mem_mem_dq                (emif_top_mem_mem_dq),
        .emif_mem_mem_dbi_n             (emif_top_mem_mem_dbi_n),
        .emif_status_local_cal_success  (ddr4_cal_success),
        .emif_status_local_cal_fail     (ddr4_cal_fail),

        // PCIe#1 Gen3 x4 (128-bit bursting Avalon-MM + CRA MSI + XCVR PreSICE Recalibration)
        .pcie_refclk_clk                (clk_pcie1),
        .pcie_npor_npor                 (pcie_npor_out),
        .pcie_npor_pin_perst            (pcie1_perstn),
        .pcie_hip_ctrl_test_in          (32'd0),
        .pcie_hip_ctrl_simu_mode_pipe   (1'b0),
        .pcie_hip_status_dlup           (pcie_dlup),
        .pcie_hip_status_lane_act       (pcie_lane_act),
        .pcie_hip_status_ltssmstate     (pcie_ltssm),
        .pcie_currentspeed_currentspeed (pcie_speed),
        .pcie_rxm_irq_irq               ({14'd0, dma_irq_p, dc_irq_pcie_s1}),
        .pcie_txs_address               (pcie_txs_address),
        .pcie_txs_chipselect            (pcie_txs_chipselect),
        .pcie_txs_byteenable            (pcie_txs_byteenable),
        .pcie_txs_readdata              (pcie_txs_readdata),
        .pcie_txs_writedata             (pcie_txs_writedata),
        .pcie_txs_read                  (pcie_txs_read),
        .pcie_txs_write                 (pcie_txs_write),
        .pcie_txs_burstcount            (pcie_txs_burstcount),
        .pcie_txs_readdatavalid         (pcie_txs_readdatavalid),
        .pcie_txs_waitrequest           (pcie_txs_waitrequest),
        .pcie_xcvr_rcfg_address         (pcie_xcvr_addr),
        .pcie_xcvr_rcfg_read            (pcie_xcvr_rd),
        .pcie_xcvr_rcfg_readdata        (pcie_xcvr_rdata),
        .pcie_xcvr_rcfg_write           (pcie_xcvr_wr),
        .pcie_xcvr_rcfg_writedata       (pcie_xcvr_wdata),
        .pcie_xcvr_rcfg_waitrequest     (pcie_xcvr_wait),
        .pcie_pll0_rcfg_address         (pcie_pll0_addr),
        .pcie_pll0_rcfg_read            (pcie_pll0_rd),
        .pcie_pll0_rcfg_readdata        (pcie_pll0_rdata),
        .pcie_pll0_rcfg_write           (pcie_pll0_wr),
        .pcie_pll0_rcfg_writedata       (pcie_pll0_wdata),
        .pcie_pll0_rcfg_waitrequest     (pcie_pll0_wait),
        .pcie_pll1_rcfg_address         (pcie_pll1_addr),
        .pcie_pll1_rcfg_read            (pcie_pll1_rd),
        .pcie_pll1_rcfg_readdata        (pcie_pll1_rdata),
        .pcie_pll1_rcfg_write           (pcie_pll1_wr),
        .pcie_pll1_rcfg_writedata       (pcie_pll1_wdata),
        .pcie_pll1_rcfg_waitrequest     (pcie_pll1_wait),
        .pcie_hip_serial_rx_in0         (pcie1_rx[0]),
        .pcie_hip_serial_rx_in1         (pcie1_rx[1]),
        .pcie_hip_serial_rx_in2         (pcie1_rx[2]),
        .pcie_hip_serial_rx_in3         (pcie1_rx[3]),
        .pcie_hip_serial_tx_out0        (pcie1_tx[0]),
        .pcie_hip_serial_tx_out1        (pcie1_tx[1]),
        .pcie_hip_serial_tx_out2        (pcie1_tx[2]),
        .pcie_hip_serial_tx_out3        (pcie1_tx[3]),
        .pcie_coreclk_clk               (pcie_coreclk),
        .pcie_app_nreset_reset_n        (pcie_app_nreset)
    );

    // =========================================================================
    // 4. BAR2 CSR Split (0x0000..0x3FFF -> nicodc_core, 0x4000..0x7FFF -> Shell CSR)
    // =========================================================================
    wire        csr_is_shell   = csr_address[14];
    wire        core_avm_read  = csr_read  && !csr_is_shell;
    wire        core_avm_write = csr_write && !csr_is_shell;
    wire        core_avm_wait;
    wire [31:0] core_avm_rdata;
    wire        core_avm_rvalid;

    // Shell CSR registers (dc_clk domain)
    reg  [31:0] shell_ctrl_r       = 32'd0;
    reg         shell_i2c_reinit_t = 1'b0;
    reg         shell_pcie_recal_t = 1'b0;
    reg         shell_rvalid       = 1'b0;
    reg  [31:0] shell_rdata        = 32'd0;

    // Pull DMA Shell CSR registers (dc_clk domain, 0x4040..0x405C)
    reg  [47:0] dma_desc_addr_r    = 48'd0;
    reg  [15:0] dma_desc_count_r   = 16'd0;
    reg         dma_irq_en_r       = 1'b0;
    reg         dma_start_t        = 1'b0;
    reg         dma_irq_clr_t      = 1'b0;
    reg         dma_soft_rst_t     = 1'b0;

    // CDC: dc_clk (150 MHz) -> pcie_coreclk (250 MHz) for Pull DMA control
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] dma_start_ps    = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] dma_irq_clr_ps  = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] dma_soft_rst_ps = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [1:0] dma_irq_en_ps   = 2'd0;
    always @(posedge pcie_coreclk or negedge pcie_app_nreset) begin
        if (!pcie_app_nreset) begin
            dma_start_ps    <= 3'd0;
            dma_irq_clr_ps  <= 3'd0;
            dma_soft_rst_ps <= 3'd0;
            dma_irq_en_ps   <= 2'd0;
        end else begin
            dma_start_ps    <= {dma_start_ps[1:0],    dma_start_t};
            dma_irq_clr_ps  <= {dma_irq_clr_ps[1:0],  dma_irq_clr_t};
            dma_soft_rst_ps <= {dma_soft_rst_ps[1:0], dma_soft_rst_t};
            dma_irq_en_ps   <= {dma_irq_en_ps[0],     dma_irq_en_r};
        end
    end
    wire dma_start_pulse_p    = dma_start_ps[2]    ^ dma_start_ps[1];
    wire dma_irq_clr_pulse_p  = dma_irq_clr_ps[2]  ^ dma_irq_clr_ps[1];
    wire dma_soft_rst_pulse_p = dma_soft_rst_ps[2] ^ dma_soft_rst_ps[1];

    nicodc_pull_dma u_pull_dma (
        .clk               (pcie_coreclk),
        .rst_n             (pcie_app_nreset),
        .start_pulse       (dma_start_pulse_p),
        .irq_clr_pulse     (dma_irq_clr_pulse_p),
        .soft_rst_pulse    (dma_soft_rst_pulse_p),
        .irq_en            (dma_irq_en_ps[1]),
        .desc_base_addr    (dma_desc_addr_r),
        .desc_count        (dma_desc_count_r),
        .busy              (dma_busy_p),
        .done_sticky       (dma_done_p),
        .err_sticky        (dma_err_p),
        .dma_irq           (dma_irq_p),
        .fsm_state_out     (dma_fsm_state_p),
        .descs_done        (dma_descs_done_p),
        .bytes_done        (dma_bytes_done_p),
        .cycles_last       (dma_cycles_last_p),
        .txs_address       (pcie_txs_address),
        .txs_chipselect    (pcie_txs_chipselect),
        .txs_byteenable    (pcie_txs_byteenable),
        .txs_read          (pcie_txs_read),
        .txs_write         (pcie_txs_write),
        .txs_writedata     (pcie_txs_writedata),
        .txs_burstcount    (pcie_txs_burstcount),
        .txs_readdata      (pcie_txs_readdata),
        .txs_readdatavalid (pcie_txs_readdatavalid),
        .txs_waitrequest   (pcie_txs_waitrequest),
        .ddr_address       (dma_wr_address),
        .ddr_write         (dma_wr_write),
        .ddr_writedata     (dma_wr_writedata),
        .ddr_byteenable    (dma_wr_byteenable),
        .ddr_burstcount    (dma_wr_burstcount),
        .ddr_waitrequest   (dma_wr_waitrequest)
    );

    // CDC: pcie_coreclk (250 MHz) -> dc_clk (150 MHz) for Pull DMA telemetry
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] dma_stat_dc_s0   = 32'd0, dma_stat_dc_s1   = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] dma_bytes_dc_s0  = 32'd0, dma_bytes_dc_s1  = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] dma_cycles_dc_s0 = 32'd0, dma_cycles_dc_s1 = 32'd0;
    always @(posedge dc_clk) begin
        dma_stat_dc_s0   <= {dma_descs_done_p, 8'd0, dma_fsm_state_p, dma_irq_p, dma_err_p, dma_done_p, dma_busy_p};
        dma_stat_dc_s1   <= dma_stat_dc_s0;
        dma_bytes_dc_s0  <= dma_bytes_done_p;
        dma_bytes_dc_s1  <= dma_bytes_dc_s0;
        dma_cycles_dc_s0 <= dma_cycles_last_p;
        dma_cycles_dc_s1 <= dma_cycles_dc_s0;
    end

    // Synchronized status into dc_clk domain for Shell CSR & nicodc_core PHY status
    wire        hpd_debounced_sys, ds250_ready_sys, nb7_ready_sys;
    wire        fpll_locked_raw, fpll_cal_busy_raw;
    wire [3:0]  tx_ready_raw, tx_cal_busy_raw;
    wire [31:0] tx_clk_hz_sys;
    wire [31:0] uptime_sec_sys;
    wire [31:0] tx_frame_cnt_sys;
    wire [31:0] underrun_cnt_dc;
    reg         crtc_en_act        = 1'b0;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [24:0] sh_stat_s0 = 25'd0, sh_stat_s1 = 25'd0;
    always @(posedge dc_clk) begin
        sh_stat_s0 <= {
            crtc_en_act,
            pcie_speed,
            pcie_lane_act,
            pcie_ltssm,
            pcie_dlup,
            modprsl,
            hpd_debounced_sys,
            nb7_ready_sys,
            ds250_ready_sys,
            tx_ready_raw,
            fpll_locked_raw,
            iopll_locked,
            ddr4_cal_fail,
            ddr4_cal_success
        };
        sh_stat_s1 <= sh_stat_s0;
    end
    wire [31:0] shell_status_dc = {7'd0, sh_stat_s1};

    // Quasi-static counters & PCIe recal telemetry synced into dc_clk
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] tx_hz_dc_s0     = 32'd0, tx_hz_dc_s1     = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] up_dc_s0        = 32'd0, up_dc_s1        = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] fc_dc_s0        = 32'd0, fc_dc_s1        = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] recal_stat_s0   = 32'd0, recal_stat_s1   = 32'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [8:0]  recal_dbg_s0    = 9'd0,  recal_dbg_s1    = 9'd0;
    always @(posedge dc_clk) begin
        tx_hz_dc_s0   <= tx_clk_hz_sys;    tx_hz_dc_s1   <= tx_hz_dc_s0;
        up_dc_s0      <= uptime_sec_sys;   up_dc_s1      <= up_dc_s0;
        fc_dc_s0      <= tx_frame_cnt_sys; fc_dc_s1      <= fc_dc_s0;
        recal_stat_s0 <= {pcie_cal_ok_ever, pcie_recal_timeout, pcie_recal_runs, pcie_cal_done_mask, pcie_coreclk_khz};
        recal_stat_s1 <= recal_stat_s0;
        recal_dbg_s0  <= {pcie_app_nreset, pcie_npor_out, pcie1_perstn, pcie_recal_need, pcie_recal_busy, pcie_recal_state};
        recal_dbg_s1  <= recal_dbg_s0;
    end

    always @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            shell_ctrl_r       <= 32'd0;
            shell_i2c_reinit_t <= 1'b0;
            shell_pcie_recal_t <= 1'b0;
            dma_desc_addr_r    <= 48'd0;
            dma_desc_count_r   <= 16'd0;
            dma_irq_en_r       <= 1'b0;
            dma_start_t        <= 1'b0;
            dma_irq_clr_t      <= 1'b0;
            dma_soft_rst_t     <= 1'b0;
            shell_rvalid       <= 1'b0;
            shell_rdata        <= 32'd0;
        end else begin
            shell_rvalid <= 1'b0;
            if (csr_write && csr_is_shell) begin
                case (csr_address[7:2])
                    6'h02: begin // 0x4008 SHELL_CTRL
                        shell_ctrl_r <= {csr_writedata[31:9], 2'b00, csr_writedata[6:0]};
                        if (csr_writedata[7])
                            shell_i2c_reinit_t <= ~shell_i2c_reinit_t;
                        if (csr_writedata[8])
                            shell_pcie_recal_t <= ~shell_pcie_recal_t;
                    end
                    6'h11: begin // 0x4044 SHELL_DMA_CTRL
                        dma_irq_en_r <= csr_writedata[1];
                        if (csr_writedata[0])
                            dma_start_t <= ~dma_start_t;
                        if (csr_writedata[2])
                            dma_irq_clr_t <= ~dma_irq_clr_t;
                        if (csr_writedata[3])
                            dma_soft_rst_t <= ~dma_soft_rst_t;
                    end
                    6'h13: dma_desc_addr_r[31:0]  <= csr_writedata;        // 0x404C
                    6'h14: dma_desc_addr_r[47:32] <= csr_writedata[15:0];  // 0x4050
                    6'h15: dma_desc_count_r       <= csr_writedata[15:0];  // 0x4054
                    default: ;
                endcase
            end
            if (csr_read && csr_is_shell) begin
                shell_rvalid <= 1'b1;
                case (csr_address[7:2])
                    6'h00:   shell_rdata <= 32'h4E445348; // "NDSH"
                    6'h01:   shell_rdata <= shell_status_dc;
                    6'h02:   shell_rdata <= shell_ctrl_r;
                    6'h03:   shell_rdata <= underrun_cnt_dc;
                    6'h04:   shell_rdata <= fc_dc_s1;
                    6'h05:   shell_rdata <= up_dc_s1;
                    6'h06:   shell_rdata <= 32'h10000000; // 256 MiB BAR4 direct VRAM window
                    6'h07:   shell_rdata <= recal_stat_s1;              // 0x401C SHELL_PCIE_RECAL_STAT
                    6'h08:   shell_rdata <= {23'd0, recal_dbg_s1};      // 0x4020 SHELL_PCIE_RECAL_DBG
                    6'h10:   shell_rdata <= 32'h4E444D41;               // 0x4040 "NDMA"
                    6'h11:   shell_rdata <= {30'd0, dma_irq_en_r, 1'b0}; // 0x4044 SHELL_DMA_CTRL
                    6'h12:   shell_rdata <= dma_stat_dc_s1;             // 0x4048 SHELL_DMA_STATUS
                    6'h13:   shell_rdata <= dma_desc_addr_r[31:0];      // 0x404C SHELL_DMA_DESC_ADDR_LO
                    6'h14:   shell_rdata <= {16'd0, dma_desc_addr_r[47:32]}; // 0x4050 SHELL_DMA_DESC_ADDR_HI
                    6'h15:   shell_rdata <= {16'd0, dma_desc_count_r};  // 0x4054 SHELL_DMA_DESC_COUNT
                    6'h16:   shell_rdata <= dma_bytes_dc_s1;            // 0x4058 SHELL_DMA_BYTES_DONE
                    6'h17:   shell_rdata <= dma_cycles_dc_s1;           // 0x405C SHELL_DMA_CYCLES_LAST
                    default: shell_rdata <= 32'd0;
                endcase
            end
        end
    end

    assign csr_waitrequest   = csr_is_shell ? 1'b0 : core_avm_wait;
    assign csr_readdatavalid = shell_rvalid | core_avm_rvalid;
    assign csr_readdata      = shell_rvalid ? shell_rdata : core_avm_rdata;

    // Snoop CRTC0 shadow/active registers from BAR2 writes to pace nicodc_disp_bridge
    reg        crtc_en_shd    = 1'b0;
    reg [1:0]  crtc_bpc_shd   = 2'd0;
    reg [15:0] crtc_h_shd     = 16'd1920;
    reg [15:0] crtc_v_shd     = 16'd1080;
    reg        crtc_bpc10_act = 1'b0;
    reg [15:0] crtc_h_act     = 16'd1920;
    reg [15:0] crtc_v_act     = 16'd1080;

    wire core_wr_fire = core_avm_write && !core_avm_wait;
    always @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            crtc_en_shd    <= 1'b0;
            crtc_bpc_shd   <= 2'd0;
            crtc_h_shd     <= 16'd1920;
            crtc_v_shd     <= 16'd1080;
            crtc_en_act    <= 1'b0;
            crtc_bpc10_act <= 1'b0;
            crtc_h_act     <= 16'd1920;
            crtc_v_act     <= 16'd1080;
        end else if (core_wr_fire) begin
            case (csr_address[13:0])
                14'h0100: begin
                    crtc_en_shd  <= csr_writedata[0];
                    crtc_bpc_shd <= csr_writedata[5:4];
                end
                14'h0114: crtc_h_shd <= csr_writedata[15:0];
                14'h0124: crtc_v_shd <= csr_writedata[15:0];
                14'h0104: if (csr_writedata[0]) begin
                    crtc_en_act    <= crtc_en_shd;
                    crtc_bpc10_act <= (crtc_bpc_shd == 2'd2);
                    crtc_h_act     <= crtc_h_shd;
                    crtc_v_act     <= crtc_v_shd;
                end
                14'h0014: if (csr_writedata[0]) begin // GLOBAL_SOFT_RESET.CORE_RST
                    crtc_en_act <= 1'b0;
                end
                default: ;
            endcase
        end
    end

    // =========================================================================
    // 5. Avalon-MM <-> AXI4-Lite & AXI4 DMA Bridges + nicodc_core (150 MHz)
    // =========================================================================
    wire        axil_awvalid, axil_awready, axil_wvalid, axil_wready, axil_bvalid, axil_bready;
    wire [15:0] axil_awaddr, axil_araddr;
    wire [31:0] axil_wdata, axil_rdata;
    wire [3:0]  axil_wstrb;
    wire [1:0]  axil_bresp, axil_rresp;
    wire        axil_arvalid, axil_arready, axil_rvalid, axil_rready;

    nicodc_avmm_to_axil u_csr_bridge (
        .clk             (dc_clk),
        .rst_n           (dc_rst_n),
        .avm_addr        (csr_address),
        .avm_read        (core_avm_read),
        .avm_write       (core_avm_write),
        .avm_writedata   (csr_writedata),
        .avm_byteenable  (csr_byteenable),
        .avm_readdata    (core_avm_rdata),
        .avm_readdatavalid(core_avm_rvalid),
        .avm_waitrequest (core_avm_wait),
        .m_axil_awvalid  (axil_awvalid),
        .m_axil_awready  (axil_awready),
        .m_axil_awaddr   (axil_awaddr),
        .m_axil_wvalid   (axil_wvalid),
        .m_axil_wready   (axil_wready),
        .m_axil_wdata    (axil_wdata),
        .m_axil_wstrb    (axil_wstrb),
        .m_axil_bvalid   (axil_bvalid),
        .m_axil_bready   (axil_bready),
        .m_axil_bresp    (axil_bresp),
        .m_axil_arvalid  (axil_arvalid),
        .m_axil_arready  (axil_arready),
        .m_axil_araddr   (axil_araddr),
        .m_axil_rvalid   (axil_rvalid),
        .m_axil_rready   (axil_rready),
        .m_axil_rdata    (axil_rdata),
        .m_axil_rresp    (axil_rresp)
    );

    wire        axi_rd_arvalid, axi_rd_arready;
    wire [1:0]  axi_rd_arid, axi_rd_arburst, axi_rd_rid, axi_rd_rresp;
    wire [47:0] axi_rd_araddr;
    wire [7:0]  axi_rd_arlen;
    wire [2:0]  axi_rd_arsize;
    wire [3:0]  axi_rd_arqos;
    wire        axi_rd_rvalid, axi_rd_rready, axi_rd_rlast;
    wire [63:0] axi_rd_rdata;

    wire        axi_wr_awvalid, axi_wr_awready;
    wire [47:0] axi_wr_awaddr;
    wire [7:0]  axi_wr_awlen;
    wire [2:0]  axi_wr_awsize;
    wire [1:0]  axi_wr_awburst, axi_wr_bresp;
    wire        axi_wr_wvalid, axi_wr_wready, axi_wr_wlast;
    wire [63:0] axi_wr_wdata;
    wire [7:0]  axi_wr_wstrb;
    wire        axi_wr_bvalid, axi_wr_bready;

    wire        pix_out_valid, pix_out_ready, pix_out_sof, pix_out_eol, pix_out_eof;
    wire [9:0]  pix_out_r, pix_out_g, pix_out_b;
    wire        pix_fifo_urgent, underrun_pulse_dc;

    // PHY / I2C / Reconfig conduit signals on dc_clk
    wire [31:0] phy_ctrl_reg;
    wire [2:0]  phy_oversample_factor;
    wire [31:0] phy_i2c_ctrl_reg, phy_i2c_addr_reg, phy_i2c_reg_reg, phy_i2c_wdata_reg;
    wire        phy_i2c_start_pulse;
    wire [31:0] phy_recfg_ctrl_reg, phy_recfg_wdata_reg;
    wire        phy_recfg_start_pulse;
    wire [15:0] phy_recfg_addr_reg;

    wire [31:0] phy_status_dc = {
        26'd0,
        (&sh_stat_s1[7:4]) & sh_stat_s1[3] & sh_stat_s1[8], // [5] LINK_UP
        (|tx_cal_busy_raw),                                 // [4] TX_CAL_BUSY
        sh_stat_s1[10],                                     // [3] HPD_DEBOUNCED
        ~sh_stat_s1[11],                                    // [2] HPD_RAW
        sh_stat_s1[3],                                      // [1] PLL_LOCKED
        (&sh_stat_s1[7:4])                                  // [0] TX_READY
    };

    // HPD edge detect in dc_clk
    reg hpd_prev_dc = 1'b0;
    always @(posedge dc_clk) hpd_prev_dc <= sh_stat_s1[10];
    wire hpd_change_dc = (sh_stat_s1[10] != hpd_prev_dc);

    nicodc_core #(
        .MAX_SCALER_DST_W (2048),
        .HAS_QSFP_PHY     (1'b1)
    ) u_core (
        .clk                   (dc_clk),
        .rst_n                 (dc_rst_n),

        .s_axil_awvalid        (axil_awvalid),
        .s_axil_awready        (axil_awready),
        .s_axil_awaddr         (axil_awaddr),
        .s_axil_wvalid         (axil_wvalid),
        .s_axil_wready         (axil_wready),
        .s_axil_wdata          (axil_wdata),
        .s_axil_wstrb          (axil_wstrb),
        .s_axil_bvalid         (axil_bvalid),
        .s_axil_bready         (axil_bready),
        .s_axil_bresp          (axil_bresp),
        .s_axil_arvalid        (axil_arvalid),
        .s_axil_arready        (axil_arready),
        .s_axil_araddr         (axil_araddr),
        .s_axil_rvalid         (axil_rvalid),
        .s_axil_rready         (axil_rready),
        .s_axil_rdata          (axil_rdata),
        .s_axil_rresp          (axil_rresp),

        .m_axi_rd_arvalid      (axi_rd_arvalid),
        .m_axi_rd_arready      (axi_rd_arready),
        .m_axi_rd_arid         (axi_rd_arid),
        .m_axi_rd_araddr       (axi_rd_araddr),
        .m_axi_rd_arlen        (axi_rd_arlen),
        .m_axi_rd_arsize       (axi_rd_arsize),
        .m_axi_rd_arburst      (axi_rd_arburst),
        .m_axi_rd_arqos        (axi_rd_arqos),
        .m_axi_rd_rvalid       (axi_rd_rvalid),
        .m_axi_rd_rready       (axi_rd_rready),
        .m_axi_rd_rid          (axi_rd_rid),
        .m_axi_rd_rdata        (axi_rd_rdata),
        .m_axi_rd_rlast        (axi_rd_rlast),
        .m_axi_rd_rresp        (axi_rd_rresp),

        .m_axi_wr_awvalid      (axi_wr_awvalid),
        .m_axi_wr_awready      (axi_wr_awready),
        .m_axi_wr_awaddr       (axi_wr_awaddr),
        .m_axi_wr_awlen        (axi_wr_awlen),
        .m_axi_wr_awsize       (axi_wr_awsize),
        .m_axi_wr_awburst      (axi_wr_awburst),
        .m_axi_wr_wvalid       (axi_wr_wvalid),
        .m_axi_wr_wready       (axi_wr_wready),
        .m_axi_wr_wdata        (axi_wr_wdata),
        .m_axi_wr_wstrb        (axi_wr_wstrb),
        .m_axi_wr_wlast        (axi_wr_wlast),
        .m_axi_wr_bvalid       (axi_wr_bvalid),
        .m_axi_wr_bready       (axi_wr_bready),
        .m_axi_wr_bresp        (axi_wr_bresp),

        .irq                   (dc_irq),

        .pix_out_valid         (pix_out_valid),
        .pix_out_ready         (pix_out_ready),
        .pix_out_r             (pix_out_r),
        .pix_out_g             (pix_out_g),
        .pix_out_b             (pix_out_b),
        .pix_out_sof           (pix_out_sof),
        .pix_out_eol           (pix_out_eol),
        .pix_out_eof           (pix_out_eof),
        .pix_fifo_urgent       (pix_fifo_urgent),
        .pix_fifo_underflow    (underrun_pulse_dc),

        .phy_ctrl_reg          (phy_ctrl_reg),
        .phy_status_in         (phy_status_dc),
        .phy_oversample_factor (phy_oversample_factor),
        .phy_tx_clk_freq_hz    (tx_hz_dc_s1),
        .phy_i2c_ctrl_reg      (phy_i2c_ctrl_reg),
        .phy_i2c_start_pulse   (phy_i2c_start_pulse),
        .phy_i2c_stat_in       (32'd0),
        .phy_i2c_addr_reg      (phy_i2c_addr_reg),
        .phy_i2c_reg_reg       (phy_i2c_reg_reg),
        .phy_i2c_wdata_reg     (phy_i2c_wdata_reg),
        .phy_i2c_rdata_in      (32'd0),
        .phy_recfg_ctrl_reg    (phy_recfg_ctrl_reg),
        .phy_recfg_start_pulse (phy_recfg_start_pulse),
        .phy_recfg_stat_in     (3'd0),
        .phy_recfg_addr_reg    (phy_recfg_addr_reg),
        .phy_recfg_wdata_reg   (phy_recfg_wdata_reg),
        .phy_recfg_rdata_in    (32'd0),
        .hpd_change_pulse      (hpd_change_dc),
        .i2c_done_pulse        (1'b0),
        .recfg_done_pulse      (1'b0)
    );

    nicodc_axi4_rd_to_avmm #(
        .DATA_FIFO_DEPTH (512),
        .META_FIFO_DEPTH (32)
    ) u_rd_dma_bridge (
        .clk               (dc_clk),
        .rst_n             (dc_rst_n),
        .s_axi_arvalid     (axi_rd_arvalid),
        .s_axi_arready     (axi_rd_arready),
        .s_axi_arid        (axi_rd_arid),
        .s_axi_araddr      (axi_rd_araddr),
        .s_axi_arlen       (axi_rd_arlen),
        .s_axi_arsize      (axi_rd_arsize),
        .s_axi_arburst     (axi_rd_arburst),
        .s_axi_arqos       (axi_rd_arqos),
        .s_axi_rvalid      (axi_rd_rvalid),
        .s_axi_rready      (axi_rd_rready),
        .s_axi_rid         (axi_rd_rid),
        .s_axi_rdata       (axi_rd_rdata),
        .s_axi_rlast       (axi_rd_rlast),
        .s_axi_rresp       (axi_rd_rresp),
        .avm_address       (dc_rd_address_32),
        .avm_read          (dc_rd_read),
        .avm_burstcount    (dc_rd_burstcount),
        .avm_waitrequest   (dc_rd_waitrequest),
        .avm_readdata      (dc_rd_readdata),
        .avm_readdatavalid (dc_rd_readdatavalid)
    );

    nicodc_axi4_wr_to_avmm u_wb_dma_bridge (
        .clk             (dc_clk),
        .rst_n           (dc_rst_n),
        .s_axi_awvalid   (axi_wr_awvalid),
        .s_axi_awready   (axi_wr_awready),
        .s_axi_awaddr    (axi_wr_awaddr),
        .s_axi_awlen     (axi_wr_awlen),
        .s_axi_awsize    (axi_wr_awsize),
        .s_axi_awburst   (axi_wr_awburst),
        .s_axi_wvalid    (axi_wr_wvalid),
        .s_axi_wready    (axi_wr_wready),
        .s_axi_wdata     (axi_wr_wdata),
        .s_axi_wstrb     (axi_wr_wstrb),
        .s_axi_wlast     (axi_wr_wlast),
        .s_axi_bvalid    (axi_wr_bvalid),
        .s_axi_bready    (axi_wr_bready),
        .s_axi_bresp     (axi_wr_bresp),
        .avm_address     (dc_wb_address_32),
        .avm_write       (dc_wb_write),
        .avm_burstcount  (dc_wb_burstcount),
        .avm_writedata   (dc_wb_writedata),
        .avm_byteenable  (dc_wb_byteenable),
        .avm_waitrequest (dc_wb_waitrequest)
    );

    // =========================================================================
    // 6. QSFP-HDMI I2C Bus 1 Auto-Initializer (sys_clk = 100 MHz)
    // =========================================================================
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] reinit_jtag_s  = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] reinit_shell_s = 3'd0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [1:0] xrst_s         = 2'd0;
    always @(posedge sys_clk) begin
        reinit_jtag_s  <= {reinit_jtag_s[1:0],  jtag_i2c_reinit_tog};
        reinit_shell_s <= {reinit_shell_s[1:0], shell_i2c_reinit_t};
        xrst_s         <= {xrst_s[0],           jtag_xcvr_rst};
    end
    wire i2c_reinit_pulse = (reinit_jtag_s[2] ^ reinit_jtag_s[1]) | (reinit_shell_s[2] ^ reinit_shell_s[1]);

    wire       scl_oe, sda_oe;
    wire [3:0] init_state_sys;
    wire [7:0] init_err_cnt_sys;

    nicodc_qsfp_hdmi_init #(
        .CLK_DIV        (250),         // 100 kHz @ 100 MHz
        .WDOG_MAX       (100_000_000), // 1 s
        .DEBOUNCE_TICKS (5_000_000),   // 50 ms
        .RETRY_TICKS    (10_000_000)   // 100 ms
    ) u_qsfp_init (
        .clk           (sys_clk),
        .rst_n         (sys_rst_n),
        .auto_en       (1'b1),
        .reinit_pulse  (i2c_reinit_pulse),
        .modprsl_n     (modprsl),
        .host_start    (1'b0),
        .host_op       (2'd0),
        .host_addr     (7'd0),
        .host_reg      (8'd0),
        .host_nrd      (3'd1),
        .host_nwr      (2'd0),
        .host_wdata    (16'd0),
        .host_busy     (),
        .host_timeout  (),
        .host_acks     (),
        .host_rdata    (),
        .host_done_cnt (),
        .hpd_debounced (hpd_debounced_sys),
        .ds250_ready   (ds250_ready_sys),
        .nb7_ready     (nb7_ready_sys),
        .init_state    (init_state_sys),
        .init_err_cnt  (init_err_cnt_sys),
        .scl_oe        (scl_oe),
        .sda_oe        (sda_oe),
        .scl_in        (scl_ch1),
        .sda_in        (sda_ch1)
    );

    assign scl_ch1 = scl_oe ? 1'b0 : 1'bz;
    assign sda_ch1 = sda_oe ? 1'b0 : 1'bz;

    // =========================================================================
    // 7. Arria 10 fPLL + 4x40-bit Native PHY + Reset Controller (1485 Mbps)
    // =========================================================================
    wire       pll_powerdown, tx_serial_clk;
    wire [3:0] tx_analogreset, tx_digitalreset;
    wire [3:0] tx_clkout;
    wire [159:0] tx_parallel_data;

    nicodc_xcvr_fpll u_fpll (
        .pll_refclk0       (clk_y5),
        .pll_powerdown     (pll_powerdown),
        .pll_locked        (fpll_locked_raw),
        .tx_serial_clk     (),
        .mcgb_rst          (pll_powerdown),
        .mcgb_serial_clk   (tx_serial_clk),
        .pll_cal_busy      (fpll_cal_busy_raw),
        .reconfig_clk0     (sys_clk),
        .reconfig_reset0   (sys_rst),
        .reconfig_write0   (1'b0),
        .reconfig_read0    (1'b0),
        .reconfig_address0 (10'd0),
        .reconfig_writedata0(32'd0),
        .reconfig_readdata0(),
        .reconfig_waitrequest0()
    );

    nicodc_xcvr_rst u_xcvr_rst (
        .clock           (sys_clk),
        .reset           (sys_rst | xrst_s[1]),
        .pll_powerdown   (pll_powerdown),
        .tx_analogreset  (tx_analogreset),
        .tx_digitalreset (tx_digitalreset),
        .tx_ready        (tx_ready_raw),
        .pll_locked      (fpll_locked_raw),
        .pll_select      (1'b0),
        .tx_cal_busy     (tx_cal_busy_raw)
    );

    wire tx_clk = tx_clkout[1];
    wire tx_all_ready = &tx_ready_raw;

    nicodc_xcvr_phy u_phy (
        .tx_analogreset        (tx_analogreset),
        .tx_digitalreset       (tx_digitalreset),
        .tx_cal_busy           (tx_cal_busy_raw),
        .tx_serial_clk0        ({4{tx_serial_clk}}),
        .tx_serial_data        (qsfp_tx),
        .tx_coreclkin          ({4{tx_clk}}),
        .tx_clkout             (tx_clkout),
        .tx_parallel_data      (tx_parallel_data),
        .unused_tx_parallel_data(352'd0),
        .reconfig_clk          (sys_clk),
        .reconfig_reset        (sys_rst),
        .reconfig_write        (1'b0),
        .reconfig_read         (1'b0),
        .reconfig_address      (12'd0),
        .reconfig_writedata    (32'd0),
        .reconfig_readdata     (),
        .reconfig_waitrequest  ()
    );

    // =========================================================================
    // 8. Async Display Bridge (dc_clk 150 MHz -> tx_clk 37.125 MHz) + TMDS PHY
    // =========================================================================
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [3:0] tx_rst_pipe = 4'hF;
    always @(posedge tx_clk or negedge tx_all_ready) begin
        if (!tx_all_ready) tx_rst_pipe <= 4'hF;
        else               tx_rst_pipe <= {1'b0, tx_rst_pipe[3:1]};
    end
    wire tx_rst_n = ~tx_rst_pipe[0];

    wire        tmds_pix_ready;
    wire [7:0]  br_r0, br_r1, br_r2, br_r3;
    wire [7:0]  br_g0, br_g1, br_g2, br_g3;
    wire [7:0]  br_b0, br_b1, br_b2, br_b3;
    wire        br_de, br_hsync, br_vsync;
    wire [2:0]  br_oversample;
    wire [31:0] tx_frame_cnt_tx;
    wire [10:0] fifo_fill_dc;

    wire       eff_force_fallback = shell_ctrl_r[0] | jtag_force_fallback;
    wire [1:0] eff_fallback_mode  = jtag_force_fallback ? jtag_fallback_mode : shell_ctrl_r[2:1];
    wire [2:0] eff_fallback_pat   = jtag_force_fallback ? jtag_fallback_pat  : shell_ctrl_r[5:3];

    nicodc_disp_bridge #(
        .FIFO_DEPTH (1024)
    ) u_disp_bridge (
        .dc_clk           (dc_clk),
        .dc_rst_n         (dc_rst_n),
        .pix_valid        (pix_out_valid),
        .pix_ready        (pix_out_ready),
        .pix_r            (pix_out_r),
        .pix_g            (pix_out_g),
        .pix_b            (pix_out_b),
        .pix_sof          (pix_out_sof),
        .pix_eol          (pix_out_eol),
        .pix_eof          (pix_out_eof),
        .pix_bpc10        (crtc_bpc10_act),
        .crtc_en          (crtc_en_act),
        .crtc_h_active    (crtc_h_act),
        .crtc_v_active    (crtc_v_act),
        .force_fallback   (eff_force_fallback),
        .fallback_mode    (eff_fallback_mode),
        .fallback_pat     (eff_fallback_pat),
        .mode_override_en (shell_ctrl_r[6]),
        .mode_override    (shell_ctrl_r[2:1]),
        .pix_fifo_urgent  (pix_fifo_urgent),
        .underrun_pulse   (underrun_pulse_dc),
        .underrun_cnt     (underrun_cnt_dc),
        .fifo_fill_dc     (fifo_fill_dc),

        .tx_clk           (tx_clk),
        .tx_rst_n         (tx_rst_n),
        .tx_pix_ready     (tmds_pix_ready),
        .out_r0           (br_r0),
        .out_g0           (br_g0),
        .out_b0           (br_b0),
        .out_r1           (br_r1),
        .out_g1           (br_g1),
        .out_b1           (br_b1),
        .out_r2           (br_r2),
        .out_g2           (br_g2),
        .out_b2           (br_b2),
        .out_r3           (br_r3),
        .out_g3           (br_g3),
        .out_b3           (br_b3),
        .out_de           (br_de),
        .out_hsync        (br_hsync),
        .out_vsync        (br_vsync),
        .out_oversample   (br_oversample),
        .tx_frame_cnt     (tx_frame_cnt_tx)
    );

    wire [1:0] tmds_os_mode = (br_oversample == 3'd2) ? 2'd1 :
                              (br_oversample == 3'd4) ? 2'd2 :
                              (br_oversample == 3'd5) ? 2'd3 : 2'd0;

    nicodc_tmds_4pix_phy u_tmds_phy (
        .tx_clk    (tx_clk),
        .tx_rst_n  (tx_rst_n),
        .os_mode   (tmds_os_mode),
        .pix_ready (tmds_pix_ready),
        .pix_de    ({4{br_de}}),
        .pix_hs    ({4{br_hsync}}),
        .pix_vs    ({4{br_vsync}}),
        .pix_r     ({br_r3, br_r2, br_r1, br_r0}),
        .pix_g     ({br_g3, br_g2, br_g1, br_g0}),
        .pix_b     ({br_b3, br_b2, br_b1, br_b0}),
        .tx_data   (tx_parallel_data)
    );

    // =========================================================================
    // 9. Telemetry Counters (sys_clk 100 MHz) & ISSP Probe
    // =========================================================================
    reg [26:0] sec_cnt = 27'd0;
    reg [31:0] uptime_r = 32'd0;
    wire       sec_tick = (sec_cnt == 27'd99_999_999);
    always @(posedge sys_clk) begin
        if (sec_tick) begin
            sec_cnt  <= 27'd0;
            uptime_r <= uptime_r + 32'd1;
        end else begin
            sec_cnt <= sec_cnt + 27'd1;
        end
    end
    assign uptime_sec_sys = uptime_r;

    // Gray-coded tx_clk frequency measurement
    reg [31:0] tx_cnt = 32'd0, tx_gray = 32'd0;
    always @(posedge tx_clk) begin
        tx_cnt  <= tx_cnt + 32'd1;
        tx_gray <= tx_cnt ^ (tx_cnt >> 1);
    end
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] txg_s0 = 32'd0, txg_s1 = 32'd0;
    always @(posedge sys_clk) begin
        txg_s0 <= tx_gray;
        txg_s1 <= txg_s0;
    end
    function automatic [31:0] gray2bin32(input [31:0] g);
        integer i;
        reg [31:0] b;
        begin
            b[31] = g[31];
            for (i = 30; i >= 0; i = i - 1) b[i] = b[i+1] ^ g[i];
            gray2bin32 = b;
        end
    endfunction
    reg [31:0] tx_bin_prev = 32'd0, tx_hz_r = 32'd0;
    wire [31:0] tx_bin_now = gray2bin32(txg_s1);
    always @(posedge sys_clk) if (sec_tick) begin
        tx_hz_r     <= tx_bin_now - tx_bin_prev;
        tx_bin_prev <= tx_bin_now;
    end
    assign tx_clk_hz_sys = tx_hz_r;

    // Gray-coded tx_frame_cnt CDC
    reg [31:0] fc_gray = 32'd0;
    always @(posedge tx_clk) fc_gray <= tx_frame_cnt_tx ^ (tx_frame_cnt_tx >> 1);
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [31:0] fcg_s0 = 32'd0, fcg_s1 = 32'd0;
    always @(posedge sys_clk) begin
        fcg_s0 <= fc_gray;
        fcg_s1 <= fcg_s0;
    end
    assign tx_frame_cnt_sys = gray2bin32(fcg_s1);

    always @(posedge sys_clk) begin
        issp_prb          <= 256'd0;
        issp_prb[31:0]    <= 32'h4E444353; // "NDCS"
        issp_prb[63:32]   <= uptime_sec_sys;
        issp_prb[95:64]   <= tx_clk_hz_sys;
        issp_prb[127:96]  <= tx_frame_cnt_sys;
        issp_prb[131:128] <= tx_ready_raw;
        issp_prb[132]     <= fpll_locked_raw;
        issp_prb[133]     <= iopll_locked;
        issp_prb[134]     <= ddr4_cal_success;
        issp_prb[135]     <= ddr4_cal_fail;
        issp_prb[136]     <= pcie_dlup;
        issp_prb[141:137] <= pcie_ltssm;
        issp_prb[145:142] <= pcie_lane_act;
        issp_prb[147:146] <= pcie_speed;
        issp_prb[148]     <= modprsl;
        issp_prb[149]     <= hpd_debounced_sys;
        issp_prb[150]     <= ds250_ready_sys;
        issp_prb[151]     <= nb7_ready_sys;
        issp_prb[153:152] <= {scl_ch1, sda_ch1};
        issp_prb[157:154] <= init_state_sys;
        issp_prb[165:158] <= init_err_cnt_sys;
        issp_prb[166]     <= crtc_en_act;
        issp_prb[167]     <= pcie1_perstn;
        issp_prb[199:168] <= underrun_cnt_dc;
        issp_prb[219:200] <= pcie_coreclk_khz;
        issp_prb[223:220] <= pcie_recal_state;
        issp_prb[229:224] <= pcie_cal_done_mask;
        issp_prb[233:230] <= pcie_recal_runs;
        issp_prb[234]     <= pcie_recal_busy;
        issp_prb[235]     <= pcie_recal_timeout;
        issp_prb[236]     <= pcie_npor_out;
        issp_prb[237]     <= pcie_app_nreset;
        issp_prb[238]     <= pcie_recal_need;
    end

    // =========================================================================
    // 10. Status LEDs
    // =========================================================================
    assign leds[0] = ddr4_cal_success;
    assign leds[1] = pcie_dlup;           // AH18 (DATA0)
    assign leds[2] = tx_all_ready;
    assign leds[3] = ds250_ready_sys;
    assign leds[4] = hpd_debounced_sys;
    assign leds[5] = crtc_en_act;
    assign leds[6] = fpll_locked_raw;
    assign leds[7] = tx_frame_cnt_sys[5]; // ~1 Hz @ 60 fps
    assign leds[8] = uptime_sec_sys[0];   // 0.5 Hz heartbeat
endmodule
