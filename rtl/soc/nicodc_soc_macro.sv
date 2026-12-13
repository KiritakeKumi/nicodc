// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_soc_macro.sv
// Ready-to-drop-in ICS55 (55nm) MPW SoC Display Subsystem Macro.
//
// Default configuration is PROFILE_ID=1 (MPW_BASIC: 2 planes, no per-plane LUTs, no scaler,
// 512x64b prefetch FIFO, 512x25b DPI async FIFO) for minimum shared-die silicon area.
// Can also be parameterized to PROFILE_ID=0 (FULL: 4 planes, per-plane LUTs, 8x4 scaler,
// t64k linebuf) or with HAS_WRITEBACK=0 (cleanly tying off m_axi_wr_*).
//
// Integrates:
//   - nicodc_prim_rst_sync (DFT-clean reset synchronizers for CSR, DC core, and Pixel domains)
//   - nicodc_soc_csr_mux   (0x0000..0x1FFF -> nicodc_core, 0x2000..0x22FF -> SoC CRU/CHIP_SYS)
//   - nicodc_core          (display pipeline, KMS atomic commit, IRQ, CRC32, optional Writeback)
//   - nicodc_axi_bus_guard (programmable burst cap, ARQOS urgent boost, hung-bus AXI watchdog)
//   - nicodc_dpi_bridge_1p (1-pix/cyc async bridge -> 24b SDR / 12b DDR / 16b YUV422 DDR DPI)
//   - nicodc_i2c_master    (open-drain DDC/EDID I2C with E-DDC segment pointer & 9-clk recovery)
//   - HPD synchronizer & debouncer

module nicodc_soc_macro #(
    parameter logic [1:0] PROFILE_ID       = 2'd1,  // 1 = MPW_BASIC (default), 0 = FULL
    parameter int         NUM_PLANES       = (PROFILE_ID == 2'd1) ? 2 : 4,
    parameter bit         HAS_PLANE_LUT    = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit         HAS_SCALER       = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit         HAS_WRITEBACK    = 1'b1,
    parameter bit         HAS_T64K_LINEBUF = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter int         PREFETCH_DEPTH   = 512,
    parameter int         DISP_FIFO_DEPTH  = (PROFILE_ID == 2'd1) ? 512 : 1024,
    parameter int         MAX_BURST_LEN    = 15,    // 16 beats = 128 B shared-bus burst cap
    parameter int         I2C_CLK_DIV      = 250,   // 100 MHz -> 100 kHz DDC I2C
    parameter int         HPD_DEBOUNCE_CYC = 200000 // ~2 ms @ 100 MHz (override small in sim)
) (
    // ---- Clocks, Async Reset & DFT ----
    input  logic        clk_core,
    input  logic        clk_pix,
    input  logic        arst_n,
    input  logic        dft_scan_mode = 1'b0,
    input  logic        dft_mbist_en  = 1'b0,

    // ---- 32-bit AXI4-Lite Configuration Slave (16-bit byte addr, clk_core domain) ----
    input  logic        s_axil_awvalid,
    output logic        s_axil_awready,
    input  logic [15:0] s_axil_awaddr,
    input  logic        s_axil_wvalid,
    output logic        s_axil_wready,
    input  logic [31:0] s_axil_wdata,
    input  logic [3:0]  s_axil_wstrb,
    output logic        s_axil_bvalid,
    input  logic        s_axil_bready,
    output logic [1:0]  s_axil_bresp,
    input  logic        s_axil_arvalid,
    output logic        s_axil_arready,
    input  logic [15:0] s_axil_araddr,
    output logic        s_axil_rvalid,
    input  logic        s_axil_rready,
    output logic [31:0] s_axil_rdata,
    output logic [1:0]  s_axil_rresp,

    // ---- 64-bit AXI4 Read Master (Shared System Memory Direct Scanout, clk_core domain) ----
    output logic        m_axi_rd_arvalid,
    input  logic        m_axi_rd_arready,
    output logic [1:0]  m_axi_rd_arid,
    output logic [47:0] m_axi_rd_araddr,
    output logic [7:0]  m_axi_rd_arlen,
    output logic [2:0]  m_axi_rd_arsize,
    output logic [1:0]  m_axi_rd_arburst,
    output logic [3:0]  m_axi_rd_arqos,
    input  logic        m_axi_rd_rvalid,
    output logic        m_axi_rd_rready,
    input  logic [1:0]  m_axi_rd_rid,
    input  logic [63:0] m_axi_rd_rdata,
    input  logic        m_axi_rd_rlast,
    input  logic [1:0]  m_axi_rd_rresp,

    // ---- 64-bit AXI4 Write Master (Writeback DMA; tied off if HAS_WRITEBACK=0) ----
    output logic        m_axi_wr_awvalid,
    input  logic        m_axi_wr_awready = 1'b0,
    output logic [47:0] m_axi_wr_awaddr,
    output logic [7:0]  m_axi_wr_awlen,
    output logic [2:0]  m_axi_wr_awsize,
    output logic [1:0]  m_axi_wr_awburst,
    output logic        m_axi_wr_wvalid,
    input  logic        m_axi_wr_wready  = 1'b0,
    output logic [63:0] m_axi_wr_wdata,
    output logic [7:0]  m_axi_wr_wstrb,
    output logic        m_axi_wr_wlast,
    input  logic        m_axi_wr_bvalid  = 1'b0,
    output logic        m_axi_wr_bready,
    input  logic [1:0]  m_axi_wr_bresp   = 2'b00,

    // ---- Parallel DPI Display Output (clk_pix domain -> External HDMI TX Bridge) ----
    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,
    output logic [23:0] dpi_data_lo,
    output logic        dpi_ddr_mode,
    output logic        dpi_pclk_inv,

    // ---- Open-Drain DDC / EDID I2C (clk_core domain; oe=1 drives pad low) ----
    output logic        i2c_scl_oe,
    output logic        i2c_sda_oe,
    input  logic        i2c_scl_in = 1'b1,
    input  logic        i2c_sda_in = 1'b1,

    // ---- Hot-Plug Detect & Interrupt ----
    input  logic        hpd_in     = 1'b0,
    output logic        irq
);

    // =========================================================================
    // 1. DFT-Clean Reset Synchronization (CSR, DC Core, Pixel Domains)
    // =========================================================================
    logic rst_csr_n;
    logic rst_core_n;
    logic rst_pix_n;
    logic soc_dc_core_rst;
    logic soc_disp_out_rst;

    nicodc_prim_rst_sync #(
        .STAGES (3)
    ) u_rst_csr (
        .clk       (clk_core),
        .arst_n    (arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_csr_n)
    );

    wire dc_core_arst_n  = dft_scan_mode ? arst_n : (arst_n && !soc_dc_core_rst);
    wire disp_out_arst_n = dft_scan_mode ? arst_n : (arst_n && !soc_disp_out_rst);

    nicodc_prim_rst_sync #(
        .STAGES (3)
    ) u_rst_core (
        .clk       (clk_core),
        .arst_n    (dc_core_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_core_n)
    );

    nicodc_prim_rst_sync #(
        .STAGES (3)
    ) u_rst_pix (
        .clk       (clk_pix),
        .arst_n    (disp_out_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_pix_n)
    );

    // =========================================================================
    // 2. CSR Address Splitter (0x0000..0x1FFF -> Core, 0x2000..0x22FF -> SoC)
    // =========================================================================
    logic        core_awvalid, core_awready;
    logic [15:0] core_awaddr;
    logic        core_wvalid, core_wready;
    logic [31:0] core_wdata;
    logic [3:0]  core_wstrb;
    logic        core_bvalid, core_bready;
    logic [1:0]  core_bresp;
    logic        core_arvalid, core_arready;
    logic [15:0] core_araddr;
    logic        core_rvalid, core_rready;
    logic [31:0] core_rdata;
    logic [1:0]  core_rresp;

    logic        cfg_wdog_en;
    logic [4:0]  cfg_wdog_timeout_shift;
    logic        cfg_urgent_boost;
    logic [7:0]  cfg_max_burst_len;
    logic        wdog_err_pulse;
    logic        wdog_rd_timeout;
    logic        wdog_wr_timeout;

    logic        unused_sys_awv, unused_sys_wv, unused_sys_br;
    logic        unused_sys_arv, unused_sys_rr;
    logic [15:0] unused_sys_awa, unused_sys_ara;
    logic [31:0] unused_sys_wd;
    logic [3:0]  unused_sys_ws;

    nicodc_soc_csr_mux #(
        .EXT_SYS_SLAVE         (1'b0),
        .UNMAPPED_SLVERR       (1'b0),
        .DEFAULT_MAX_BURST_LEN (MAX_BURST_LEN[7:0])
    ) u_csr_mux (
        .clk                    (clk_core),
        .rst_n                  (rst_csr_n),
        .s_axil_awvalid         (s_axil_awvalid),
        .s_axil_awready         (s_axil_awready),
        .s_axil_awaddr          (s_axil_awaddr),
        .s_axil_wvalid          (s_axil_wvalid),
        .s_axil_wready          (s_axil_wready),
        .s_axil_wdata           (s_axil_wdata),
        .s_axil_wstrb           (s_axil_wstrb),
        .s_axil_bvalid          (s_axil_bvalid),
        .s_axil_bready          (s_axil_bready),
        .s_axil_bresp           (s_axil_bresp),
        .s_axil_arvalid         (s_axil_arvalid),
        .s_axil_arready         (s_axil_arready),
        .s_axil_araddr          (s_axil_araddr),
        .s_axil_rvalid          (s_axil_rvalid),
        .s_axil_rready          (s_axil_rready),
        .s_axil_rdata           (s_axil_rdata),
        .s_axil_rresp           (s_axil_rresp),
        .m_core_awvalid         (core_awvalid),
        .m_core_awready         (core_awready),
        .m_core_awaddr          (core_awaddr),
        .m_core_wvalid          (core_wvalid),
        .m_core_wready          (core_wready),
        .m_core_wdata           (core_wdata),
        .m_core_wstrb           (core_wstrb),
        .m_core_bvalid          (core_bvalid),
        .m_core_bready          (core_bready),
        .m_core_bresp           (core_bresp),
        .m_core_arvalid         (core_arvalid),
        .m_core_arready         (core_arready),
        .m_core_araddr          (core_araddr),
        .m_core_rvalid          (core_rvalid),
        .m_core_rready          (core_rready),
        .m_core_rdata           (core_rdata),
        .m_core_rresp           (core_rresp),
        .m_sys_awvalid          (unused_sys_awv),
        .m_sys_awaddr           (unused_sys_awa),
        .m_sys_wvalid           (unused_sys_wv),
        .m_sys_wdata            (unused_sys_wd),
        .m_sys_wstrb            (unused_sys_ws),
        .m_sys_bready           (unused_sys_br),
        .m_sys_arvalid          (unused_sys_arv),
        .m_sys_araddr           (unused_sys_ara),
        .m_sys_rready           (unused_sys_rr),
        .wdog_err_pulse         (wdog_err_pulse),
        .dft_scan_mode          (dft_scan_mode),
        .mbist_done_in          (1'b0),
        .mbist_pass_in          (1'b0),
        .cfg_wdog_en            (cfg_wdog_en),
        .cfg_wdog_timeout_shift (cfg_wdog_timeout_shift),
        .cfg_urgent_boost       (cfg_urgent_boost),
        .cfg_max_burst_len      (cfg_max_burst_len),
        .soc_dc_core_rst        (soc_dc_core_rst),
        .soc_disp_out_rst       (soc_disp_out_rst)
    );

    // =========================================================================
    // 3. Display Controller Core (nicodc_core)
    // =========================================================================
    logic        c_rd_arvalid, c_rd_arready;
    logic [1:0]  c_rd_arid;
    logic [47:0] c_rd_araddr;
    logic [7:0]  c_rd_arlen;
    logic [2:0]  c_rd_arsize;
    logic [1:0]  c_rd_arburst;
    logic [3:0]  c_rd_arqos;
    logic        c_rd_rvalid, c_rd_rready;
    logic [1:0]  c_rd_rid;
    logic [63:0] c_rd_rdata;
    logic        c_rd_rlast;
    logic [1:0]  c_rd_rresp;

    logic        c_wr_awvalid, c_wr_awready;
    logic [47:0] c_wr_awaddr;
    logic [7:0]  c_wr_awlen;
    logic [2:0]  c_wr_awsize;
    logic [1:0]  c_wr_awburst;
    logic        c_wr_wvalid, c_wr_wready;
    logic [63:0] c_wr_wdata;
    logic [7:0]  c_wr_wstrb;
    logic        c_wr_wlast;
    logic        c_wr_bvalid, c_wr_bready;
    logic [1:0]  c_wr_bresp;

    logic        pix_out_valid, pix_out_ready;
    logic [9:0]  pix_out_r, pix_out_g, pix_out_b;
    logic        pix_out_sof, pix_out_eol, pix_out_eof;
    logic        pix_fifo_urgent;
    logic        pix_fifo_underflow;

    logic        vblank_pulse_dc;
    logic        in_vblank_dc;
    logic [15:0] cur_line_dc;

    logic        disp_crtc_en;
    logic [1:0]  disp_out_bpc;
    logic [15:0] disp_h_active, disp_h_fp, disp_h_sync, disp_h_bp;
    logic [15:0] disp_v_active, disp_v_fp, disp_v_sync, disp_v_bp;
    logic [2:0]  disp_polarity;
    logic        disp_vrr_en;
    logic [15:0] disp_vfp_max;
    logic        disp_timing_commit_pulse;
    logic [31:0] disp_dpi_ctrl_reg;
    logic        disp_i2c_recover_pulse;
    logic [31:0] disp_i2c_eddc_seg_reg;

    logic [31:0] phy_ctrl_reg;
    logic [31:0] phy_status_in;
    logic [2:0]  phy_oversample_factor;
    logic [31:0] phy_i2c_ctrl_reg;
    logic        phy_i2c_start_pulse;
    logic [31:0] phy_i2c_stat_in;
    logic [31:0] phy_i2c_addr_reg;
    logic [31:0] phy_i2c_reg_reg;
    logic [31:0] phy_i2c_wdata_reg;
    logic [31:0] phy_i2c_rdata_in;
    logic [31:0] phy_recfg_ctrl_reg;
    logic        phy_recfg_start_pulse;
    logic [15:0] phy_recfg_addr_reg;
    logic [31:0] phy_recfg_wdata_reg;
    logic        hpd_change_pulse;
    logic        i2c_done_pulse;

    nicodc_core #(
        .MAX_SCALER_DST_W (2048),
        .HAS_QSFP_PHY     (1'b0),
        .NUM_PLANES       (NUM_PLANES),
        .HAS_PLANE_LUT    (HAS_PLANE_LUT),
        .HAS_SCALER       (HAS_SCALER),
        .HAS_WRITEBACK    (HAS_WRITEBACK),
        .HAS_DPI_OUT      (1'b1),
        .HAS_LOCAL_VRAM   (1'b0),
        .HAS_SYS_DIRECT   (1'b1),
        .HAS_T64K_LINEBUF (HAS_T64K_LINEBUF),
        .PREFETCH_DEPTH   (PREFETCH_DEPTH),
        .PROFILE_ID       (PROFILE_ID)
    ) u_core (
        .clk                      (clk_core),
        .rst_n                    (rst_core_n),
        .s_axil_awvalid           (core_awvalid),
        .s_axil_awready           (core_awready),
        .s_axil_awaddr            (core_awaddr),
        .s_axil_wvalid            (core_wvalid),
        .s_axil_wready            (core_wready),
        .s_axil_wdata             (core_wdata),
        .s_axil_wstrb             (core_wstrb),
        .s_axil_bvalid            (core_bvalid),
        .s_axil_bready            (core_bready),
        .s_axil_bresp             (core_bresp),
        .s_axil_arvalid           (core_arvalid),
        .s_axil_arready           (core_arready),
        .s_axil_araddr            (core_araddr),
        .s_axil_rvalid            (core_rvalid),
        .s_axil_rready            (core_rready),
        .s_axil_rdata             (core_rdata),
        .s_axil_rresp             (core_rresp),
        .m_axi_rd_arvalid         (c_rd_arvalid),
        .m_axi_rd_arready         (c_rd_arready),
        .m_axi_rd_arid            (c_rd_arid),
        .m_axi_rd_araddr          (c_rd_araddr),
        .m_axi_rd_arlen           (c_rd_arlen),
        .m_axi_rd_arsize          (c_rd_arsize),
        .m_axi_rd_arburst         (c_rd_arburst),
        .m_axi_rd_arqos           (c_rd_arqos),
        .m_axi_rd_rvalid          (c_rd_rvalid),
        .m_axi_rd_rready          (c_rd_rready),
        .m_axi_rd_rid             (c_rd_rid),
        .m_axi_rd_rdata           (c_rd_rdata),
        .m_axi_rd_rlast           (c_rd_rlast),
        .m_axi_rd_rresp           (c_rd_rresp),
        .m_axi_wr_awvalid         (c_wr_awvalid),
        .m_axi_wr_awready         (c_wr_awready),
        .m_axi_wr_awaddr          (c_wr_awaddr),
        .m_axi_wr_awlen           (c_wr_awlen),
        .m_axi_wr_awsize          (c_wr_awsize),
        .m_axi_wr_awburst         (c_wr_awburst),
        .m_axi_wr_wvalid          (c_wr_wvalid),
        .m_axi_wr_wready          (c_wr_wready),
        .m_axi_wr_wdata           (c_wr_wdata),
        .m_axi_wr_wstrb           (c_wr_wstrb),
        .m_axi_wr_wlast           (c_wr_wlast),
        .m_axi_wr_bvalid          (c_wr_bvalid),
        .m_axi_wr_bready          (c_wr_bready),
        .m_axi_wr_bresp           (c_wr_bresp),
        .irq                      (irq),
        .pix_out_valid            (pix_out_valid),
        .pix_out_ready            (pix_out_ready),
        .pix_out_r                (pix_out_r),
        .pix_out_g                (pix_out_g),
        .pix_out_b                (pix_out_b),
        .pix_out_sof              (pix_out_sof),
        .pix_out_eol              (pix_out_eol),
        .pix_out_eof              (pix_out_eof),
        .pix_fifo_urgent          (pix_fifo_urgent),
        .pix_fifo_underflow       (pix_fifo_underflow),
        .phy_ctrl_reg             (phy_ctrl_reg),
        .phy_status_in            (phy_status_in),
        .phy_oversample_factor    (phy_oversample_factor),
        .phy_tx_clk_freq_hz       (32'd0),
        .phy_i2c_ctrl_reg         (phy_i2c_ctrl_reg),
        .phy_i2c_start_pulse      (phy_i2c_start_pulse),
        .phy_i2c_stat_in          (phy_i2c_stat_in),
        .phy_i2c_addr_reg         (phy_i2c_addr_reg),
        .phy_i2c_reg_reg          (phy_i2c_reg_reg),
        .phy_i2c_wdata_reg        (phy_i2c_wdata_reg),
        .phy_i2c_rdata_in         (phy_i2c_rdata_in),
        .phy_recfg_ctrl_reg       (phy_recfg_ctrl_reg),
        .phy_recfg_start_pulse    (phy_recfg_start_pulse),
        .phy_recfg_stat_in        (3'd0),
        .phy_recfg_addr_reg       (phy_recfg_addr_reg),
        .phy_recfg_wdata_reg      (phy_recfg_wdata_reg),
        .phy_recfg_rdata_in       (32'd0),
        .hpd_change_pulse         (hpd_change_pulse),
        .i2c_done_pulse           (i2c_done_pulse),
        .recfg_done_pulse         (1'b0),
        .dft_scan_mode            (dft_scan_mode),
        .dft_mbist_en             (dft_mbist_en),
        .ext_vblank_en            (1'b1),
        .ext_vblank_pulse         (vblank_pulse_dc),
        .ext_in_vblank            (in_vblank_dc),
        .ext_cur_line             (cur_line_dc),
        .ext_sg_dma_irq           (1'b0),
        .ext_wdog_err_pulse       (wdog_err_pulse),
        .disp_crtc_en             (disp_crtc_en),
        .disp_out_bpc             (disp_out_bpc),
        .disp_h_active            (disp_h_active),
        .disp_h_fp                (disp_h_fp),
        .disp_h_sync              (disp_h_sync),
        .disp_h_bp                (disp_h_bp),
        .disp_v_active            (disp_v_active),
        .disp_v_fp                (disp_v_fp),
        .disp_v_sync              (disp_v_sync),
        .disp_v_bp                (disp_v_bp),
        .disp_polarity            (disp_polarity),
        .disp_vrr_en              (disp_vrr_en),
        .disp_vfp_max             (disp_vfp_max),
        .disp_timing_commit_pulse (disp_timing_commit_pulse),
        .disp_dpi_ctrl_reg        (disp_dpi_ctrl_reg),
        .disp_i2c_recover_pulse   (disp_i2c_recover_pulse),
        .disp_i2c_eddc_seg_reg    (disp_i2c_eddc_seg_reg)
    );

    // =========================================================================
    // 4. AXI4 Bus Safety Guard (Burst Cap + QoS Mapping + Hung-Bus Watchdog)
    // =========================================================================
    nicodc_axi_bus_guard #(
        .ADDR_W        (48),
        .DATA_W        (64),
        .ID_W          (2),
        .MAX_BURST_LEN (MAX_BURST_LEN),
        .HAS_WRITE_CH  (HAS_WRITEBACK)
    ) u_axi_guard (
        .clk                (clk_core),
        .rst_n              (rst_core_n),
        .cfg_max_burst_len  (cfg_max_burst_len),
        .urgent_boost       (cfg_urgent_boost),
        .disp_urgent        (pix_fifo_urgent),
        .wdog_en            (cfg_wdog_en),
        .wdog_timeout_shift (cfg_wdog_timeout_shift),
        .wdog_err_pulse     (wdog_err_pulse),
        .wdog_rd_timeout    (wdog_rd_timeout),
        .wdog_wr_timeout    (wdog_wr_timeout),
        .s_rd_arvalid       (c_rd_arvalid),
        .s_rd_arready       (c_rd_arready),
        .s_rd_arid          (c_rd_arid),
        .s_rd_araddr        (c_rd_araddr),
        .s_rd_arlen         (c_rd_arlen),
        .s_rd_arsize        (c_rd_arsize),
        .s_rd_arburst       (c_rd_arburst),
        .s_rd_arqos         (c_rd_arqos),
        .s_rd_rvalid        (c_rd_rvalid),
        .s_rd_rready        (c_rd_rready),
        .s_rd_rid           (c_rd_rid),
        .s_rd_rdata         (c_rd_rdata),
        .s_rd_rlast         (c_rd_rlast),
        .s_rd_rresp         (c_rd_rresp),
        .m_rd_arvalid       (m_axi_rd_arvalid),
        .m_rd_arready       (m_axi_rd_arready),
        .m_rd_arid          (m_axi_rd_arid),
        .m_rd_araddr        (m_axi_rd_araddr),
        .m_rd_arlen         (m_axi_rd_arlen),
        .m_rd_arsize        (m_axi_rd_arsize),
        .m_rd_arburst       (m_axi_rd_arburst),
        .m_rd_arqos         (m_axi_rd_arqos),
        .m_rd_rvalid        (m_axi_rd_rvalid),
        .m_rd_rready        (m_axi_rd_rready),
        .m_rd_rid           (m_axi_rd_rid),
        .m_rd_rdata         (m_axi_rd_rdata),
        .m_rd_rlast         (m_axi_rd_rlast),
        .m_rd_rresp         (m_axi_rd_rresp),
        .s_wr_awvalid       (c_wr_awvalid),
        .s_wr_awready       (c_wr_awready),
        .s_wr_awaddr        (c_wr_awaddr),
        .s_wr_awlen         (c_wr_awlen),
        .s_wr_awsize        (c_wr_awsize),
        .s_wr_awburst       (c_wr_awburst),
        .s_wr_wvalid        (c_wr_wvalid),
        .s_wr_wready        (c_wr_wready),
        .s_wr_wdata         (c_wr_wdata),
        .s_wr_wstrb         (c_wr_wstrb),
        .s_wr_wlast         (c_wr_wlast),
        .s_wr_bvalid        (c_wr_bvalid),
        .s_wr_bready        (c_wr_bready),
        .s_wr_bresp         (c_wr_bresp),
        .m_wr_awvalid       (m_axi_wr_awvalid),
        .m_wr_awready       (m_axi_wr_awready),
        .m_wr_awaddr        (m_axi_wr_awaddr),
        .m_wr_awlen         (m_axi_wr_awlen),
        .m_wr_awsize        (m_axi_wr_awsize),
        .m_wr_awburst       (m_axi_wr_awburst),
        .m_wr_wvalid        (m_axi_wr_wvalid),
        .m_wr_wready        (m_axi_wr_wready),
        .m_wr_wdata         (m_axi_wr_wdata),
        .m_wr_wstrb         (m_axi_wr_wstrb),
        .m_wr_wlast         (m_axi_wr_wlast),
        .m_wr_bvalid        (m_axi_wr_bvalid),
        .m_wr_bready        (m_axi_wr_bready),
        .m_wr_bresp         (m_axi_wr_bresp)
    );

    // =========================================================================
    // 5. Async 1-Pixel/Cycle Parallel DPI Display Bridge (clk_core -> clk_pix)
    // =========================================================================
    wire [2:0] eff_dpi_polarity = {
        disp_polarity[2] ^ disp_dpi_ctrl_reg[4], // DE polarity
        disp_polarity[1] ^ disp_dpi_ctrl_reg[6], // VSYNC polarity
        disp_polarity[0] ^ disp_dpi_ctrl_reg[5]  // HSYNC polarity
    };

    logic [31:0]                     dpi_underrun_cnt;
    logic [$clog2(DISP_FIFO_DEPTH):0] dpi_fifo_fill_dc;
    logic [31:0]                     dpi_tx_frame_cnt_dc;
    logic [31:0]                     dpi_tx_frame_cnt;

    nicodc_dpi_bridge_1p #(
        .FIFO_DEPTH    (DISP_FIFO_DEPTH),
        .URGENT_THRESH (DISP_FIFO_DEPTH / 4)
    ) u_dpi_bridge (
        .dc_clk              (clk_core),
        .dc_rst_n            (rst_core_n),
        .pix_valid           (pix_out_valid),
        .pix_ready           (pix_out_ready),
        .pix_r               (pix_out_r),
        .pix_g               (pix_out_g),
        .pix_b               (pix_out_b),
        .pix_sof             (pix_out_sof),
        .pix_eol             (pix_out_eol),
        .pix_eof             (pix_out_eof),
        .pix_bpc10           (disp_out_bpc == 2'd2),
        .crtc_en             (disp_crtc_en),
        .h_active            (disp_h_active),
        .h_fp                (disp_h_fp),
        .h_sync              (disp_h_sync),
        .h_bp                (disp_h_bp),
        .v_active            (disp_v_active),
        .v_fp                (disp_v_fp),
        .v_sync              (disp_v_sync),
        .v_bp                (disp_v_bp),
        .polarity            (eff_dpi_polarity),
        .vrr_en              (disp_vrr_en),
        .vfp_max             (disp_vfp_max),
        .commit_pending      (1'b0),
        .timing_commit_pulse (disp_timing_commit_pulse),
        .dpi_en              (disp_dpi_ctrl_reg[0]),
        .dpi_mode            (disp_dpi_ctrl_reg[2:1]),
        .dpi_pclk_inv_cfg    (disp_dpi_ctrl_reg[3]),
        .force_fallback      (1'b0),
        .fallback_pat        (3'd0),
        .pix_fifo_urgent     (pix_fifo_urgent),
        .underrun_pulse      (pix_fifo_underflow),
        .underrun_cnt        (dpi_underrun_cnt),
        .fifo_fill_dc        (dpi_fifo_fill_dc),
        .vblank_pulse_dc     (vblank_pulse_dc),
        .in_vblank_dc        (in_vblank_dc),
        .cur_line_dc         (cur_line_dc),
        .tx_frame_cnt_dc     (dpi_tx_frame_cnt_dc),
        .dft_mbist_en        (dft_mbist_en),
        .dft_ema             (3'd0),
        .pix_clk             (clk_pix),
        .pix_rst_n           (rst_pix_n),
        .dpi_de              (dpi_de),
        .dpi_hsync           (dpi_hsync),
        .dpi_vsync           (dpi_vsync),
        .dpi_data_hi         (dpi_data_hi),
        .dpi_data_lo         (dpi_data_lo),
        .dpi_ddr_mode        (dpi_ddr_mode),
        .dpi_pclk_inv        (dpi_pclk_inv),
        .tx_frame_cnt        (dpi_tx_frame_cnt)
    );

    // =========================================================================
    // 6. Open-Drain DDC / EDID I2C Master (with E-DDC Segment & 9-Clk Recovery)
    // =========================================================================
    logic [1:0]  i2c_op;
    logic [2:0]  i2c_nrd;
    logic        i2c_busy;
    logic        i2c_timeout;
    logic [3:0]  i2c_acks;
    logic [31:0] i2c_rdata;
    logic [15:0] i2c_done_cnt;
    logic        i2c_done_sticky;

    always_comb begin
        if (phy_i2c_ctrl_reg[1]) begin
            i2c_op = (phy_i2c_addr_reg[9:8] == 2'd0) ? 2'd0 : 2'd2; // PROBE_RD or RD_REG
        end else begin
            i2c_op = (phy_i2c_addr_reg[9:8] == 2'd0) ? 2'd3 : 2'd1; // QUICK_WR or WR_REG
        end
        i2c_nrd = (disp_i2c_eddc_seg_reg[14:12] == 3'd0) ? 3'd1 : disp_i2c_eddc_seg_reg[14:12];
    end

    nicodc_i2c_master #(
        .CLK_DIV (I2C_CLK_DIV)
    ) u_ddc_i2c (
        .clk           (clk_core),
        .rst_n         (rst_core_n),
        .start         (phy_i2c_start_pulse),
        .op            (i2c_op),
        .addr          (phy_i2c_addr_reg[6:0]),
        .reg_addr      (phy_i2c_reg_reg[7:0]),
        .nrd           (i2c_nrd),
        .nwr           (2'd1),
        .wdata         ({8'd0, phy_i2c_wdata_reg[7:0]}),
        .busy          (i2c_busy),
        .done          (i2c_done_pulse),
        .timeout       (i2c_timeout),
        .acks          (i2c_acks),
        .rdata         (i2c_rdata),
        .done_cnt      (i2c_done_cnt),
        .scl_oe        (i2c_scl_oe),
        .sda_oe        (i2c_sda_oe),
        .scl_in        (i2c_scl_in),
        .sda_in        (i2c_sda_in),
        .seg_en        (disp_i2c_eddc_seg_reg[8]),
        .seg_ptr       (disp_i2c_eddc_seg_reg[7:0]),
        .recover_pulse (disp_i2c_recover_pulse)
    );

    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            i2c_done_sticky <= 1'b0;
        end else if (phy_i2c_start_pulse) begin
            i2c_done_sticky <= 1'b0;
        end else if (i2c_done_pulse) begin
            i2c_done_sticky <= 1'b1;
        end
    end

    wire i2c_nack_flag = i2c_done_sticky && !i2c_acks[0];
    wire i2c_rx_valid  = i2c_done_sticky && phy_i2c_ctrl_reg[1] && !i2c_timeout && i2c_acks[0];
    assign phy_i2c_stat_in  = {27'd0, i2c_rx_valid, i2c_timeout, i2c_nack_flag, i2c_done_sticky, i2c_busy};
    assign phy_i2c_rdata_in = i2c_rdata;

    // =========================================================================
    // 7. Hot-Plug Detect (HPD) Synchronizer & Debouncer
    // =========================================================================
    logic hpd_sync;
    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_hpd (
        .clk   (clk_core),
        .rst_n (rst_core_n),
        .d     (hpd_in),
        .q     (hpd_sync)
    );

    localparam int HPD_CNT_W = (HPD_DEBOUNCE_CYC > 1) ? $clog2(HPD_DEBOUNCE_CYC + 1) : 1;
    logic [HPD_CNT_W-1:0] hpd_cnt;
    logic                 hpd_debounced;

    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            hpd_cnt          <= {HPD_CNT_W{1'b0}};
            hpd_debounced    <= 1'b0;
            hpd_change_pulse <= 1'b0;
        end else begin
            hpd_change_pulse <= 1'b0;
            if (hpd_sync == hpd_debounced) begin
                hpd_cnt <= {HPD_CNT_W{1'b0}};
            end else if (hpd_cnt >= HPD_DEBOUNCE_CYC[HPD_CNT_W-1:0]) begin
                hpd_debounced    <= hpd_sync;
                hpd_cnt          <= {HPD_CNT_W{1'b0}};
                hpd_change_pulse <= 1'b1;
            end else begin
                hpd_cnt <= hpd_cnt + {{(HPD_CNT_W-1){1'b0}}, 1'b1};
            end
        end
    end

    // PHY_STATUS: [5]=LINK_UP, [4]=TX_CAL_BUSY(0), [3]=HPD_DEBOUNCED, [2]=HPD_RAW, [1]=PLL_LOCKED(1), [0]=TX_READY(1)
    assign phy_status_in = {26'd0, hpd_debounced, 1'b0, hpd_debounced, hpd_sync, 1'b1, 1'b1};

    // Absorb unused conduit bits cleanly for strict -Wall lint
    logic unused_macro_sigs;
    assign unused_macro_sigs = &{
        1'b0,
        unused_sys_awv, unused_sys_awa, unused_sys_wv, unused_sys_wd,
        unused_sys_ws, unused_sys_br, unused_sys_arv, unused_sys_ara, unused_sys_rr,
        wdog_rd_timeout, wdog_wr_timeout,
        dpi_underrun_cnt, dpi_fifo_fill_dc, dpi_tx_frame_cnt_dc, dpi_tx_frame_cnt,
        i2c_acks[3:1], i2c_done_cnt,
        phy_ctrl_reg, phy_oversample_factor,
        phy_i2c_ctrl_reg[31:2], phy_i2c_ctrl_reg[0],
        phy_i2c_addr_reg[31:10], phy_i2c_addr_reg[7],
        phy_i2c_reg_reg[31:8], phy_i2c_wdata_reg[31:8],
        phy_recfg_ctrl_reg, phy_recfg_start_pulse, phy_recfg_addr_reg, phy_recfg_wdata_reg,
        disp_dpi_ctrl_reg[31:7],
        disp_i2c_eddc_seg_reg[31:15], disp_i2c_eddc_seg_reg[11:9]
    };

endmodule
