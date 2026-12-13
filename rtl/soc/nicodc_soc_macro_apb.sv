// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_soc_macro_apb.sv
// APB3/APB4 convenience wrapper around nicodc_soc_macro for academic/MPW RISC-V & ARM SoCs
// whose peripheral bus is APB3 (e.g., RocketChip/XiangShan/CVA6/Cortex-M APB subsystem).

module nicodc_soc_macro_apb #(
    parameter logic [1:0] PROFILE_ID       = 2'd1,  // 1 = MPW_BASIC (default), 0 = FULL
    parameter int         NUM_PLANES       = (PROFILE_ID == 2'd1) ? 2 : 4,
    parameter bit         HAS_PLANE_LUT    = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit         HAS_SCALER       = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit         HAS_WRITEBACK    = 1'b1,
    parameter bit         HAS_T64K_LINEBUF = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter int         PREFETCH_DEPTH   = 512,
    parameter int         DISP_FIFO_DEPTH  = (PROFILE_ID == 2'd1) ? 512 : 1024,
    parameter int         MAX_BURST_LEN    = 15,
    parameter int         I2C_CLK_DIV      = 250,
    parameter int         HPD_DEBOUNCE_CYC = 200000
) (
    // ---- Clocks, Async Reset & DFT ----
    input  logic        clk_core,
    input  logic        clk_pix,
    input  logic        arst_n,
    input  logic        dft_scan_mode = 1'b0,
    input  logic        dft_mbist_en  = 1'b0,

    // ---- 32-bit APB3/APB4 Configuration Slave (16-bit byte addr, clk_core domain) ----
    input  logic [15:0] s_apb_paddr,
    input  logic        s_apb_psel,
    input  logic        s_apb_penable,
    input  logic        s_apb_pwrite,
    input  logic [31:0] s_apb_pwdata,
    input  logic [3:0]  s_apb_pstrb   = 4'hF,
    output logic [31:0] s_apb_prdata,
    output logic        s_apb_pready,
    output logic        s_apb_pslverr,

    // ---- 64-bit AXI4 Read Master (Shared System Memory Direct Scanout) ----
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

    // ---- Parallel DPI Display Output ----
    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,
    output logic [23:0] dpi_data_lo,
    output logic        dpi_ddr_mode,
    output logic        dpi_pclk_inv,

    // ---- Open-Drain DDC / EDID I2C ----
    output logic        i2c_scl_oe,
    output logic        i2c_sda_oe,
    input  logic        i2c_scl_in = 1'b1,
    input  logic        i2c_sda_in = 1'b1,

    // ---- Hot-Plug Detect & Interrupt ----
    input  logic        hpd_in     = 1'b0,
    output logic        irq
);

    logic rst_apb_n;
    nicodc_prim_rst_sync #(
        .STAGES (3)
    ) u_rst_apb (
        .clk       (clk_core),
        .arst_n    (arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_apb_n)
    );

    logic        axil_awvalid, axil_awready;
    logic [15:0] axil_awaddr;
    logic        axil_wvalid, axil_wready;
    logic [31:0] axil_wdata;
    logic [3:0]  axil_wstrb;
    logic        axil_bvalid, axil_bready;
    logic [1:0]  axil_bresp;
    logic        axil_arvalid, axil_arready;
    logic [15:0] axil_araddr;
    logic        axil_rvalid, axil_rready;
    logic [31:0] axil_rdata;
    logic [1:0]  axil_rresp;

    nicodc_apb_to_axil u_apb_bridge (
        .clk            (clk_core),
        .rst_n          (rst_apb_n),
        .paddr          (s_apb_paddr),
        .psel           (s_apb_psel),
        .penable        (s_apb_penable),
        .pwrite         (s_apb_pwrite),
        .pwdata         (s_apb_pwdata),
        .pstrb          (s_apb_pstrb),
        .prdata         (s_apb_prdata),
        .pready         (s_apb_pready),
        .pslverr        (s_apb_pslverr),
        .m_axil_awvalid (axil_awvalid),
        .m_axil_awready (axil_awready),
        .m_axil_awaddr  (axil_awaddr),
        .m_axil_wvalid  (axil_wvalid),
        .m_axil_wready  (axil_wready),
        .m_axil_wdata   (axil_wdata),
        .m_axil_wstrb   (axil_wstrb),
        .m_axil_bvalid  (axil_bvalid),
        .m_axil_bready  (axil_bready),
        .m_axil_bresp   (axil_bresp),
        .m_axil_arvalid (axil_arvalid),
        .m_axil_arready (axil_arready),
        .m_axil_araddr  (axil_araddr),
        .m_axil_rvalid  (axil_rvalid),
        .m_axil_rready  (axil_rready),
        .m_axil_rdata   (axil_rdata),
        .m_axil_rresp   (axil_rresp)
    );

    nicodc_soc_macro #(
        .PROFILE_ID       (PROFILE_ID),
        .NUM_PLANES       (NUM_PLANES),
        .HAS_PLANE_LUT    (HAS_PLANE_LUT),
        .HAS_SCALER       (HAS_SCALER),
        .HAS_WRITEBACK    (HAS_WRITEBACK),
        .HAS_T64K_LINEBUF (HAS_T64K_LINEBUF),
        .PREFETCH_DEPTH   (PREFETCH_DEPTH),
        .DISP_FIFO_DEPTH  (DISP_FIFO_DEPTH),
        .MAX_BURST_LEN    (MAX_BURST_LEN),
        .I2C_CLK_DIV      (I2C_CLK_DIV),
        .HPD_DEBOUNCE_CYC (HPD_DEBOUNCE_CYC)
    ) u_soc_macro (
        .clk_core         (clk_core),
        .clk_pix          (clk_pix),
        .arst_n           (arst_n),
        .dft_scan_mode    (dft_scan_mode),
        .dft_mbist_en     (dft_mbist_en),
        .s_axil_awvalid   (axil_awvalid),
        .s_axil_awready   (axil_awready),
        .s_axil_awaddr    (axil_awaddr),
        .s_axil_wvalid    (axil_wvalid),
        .s_axil_wready    (axil_wready),
        .s_axil_wdata     (axil_wdata),
        .s_axil_wstrb     (axil_wstrb),
        .s_axil_bvalid    (axil_bvalid),
        .s_axil_bready    (axil_bready),
        .s_axil_bresp     (axil_bresp),
        .s_axil_arvalid   (axil_arvalid),
        .s_axil_arready   (axil_arready),
        .s_axil_araddr    (axil_araddr),
        .s_axil_rvalid    (axil_rvalid),
        .s_axil_rready    (axil_rready),
        .s_axil_rdata     (axil_rdata),
        .s_axil_rresp     (axil_rresp),
        .m_axi_rd_arvalid (m_axi_rd_arvalid),
        .m_axi_rd_arready (m_axi_rd_arready),
        .m_axi_rd_arid    (m_axi_rd_arid),
        .m_axi_rd_araddr  (m_axi_rd_araddr),
        .m_axi_rd_arlen   (m_axi_rd_arlen),
        .m_axi_rd_arsize  (m_axi_rd_arsize),
        .m_axi_rd_arburst (m_axi_rd_arburst),
        .m_axi_rd_arqos   (m_axi_rd_arqos),
        .m_axi_rd_rvalid  (m_axi_rd_rvalid),
        .m_axi_rd_rready  (m_axi_rd_rready),
        .m_axi_rd_rid     (m_axi_rd_rid),
        .m_axi_rd_rdata   (m_axi_rd_rdata),
        .m_axi_rd_rlast   (m_axi_rd_rlast),
        .m_axi_rd_rresp   (m_axi_rd_rresp),
        .m_axi_wr_awvalid (m_axi_wr_awvalid),
        .m_axi_wr_awready (m_axi_wr_awready),
        .m_axi_wr_awaddr  (m_axi_wr_awaddr),
        .m_axi_wr_awlen   (m_axi_wr_awlen),
        .m_axi_wr_awsize  (m_axi_wr_awsize),
        .m_axi_wr_awburst (m_axi_wr_awburst),
        .m_axi_wr_wvalid  (m_axi_wr_wvalid),
        .m_axi_wr_wready  (m_axi_wr_wready),
        .m_axi_wr_wdata   (m_axi_wr_wdata),
        .m_axi_wr_wstrb   (m_axi_wr_wstrb),
        .m_axi_wr_wlast   (m_axi_wr_wlast),
        .m_axi_wr_bvalid  (m_axi_wr_bvalid),
        .m_axi_wr_bready  (m_axi_wr_bready),
        .m_axi_wr_bresp   (m_axi_wr_bresp),
        .dpi_de           (dpi_de),
        .dpi_hsync        (dpi_hsync),
        .dpi_vsync        (dpi_vsync),
        .dpi_data_hi      (dpi_data_hi),
        .dpi_data_lo      (dpi_data_lo),
        .dpi_ddr_mode     (dpi_ddr_mode),
        .dpi_pclk_inv     (dpi_pclk_inv),
        .i2c_scl_oe       (i2c_scl_oe),
        .i2c_sda_oe       (i2c_sda_oe),
        .i2c_scl_in       (i2c_scl_in),
        .i2c_sda_in       (i2c_sda_in),
        .hpd_in           (hpd_in),
        .irq              (irq)
    );

endmodule
