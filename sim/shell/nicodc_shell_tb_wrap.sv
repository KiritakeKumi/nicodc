// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_shell_tb_wrap.sv
// Combined unit + end-to-end integration testbench wrapper for MS1768 shell bridges:
//   1. Standalone nicodc_avmm_to_axil (Unit Test 1)
//   2. Standalone nicodc_axi4_rd_to_avmm (Unit Test 2)
//   3. Standalone nicodc_axi4_wr_to_avmm (Unit Test 3)
//   4. Standalone nicodc_disp_bridge (Unit Test 4)
//   5. Full End-to-End Integration:
//        Avalon-MM CSR -> nicodc_avmm_to_axil -> nicodc_core
//          -> nicodc_axi4_rd_to_avmm / nicodc_axi4_wr_to_avmm (64-bit Avalon-MM DRAM)
//          -> nicodc_disp_bridge (async dc_clk 150 MHz -> tx_clk 37.125 MHz)
//          -> nicodc_tmds_4pix_phy

module nicodc_shell_tb_wrap (
    input  logic        dc_clk,
    input  logic        dc_rst_n,
    input  logic        tx_clk,
    input  logic        tx_rst_n,

    // =========================================================================
    // Unit 1: Standalone nicodc_avmm_to_axil
    // =========================================================================
    input  logic [15:0] u1_avm_addr,
    input  logic        u1_avm_read,
    input  logic        u1_avm_write,
    input  logic [31:0] u1_avm_writedata,
    input  logic [3:0]  u1_avm_byteenable,
    output logic [31:0] u1_avm_readdata,
    output logic        u1_avm_readdatavalid,
    output logic        u1_avm_waitrequest,

    output logic        u1_axil_awvalid,
    input  logic        u1_axil_awready,
    output logic [15:0] u1_axil_awaddr,
    output logic        u1_axil_wvalid,
    input  logic        u1_axil_wready,
    output logic [31:0] u1_axil_wdata,
    output logic [3:0]  u1_axil_wstrb,
    input  logic        u1_axil_bvalid,
    output logic        u1_axil_bready,
    input  logic [1:0]  u1_axil_bresp,
    output logic        u1_axil_arvalid,
    input  logic        u1_axil_arready,
    output logic [15:0] u1_axil_araddr,
    input  logic        u1_axil_rvalid,
    output logic        u1_axil_rready,
    input  logic [31:0] u1_axil_rdata,
    input  logic [1:0]  u1_axil_rresp,

    // =========================================================================
    // Unit 2: Standalone nicodc_axi4_rd_to_avmm
    // =========================================================================
    input  logic        u2_arvalid,
    output logic        u2_arready,
    input  logic [1:0]  u2_arid,
    input  logic [47:0] u2_araddr,
    input  logic [7:0]  u2_arlen,
    input  logic [2:0]  u2_arsize,
    input  logic [1:0]  u2_arburst,
    input  logic [3:0]  u2_arqos,
    output logic        u2_rvalid,
    input  logic        u2_rready,
    output logic [1:0]  u2_rid,
    output logic [63:0] u2_rdata,
    output logic        u2_rlast,
    output logic [1:0]  u2_rresp,

    output logic [31:0] u2_avm_address,
    output logic        u2_avm_read,
    output logic [6:0]  u2_avm_burstcount,
    input  logic        u2_avm_waitrequest,
    input  logic [63:0] u2_avm_readdata,
    input  logic        u2_avm_readdatavalid,

    // =========================================================================
    // Unit 3: Standalone nicodc_axi4_wr_to_avmm
    // =========================================================================
    input  logic        u3_awvalid,
    output logic        u3_awready,
    input  logic [47:0] u3_awaddr,
    input  logic [7:0]  u3_awlen,
    input  logic [2:0]  u3_awsize,
    input  logic [1:0]  u3_awburst,
    input  logic        u3_wvalid,
    output logic        u3_wready,
    input  logic [63:0] u3_wdata,
    input  logic [7:0]  u3_wstrb,
    input  logic        u3_wlast,
    output logic        u3_bvalid,
    input  logic        u3_bready,
    output logic [1:0]  u3_bresp,

    output logic [31:0] u3_avm_address,
    output logic        u3_avm_write,
    output logic [6:0]  u3_avm_burstcount,
    output logic [63:0] u3_avm_writedata,
    output logic [7:0]  u3_avm_byteenable,
    input  logic        u3_avm_waitrequest,

    // =========================================================================
    // Unit 4: Standalone nicodc_disp_bridge
    // =========================================================================
    input  logic        u4_pix_valid,
    output logic        u4_pix_ready,
    input  logic [9:0]  u4_pix_r,
    input  logic [9:0]  u4_pix_g,
    input  logic [9:0]  u4_pix_b,
    input  logic        u4_pix_sof,
    input  logic        u4_pix_eol,
    input  logic        u4_pix_eof,
    input  logic        u4_pix_bpc10,
    input  logic        u4_crtc_en,
    input  logic [15:0] u4_crtc_h_active,
    input  logic [15:0] u4_crtc_v_active,
    input  logic        u4_force_fallback,
    input  logic [1:0]  u4_fallback_mode,
    input  logic [2:0]  u4_fallback_pat,
    input  logic        u4_mode_override_en,
    input  logic [1:0]  u4_mode_override,
    output logic        u4_pix_fifo_urgent,
    output logic        u4_underrun_pulse,
    output logic [31:0] u4_underrun_cnt,
    output logic [10:0] u4_fifo_fill_dc,
    input  logic        u4_tx_pix_ready,
    output logic [7:0]  u4_out_r0, u4_out_r1, u4_out_r2, u4_out_r3,
    output logic [7:0]  u4_out_g0, u4_out_g1, u4_out_g2, u4_out_g3,
    output logic [7:0]  u4_out_b0, u4_out_b1, u4_out_b2, u4_out_b3,
    output logic        u4_out_de,
    output logic        u4_out_hsync,
    output logic        u4_out_vsync,
    output logic [2:0]  u4_out_oversample,
    output logic [31:0] u4_tx_frame_cnt,

    // =========================================================================
    // Unit 5: Full End-to-End Shell + nicodc_core + TMDS PHY Integration
    // =========================================================================
    input  logic [15:0] sys_csr_addr,
    input  logic        sys_csr_read,
    input  logic        sys_csr_write,
    input  logic [31:0] sys_csr_writedata,
    input  logic [3:0]  sys_csr_byteenable,
    output logic [31:0] sys_csr_readdata,
    output logic        sys_csr_readdatavalid,
    output logic        sys_csr_waitrequest,

    // 64-bit Avalon-MM Read Master to DRAM model
    output logic [31:0] sys_rd_address,
    output logic        sys_rd_read,
    output logic [6:0]  sys_rd_burstcount,
    input  logic        sys_rd_waitrequest,
    input  logic [63:0] sys_rd_readdata,
    input  logic        sys_rd_readdatavalid,

    // 64-bit Avalon-MM Write Master to DRAM model
    output logic [31:0] sys_wr_address,
    output logic        sys_wr_write,
    output logic [6:0]  sys_wr_burstcount,
    output logic [63:0] sys_wr_writedata,
    output logic [7:0]  sys_wr_byteenable,
    input  logic        sys_wr_waitrequest,

    // Shell display bridge controls & observability
    input  logic        sys_crtc_en_hint,
    input  logic [15:0] sys_h_active_hint,
    input  logic [15:0] sys_v_active_hint,
    input  logic        sys_pix_bpc10,
    input  logic        sys_force_fallback,
    input  logic [1:0]  sys_fallback_mode,
    input  logic        sys_mode_override_en,
    input  logic [1:0]  sys_mode_override,

    output logic        sys_irq,
    output logic [31:0] sys_underrun_cnt,
    output logic [7:0]  sys_out_r0, sys_out_r1, sys_out_r2, sys_out_r3,
    output logic [7:0]  sys_out_g0, sys_out_g1, sys_out_g2, sys_out_g3,
    output logic [7:0]  sys_out_b0, sys_out_b1, sys_out_b2, sys_out_b3,
    output logic        sys_out_de,
    output logic        sys_out_hsync,
    output logic        sys_out_vsync,
    output logic [2:0]  sys_out_oversample,
    output logic [31:0] sys_tx_frame_cnt,
    output logic [159:0] sys_tmds_tx_data
);

    // =========================================================================
    // Unit 1 instance
    // =========================================================================
    nicodc_avmm_to_axil u_unit1 (
        .clk               (dc_clk),
        .rst_n             (dc_rst_n),
        .avm_addr          (u1_avm_addr),
        .avm_read          (u1_avm_read),
        .avm_write         (u1_avm_write),
        .avm_writedata     (u1_avm_writedata),
        .avm_byteenable    (u1_avm_byteenable),
        .avm_readdata      (u1_avm_readdata),
        .avm_readdatavalid (u1_avm_readdatavalid),
        .avm_waitrequest   (u1_avm_waitrequest),
        .m_axil_awvalid    (u1_axil_awvalid),
        .m_axil_awready    (u1_axil_awready),
        .m_axil_awaddr     (u1_axil_awaddr),
        .m_axil_wvalid     (u1_axil_wvalid),
        .m_axil_wready     (u1_axil_wready),
        .m_axil_wdata      (u1_axil_wdata),
        .m_axil_wstrb      (u1_axil_wstrb),
        .m_axil_bvalid     (u1_axil_bvalid),
        .m_axil_bready     (u1_axil_bready),
        .m_axil_bresp      (u1_axil_bresp),
        .m_axil_arvalid    (u1_axil_arvalid),
        .m_axil_arready    (u1_axil_arready),
        .m_axil_araddr     (u1_axil_araddr),
        .m_axil_rvalid     (u1_axil_rvalid),
        .m_axil_rready     (u1_axil_rready),
        .m_axil_rdata      (u1_axil_rdata),
        .m_axil_rresp      (u1_axil_rresp)
    );

    // =========================================================================
    // Unit 2 instance
    // =========================================================================
    nicodc_axi4_rd_to_avmm u_unit2 (
        .clk               (dc_clk),
        .rst_n             (dc_rst_n),
        .s_axi_arvalid     (u2_arvalid),
        .s_axi_arready     (u2_arready),
        .s_axi_arid        (u2_arid),
        .s_axi_araddr      (u2_araddr),
        .s_axi_arlen       (u2_arlen),
        .s_axi_arsize      (u2_arsize),
        .s_axi_arburst     (u2_arburst),
        .s_axi_arqos       (u2_arqos),
        .s_axi_rvalid      (u2_rvalid),
        .s_axi_rready      (u2_rready),
        .s_axi_rid         (u2_rid),
        .s_axi_rdata       (u2_rdata),
        .s_axi_rlast       (u2_rlast),
        .s_axi_rresp       (u2_rresp),
        .avm_address       (u2_avm_address),
        .avm_read          (u2_avm_read),
        .avm_burstcount    (u2_avm_burstcount),
        .avm_waitrequest   (u2_avm_waitrequest),
        .avm_readdata      (u2_avm_readdata),
        .avm_readdatavalid (u2_avm_readdatavalid)
    );

    // =========================================================================
    // Unit 3 instance
    // =========================================================================
    nicodc_axi4_wr_to_avmm u_unit3 (
        .clk             (dc_clk),
        .rst_n           (dc_rst_n),
        .s_axi_awvalid   (u3_awvalid),
        .s_axi_awready   (u3_awready),
        .s_axi_awaddr    (u3_awaddr),
        .s_axi_awlen     (u3_awlen),
        .s_axi_awsize    (u3_awsize),
        .s_axi_awburst   (u3_awburst),
        .s_axi_wvalid    (u3_wvalid),
        .s_axi_wready    (u3_wready),
        .s_axi_wdata     (u3_wdata),
        .s_axi_wstrb     (u3_wstrb),
        .s_axi_wlast     (u3_wlast),
        .s_axi_bvalid    (u3_bvalid),
        .s_axi_bready    (u3_bready),
        .s_axi_bresp     (u3_bresp),
        .avm_address     (u3_avm_address),
        .avm_write       (u3_avm_write),
        .avm_burstcount  (u3_avm_burstcount),
        .avm_writedata   (u3_avm_writedata),
        .avm_byteenable  (u3_avm_byteenable),
        .avm_waitrequest (u3_avm_waitrequest)
    );

    // =========================================================================
    // Unit 4 instance
    // =========================================================================
    nicodc_disp_bridge u_unit4 (
        .dc_clk           (dc_clk),
        .dc_rst_n         (dc_rst_n),
        .pix_valid        (u4_pix_valid),
        .pix_ready        (u4_pix_ready),
        .pix_r            (u4_pix_r),
        .pix_g            (u4_pix_g),
        .pix_b            (u4_pix_b),
        .pix_sof          (u4_pix_sof),
        .pix_eol          (u4_pix_eol),
        .pix_eof          (u4_pix_eof),
        .pix_bpc10        (u4_pix_bpc10),
        .crtc_en          (u4_crtc_en),
        .crtc_h_active    (u4_crtc_h_active),
        .crtc_v_active    (u4_crtc_v_active),
        .force_fallback   (u4_force_fallback),
        .fallback_mode    (u4_fallback_mode),
        .fallback_pat     (u4_fallback_pat),
        .mode_override_en (u4_mode_override_en),
        .mode_override    (u4_mode_override),
        .pix_fifo_urgent  (u4_pix_fifo_urgent),
        .underrun_pulse   (u4_underrun_pulse),
        .underrun_cnt     (u4_underrun_cnt),
        .fifo_fill_dc     (u4_fifo_fill_dc),
        .tx_clk           (tx_clk),
        .tx_rst_n         (tx_rst_n),
        .tx_pix_ready     (u4_tx_pix_ready),
        .out_r0           (u4_out_r0),
        .out_r1           (u4_out_r1),
        .out_r2           (u4_out_r2),
        .out_r3           (u4_out_r3),
        .out_g0           (u4_out_g0),
        .out_g1           (u4_out_g1),
        .out_g2           (u4_out_g2),
        .out_g3           (u4_out_g3),
        .out_b0           (u4_out_b0),
        .out_b1           (u4_out_b1),
        .out_b2           (u4_out_b2),
        .out_b3           (u4_out_b3),
        .out_de           (u4_out_de),
        .out_hsync        (u4_out_hsync),
        .out_vsync        (u4_out_vsync),
        .out_oversample   (u4_out_oversample),
        .tx_frame_cnt     (u4_tx_frame_cnt)
    );

    // =========================================================================
    // Unit 5: End-to-End Integration
    // =========================================================================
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

    nicodc_avmm_to_axil u_sys_csr (
        .clk               (dc_clk),
        .rst_n             (dc_rst_n),
        .avm_addr          (sys_csr_addr),
        .avm_read          (sys_csr_read),
        .avm_write         (sys_csr_write),
        .avm_writedata     (sys_csr_writedata),
        .avm_byteenable    (sys_csr_byteenable),
        .avm_readdata      (sys_csr_readdata),
        .avm_readdatavalid (sys_csr_readdatavalid),
        .avm_waitrequest   (sys_csr_waitrequest),
        .m_axil_awvalid    (axil_awvalid),
        .m_axil_awready    (axil_awready),
        .m_axil_awaddr     (axil_awaddr),
        .m_axil_wvalid     (axil_wvalid),
        .m_axil_wready     (axil_wready),
        .m_axil_wdata      (axil_wdata),
        .m_axil_wstrb      (axil_wstrb),
        .m_axil_bvalid     (axil_bvalid),
        .m_axil_bready     (axil_bready),
        .m_axil_bresp      (axil_bresp),
        .m_axil_arvalid    (axil_arvalid),
        .m_axil_arready    (axil_arready),
        .m_axil_araddr     (axil_araddr),
        .m_axil_rvalid     (axil_rvalid),
        .m_axil_rready     (axil_rready),
        .m_axil_rdata      (axil_rdata),
        .m_axil_rresp      (axil_rresp)
    );

    logic        rd_arvalid, rd_arready;
    logic [1:0]  rd_arid;
    logic [47:0] rd_araddr;
    logic [7:0]  rd_arlen;
    logic [2:0]  rd_arsize;
    logic [1:0]  rd_arburst;
    logic [3:0]  rd_arqos;
    logic        rd_rvalid, rd_rready;
    logic [1:0]  rd_rid;
    logic [63:0] rd_rdata;
    logic        rd_rlast;
    logic [1:0]  rd_rresp;

    logic        wr_awvalid, wr_awready;
    logic [47:0] wr_awaddr;
    logic [7:0]  wr_awlen;
    logic [2:0]  wr_awsize;
    logic [1:0]  wr_awburst;
    logic        wr_wvalid, wr_wready;
    logic [63:0] wr_wdata;
    logic [7:0]  wr_wstrb;
    logic        wr_wlast;
    logic        wr_bvalid, wr_bready;
    logic [1:0]  wr_bresp;

    logic        pix_out_valid, pix_out_ready;
    logic [9:0]  pix_out_r, pix_out_g, pix_out_b;
    logic        pix_out_sof, pix_out_eol, pix_out_eof;
    logic        pix_fifo_urgent, pix_fifo_underflow;
    logic [10:0] sys_fifo_fill_unused;

    logic [31:0] phy_ctrl_u, phy_i2c_ctrl_u, phy_i2c_addr_u, phy_i2c_reg_u, phy_i2c_wdata_u;
    logic [31:0] phy_recfg_ctrl_u, phy_recfg_wdata_u;
    logic [15:0] phy_recfg_addr_u;
    logic [2:0]  phy_os_u;
    logic        phy_i2c_st_u, phy_recfg_st_u;

    nicodc_core #(
        .MAX_SCALER_DST_W (256),
        .HAS_QSFP_PHY     (1'b1)
    ) u_sys_core (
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
        .m_axi_rd_arvalid      (rd_arvalid),
        .m_axi_rd_arready      (rd_arready),
        .m_axi_rd_arid         (rd_arid),
        .m_axi_rd_araddr       (rd_araddr),
        .m_axi_rd_arlen        (rd_arlen),
        .m_axi_rd_arsize       (rd_arsize),
        .m_axi_rd_arburst      (rd_arburst),
        .m_axi_rd_arqos        (rd_arqos),
        .m_axi_rd_rvalid       (rd_rvalid),
        .m_axi_rd_rready       (rd_rready),
        .m_axi_rd_rid          (rd_rid),
        .m_axi_rd_rdata        (rd_rdata),
        .m_axi_rd_rlast        (rd_rlast),
        .m_axi_rd_rresp        (rd_rresp),
        .m_axi_wr_awvalid      (wr_awvalid),
        .m_axi_wr_awready      (wr_awready),
        .m_axi_wr_awaddr       (wr_awaddr),
        .m_axi_wr_awlen        (wr_awlen),
        .m_axi_wr_awsize       (wr_awsize),
        .m_axi_wr_awburst      (wr_awburst),
        .m_axi_wr_wvalid       (wr_wvalid),
        .m_axi_wr_wready       (wr_wready),
        .m_axi_wr_wdata        (wr_wdata),
        .m_axi_wr_wstrb        (wr_wstrb),
        .m_axi_wr_wlast        (wr_wlast),
        .m_axi_wr_bvalid       (wr_bvalid),
        .m_axi_wr_bready       (wr_bready),
        .m_axi_wr_bresp        (wr_bresp),
        .irq                   (sys_irq),
        .pix_out_valid         (pix_out_valid),
        .pix_out_ready         (pix_out_ready),
        .pix_out_r             (pix_out_r),
        .pix_out_g             (pix_out_g),
        .pix_out_b             (pix_out_b),
        .pix_out_sof           (pix_out_sof),
        .pix_out_eol           (pix_out_eol),
        .pix_out_eof           (pix_out_eof),
        .pix_fifo_urgent       (pix_fifo_urgent),
        .pix_fifo_underflow    (pix_fifo_underflow),
        .phy_ctrl_reg          (phy_ctrl_u),
        .phy_status_in         (32'd0),
        .phy_oversample_factor (phy_os_u),
        .phy_tx_clk_freq_hz    (32'd37125000),
        .phy_i2c_ctrl_reg      (phy_i2c_ctrl_u),
        .phy_i2c_start_pulse   (phy_i2c_st_u),
        .phy_i2c_stat_in       (32'd0),
        .phy_i2c_addr_reg      (phy_i2c_addr_u),
        .phy_i2c_reg_reg       (phy_i2c_reg_u),
        .phy_i2c_wdata_reg     (phy_i2c_wdata_u),
        .phy_i2c_rdata_in      (32'd0),
        .phy_recfg_ctrl_reg    (phy_recfg_ctrl_u),
        .phy_recfg_start_pulse (phy_recfg_st_u),
        .phy_recfg_stat_in     (3'd0),
        .phy_recfg_addr_reg    (phy_recfg_addr_u),
        .phy_recfg_wdata_reg   (phy_recfg_wdata_u),
        .phy_recfg_rdata_in    (32'd0),
        .hpd_change_pulse      (1'b0),
        .i2c_done_pulse        (1'b0),
        .recfg_done_pulse      (1'b0),
        /* verilator lint_off PINCONNECTEMPTY */
        .disp_crtc_en             (),
        .disp_out_bpc             (),
        .disp_h_active            (),
        .disp_h_fp                (),
        .disp_h_sync              (),
        .disp_h_bp                (),
        .disp_v_active            (),
        .disp_v_fp                (),
        .disp_v_sync              (),
        .disp_v_bp                (),
        .disp_polarity            (),
        .disp_vrr_en              (),
        .disp_vfp_max             (),
        .disp_timing_commit_pulse (),
        .disp_dpi_ctrl_reg        (),
        .disp_i2c_recover_pulse   (),
        .disp_i2c_eddc_seg_reg    ()
        /* verilator lint_on PINCONNECTEMPTY */
    );

    nicodc_axi4_rd_to_avmm u_sys_rd (
        .clk               (dc_clk),
        .rst_n             (dc_rst_n),
        .s_axi_arvalid     (rd_arvalid),
        .s_axi_arready     (rd_arready),
        .s_axi_arid        (rd_arid),
        .s_axi_araddr      (rd_araddr),
        .s_axi_arlen       (rd_arlen),
        .s_axi_arsize      (rd_arsize),
        .s_axi_arburst     (rd_arburst),
        .s_axi_arqos       (rd_arqos),
        .s_axi_rvalid      (rd_rvalid),
        .s_axi_rready      (rd_rready),
        .s_axi_rid         (rd_rid),
        .s_axi_rdata       (rd_rdata),
        .s_axi_rlast       (rd_rlast),
        .s_axi_rresp       (rd_rresp),
        .avm_address       (sys_rd_address),
        .avm_read          (sys_rd_read),
        .avm_burstcount    (sys_rd_burstcount),
        .avm_waitrequest   (sys_rd_waitrequest),
        .avm_readdata      (sys_rd_readdata),
        .avm_readdatavalid (sys_rd_readdatavalid)
    );

    nicodc_axi4_wr_to_avmm u_sys_wr (
        .clk             (dc_clk),
        .rst_n           (dc_rst_n),
        .s_axi_awvalid   (wr_awvalid),
        .s_axi_awready   (wr_awready),
        .s_axi_awaddr    (wr_awaddr),
        .s_axi_awlen     (wr_awlen),
        .s_axi_awsize    (wr_awsize),
        .s_axi_awburst   (wr_awburst),
        .s_axi_wvalid    (wr_wvalid),
        .s_axi_wready    (wr_wready),
        .s_axi_wdata     (wr_wdata),
        .s_axi_wstrb     (wr_wstrb),
        .s_axi_wlast     (wr_wlast),
        .s_axi_bvalid    (wr_bvalid),
        .s_axi_bready    (wr_bready),
        .s_axi_bresp     (wr_bresp),
        .avm_address     (sys_wr_address),
        .avm_write       (sys_wr_write),
        .avm_burstcount  (sys_wr_burstcount),
        .avm_writedata   (sys_wr_writedata),
        .avm_byteenable  (sys_wr_byteenable),
        .avm_waitrequest (sys_wr_waitrequest)
    );

    logic sys_phy_pix_ready;

    nicodc_disp_bridge u_sys_disp (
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
        .pix_bpc10        (sys_pix_bpc10),
        .crtc_en          (sys_crtc_en_hint),
        .crtc_h_active    (sys_h_active_hint),
        .crtc_v_active    (sys_v_active_hint),
        .force_fallback   (sys_force_fallback),
        .fallback_mode    (sys_fallback_mode),
        .fallback_pat     (3'd0),
        .mode_override_en (sys_mode_override_en),
        .mode_override    (sys_mode_override),
        .pix_fifo_urgent  (pix_fifo_urgent),
        .underrun_pulse   (pix_fifo_underflow),
        .underrun_cnt     (sys_underrun_cnt),
        .fifo_fill_dc     (sys_fifo_fill_unused),
        .tx_clk           (tx_clk),
        .tx_rst_n         (tx_rst_n),
        .tx_pix_ready     (sys_phy_pix_ready),
        .out_r0           (sys_out_r0),
        .out_r1           (sys_out_r1),
        .out_r2           (sys_out_r2),
        .out_r3           (sys_out_r3),
        .out_g0           (sys_out_g0),
        .out_g1           (sys_out_g1),
        .out_g2           (sys_out_g2),
        .out_g3           (sys_out_g3),
        .out_b0           (sys_out_b0),
        .out_b1           (sys_out_b1),
        .out_b2           (sys_out_b2),
        .out_b3           (sys_out_b3),
        .out_de           (sys_out_de),
        .out_hsync        (sys_out_hsync),
        .out_vsync        (sys_out_vsync),
        .out_oversample   (sys_out_oversample),
        .tx_frame_cnt     (sys_tx_frame_cnt)
    );

    wire [1:0] sys_phy_os_mode = (sys_out_oversample == 3'd2) ? 2'd1 : 2'd0;

    nicodc_tmds_4pix_phy u_sys_phy (
        .tx_clk    (tx_clk),
        .tx_rst_n  (tx_rst_n),
        .os_mode   (sys_phy_os_mode),
        .pix_ready (sys_phy_pix_ready),
        .pix_de    ({4{sys_out_de}}),
        .pix_hs    ({4{sys_out_hsync}}),
        .pix_vs    ({4{sys_out_vsync}}),
        .pix_r     ({sys_out_r3, sys_out_r2, sys_out_r1, sys_out_r0}),
        .pix_g     ({sys_out_g3, sys_out_g2, sys_out_g1, sys_out_g0}),
        .pix_b     ({sys_out_b3, sys_out_b2, sys_out_b1, sys_out_b0}),
        .tx_data   (sys_tmds_tx_data)
    );

    logic unused_wrap;
    assign unused_wrap = &{
        1'b0, sys_fifo_fill_unused, phy_ctrl_u, phy_i2c_ctrl_u, phy_i2c_addr_u,
        phy_i2c_reg_u, phy_i2c_wdata_u, phy_recfg_ctrl_u, phy_recfg_wdata_u,
        phy_recfg_addr_u, phy_os_u, phy_i2c_st_u, phy_recfg_st_u
    };

endmodule
