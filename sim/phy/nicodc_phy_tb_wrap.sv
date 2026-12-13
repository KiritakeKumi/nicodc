// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_phy_tb_wrap.sv
// Simulation testbench wrapper exercising nicodc_tmds_4pix_phy, nicodc_timing_gen_4p,
// and nicodc_qsfp_hdmi_init together.

module nicodc_phy_tb_wrap (
    // TX clock domain
    input  wire         tx_clk,
    input  wire         tx_rst_n,
    input  wire         use_ext_pix,
    input  wire [1:0]   os_mode,
    input  wire [3:0]   ext_de,
    input  wire [3:0]   ext_hs,
    input  wire [3:0]   ext_vs,
    input  wire [31:0]  ext_r,
    input  wire [31:0]  ext_g,
    input  wire [31:0]  ext_b,
    input  wire [13:0]  h_active,
    input  wire [13:0]  h_fp,
    input  wire [13:0]  h_sync,
    input  wire [13:0]  h_bp,
    input  wire [13:0]  v_active,
    input  wire [13:0]  v_fp,
    input  wire [13:0]  v_sync,
    input  wire [13:0]  v_bp,
    input  wire         hs_pol,
    input  wire         vs_pol,
    input  wire [2:0]   pat_sel,
    output wire [3:0]   tg_de,
    output wire [3:0]   tg_hs,
    output wire [3:0]   tg_vs,
    output wire [31:0]  frame_cnt,
    output wire [159:0] tx_data,
    // System / I2C domain
    input  wire         sys_clk,
    input  wire         sys_rst_n,
    input  wire         auto_en,
    input  wire         reinit_pulse,
    input  wire         modprsl_n,
    input  wire         host_start,
    input  wire [1:0]   host_op,
    input  wire [6:0]   host_addr,
    input  wire [7:0]   host_reg,
    input  wire [2:0]   host_nrd,
    input  wire [1:0]   host_nwr,
    input  wire [15:0]  host_wdata,
    output wire         host_busy,
    output wire         host_timeout,
    output wire [3:0]   host_acks,
    output wire [31:0]  host_rdata,
    output wire [15:0]  host_done_cnt,
    output wire         hpd_debounced,
    output wire         ds250_ready,
    output wire         nb7_ready,
    output wire [3:0]   init_state,
    output wire [7:0]   init_err_cnt,
    output wire         scl_oe,
    output wire         sda_oe,
    input  wire         scl_in,
    input  wire         sda_in
);
    wire        pix_ready;
    wire [31:0] tg_r, tg_g, tg_b;

    nicodc_timing_gen_4p u_tg (
        .clk       (tx_clk),
        .rst_n     (tx_rst_n),
        .pix_ready (pix_ready),
        .h_active  (h_active),
        .h_fp      (h_fp),
        .h_sync    (h_sync),
        .h_bp      (h_bp),
        .v_active  (v_active),
        .v_fp      (v_fp),
        .v_sync    (v_sync),
        .v_bp      (v_bp),
        .hs_pol    (hs_pol),
        .vs_pol    (vs_pol),
        .pat_sel   (pat_sel),
        .pix_de    (tg_de),
        .pix_hs    (tg_hs),
        .pix_vs    (tg_vs),
        .pix_r     (tg_r),
        .pix_g     (tg_g),
        .pix_b     (tg_b),
        .frame_cnt (frame_cnt)
    );

    nicodc_tmds_4pix_phy u_phy (
        .tx_clk    (tx_clk),
        .tx_rst_n  (tx_rst_n),
        .os_mode   (os_mode),
        .pix_ready (pix_ready),
        .pix_de    (use_ext_pix ? ext_de : tg_de),
        .pix_hs    (use_ext_pix ? ext_hs : tg_hs),
        .pix_vs    (use_ext_pix ? ext_vs : tg_vs),
        .pix_r     (use_ext_pix ? ext_r  : tg_r),
        .pix_g     (use_ext_pix ? ext_g  : tg_g),
        .pix_b     (use_ext_pix ? ext_b  : tg_b),
        .tx_data   (tx_data)
    );

    nicodc_qsfp_hdmi_init #(
        .CLK_DIV        (4),
        .WDOG_MAX       (5000),
        .DEBOUNCE_TICKS (16),
        .RETRY_TICKS    (32)
    ) u_init (
        .clk           (sys_clk),
        .rst_n         (sys_rst_n),
        .auto_en       (auto_en),
        .reinit_pulse  (reinit_pulse),
        .modprsl_n     (modprsl_n),
        .host_start    (host_start),
        .host_op       (host_op),
        .host_addr     (host_addr),
        .host_reg      (host_reg),
        .host_nrd      (host_nrd),
        .host_nwr      (host_nwr),
        .host_wdata    (host_wdata),
        .host_busy     (host_busy),
        .host_timeout  (host_timeout),
        .host_acks     (host_acks),
        .host_rdata    (host_rdata),
        .host_done_cnt (host_done_cnt),
        .hpd_debounced (hpd_debounced),
        .ds250_ready   (ds250_ready),
        .nb7_ready     (nb7_ready),
        .init_state    (init_state),
        .init_err_cnt  (init_err_cnt),
        .scl_oe        (scl_oe),
        .sda_oe        (sda_oe),
        .scl_in        (scl_in),
        .sda_in        (sda_in)
    );
endmodule
