// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_core.sv
// Vendor-neutral / ICS55 55nm ASIC / FPGA top-level display controller core for nicodc.
// Integrates:
//   - nicodc_regfile (32-bit AXI4-Lite slave, KMS shadow regs, atomic commit, IRQ, PHY/DPI bridge)
//   - NUM_PLANES x nicodc_plane_fetch (Linear + t64k, NV12/P010 dual-plane) + nicodc_axi_rd_arb
//   - Optional nicodc_scaler (Plane 2 8x4 64-phase polyphase FIR scaler, HAS_SCALER)
//   - NUM_PLANES x nicodc_unpack + per-plane color pipeline (CSC -> [Degamma] -> CTM -> [Gamma])
//   - nicodc_compositor (zpos-sorted alpha blending) & nicodc_pattern_gen
//   - CRTC color pipeline (Degamma LUT -> 3x3 CTM -> Gamma LUT) -> nicodc_dither (4x4 Bayer)
//   - nicodc_crc32 (per-channel IEEE 802.3 CRC-32)
//   - Optional nicodc_wb_dma (64-bit AXI4 writeback DMA, HAS_WRITEBACK)
//   - Integrated clock gating (nicodc_prim_icg) + DFT scan/MBIST hooks + real external VBLANK sync
//
// Supports FULL (PROFILE_ID=0) and MPW_BASIC (PROFILE_ID=1) profiles while staying
// 100% backward-compatible with existing FPGA shells and testbenches.
// Bit-exact equivalent to nicodc::render_frame() in model/src/pipeline.cpp.

module nicodc_core #(
    parameter int         MAX_SCALER_DST_W = 2048,
    parameter bit         HAS_QSFP_PHY     = 1'b1,
    parameter int         NUM_PLANES       = 4,     // 4 (FULL) or 2 (MPW_BASIC)
    parameter bit         HAS_PLANE_LUT    = 1'b1,  // 1 (FULL) or 0 (MPW_BASIC)
    parameter bit         HAS_SCALER       = 1'b1,  // 1 (FULL) or 0 (MPW_BASIC)
    parameter bit         HAS_WRITEBACK    = 1'b1,
    parameter bit         HAS_DPI_OUT      = 1'b1,
    parameter bit         HAS_LOCAL_VRAM   = 1'b1,
    parameter bit         HAS_SYS_DIRECT   = 1'b1,
    parameter bit         HAS_T64K_LINEBUF = 1'b0,
    parameter int         PREFETCH_DEPTH   = 256,   // 256 (FPGA) or 512 (ASIC sys-direct)
    parameter logic [1:0] PROFILE_ID       = 2'd0   // 0=FULL, 1=MPW_BASIC
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- 32-bit AXI4-Lite Register Slave (PCIe BAR2 / SoC MMIO) ----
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

    // ---- 64-bit AXI4 Read Master (Plane Framebuffer Fetch, urgent QoS) ----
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

    // ---- 64-bit AXI4 Write Master (Writeback Connector DMA) ----
    output logic        m_axi_wr_awvalid,
    input  logic        m_axi_wr_awready,
    output logic [47:0] m_axi_wr_awaddr,
    output logic [7:0]  m_axi_wr_awlen,
    output logic [2:0]  m_axi_wr_awsize,
    output logic [1:0]  m_axi_wr_awburst,
    output logic        m_axi_wr_wvalid,
    input  logic        m_axi_wr_wready,
    output logic [63:0] m_axi_wr_wdata,
    output logic [7:0]  m_axi_wr_wstrb,
    output logic        m_axi_wr_wlast,
    input  logic        m_axi_wr_bvalid,
    output logic        m_axi_wr_bready,
    input  logic [1:0]  m_axi_wr_bresp,

    // ---- Interrupt ----
    output logic        irq,

    // ---- Post-Dither Pixel Output Stream (to async FIFO -> DPI / DVI TMDS PHY) ----
    output logic        pix_out_valid,
    input  logic        pix_out_ready,
    output logic [9:0]  pix_out_r,
    output logic [9:0]  pix_out_g,
    output logic [9:0]  pix_out_b,
    output logic        pix_out_sof,
    output logic        pix_out_eol,
    output logic        pix_out_eof,
    input  logic        pix_fifo_urgent,
    input  logic        pix_fifo_underflow,

    // ---- QSFP-HDMI PHY MMIO Conduit (to board shell) ----
    output logic [31:0] phy_ctrl_reg,
    input  logic [31:0] phy_status_in,
    output logic [2:0]  phy_oversample_factor,
    input  logic [31:0] phy_tx_clk_freq_hz,
    output logic [31:0] phy_i2c_ctrl_reg,
    output logic        phy_i2c_start_pulse,
    input  logic [31:0] phy_i2c_stat_in,
    output logic [31:0] phy_i2c_addr_reg,
    output logic [31:0] phy_i2c_reg_reg,
    output logic [31:0] phy_i2c_wdata_reg,
    input  logic [31:0] phy_i2c_rdata_in,
    output logic [31:0] phy_recfg_ctrl_reg,
    output logic        phy_recfg_start_pulse,
    input  logic [2:0]  phy_recfg_stat_in,
    output logic [15:0] phy_recfg_addr_reg,
    output logic [31:0] phy_recfg_wdata_reg,
    input  logic [31:0] phy_recfg_rdata_in,
    input  logic        hpd_change_pulse,
    input  logic        i2c_done_pulse,
    input  logic        recfg_done_pulse,

    // ---- ASIC / Real VBLANK / Programmable Timing / DFT Ports (safe defaults) ----
    input  logic        dft_scan_mode      = 1'b0,
    input  logic        dft_mbist_en       = 1'b0,
    input  logic        ext_vblank_en      = 1'b0,
    input  logic        ext_vblank_pulse   = 1'b0,
    input  logic        ext_in_vblank      = 1'b0,
    input  logic [15:0] ext_cur_line       = 16'd0,
    input  logic        ext_sg_dma_irq     = 1'b0,
    input  logic        ext_wdog_err_pulse = 1'b0,

    // ---- Exported Programmable Display Timing & Backend Control ----
    output logic        disp_crtc_en,
    output logic [1:0]  disp_out_bpc,
    output logic [15:0] disp_h_active,
    output logic [15:0] disp_h_fp,
    output logic [15:0] disp_h_sync,
    output logic [15:0] disp_h_bp,
    output logic [15:0] disp_v_active,
    output logic [15:0] disp_v_fp,
    output logic [15:0] disp_v_sync,
    output logic [15:0] disp_v_bp,
    output logic [2:0]  disp_polarity,
    output logic        disp_vrr_en,
    output logic [15:0] disp_vfp_max,
    output logic        disp_timing_commit_pulse,
    output logic [31:0] disp_dpi_ctrl_reg,
    output logic        disp_i2c_recover_pulse,
    output logic [31:0] disp_i2c_eddc_seg_reg
);
    localparam bit USE_P2_SCALER = HAS_SCALER && (NUM_PLANES > 2);
    localparam int PLANE_COL_LAT = HAS_PLANE_LUT ? 10 : 1; // FULL: CSC[2]+Deg[3]+CTM[2]+Gam[3]; MPW_BASIC: 1-cyc bypass reg
    localparam int SB_COMP_IDX   = PLANE_COL_LAT - 1;      // 9 (FULL) or 0 (MPW_BASIC)
    localparam int SB_CRTC_IDX   = SB_COMP_IDX + 9;        // +9 compositor
    localparam int SB_DITH_IDX   = SB_CRTC_IDX + 8;        // +8 CRTC color (Deg[3]+CTM[2]+Gam[3])
    localparam int SB_OUT_IDX    = SB_DITH_IDX + 1;        // +1 dither

    // =========================================================================
    // 1. AXI4-Lite Register File & Shadow Registers
    // =========================================================================
    logic        soft_rst_core, soft_rst_phy, soft_fifo_flush;
    logic        int_vblank_in, int_vblank_pulse, scanout_active;
    logic        reg_vblank_in, reg_vblank_pulse;
    logic [15:0] reg_cur_line;
    logic        wb_busy, wb_done_pulse, wb_err_pulse;
    logic [15:0] wb_lines_written;
    logic [31:0] crc_r, crc_g, crc_b;
    logic        crc_valid_unused;
    logic        commit_applied_pulse;
    logic [6:0]  clkgate_ctrl_reg;

    logic        act_crtc_en, act_crtc_wb_en;
    logic [1:0]  act_crtc_out_bpc;
    logic [15:0] act_h_active, act_h_fp, act_h_sync, act_h_bp;
    logic [15:0] act_v_active, act_v_fp, act_v_sync, act_v_bp;
    logic [2:0]  act_polarity;
    logic        act_vrr_en;
    logic [15:0] act_vfp_max;
    logic [9:0]  act_bg_r10, act_bg_g10, act_bg_b10;
    logic        act_crc_en, act_dither_en;
    logic [1:0]  act_dither_out_bpc;
    logic        act_pat_en;
    logic [2:0]  act_pat_mode;
    logic [15:0] act_pat_param;
    logic        act_crtc_degamma_en, act_crtc_ctm_en, act_crtc_gamma_en;
    logic signed [15:0] act_crtc_ctm [0:8];

    logic        act_wb_en, act_wb_oneshot;
    logic [3:0]  act_wb_format;
    logic [47:0] act_wb_addr;
    logic [15:0] act_wb_pitch;

    logic [3:0]  act_p_en, act_p_csc_en, act_p_degamma_en, act_p_ctm_en, act_p_gamma_en, act_p_scaler_en;
    logic [4:0]  act_p_fmt        [0:3];
    logic [1:0]  act_p_mod        [0:3];
    logic [15:0] act_p_src_w      [0:3];
    logic [15:0] act_p_src_h      [0:3];
    logic signed [15:0] act_p_dst_x [0:3];
    logic signed [15:0] act_p_dst_y [0:3];
    logic [15:0] act_p_dst_w      [0:3];
    logic [15:0] act_p_dst_h      [0:3];
    logic [3:0]  act_p_zpos       [0:3];
    logic [7:0]  act_p_alpha      [0:3];
    logic [1:0]  act_p_blend      [0:3];
    logic [47:0] act_p_fb0_addr   [0:3];
    logic [15:0] act_p_fb0_pitch  [0:3];
    logic [47:0] act_p_fb1_addr   [0:3];
    logic [15:0] act_p_fb1_pitch  [0:3];
    logic signed [15:0] act_p_csc_coeff  [0:3][0:8];
    logic signed [15:0] act_p_csc_offset [0:3][0:2];
    logic signed [15:0] act_p_ctm_coeff  [0:3][0:8];

    logic        act_sc_h_en, act_sc_v_en, act_sc_nearest;
    logic [7:0]  act_sc_init_phase_x, act_sc_init_phase_y;
    logic [19:0] act_sc_step_x, act_sc_step_y;

    logic        degamma_lut_wr_en, gamma_lut_wr_en;
    logic [3:0]  degamma_lut_wr_target, gamma_lut_wr_target;
    logic [1:0]  degamma_lut_wr_chan, gamma_lut_wr_chan;
    logic [7:0]  degamma_lut_wr_addr, gamma_lut_wr_addr;
    logic [11:0] degamma_lut_wr_data, gamma_lut_wr_data;

    logic        sc_coeff_wr_en, sc_coeff_wr_axis;
    logic [5:0]  sc_coeff_wr_phase;
    logic [2:0]  sc_coeff_wr_tap;
    logic [15:0] sc_coeff_wr_data;

    // Boundary AXI read / write bus error detection
    wire       rd_err_evt        = m_axi_rd_rvalid && m_axi_rd_rready && (m_axi_rd_rresp != 2'b00);
    wire [3:0] rd_err_plane_mask = rd_err_evt ? (4'd1 << m_axi_rd_rid) : 4'd0;
    wire       axi_wb_err_evt    = HAS_WRITEBACK ? (m_axi_wr_bvalid && m_axi_wr_bready && (m_axi_wr_bresp != 2'b00)) : 1'b0;

    nicodc_regfile #(
        .HAS_QSFP_PHY     (HAS_QSFP_PHY),
        .NUM_PLANES       (NUM_PLANES),
        .HAS_PLANE_LUT    (HAS_PLANE_LUT),
        .HAS_SCALER       (HAS_SCALER),
        .HAS_WRITEBACK    (HAS_WRITEBACK),
        .HAS_DPI_OUT      (HAS_DPI_OUT),
        .HAS_LOCAL_VRAM   (HAS_LOCAL_VRAM),
        .HAS_SYS_DIRECT   (HAS_SYS_DIRECT),
        .HAS_T64K_LINEBUF (HAS_T64K_LINEBUF),
        .PROFILE_ID       (PROFILE_ID)
    ) u_regfile (
        .clk                    (clk),
        .rst_n                  (rst_n),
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
        .irq                    (irq),
        .soft_rst_core          (soft_rst_core),
        .soft_rst_phy           (soft_rst_phy),
        .soft_fifo_flush        (soft_fifo_flush),
        .vblank_in              (reg_vblank_in),
        .vblank_pulse           (reg_vblank_pulse),
        .scanout_active         (scanout_active),
        .cur_line               (reg_cur_line),
        .underflow_pulse        (pix_fifo_underflow),
        .wb_busy                (wb_busy),
        .wb_done_pulse          (wb_done_pulse),
        .wb_err_pulse           (wb_err_pulse || axi_wb_err_evt),
        .wb_lines_written       (wb_lines_written),
        .crc_r_in               (crc_r),
        .crc_g_in               (crc_g),
        .crc_b_in               (crc_b),
        .hpd_change_pulse       (hpd_change_pulse),
        .i2c_done_pulse         (i2c_done_pulse),
        .recfg_done_pulse       (recfg_done_pulse),
        .rd_err_pulse           (rd_err_evt),
        .rd_err_plane_mask      (rd_err_plane_mask),
        .sg_dma_irq             (ext_sg_dma_irq),
        .wdog_err_pulse         (ext_wdog_err_pulse),
        .clkgate_ctrl_reg       (clkgate_ctrl_reg),
        .commit_applied_pulse   (commit_applied_pulse),
        .act_crtc_en            (act_crtc_en),
        .act_crtc_out_bpc       (act_crtc_out_bpc),
        .act_crtc_wb_en         (act_crtc_wb_en),
        .act_h_active           (act_h_active),
        .act_h_fp               (act_h_fp),
        .act_h_sync             (act_h_sync),
        .act_h_bp               (act_h_bp),
        .act_v_active           (act_v_active),
        .act_v_fp               (act_v_fp),
        .act_v_sync             (act_v_sync),
        .act_v_bp               (act_v_bp),
        .act_polarity           (act_polarity),
        .act_vrr_en             (act_vrr_en),
        .act_vfp_max            (act_vfp_max),
        .act_bg_r10             (act_bg_r10),
        .act_bg_g10             (act_bg_g10),
        .act_bg_b10             (act_bg_b10),
        .act_crc_en             (act_crc_en),
        .act_dither_en          (act_dither_en),
        .act_dither_out_bpc     (act_dither_out_bpc),
        .act_pat_en             (act_pat_en),
        .act_pat_mode           (act_pat_mode),
        .act_pat_param          (act_pat_param),
        .act_crtc_degamma_en    (act_crtc_degamma_en),
        .act_crtc_ctm_en        (act_crtc_ctm_en),
        .act_crtc_gamma_en      (act_crtc_gamma_en),
        .act_crtc_ctm           (act_crtc_ctm),
        .act_wb_en              (act_wb_en),
        .act_wb_oneshot         (act_wb_oneshot),
        .act_wb_format          (act_wb_format),
        .act_wb_addr            (act_wb_addr),
        .act_wb_pitch           (act_wb_pitch),
        .act_p_en               (act_p_en),
        .act_p_csc_en           (act_p_csc_en),
        .act_p_degamma_en       (act_p_degamma_en),
        .act_p_ctm_en           (act_p_ctm_en),
        .act_p_gamma_en         (act_p_gamma_en),
        .act_p_scaler_en        (act_p_scaler_en),
        .act_p_fmt              (act_p_fmt),
        .act_p_mod              (act_p_mod),
        .act_p_src_w            (act_p_src_w),
        .act_p_src_h            (act_p_src_h),
        .act_p_dst_x            (act_p_dst_x),
        .act_p_dst_y            (act_p_dst_y),
        .act_p_dst_w            (act_p_dst_w),
        .act_p_dst_h            (act_p_dst_h),
        .act_p_zpos             (act_p_zpos),
        .act_p_alpha            (act_p_alpha),
        .act_p_blend            (act_p_blend),
        .act_p_fb0_addr         (act_p_fb0_addr),
        .act_p_fb0_pitch        (act_p_fb0_pitch),
        .act_p_fb1_addr         (act_p_fb1_addr),
        .act_p_fb1_pitch        (act_p_fb1_pitch),
        .act_p_csc_coeff        (act_p_csc_coeff),
        .act_p_csc_offset       (act_p_csc_offset),
        .act_p_ctm_coeff        (act_p_ctm_coeff),
        .act_sc_h_en            (act_sc_h_en),
        .act_sc_v_en            (act_sc_v_en),
        .act_sc_nearest         (act_sc_nearest),
        .act_sc_init_phase_x    (act_sc_init_phase_x),
        .act_sc_init_phase_y    (act_sc_init_phase_y),
        .act_sc_step_x          (act_sc_step_x),
        .act_sc_step_y          (act_sc_step_y),
        .degamma_lut_wr_en      (degamma_lut_wr_en),
        .degamma_lut_wr_target  (degamma_lut_wr_target),
        .degamma_lut_wr_chan    (degamma_lut_wr_chan),
        .degamma_lut_wr_addr    (degamma_lut_wr_addr),
        .degamma_lut_wr_data    (degamma_lut_wr_data),
        .gamma_lut_wr_en        (gamma_lut_wr_en),
        .gamma_lut_wr_target    (gamma_lut_wr_target),
        .gamma_lut_wr_chan      (gamma_lut_wr_chan),
        .gamma_lut_wr_addr      (gamma_lut_wr_addr),
        .gamma_lut_wr_data      (gamma_lut_wr_data),
        .sc_coeff_wr_en         (sc_coeff_wr_en),
        .sc_coeff_wr_axis       (sc_coeff_wr_axis),
        .sc_coeff_wr_phase      (sc_coeff_wr_phase),
        .sc_coeff_wr_tap        (sc_coeff_wr_tap),
        .sc_coeff_wr_data       (sc_coeff_wr_data),
        .phy_ctrl_reg           (phy_ctrl_reg),
        .phy_status_in          (phy_status_in),
        .phy_oversample_factor  (phy_oversample_factor),
        .phy_tx_clk_freq_hz     (phy_tx_clk_freq_hz),
        .phy_i2c_ctrl_reg       (phy_i2c_ctrl_reg),
        .phy_i2c_start_pulse    (phy_i2c_start_pulse),
        .phy_i2c_stat_in        (phy_i2c_stat_in),
        .phy_i2c_addr_reg       (phy_i2c_addr_reg),
        .phy_i2c_reg_reg        (phy_i2c_reg_reg),
        .phy_i2c_wdata_reg      (phy_i2c_wdata_reg),
        .phy_i2c_rdata_in       (phy_i2c_rdata_in),
        .phy_recfg_ctrl_reg     (phy_recfg_ctrl_reg),
        .phy_recfg_start_pulse  (phy_recfg_start_pulse),
        .phy_recfg_stat_in      (phy_recfg_stat_in),
        .phy_recfg_addr_reg     (phy_recfg_addr_reg),
        .phy_recfg_wdata_reg    (phy_recfg_wdata_reg),
        .phy_recfg_rdata_in     (phy_recfg_rdata_in),
        .disp_dpi_ctrl_reg      (disp_dpi_ctrl_reg),
        .disp_i2c_recover_pulse (disp_i2c_recover_pulse),
        .disp_i2c_eddc_seg_reg  (disp_i2c_eddc_seg_reg)
    );

    // Exported programmable timing and commit pulse to display backend
    assign disp_crtc_en             = act_crtc_en;
    assign disp_out_bpc             = act_crtc_out_bpc;
    assign disp_h_active            = act_h_active;
    assign disp_h_fp                = act_h_fp;
    assign disp_h_sync              = act_h_sync;
    assign disp_h_bp                = act_h_bp;
    assign disp_v_active            = act_v_active;
    assign disp_v_fp                = act_v_fp;
    assign disp_v_sync              = act_v_sync;
    assign disp_v_bp                = act_v_bp;
    assign disp_polarity            = act_polarity;
    assign disp_vrr_en              = act_vrr_en;
    assign disp_vfp_max             = act_vfp_max;
    assign disp_timing_commit_pulse = commit_applied_pulse;

    // Registered reset for clean reset tree with DFT scan bypass
    logic pipe_rst_n_r;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) pipe_rst_n_r <= 1'b0;
        else        pipe_rst_n_r <= ~soft_rst_core;
    end
    wire pipe_rst_n = dft_scan_mode ? rst_n : pipe_rst_n_r;

    // =========================================================================
    // 2. Frame / Scanline Control FSM
    // =========================================================================
    typedef enum logic [2:0] {
        ST_IDLE       = 3'd0,
        ST_LINE_PREP  = 3'd1,
        ST_LINE_SKIP  = 3'd2,
        ST_SCAN       = 3'd3,
        ST_LINE_DRAIN = 3'd4,
        ST_PIPE_FLUSH = 3'd5,
        ST_WB_WAIT    = 3'd6,
        ST_VBLANK     = 3'd7
    } ctrl_state_t;

    ctrl_state_t st;
    logic [15:0] cx, cy;
    logic        wb_frame_en;
    logic        frame_start_pulse;
    logic        eof_seen_at_out;
    logic        ext_vb_seen;
    logic [1:0]  dither_bpc_eff;

    // Effective output BPC (matches model: DITHER_CTRL.OUT_BPC if nonzero or CRTC0_CTRL.OUT_BPC)
    assign dither_bpc_eff = (act_dither_out_bpc != 2'd0) ? act_dither_out_bpc : act_crtc_out_bpc;

    assign int_vblank_in  = (st == ST_IDLE) || (st == ST_VBLANK);
    assign scanout_active = (st != ST_IDLE) && (st != ST_VBLANK);

    // Select between internal frame-end vblank and physical display-domain synced vblank
    assign reg_vblank_in    = ext_vblank_en ? ext_in_vblank    : int_vblank_in;
    assign reg_vblank_pulse = ext_vblank_en ? ext_vblank_pulse : int_vblank_pulse;
    assign reg_cur_line     = ext_vblank_en ? ext_cur_line     : cy;

    // Plane geometry validity & scanline visibility
    logic [3:0] p_geom_ok;
    logic [3:0] p_y_vis;
    logic [3:0] p_x_vis;
    logic signed [16:0] cy_s, cx_s;
    assign cy_s = $signed({1'b0, cy});
    assign cx_s = $signed({1'b0, cx});

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            logic signed [16:0] dx_s, dy_s, dw_s, dh_s;
            dx_s = $signed({act_p_dst_x[p][15], act_p_dst_x[p]});
            dy_s = $signed({act_p_dst_y[p][15], act_p_dst_y[p]});
            dw_s = $signed({1'b0, act_p_dst_w[p]});
            dh_s = $signed({1'b0, act_p_dst_h[p]});
            p_geom_ok[p] = (p < NUM_PLANES) && !act_pat_en && act_p_en[p] &&
                           (act_p_src_w[p] != 16'd0) && (act_p_src_h[p] != 16'd0) &&
                           (act_p_dst_w[p] != 16'd0) && (act_p_dst_h[p] != 16'd0) &&
                           (dx_s < $signed({1'b0, act_h_active})) &&
                           ((dx_s + dw_s) > 17'sd0);
            p_y_vis[p]   = p_geom_ok[p] && (cy_s >= dy_s) && (cy_s < (dy_s + dh_s));
            p_x_vis[p]   = p_y_vis[p]   && (cx_s >= dx_s) && (cx_s < (dx_s + dw_s));
        end
    end

    // =========================================================================
    // 3. NUM_PLANES x Plane Fetch DMA + AXI4 Read Arbiter + Unpack + Optional Plane 2 Scaler
    // =========================================================================
    logic [3:0]        pf_arvalid, pf_arready, pf_rvalid, pf_rready, pf_rlast;
    logic [3:0][47:0]  pf_araddr;
    logic [3:0][7:0]   pf_arlen;
    logic [3:0][2:0]   pf_arsize;
    logic [3:0][1:0]   pf_arburst;
    logic [3:0][3:0]   pf_arqos;
    logic [3:0][63:0]  pf_rdata;
    logic [3:0][1:0]   pf_rresp;

    logic [3:0]        pf_line_start;
    logic [13:0]       pf_src_y [0:3];
    logic [3:0]        pf_out_valid, pf_out_ready, pf_out_eol, pf_line_done;
    logic [31:0]       pf_out_raw0 [0:3];
    logic [31:0]       pf_out_raw1 [0:3];

    // Unpacked pixels from each plane_fetch
    logic [11:0]       pf_unp_r [0:3];
    logic [11:0]       pf_unp_g [0:3];
    logic [11:0]       pf_unp_b [0:3];
    logic [7:0]        pf_unp_a [0:3];

    // Plane 2 scaler signals
    logic        sc_req_line_valid, sc_req_line_ready;
    logic [13:0] sc_req_src_y;
    logic        sc_in_ready;
    logic        sc_dst_line_start;
    logic [13:0] sc_dst_y;
    logic        sc_out_valid, sc_out_ready, sc_out_eol;
    logic [11:0] sc_out_r, sc_out_g, sc_out_b;
    logic [7:0]  sc_out_a;
    logic        pf2_busy;

    always_ff @(posedge clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            pf2_busy <= 1'b0;
        end else if (frame_start_pulse) begin
            pf2_busy <= 1'b0;
        end else if (sc_req_line_valid && sc_req_line_ready) begin
            pf2_busy <= 1'b1;
        end else if (pf_line_done[2]) begin
            pf2_busy <= 1'b0;
        end
    end
    assign sc_req_line_ready = !pf2_busy;

    genvar gp;
    generate
        for (gp = 0; gp < 4; gp++) begin : gen_planes
            if (gp < NUM_PLANES) begin : g_active_fetch
                nicodc_plane_fetch #(
                    .PREFETCH_DEPTH   (PREFETCH_DEPTH),
                    .HAS_T64K_LINEBUF (HAS_T64K_LINEBUF)
                ) u_fetch (
                    .clk          (clk),
                    .rst_n        (pipe_rst_n),
                    .dft_mbist_en (dft_mbist_en),
                    .line_start   (pf_line_start[gp]),
                    .src_y        (pf_src_y[gp]),
                    .src_w        (act_p_src_w[gp][13:0]),
                    .src_h        (act_p_src_h[gp][13:0]),
                    .fmt          (act_p_fmt[gp]),
                    .modifier     (act_p_mod[gp]),
                    .fb0_addr     (act_p_fb0_addr[gp]),
                    .fb0_pitch    (act_p_fb0_pitch[gp]),
                    .fb1_addr     (act_p_fb1_addr[gp]),
                    .fb1_pitch    (act_p_fb1_pitch[gp]),
                    .urgent       (pix_fifo_urgent),
                    .out_valid    (pf_out_valid[gp]),
                    .out_ready    (pf_out_ready[gp]),
                    .out_raw0     (pf_out_raw0[gp]),
                    .out_raw1     (pf_out_raw1[gp]),
                    .out_eol      (pf_out_eol[gp]),
                    .line_done    (pf_line_done[gp]),
                    .arvalid      (pf_arvalid[gp]),
                    .arready      (pf_arready[gp]),
                    .araddr       (pf_araddr[gp]),
                    .arlen        (pf_arlen[gp]),
                    .arsize       (pf_arsize[gp]),
                    .arburst      (pf_arburst[gp]),
                    .arqos        (pf_arqos[gp]),
                    .rvalid       (pf_rvalid[gp]),
                    .rready       (pf_rready[gp]),
                    .rdata        (pf_rdata[gp]),
                    .rlast        (pf_rlast[gp]),
                    .rresp        (pf_rresp[gp])
                );

                nicodc_unpack u_unpack (
                    .fmt   (act_p_fmt[gp]),
                    .raw0  (pf_out_raw0[gp]),
                    .raw1  (pf_out_raw1[gp]),
                    .out_r (pf_unp_r[gp]),
                    .out_g (pf_unp_g[gp]),
                    .out_b (pf_unp_b[gp]),
                    .out_a (pf_unp_a[gp])
                );
            end else begin : g_tieoff_fetch
                assign pf_out_valid[gp] = 1'b0;
                assign pf_out_raw0[gp]  = 32'd0;
                assign pf_out_raw1[gp]  = 32'd0;
                assign pf_out_eol[gp]   = 1'b0;
                assign pf_line_done[gp] = 1'b0;
                assign pf_arvalid[gp]   = 1'b0;
                assign pf_araddr[gp]    = 48'd0;
                assign pf_arlen[gp]     = 8'd0;
                assign pf_arsize[gp]    = 3'd0;
                assign pf_arburst[gp]   = 2'd0;
                assign pf_arqos[gp]     = 4'd0;
                assign pf_rready[gp]    = 1'b0;
                assign pf_unp_r[gp]     = 12'd0;
                assign pf_unp_g[gp]     = 12'd0;
                assign pf_unp_b[gp]     = 12'd0;
                assign pf_unp_a[gp]     = 8'd0;
            end
        end
    endgenerate

    nicodc_axi_rd_arb #(
        .N               (4),
        .MAX_OUTSTANDING (8)
    ) u_rd_arb (
        .clk       (clk),
        .rst_n     (pipe_rst_n),
        .s_arvalid (pf_arvalid),
        .s_arready (pf_arready),
        .s_araddr  (pf_araddr),
        .s_arlen   (pf_arlen),
        .s_arsize  (pf_arsize),
        .s_arburst (pf_arburst),
        .s_arqos   (pf_arqos),
        .s_rvalid  (pf_rvalid),
        .s_rready  (pf_rready),
        .s_rdata   (pf_rdata),
        .s_rlast   (pf_rlast),
        .s_rresp   (pf_rresp),
        .m_arvalid (m_axi_rd_arvalid),
        .m_arready (m_axi_rd_arready),
        .m_arid    (m_axi_rd_arid),
        .m_araddr  (m_axi_rd_araddr),
        .m_arlen   (m_axi_rd_arlen),
        .m_arsize  (m_axi_rd_arsize),
        .m_arburst (m_axi_rd_arburst),
        .m_arqos   (m_axi_rd_arqos),
        .m_rvalid  (m_axi_rd_rvalid),
        .m_rready  (m_axi_rd_rready),
        .m_rid     (m_axi_rd_rid),
        .m_rdata   (m_axi_rd_rdata),
        .m_rlast   (m_axi_rd_rlast),
        .m_rresp   (m_axi_rd_rresp)
    );

    generate
        if (USE_P2_SCALER) begin : gen_scaler
            logic clk_scaler;
            wire  scaler_need_clk = (act_crtc_en && act_p_en[2] && !act_pat_en) ||
                                    sc_coeff_wr_en || frame_start_pulse || !pipe_rst_n;
            wire  scaler_icg_en   = !(clkgate_ctrl_reg[0] && clkgate_ctrl_reg[5]) || scaler_need_clk;

            nicodc_prim_icg u_icg_scaler (
                .clk_in  (clk),
                .en      (scaler_icg_en),
                .test_en (dft_scan_mode),
                .clk_out (clk_scaler)
            );

            nicodc_scaler #(
                .MAX_DST_W (MAX_SCALER_DST_W)
            ) u_scaler (
                .clk            (clk_scaler),
                .rst_n          (pipe_rst_n),
                .coeff_wr_en    (sc_coeff_wr_en),
                .coeff_axis     (sc_coeff_wr_axis),
                .coeff_phase    (sc_coeff_wr_phase),
                .coeff_tap      (sc_coeff_wr_tap),
                .coeff_data     (sc_coeff_wr_data),
                .frame_start    (frame_start_pulse),
                .scaler_en      (act_p_scaler_en[2]),
                .h_en           (act_sc_h_en),
                .v_en           (act_sc_v_en),
                .nearest        (act_sc_nearest),
                .src_w          (act_p_src_w[2][13:0]),
                .src_h          (act_p_src_h[2][13:0]),
                .dst_w          (act_p_dst_w[2][13:0]),
                .dst_h          (act_p_dst_h[2][13:0]),
                .step_x         (act_sc_step_x),
                .step_y         (act_sc_step_y),
                .init_phase_x   (act_sc_init_phase_x),
                .init_phase_y   (act_sc_init_phase_y),
                .req_line_valid (sc_req_line_valid),
                .req_line_ready (sc_req_line_ready),
                .req_src_y      (sc_req_src_y),
                .in_valid       (pf_out_valid[2]),
                .in_ready       (sc_in_ready),
                .in_r           (pf_unp_r[2]),
                .in_g           (pf_unp_g[2]),
                .in_b           (pf_unp_b[2]),
                .in_a           (pf_unp_a[2]),
                .in_eol         (pf_out_eol[2]),
                .dst_line_start (sc_dst_line_start),
                .dst_y          (sc_dst_y),
                .out_valid      (sc_out_valid),
                .out_ready      (sc_out_ready),
                .out_r          (sc_out_r),
                .out_g          (sc_out_g),
                .out_b          (sc_out_b),
                .out_a          (sc_out_a),
                .out_eol        (sc_out_eol),
                .dft_mbist_en   (dft_mbist_en)
            );
        end else begin : gen_no_scaler
            assign sc_req_line_valid = 1'b0;
            assign sc_req_src_y      = 14'd0;
            assign sc_in_ready       = 1'b0;
            assign sc_out_valid      = 1'b0;
            assign sc_out_r          = 12'd0;
            assign sc_out_g          = 12'd0;
            assign sc_out_b          = 12'd0;
            assign sc_out_a          = 8'd0;
            assign sc_out_eol        = 1'b0;
        end
    endgenerate

    // Unified per-plane pixel stream after unpack / scaler
    logic [3:0]  ps_valid;
    logic [3:0]  ps_eol;
    logic [11:0] ps_r [0:3];
    logic [11:0] ps_g [0:3];
    logic [11:0] ps_b [0:3];
    logic [7:0]  ps_a [0:3];

    // Hold last pixel of non-scaled plane when dst_w > src_w (clamp_to_edge)
    logic [3:0]  p_eol_seen;
    logic [11:0] p_last_r [0:3];
    logic [11:0] p_last_g [0:3];
    logic [11:0] p_last_b [0:3];
    logic [7:0]  p_last_a [0:3];
    logic [15:0] p_skip_rem [0:3];

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            if ((p == 2) && USE_P2_SCALER) begin
                ps_valid[p] = p_eol_seen[p] ? 1'b1 : sc_out_valid;
                ps_eol[p]   = sc_out_eol;
                ps_r[p]     = p_eol_seen[p] ? p_last_r[p] : sc_out_r;
                ps_g[p]     = p_eol_seen[p] ? p_last_g[p] : sc_out_g;
                ps_b[p]     = p_eol_seen[p] ? p_last_b[p] : sc_out_b;
                ps_a[p]     = p_eol_seen[p] ? p_last_a[p] : sc_out_a;
            end else begin
                ps_valid[p] = p_eol_seen[p] ? 1'b1 : pf_out_valid[p];
                ps_eol[p]   = pf_out_eol[p];
                ps_r[p]     = p_eol_seen[p] ? p_last_r[p] : pf_unp_r[p];
                ps_g[p]     = p_eol_seen[p] ? p_last_g[p] : pf_unp_g[p];
                ps_b[p]     = p_eol_seen[p] ? p_last_b[p] : pf_unp_b[p];
                ps_a[p]     = p_eol_seen[p] ? p_last_a[p] : pf_unp_a[p];
            end
        end
    end

    // Downstream global pipeline clock-enable (backpressure from WB DMA & external pixel sink)
    logic        out_vld, out_sof, out_eol, out_eof;
    logic [9:0]  out_r, out_g, out_b;
    logic        wb_in_ready;
    logic        pipe_ce;

    assign pipe_ce = (!out_vld) || ((!wb_frame_en || wb_in_ready) && pix_out_ready);

    // Check if all planes covering (cx, cy) have valid pixel data
    logic all_cov_valid;
    always_comb begin
        all_cov_valid = 1'b1;
        for (int p = 0; p < 4; p++) begin
            if (p_x_vis[p] && !ps_valid[p])
                all_cov_valid = 1'b0;
        end
    end

    wire scan_fire = (st == ST_SCAN) && pipe_ce && all_cov_valid;

    // Ready signals to plane_fetch and scaler
    logic [3:0] p_consume;
    always_comb begin
        p_consume = 4'd0;
        for (int p = 0; p < 4; p++) begin
            if (st == ST_LINE_SKIP) begin
                p_consume[p] = p_y_vis[p] && !p_eol_seen[p] && (p_skip_rem[p] != 16'd0);
            end else if (st == ST_SCAN) begin
                p_consume[p] = scan_fire && p_x_vis[p] && !p_eol_seen[p];
            end else if (st == ST_LINE_DRAIN) begin
                p_consume[p] = p_y_vis[p] && !p_eol_seen[p];
            end
        end
        pf_out_ready[0] = p_consume[0];
        pf_out_ready[1] = p_consume[1];
        pf_out_ready[2] = USE_P2_SCALER ? sc_in_ready : p_consume[2];
        pf_out_ready[3] = p_consume[3];
        sc_out_ready    = USE_P2_SCALER ? p_consume[2] : 1'b0;
    end

    // Plane fetch / scaler line_start control
    always_comb begin
        logic [15:0] rel_y;
        rel_y = 16'd0;
        pf_line_start = 4'd0;
        for (int p = 0; p < 4; p++) pf_src_y[p] = 14'd0;
        sc_dst_line_start = 1'b0;
        sc_dst_y          = 14'd0;

        if (USE_P2_SCALER) begin
            pf_line_start[2] = sc_req_line_valid && sc_req_line_ready;
            pf_src_y[2]      = sc_req_src_y;
        end

        if ((st == ST_LINE_PREP) && !frame_start_pulse) begin
            for (int p = 0; p < 4; p++) begin
                rel_y = cy - act_p_dst_y[p];
                if (p_y_vis[p]) begin
                    if ((p == 2) && USE_P2_SCALER) begin
                        sc_dst_line_start = 1'b1;
                        sc_dst_y          = rel_y[13:0];
                    end else begin
                        pf_line_start[p] = 1'b1;
                        pf_src_y[p]      = (rel_y < act_p_src_h[p]) ? rel_y[13:0]
                                                                    : (act_p_src_h[p][13:0] - 14'd1);
                    end
                end
            end
        end
    end

    // Check skip/drain completion across all active planes
    logic skip_all_done, drain_all_done;
    always_comb begin
        skip_all_done  = 1'b1;
        drain_all_done = 1'b1;
        for (int p = 0; p < 4; p++) begin
            if (p_y_vis[p] && !p_eol_seen[p] && (p_skip_rem[p] != 16'd0))
                skip_all_done = 1'b0;
            if (p_y_vis[p] && !p_eol_seen[p])
                drain_all_done = 1'b0;
        end
    end

    // Main FSM state transitions
    always_ff @(posedge clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            st                <= ST_IDLE;
            cx                <= 16'd0;
            cy                <= 16'd0;
            wb_frame_en       <= 1'b0;
            frame_start_pulse <= 1'b0;
            int_vblank_pulse  <= 1'b0;
            eof_seen_at_out   <= 1'b0;
            ext_vb_seen       <= 1'b0;
            p_eol_seen        <= 4'd0;
            for (int p = 0; p < 4; p++) begin
                p_skip_rem[p] <= 16'd0;
                p_last_r[p]   <= 12'd0;
                p_last_g[p]   <= 12'd0;
                p_last_b[p]   <= 12'd0;
                p_last_a[p]   <= 8'd255;
            end
        end else begin
            frame_start_pulse <= 1'b0;
            int_vblank_pulse  <= 1'b0;

            if (ext_vblank_pulse)
                ext_vb_seen <= 1'b1;

            // Track end-of-frame pixel exiting pipeline
            if (out_vld && out_eof && pipe_ce)
                eof_seen_at_out <= 1'b1;

            // Track per-plane pixel consumption, skip countdown, and EOL latch
            for (int p = 0; p < 4; p++) begin
                logic raw_vld;
                raw_vld = ((p == 2) && USE_P2_SCALER) ? sc_out_valid : pf_out_valid[p];
                if (p_consume[p] && raw_vld) begin
                    if (st == ST_LINE_SKIP && (p_skip_rem[p] != 16'd0))
                        p_skip_rem[p] <= p_skip_rem[p] - 16'd1;
                    if (ps_eol[p]) begin
                        p_eol_seen[p] <= 1'b1;
                        p_last_r[p]   <= ((p == 2) && USE_P2_SCALER) ? sc_out_r : pf_unp_r[p];
                        p_last_g[p]   <= ((p == 2) && USE_P2_SCALER) ? sc_out_g : pf_unp_g[p];
                        p_last_b[p]   <= ((p == 2) && USE_P2_SCALER) ? sc_out_b : pf_unp_b[p];
                        p_last_a[p]   <= ((p == 2) && USE_P2_SCALER) ? sc_out_a : pf_unp_a[p];
                    end
                end
            end

            case (st)
                ST_IDLE: begin
                    cy <= 16'd0;
                    cx <= 16'd0;
                    if (act_crtc_en && (act_h_active != 16'd0) && (act_v_active != 16'd0)) begin
                        wb_frame_en       <= HAS_WRITEBACK && act_crtc_wb_en && act_wb_en;
                        frame_start_pulse <= 1'b1;
                        eof_seen_at_out   <= 1'b0;
                        ext_vb_seen       <= 1'b0;
                        st                <= ST_LINE_PREP;
                    end
                end

                ST_LINE_PREP: begin
                    cx         <= 16'd0;
                    p_eol_seen <= 4'd0;
                    if (!frame_start_pulse) begin
                        for (int p = 0; p < 4; p++) begin
                            if (p_y_vis[p] && (act_p_dst_x[p] < 16'sd0))
                                p_skip_rem[p] <= 16'd0 - act_p_dst_x[p];
                            else
                                p_skip_rem[p] <= 16'd0;
                        end
                        st <= ST_LINE_SKIP;
                    end
                end

                ST_LINE_SKIP: begin
                    if (skip_all_done)
                        st <= ST_SCAN;
                end

                ST_SCAN: begin
                    if (scan_fire) begin
                        if (cx + 16'd1 >= act_h_active) begin
                            st <= ST_LINE_DRAIN;
                        end else begin
                            cx <= cx + 16'd1;
                        end
                    end
                end

                ST_LINE_DRAIN: begin
                    if (drain_all_done) begin
                        if (cy + 16'd1 >= act_v_active) begin
                            st <= ST_PIPE_FLUSH;
                        end else begin
                            cy <= cy + 16'd1;
                            st <= ST_LINE_PREP;
                        end
                    end
                end

                ST_PIPE_FLUSH: begin
                    if (eof_seen_at_out) begin
                        if (wb_frame_en)
                            st <= ST_WB_WAIT;
                        else begin
                            int_vblank_pulse <= 1'b1;
                            st               <= ST_VBLANK;
                        end
                    end
                end

                ST_WB_WAIT: begin
                    if (!wb_busy) begin
                        int_vblank_pulse <= 1'b1;
                        st               <= ST_VBLANK;
                    end
                end

                ST_VBLANK: begin
                    if (!ext_vblank_en || ext_vb_seen || !act_crtc_en) begin
                        wb_frame_en <= 1'b0;
                        st          <= ST_IDLE;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 4. Per-Plane Color Pipeline (10 cyc if HAS_PLANE_LUT=1, 1 cyc bypass reg if HAS_PLANE_LUT=0)
    //    Clock-gated per plane via nicodc_prim_icg (CLKGATE_CTRL).
    // =========================================================================
    logic [11:0] p_col_r [0:3];
    logic [11:0] p_col_g [0:3];
    logic [11:0] p_col_b [0:3];
    logic [7:0]  p_col_a [0:3];
    logic [3:0]  p_col_vld_unused;

    generate
        for (gp = 0; gp < 4; gp++) begin : gen_plane_color
            if (gp < NUM_PLANES) begin : g_active_color
                logic        clk_pcol;

                wire pcol_lut_wr   = HAS_PLANE_LUT && (
                                         (degamma_lut_wr_en && (degamma_lut_wr_target == gp[3:0])) ||
                                         (gamma_lut_wr_en   && (gamma_lut_wr_target   == gp[3:0]))
                                     );
                wire pcol_need_clk = (act_crtc_en && act_p_en[gp] && !act_pat_en) ||
                                     pcol_lut_wr || !pipe_rst_n;
                wire pcol_icg_en   = !(clkgate_ctrl_reg[0] && clkgate_ctrl_reg[1 + gp]) || pcol_need_clk;

                nicodc_prim_icg u_icg_pcol (
                    .clk_in  (clk),
                    .en      (pcol_icg_en),
                    .test_en (dft_scan_mode),
                    .clk_out (clk_pcol)
                );

                if (HAS_PLANE_LUT) begin : g_full_plane_color
                    logic        csc_v, deg_v, ctm_v;
                    logic [11:0] csc_r, csc_g, csc_b;
                    logic [7:0]  csc_a;
                    logic [11:0] deg_r, deg_g, deg_b;
                    logic [7:0]  deg_a;
                    logic [11:0] ctm_r, ctm_g, ctm_b;
                    logic [7:0]  ctm_a;

                    nicodc_csc u_csc (
                        .clk       (clk_pcol),
                        .rst_n     (pipe_rst_n),
                        .ce        (pipe_ce),
                        .en        (act_p_csc_en[gp]),
                        .in_valid  (scan_fire),
                        .in_r      (ps_r[gp]),
                        .in_g      (ps_g[gp]),
                        .in_b      (ps_b[gp]),
                        .in_a      (ps_a[gp]),
                        .coeff     (act_p_csc_coeff[gp]),
                        .offset    (act_p_csc_offset[gp]),
                        .out_valid (csc_v),
                        .out_r     (csc_r),
                        .out_g     (csc_g),
                        .out_b     (csc_b),
                        .out_a     (csc_a)
                    );

                    nicodc_lut1d u_degamma (
                        .clk          (clk_pcol),
                        .rst_n        (pipe_rst_n),
                        .ce           (pipe_ce),
                        .en           (act_p_degamma_en[gp]),
                        .wr_en        (degamma_lut_wr_en && (degamma_lut_wr_target == gp[3:0])),
                        .wr_chan      (degamma_lut_wr_chan),
                        .wr_addr      (degamma_lut_wr_addr),
                        .wr_data      (degamma_lut_wr_data),
                        .in_valid     (csc_v),
                        .in_r         (csc_r),
                        .in_g         (csc_g),
                        .in_b         (csc_b),
                        .in_a         (csc_a),
                        .out_valid    (deg_v),
                        .out_r        (deg_r),
                        .out_g        (deg_g),
                        .out_b        (deg_b),
                        .out_a        (deg_a),
                        .dft_mbist_en (dft_mbist_en)
                    );

                    nicodc_ctm3x3 u_ctm (
                        .clk       (clk_pcol),
                        .rst_n     (pipe_rst_n),
                        .ce        (pipe_ce),
                        .en        (act_p_ctm_en[gp]),
                        .in_valid  (deg_v),
                        .in_r      (deg_r),
                        .in_g      (deg_g),
                        .in_b      (deg_b),
                        .in_a      (deg_a),
                        .coeff     (act_p_ctm_coeff[gp]),
                        .out_valid (ctm_v),
                        .out_r     (ctm_r),
                        .out_g     (ctm_g),
                        .out_b     (ctm_b),
                        .out_a     (ctm_a)
                    );

                    nicodc_lut1d u_gamma (
                        .clk          (clk_pcol),
                        .rst_n        (pipe_rst_n),
                        .ce           (pipe_ce),
                        .en           (act_p_gamma_en[gp]),
                        .wr_en        (gamma_lut_wr_en && (gamma_lut_wr_target == gp[3:0])),
                        .wr_chan      (gamma_lut_wr_chan),
                        .wr_addr      (gamma_lut_wr_addr),
                        .wr_data      (gamma_lut_wr_data),
                        .in_valid     (ctm_v),
                        .in_r         (ctm_r),
                        .in_g         (ctm_g),
                        .in_b         (ctm_b),
                        .in_a         (ctm_a),
                        .out_valid    (p_col_vld_unused[gp]),
                        .out_r        (p_col_r[gp]),
                        .out_g        (p_col_g[gp]),
                        .out_b        (p_col_b[gp]),
                        .out_a        (p_col_a[gp]),
                        .dft_mbist_en (dft_mbist_en)
                    );
                end else begin : g_mpw_plane_bypass
                    // Compact MPW_BASIC mode: 1-cycle register bypass (CRTC color pipeline remains full)
                    logic        byp_v;
                    logic [11:0] byp_r, byp_g, byp_b;
                    logic [7:0]  byp_a;
                    always_ff @(posedge clk_pcol or negedge pipe_rst_n) begin
                        if (!pipe_rst_n) begin
                            byp_v <= 1'b0;
                            byp_r <= 12'd0;
                            byp_g <= 12'd0;
                            byp_b <= 12'd0;
                            byp_a <= 8'd0;
                        end else if (pipe_ce) begin
                            byp_v <= scan_fire;
                            byp_r <= ps_r[gp];
                            byp_g <= ps_g[gp];
                            byp_b <= ps_b[gp];
                            byp_a <= ps_a[gp];
                        end
                    end
                    assign p_col_vld_unused[gp] = byp_v;
                    assign p_col_r[gp]          = byp_r;
                    assign p_col_g[gp]          = byp_g;
                    assign p_col_b[gp]          = byp_b;
                    assign p_col_a[gp]          = byp_a;
                end
            end else begin : g_tieoff_color
                assign p_col_vld_unused[gp] = 1'b0;
                assign p_col_r[gp]          = 12'd0;
                assign p_col_g[gp]          = 12'd0;
                assign p_col_b[gp]          = 12'd0;
                assign p_col_a[gp]          = 8'd0;
            end
        end
    endgenerate

    // =========================================================================
    // 5. Sideband Delay Pipeline (SB_OUT_IDX+1 stages matching pixel datapath)
    //    Stage 0..SB_COMP_IDX            : per-plane color -> feeds compositor & pattern_gen
    //    Stage SB_COMP_IDX+1..SB_CRTC_IDX: compositor (9 cyc) -> feeds CRTC degamma
    //    Stage SB_CRTC_IDX+1..SB_DITH_IDX: CRTC color (8 cyc) -> feeds dither (x[1:0], y[1:0])
    //    Stage SB_OUT_IDX                : dither (1 cyc) -> aligns with out_r/g/b
    // =========================================================================
    logic        sb_vld [0:SB_OUT_IDX];
    logic        sb_sof [0:SB_OUT_IDX];
    logic        sb_eol [0:SB_OUT_IDX];
    logic        sb_eof [0:SB_OUT_IDX];
    logic [15:0] sb_x   [0:SB_CRTC_IDX];
    logic [15:0] sb_y   [0:SB_CRTC_IDX];
    logic [1:0]  sb_x2  [SB_CRTC_IDX+1:SB_OUT_IDX];
    logic [1:0]  sb_y2  [SB_CRTC_IDX+1:SB_OUT_IDX];
    logic [3:0]  sb_cov [0:SB_COMP_IDX];

    wire in_sof = scan_fire && (cx == 16'd0) && (cy == 16'd0);
    wire in_eol = scan_fire && (cx + 16'd1 >= act_h_active);
    wire in_eof = in_eol && (cy + 16'd1 >= act_v_active);

    always_ff @(posedge clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            for (int i = 0; i <= SB_OUT_IDX; i++) begin
                sb_vld[i] <= 1'b0;
                sb_sof[i] <= 1'b0;
                sb_eol[i] <= 1'b0;
                sb_eof[i] <= 1'b0;
            end
            for (int i = 0; i <= SB_CRTC_IDX; i++) begin
                sb_x[i] <= 16'd0;
                sb_y[i] <= 16'd0;
            end
            for (int i = SB_CRTC_IDX + 1; i <= SB_OUT_IDX; i++) begin
                sb_x2[i] <= 2'd0;
                sb_y2[i] <= 2'd0;
            end
            for (int i = 0; i <= SB_COMP_IDX; i++) sb_cov[i] <= 4'd0;
        end else if (pipe_ce) begin
            sb_vld[0] <= scan_fire;
            sb_sof[0] <= in_sof;
            sb_eol[0] <= in_eol;
            sb_eof[0] <= in_eof;
            sb_x[0]   <= cx;
            sb_y[0]   <= cy;
            sb_cov[0] <= p_x_vis;

            for (int i = 1; i <= SB_OUT_IDX; i++) begin
                sb_vld[i] <= sb_vld[i-1];
                sb_sof[i] <= sb_sof[i-1];
                sb_eol[i] <= sb_eol[i-1];
                sb_eof[i] <= sb_eof[i-1];
            end
            for (int i = 1; i <= SB_COMP_IDX; i++) sb_cov[i] <= sb_cov[i-1];
            for (int i = 1; i <= SB_CRTC_IDX; i++) begin
                sb_x[i] <= sb_x[i-1];
                sb_y[i] <= sb_y[i-1];
            end
            sb_x2[SB_CRTC_IDX+1] <= sb_x[SB_CRTC_IDX][1:0];
            sb_y2[SB_CRTC_IDX+1] <= sb_y[SB_CRTC_IDX][1:0];
            for (int i = SB_CRTC_IDX + 2; i <= SB_OUT_IDX; i++) begin
                sb_x2[i] <= sb_x2[i-1];
                sb_y2[i] <= sb_y2[i-1];
            end
        end
    end

    // =========================================================================
    // 6. Compositor (9 cycles) & Pattern Generator (1 cycle + 8 delay = 9 cycles)
    // =========================================================================
    logic        comp_vld;
    logic [11:0] comp_r, comp_g, comp_b;
    logic        comp_cov_arr [0:3];
    always_comb begin
        for (int p = 0; p < 4; p++) comp_cov_arr[p] = sb_cov[SB_COMP_IDX][p];
    end

    nicodc_compositor u_compositor (
        .clk       (clk),
        .rst_n     (pipe_rst_n),
        .ce        (pipe_ce),
        .in_valid  (sb_vld[SB_COMP_IDX]),
        .bg_r10    (act_bg_r10),
        .bg_g10    (act_bg_g10),
        .bg_b10    (act_bg_b10),
        .p_cov     (comp_cov_arr),
        .p_zpos    (act_p_zpos),
        .p_alpha   (act_p_alpha),
        .p_blend   (act_p_blend),
        .p_r       (p_col_r),
        .p_g       (p_col_g),
        .p_b       (p_col_b),
        .p_a       (p_col_a),
        .out_valid (comp_vld),
        .out_r     (comp_r),
        .out_g     (comp_g),
        .out_b     (comp_b)
    );

    logic        pat_vld_s1;
    logic [11:0] pat_r_s1, pat_g_s1, pat_b_s1;
    logic [7:0]  pat_a_unused;

    nicodc_pattern_gen u_pattern (
        .clk           (clk),
        .rst_n         (pipe_rst_n),
        .ce            (pipe_ce),
        .in_valid      (sb_vld[SB_COMP_IDX]),
        .pattern_mode  (act_pat_mode[1:0]),
        .pattern_param (act_pat_param),
        .width         (act_h_active),
        .height        (act_v_active),
        .x             (sb_x[SB_COMP_IDX]),
        .y             (sb_y[SB_COMP_IDX]),
        .bg_r10        (act_bg_r10),
        .bg_g10        (act_bg_g10),
        .bg_b10        (act_bg_b10),
        .out_valid     (pat_vld_s1),
        .out_r         (pat_r_s1),
        .out_g         (pat_g_s1),
        .out_b         (pat_b_s1),
        .out_a         (pat_a_unused)
    );

    // 8-cycle delay to align pattern_gen (1 cyc) with compositor (9 cyc)
    logic [11:0] pat_r_d [0:7];
    logic [11:0] pat_g_d [0:7];
    logic [11:0] pat_b_d [0:7];
    always_ff @(posedge clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            for (int i = 0; i < 8; i++) begin
                pat_r_d[i] <= 12'd0;
                pat_g_d[i] <= 12'd0;
                pat_b_d[i] <= 12'd0;
            end
        end else if (pipe_ce) begin
            pat_r_d[0] <= pat_r_s1; pat_g_d[0] <= pat_g_s1; pat_b_d[0] <= pat_b_s1;
            for (int i = 1; i < 8; i++) begin
                pat_r_d[i] <= pat_r_d[i-1];
                pat_g_d[i] <= pat_g_d[i-1];
                pat_b_d[i] <= pat_b_d[i-1];
            end
        end
    end

    wire [11:0] stage12_r = act_pat_en ? pat_r_d[7] : comp_r;
    wire [11:0] stage12_g = act_pat_en ? pat_g_d[7] : comp_g;
    wire [11:0] stage12_b = act_pat_en ? pat_b_d[7] : comp_b;

    // =========================================================================
    // 7. CRTC Post-Processing (9 cycles: Degamma[3] -> CTM[2] -> Gamma[3] -> Dither[1])
    // =========================================================================
    logic        cdeg_v, cctm_v, cgam_v, dith_v;
    logic [11:0] cdeg_r, cdeg_g, cdeg_b;
    logic [7:0]  cdeg_a_u, cctm_a_u, cgam_a_u;
    logic [11:0] cctm_r, cctm_g, cctm_b;
    logic [11:0] cgam_r, cgam_g, cgam_b;

    nicodc_lut1d u_crtc_degamma (
        .clk          (clk),
        .rst_n        (pipe_rst_n),
        .ce           (pipe_ce),
        .en           (act_crtc_degamma_en),
        .wr_en        (degamma_lut_wr_en && (degamma_lut_wr_target == 4'd4)),
        .wr_chan      (degamma_lut_wr_chan),
        .wr_addr      (degamma_lut_wr_addr),
        .wr_data      (degamma_lut_wr_data),
        .in_valid     (comp_vld),
        .in_r         (stage12_r),
        .in_g         (stage12_g),
        .in_b         (stage12_b),
        .in_a         (8'hFF),
        .out_valid    (cdeg_v),
        .out_r        (cdeg_r),
        .out_g        (cdeg_g),
        .out_b        (cdeg_b),
        .out_a        (cdeg_a_u),
        .dft_mbist_en (dft_mbist_en)
    );

    nicodc_ctm3x3 u_crtc_ctm (
        .clk       (clk),
        .rst_n     (pipe_rst_n),
        .ce        (pipe_ce),
        .en        (act_crtc_ctm_en),
        .in_valid  (cdeg_v),
        .in_r      (cdeg_r),
        .in_g      (cdeg_g),
        .in_b      (cdeg_b),
        .in_a      (8'hFF),
        .coeff     (act_crtc_ctm),
        .out_valid (cctm_v),
        .out_r     (cctm_r),
        .out_g     (cctm_g),
        .out_b     (cctm_b),
        .out_a     (cctm_a_u)
    );

    nicodc_lut1d u_crtc_gamma (
        .clk          (clk),
        .rst_n        (pipe_rst_n),
        .ce           (pipe_ce),
        .en           (act_crtc_gamma_en),
        .wr_en        (gamma_lut_wr_en && (gamma_lut_wr_target == 4'd4)),
        .wr_chan      (gamma_lut_wr_chan),
        .wr_addr      (gamma_lut_wr_addr),
        .wr_data      (gamma_lut_wr_data),
        .in_valid     (cctm_v),
        .in_r         (cctm_r),
        .in_g         (cctm_g),
        .in_b         (cctm_b),
        .in_a         (8'hFF),
        .out_valid    (cgam_v),
        .out_r        (cgam_r),
        .out_g        (cgam_g),
        .out_b        (cgam_b),
        .out_a        (cgam_a_u),
        .dft_mbist_en (dft_mbist_en)
    );

    nicodc_dither u_dither (
        .clk       (clk),
        .rst_n     (pipe_rst_n),
        .ce        (pipe_ce),
        .en        (act_dither_en),
        .out_bpc   (dither_bpc_eff),
        .in_valid  (cgam_v),
        .x         (sb_x2[SB_DITH_IDX]),
        .y         (sb_y2[SB_DITH_IDX]),
        .in_r      (cgam_r),
        .in_g      (cgam_g),
        .in_b      (cgam_b),
        .out_valid (dith_v),
        .out_r     (out_r),
        .out_g     (out_g),
        .out_b     (out_b)
    );

    assign out_vld = dith_v;
    assign out_sof = sb_sof[SB_OUT_IDX];
    assign out_eol = sb_eol[SB_OUT_IDX];
    assign out_eof = sb_eof[SB_OUT_IDX];

    // =========================================================================
    // 8. Per-Channel CRC-32, Optional Writeback DMA, and Pixel Output Port
    // =========================================================================
    wire out_fire = out_vld && pipe_ce;

    nicodc_crc32 u_crc32 (
        .clk         (clk),
        .rst_n       (pipe_rst_n),
        .en          (act_crc_en),
        .frame_start (out_fire && out_sof),
        .pix_valid   (out_fire),
        .in_r        (out_r),
        .in_g        (out_g),
        .in_b        (out_b),
        .frame_end   (out_fire && out_eof),
        .crc_valid   (crc_valid_unused),
        .crc_r       (crc_r),
        .crc_g       (crc_g),
        .crc_b       (crc_b)
    );

    generate
        if (HAS_WRITEBACK) begin : gen_wb_dma
            logic clk_wb;
            wire  wb_need_clk = (act_crtc_en && act_crtc_wb_en && act_wb_en) ||
                                wb_frame_en || wb_busy || frame_start_pulse || !pipe_rst_n;
            wire  wb_icg_en   = !(clkgate_ctrl_reg[0] && clkgate_ctrl_reg[6]) || wb_need_clk;

            nicodc_prim_icg u_icg_wb (
                .clk_in  (clk),
                .en      (wb_icg_en),
                .test_en (dft_scan_mode),
                .clk_out (clk_wb)
            );

            nicodc_wb_dma u_wb_dma (
                .clk           (clk_wb),
                .rst_n         (pipe_rst_n),
                .dft_mbist_en  (dft_mbist_en),
                .frame_start   (frame_start_pulse),
                .wb_en         (wb_frame_en),
                .wb_format     (act_wb_format[0]),
                .out_bpc       (dither_bpc_eff),
                .wb_addr       (act_wb_addr),
                .wb_pitch      (act_wb_pitch),
                .width         (act_h_active[13:0]),
                .height        (act_v_active[13:0]),
                .in_valid      (out_vld && wb_frame_en && pix_out_ready),
                .in_ready      (wb_in_ready),
                .in_r          (out_r),
                .in_g          (out_g),
                .in_b          (out_b),
                .in_eol        (out_eol),
                .in_eof        (out_eof),
                .busy          (wb_busy),
                .done_pulse    (wb_done_pulse),
                .err           (wb_err_pulse),
                .lines_written (wb_lines_written),
                .awvalid       (m_axi_wr_awvalid),
                .awready       (m_axi_wr_awready),
                .awaddr        (m_axi_wr_awaddr),
                .awlen         (m_axi_wr_awlen),
                .awsize        (m_axi_wr_awsize),
                .awburst       (m_axi_wr_awburst),
                .wvalid        (m_axi_wr_wvalid),
                .wready        (m_axi_wr_wready),
                .wdata         (m_axi_wr_wdata),
                .wstrb         (m_axi_wr_wstrb),
                .wlast         (m_axi_wr_wlast),
                .bvalid        (m_axi_wr_bvalid),
                .bready        (m_axi_wr_bready),
                .bresp         (m_axi_wr_bresp)
            );
        end else begin : gen_no_wb_dma
            assign wb_in_ready      = 1'b1;
            assign wb_busy          = 1'b0;
            assign wb_done_pulse    = 1'b0;
            assign wb_err_pulse     = 1'b0;
            assign wb_lines_written = 16'd0;
            assign m_axi_wr_awvalid = 1'b0;
            assign m_axi_wr_awaddr  = 48'd0;
            assign m_axi_wr_awlen   = 8'd0;
            assign m_axi_wr_awsize  = 3'd0;
            assign m_axi_wr_awburst = 2'd0;
            assign m_axi_wr_wvalid  = 1'b0;
            assign m_axi_wr_wdata   = 64'd0;
            assign m_axi_wr_wstrb   = 8'd0;
            assign m_axi_wr_wlast   = 1'b0;
            assign m_axi_wr_bready  = 1'b0;
        end
    endgenerate

    assign pix_out_valid = out_vld && (!wb_frame_en || wb_in_ready);
    assign pix_out_r     = out_r;
    assign pix_out_g     = out_g;
    assign pix_out_b     = out_b;
    assign pix_out_sof   = out_sof;
    assign pix_out_eol   = out_eol;
    assign pix_out_eof   = out_eof;

    // Absorb informational and profile-dependent unused signals cleanly for strict -Wall
    logic unused_core;
    always_comb begin
        unused_core = &{
            1'b0, soft_rst_phy, soft_fifo_flush,
            act_pat_mode[2], act_wb_format, act_wb_oneshot,
            act_wb_en, act_wb_addr, act_wb_pitch, act_crtc_wb_en,
            act_p_scaler_en, act_p_degamma_en, act_p_gamma_en,
            act_sc_h_en, act_sc_v_en, act_sc_nearest,
            act_sc_init_phase_x, act_sc_init_phase_y, act_sc_step_x, act_sc_step_y,
            sc_coeff_wr_en, sc_coeff_wr_axis, sc_coeff_wr_phase, sc_coeff_wr_tap, sc_coeff_wr_data,
            sc_dst_line_start, sc_dst_y, sc_out_ready,
            clkgate_ctrl_reg, dft_scan_mode, dft_mbist_en,
            m_axi_wr_awready, m_axi_wr_wready, m_axi_wr_bvalid, m_axi_wr_bresp,
            p_col_vld_unused, pat_vld_s1, pat_a_unused, cdeg_a_u, cctm_a_u, cgam_a_u,
            crc_valid_unused, sb_x2[SB_OUT_IDX], sb_y2[SB_OUT_IDX],
            pf_line_done, pf_arready, pf_rvalid, pf_rlast,
            pf_out_ready, pf_line_start
        };
        for (int p = 0; p < 4; p++) begin
            unused_core ^= ^{
                act_p_en[p], act_p_csc_en[p], act_p_ctm_en[p],
                act_p_fmt[p], act_p_mod[p], act_p_src_w[p], act_p_src_h[p],
                act_p_fb0_addr[p], act_p_fb0_pitch[p], act_p_fb1_addr[p], act_p_fb1_pitch[p],
                pf_src_y[p], pf_rdata[p], pf_rresp[p], pf_out_raw0[p], pf_out_raw1[p]
            };
            for (int ci = 0; ci < 9; ci++) begin
                unused_core ^= ^{act_p_csc_coeff[p][ci], act_p_ctm_coeff[p][ci]};
            end
            for (int ci = 0; ci < 3; ci++) begin
                unused_core ^= ^act_p_csc_offset[p][ci];
            end
        end
    end
endmodule
