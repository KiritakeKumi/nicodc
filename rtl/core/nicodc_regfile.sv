// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_regfile.sv
// 32-bit AXI4-Lite register file with KMS double-buffered shadow registers,
// atomic commit (vblank or immediate), IRQ controller, indirect LUT & scaler
// coefficient write ports, and QSFP-HDMI PHY MMIO bridge.
// Strictly implements spec/regmap/nicodc_regmap.yaml via nicodc_regs_pkg.

module nicodc_regfile #(
    parameter bit         HAS_QSFP_PHY     = 1'b1,
    parameter int         NUM_PLANES       = 4,
    parameter bit         HAS_PLANE_LUT    = 1'b1,
    parameter bit         HAS_SCALER       = 1'b1,
    parameter bit         HAS_WRITEBACK    = 1'b1,
    parameter bit         HAS_DPI_OUT      = 1'b1,
    parameter bit         HAS_LOCAL_VRAM   = 1'b1,
    parameter bit         HAS_SYS_DIRECT   = 1'b1,
    parameter bit         HAS_T64K_LINEBUF = 1'b0,
    parameter logic [1:0] PROFILE_ID       = 2'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    // ---- AXI4-Lite Slave (32-bit data, 16-bit byte address) ----
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,
    input  wire [15:0] s_axil_awaddr,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,
    input  wire [31:0] s_axil_wdata,
    input  wire [3:0]  s_axil_wstrb,
    output reg         s_axil_bvalid,
    input  wire        s_axil_bready,
    output wire [1:0]  s_axil_bresp,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    input  wire [15:0] s_axil_araddr,
    output reg         s_axil_rvalid,
    input  wire        s_axil_rready,
    output reg  [31:0] s_axil_rdata,
    output wire [1:0]  s_axil_rresp,

    // ---- Interrupt & Soft Reset ----
    output wire        irq,
    output reg         soft_rst_core,
    output reg         soft_rst_phy,
    output reg         soft_fifo_flush,

    // ---- Status & Event inputs from Core / PHY ----
    input  wire        vblank_in,
    input  wire        vblank_pulse,
    input  wire        scanout_active,
    input  wire [15:0] cur_line,
    input  wire        underflow_pulse,
    input  wire        wb_busy,
    input  wire        wb_done_pulse,
    input  wire        wb_err_pulse,
    input  wire [15:0] wb_lines_written,
    input  wire [31:0] crc_r_in,
    input  wire [31:0] crc_g_in,
    input  wire [31:0] crc_b_in,
    input  wire        hpd_change_pulse,
    input  wire        i2c_done_pulse,
    input  wire        recfg_done_pulse,
    input  wire        rd_err_pulse      = 1'b0,
    input  wire [3:0]  rd_err_plane_mask = 4'd0,
    input  wire        sg_dma_irq        = 1'b0,
    input  wire        wdog_err_pulse    = 1'b0,

    // ---- Clock gating control ----
    output reg  [6:0]  clkgate_ctrl_reg,

    // ---- Commit handshake to scanout engine ----
    output reg         commit_applied_pulse,

    // ---- Active CRTC0 configuration ----
    output reg         act_crtc_en,
    output reg  [1:0]  act_crtc_out_bpc,
    output reg         act_crtc_wb_en,
    output reg  [15:0] act_h_active,
    output reg  [15:0] act_h_fp,
    output reg  [15:0] act_h_sync,
    output reg  [15:0] act_h_bp,
    output reg  [15:0] act_v_active,
    output reg  [15:0] act_v_fp,
    output reg  [15:0] act_v_sync,
    output reg  [15:0] act_v_bp,
    output reg  [2:0]  act_polarity,
    output reg         act_vrr_en,
    output reg  [15:0] act_vfp_max,
    output reg  [9:0]  act_bg_r10,
    output reg  [9:0]  act_bg_g10,
    output reg  [9:0]  act_bg_b10,
    output reg         act_crc_en,
    output reg         act_dither_en,
    output reg  [1:0]  act_dither_out_bpc,
    output reg         act_pat_en,
    output reg  [2:0]  act_pat_mode,
    output reg  [15:0] act_pat_param,
    output reg         act_crtc_degamma_en,
    output reg         act_crtc_ctm_en,
    output reg         act_crtc_gamma_en,
    output reg signed [15:0] act_crtc_ctm [0:8],

    // ---- Active Writeback configuration ----
    output reg         act_wb_en,
    output reg         act_wb_oneshot,
    output reg  [3:0]  act_wb_format,
    output reg  [47:0] act_wb_addr,
    output reg  [15:0] act_wb_pitch,

    // ---- Active Plane 0..3 configuration ----
    output reg  [3:0]  act_p_en,
    output reg  [3:0]  act_p_csc_en,
    output reg  [3:0]  act_p_degamma_en,
    output reg  [3:0]  act_p_ctm_en,
    output reg  [3:0]  act_p_gamma_en,
    output reg  [3:0]  act_p_scaler_en,
    output reg  [4:0]  act_p_fmt        [0:3],
    output reg  [1:0]  act_p_mod        [0:3],
    output reg  [15:0] act_p_src_w      [0:3],
    output reg  [15:0] act_p_src_h      [0:3],
    output reg signed [15:0] act_p_dst_x [0:3],
    output reg signed [15:0] act_p_dst_y [0:3],
    output reg  [15:0] act_p_dst_w      [0:3],
    output reg  [15:0] act_p_dst_h      [0:3],
    output reg  [3:0]  act_p_zpos       [0:3],
    output reg  [7:0]  act_p_alpha      [0:3],
    output reg  [1:0]  act_p_blend      [0:3],
    output reg  [47:0] act_p_fb0_addr   [0:3],
    output reg  [15:0] act_p_fb0_pitch  [0:3],
    output reg  [47:0] act_p_fb1_addr   [0:3],
    output reg  [15:0] act_p_fb1_pitch  [0:3],
    output reg signed [15:0] act_p_csc_coeff  [0:3][0:8],
    output reg signed [15:0] act_p_csc_offset [0:3][0:2],
    output reg signed [15:0] act_p_ctm_coeff  [0:3][0:8],

    // ---- Active Plane 2 Scaler configuration ----
    output reg         act_sc_h_en,
    output reg         act_sc_v_en,
    output reg         act_sc_nearest,
    output reg  [7:0]  act_sc_init_phase_x,
    output reg  [7:0]  act_sc_init_phase_y,
    output reg  [19:0] act_sc_step_x,
    output reg  [19:0] act_sc_step_y,

    // ---- Indirect LUT & Scaler Coeff RAM write ports ----
    output reg         degamma_lut_wr_en,
    output reg  [3:0]  degamma_lut_wr_target, // 0..3 = planes, 4 = CRTC
    output reg  [1:0]  degamma_lut_wr_chan,   // 0=R, 1=G, 2=B, 3=ALL
    output reg  [7:0]  degamma_lut_wr_addr,
    output reg  [11:0] degamma_lut_wr_data,

    output reg         gamma_lut_wr_en,
    output reg  [3:0]  gamma_lut_wr_target,
    output reg  [1:0]  gamma_lut_wr_chan,
    output reg  [7:0]  gamma_lut_wr_addr,
    output reg  [11:0] gamma_lut_wr_data,

    output reg         sc_coeff_wr_en,
    output reg         sc_coeff_wr_axis,      // 0=H, 1=V
    output reg  [5:0]  sc_coeff_wr_phase,
    output reg  [2:0]  sc_coeff_wr_tap,
    output reg  [15:0] sc_coeff_wr_data,

    // ---- QSFP-HDMI PHY MMIO Conduit ----
    output reg  [31:0] phy_ctrl_reg,
    input  wire [31:0] phy_status_in,
    output reg  [2:0]  phy_oversample_factor,
    input  wire [31:0] phy_tx_clk_freq_hz,
    output reg  [31:0] phy_i2c_ctrl_reg,
    output reg         phy_i2c_start_pulse,
    input  wire [31:0] phy_i2c_stat_in,
    output reg  [31:0] phy_i2c_addr_reg,
    output reg  [31:0] phy_i2c_reg_reg,
    output reg  [31:0] phy_i2c_wdata_reg,
    input  wire [31:0] phy_i2c_rdata_in,
    output reg  [31:0] phy_recfg_ctrl_reg,
    output reg         phy_recfg_start_pulse,
    input  wire [2:0]  phy_recfg_stat_in,     // {err, done, busy}
    output reg  [15:0] phy_recfg_addr_reg,
    output reg  [31:0] phy_recfg_wdata_reg,
    input  wire [31:0] phy_recfg_rdata_in,

    // ---- ASIC DPI / E-DDC Display Backend Control ----
    output reg  [31:0] disp_dpi_ctrl_reg,
    output reg         disp_i2c_recover_pulse,
    output reg  [31:0] disp_i2c_eddc_seg_reg
);
    import nicodc_regs_pkg::*;

    localparam logic [31:0] CAPS_VAL = {
        8'd0,
        PROFILE_ID,
        HAS_T64K_LINEBUF,
        HAS_PLANE_LUT,
        HAS_SYS_DIRECT,
        HAS_LOCAL_VRAM,
        HAS_DPI_OUT,
        HAS_QSFP_PHY,
        1'b1,
        HAS_WRITEBACK,
        HAS_SCALER,
        1'b1,
        4'd1,
        NUM_PLANES[3:0],
        4'd1
    };

    // ---- AXI4-Lite simple single-beat handshake ----
    reg        aw_hold;
    reg [15:0] aw_addr_r;
    reg        w_hold;
    reg [31:0] w_data_r;
    reg [3:0]  w_strb_r;

    assign s_axil_awready = !aw_hold && !s_axil_bvalid;
    assign s_axil_wready  = !w_hold  && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00; // OKAY
    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00; // OKAY

    wire wr_fire = (aw_hold || (s_axil_awvalid && s_axil_awready)) &&
                   (w_hold  || (s_axil_wvalid  && s_axil_wready))  &&
                   !s_axil_bvalid;
    wire [15:0] wr_addr = aw_hold ? aw_addr_r : s_axil_awaddr;
    wire [31:0] wr_data = w_hold  ? w_data_r  : s_axil_wdata;
    wire [3:0]  wr_strb = w_hold  ? w_strb_r  : s_axil_wstrb;

    function automatic [31:0] apply_wstrb(input [31:0] old_v, input [31:0] new_v, input [3:0] strb);
        reg [31:0] res;
        begin
            res[ 7: 0] = strb[0] ? new_v[ 7: 0] : old_v[ 7: 0];
            res[15: 8] = strb[1] ? new_v[15: 8] : old_v[15: 8];
            res[23:16] = strb[2] ? new_v[23:16] : old_v[23:16];
            res[31:24] = strb[3] ? new_v[31:24] : old_v[31:24];
            apply_wstrb = res;
        end
    endfunction

    // ---- Global & Live registers ----
    reg [9:0]  irq_status;
    reg [9:0]  irq_enable;
    assign irq = |(irq_status & irq_enable);

    reg        bus_err_rd;
    reg        bus_err_wb;
    reg        bus_err_wdog;
    reg [3:0]  bus_err_plane;

    reg [15:0] vline_pos;
    reg        vline_en;
    reg [15:0] prev_cur_line;
    wire       vline_pulse = vline_en && scanout_active &&
                             (cur_line == vline_pos) && (prev_cur_line != vline_pos);

    wire [9:0] irq_events = {
        wdog_err_pulse,
        sg_dma_irq,
        (rd_err_pulse || wb_err_pulse),
        recfg_done_pulse,
        i2c_done_pulse,
        hpd_change_pulse,
        wb_done_pulse,
        underflow_pulse,
        vline_pulse,
        vblank_pulse
    };

    reg [31:0] underflow_cnt;
    reg        wb_done_sticky;
    reg        wb_err_sticky;
    reg        commit_pending;
    reg [31:0] active_seq;

    // ---- Shadow registers ----
    reg        sh_crtc_en;
    reg [1:0]  sh_crtc_out_bpc;
    reg        sh_crtc_wb_en;
    reg [31:0] sh_commit_seq;
    reg [15:0] sh_h_active, sh_h_fp, sh_h_sync, sh_h_bp;
    reg [15:0] sh_v_active, sh_v_fp, sh_v_sync, sh_v_bp;
    reg [2:0]  sh_polarity;
    reg        sh_vrr_en;
    reg [15:0] sh_vfp_max;
    reg [29:0] sh_bg_color;
    reg [3:0]  sh_crc_ctrl;
    reg [8:0]  sh_dither_ctrl;
    reg [31:0] sh_pat_ctrl;

    reg        sh_wb_en;
    reg        sh_wb_oneshot;
    reg [3:0]  sh_wb_format;
    reg [47:0] sh_wb_addr;
    reg [15:0] sh_wb_pitch;

    reg [5:0]  sh_p_ctrl       [0:3];
    reg [4:0]  sh_p_fmt        [0:3];
    reg [1:0]  sh_p_mod        [0:3];
    reg [15:0] sh_p_src_w      [0:3];
    reg [15:0] sh_p_src_h      [0:3];
    reg [15:0] sh_p_dst_x      [0:3];
    reg [15:0] sh_p_dst_y      [0:3];
    reg [15:0] sh_p_dst_w      [0:3];
    reg [15:0] sh_p_dst_h      [0:3];
    reg [3:0]  sh_p_zpos       [0:3];
    reg [7:0]  sh_p_alpha      [0:3];
    reg [1:0]  sh_p_blend      [0:3];
    reg [47:0] sh_p_fb0_addr   [0:3];
    reg [15:0] sh_p_fb0_pitch  [0:3];
    reg [47:0] sh_p_fb1_addr   [0:3];
    reg [15:0] sh_p_fb1_pitch  [0:3];
    reg [15:0] sh_p_csc_coeff  [0:3][0:8];
    reg [15:0] sh_p_csc_offset [0:3][0:2];
    reg [15:0] sh_p_ctm_coeff  [0:3][0:8];

    reg [31:0] sh_sc_ctrl;
    reg [19:0] sh_sc_step_x;
    reg [19:0] sh_sc_step_y;
    reg [31:0] sc_coeff_idx_reg;

    reg [2:0]  sh_crtc_color_ctrl;
    reg [15:0] sh_crtc_ctm [0:8];
    reg [1:0]  plane_ctm_sel;
    reg [31:0] degamma_lut_idx_reg;
    reg [31:0] gamma_lut_idx_reg;

    // Immediate commit trigger
    reg        commit_imm_req;
    wire       do_commit = commit_imm_req || (commit_pending && (vblank_pulse || !act_crtc_en));

    integer pi, ci;

    // Plane index & offset decoding for 0x0400..0x07FF
    wire       is_plane_wr = (wr_addr[15:10] == 6'b0000_01); // 0x0400..0x07FF
    wire [1:0] wr_pidx     = wr_addr[9:8];
    wire [7:0] wr_poff     = wr_addr[7:0];

    wire       is_plane_rd = (s_axil_araddr[15:10] == 6'b0000_01);
    wire [1:0] rd_pidx     = s_axil_araddr[9:8];
    wire [7:0] rd_poff     = s_axil_araddr[7:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_hold              <= 1'b0;
            aw_addr_r            <= 16'd0;
            w_hold               <= 1'b0;
            w_data_r             <= 32'd0;
            w_strb_r             <= 4'd0;
            s_axil_bvalid        <= 1'b0;
            s_axil_rvalid        <= 1'b0;
            s_axil_rdata         <= 32'd0;

            irq_status           <= 10'd0;
            irq_enable           <= 10'd0;
            bus_err_rd           <= 1'b0;
            bus_err_wb           <= 1'b0;
            bus_err_wdog         <= 1'b0;
            bus_err_plane        <= 4'd0;
            clkgate_ctrl_reg     <= NICODC_GLOBAL_CLKGATE_CTRL_RESET[6:0];
            soft_rst_core        <= 1'b0;
            soft_rst_phy         <= 1'b0;
            soft_fifo_flush      <= 1'b0;
            vline_pos            <= 16'd0;
            vline_en             <= 1'b0;
            prev_cur_line        <= 16'hFFFF;
            underflow_cnt        <= 32'd0;
            wb_done_sticky       <= 1'b0;
            wb_err_sticky        <= 1'b0;
            commit_pending       <= 1'b0;
            commit_imm_req       <= 1'b0;
            commit_applied_pulse <= 1'b0;
            active_seq           <= 32'd0;

            // Reset shadow & active CRTC0
            sh_crtc_en           <= 1'b0;
            sh_crtc_out_bpc      <= 2'd0;
            sh_crtc_wb_en        <= 1'b0;
            sh_commit_seq        <= 32'd0;
            sh_h_active          <= 16'd1920;
            sh_h_fp              <= 16'd88;
            sh_h_sync            <= 16'd44;
            sh_h_bp              <= 16'd148;
            sh_v_active          <= 16'd1080;
            sh_v_fp              <= 16'd4;
            sh_v_sync            <= 16'd5;
            sh_v_bp              <= 16'd36;
            sh_polarity          <= 3'b111;
            sh_vrr_en            <= 1'b0;
            sh_vfp_max           <= 16'd0;
            sh_bg_color          <= 30'd0;
            sh_crc_ctrl          <= 4'd0;
            sh_dither_ctrl       <= 9'd0;
            sh_pat_ctrl          <= 32'd0;

            act_crtc_en          <= 1'b0;
            act_crtc_out_bpc     <= 2'd0;
            act_crtc_wb_en       <= 1'b0;
            act_h_active         <= 16'd1920;
            act_h_fp             <= 16'd88;
            act_h_sync           <= 16'd44;
            act_h_bp             <= 16'd148;
            act_v_active         <= 16'd1080;
            act_v_fp             <= 16'd4;
            act_v_sync           <= 16'd5;
            act_v_bp             <= 16'd36;
            act_polarity         <= 3'b111;
            act_vrr_en           <= 1'b0;
            act_vfp_max          <= 16'd0;
            act_bg_r10           <= 10'd0;
            act_bg_g10           <= 10'd0;
            act_bg_b10           <= 10'd0;
            act_crc_en           <= 1'b0;
            act_dither_en        <= 1'b0;
            act_dither_out_bpc   <= 2'd0;
            act_pat_en           <= 1'b0;
            act_pat_mode         <= 3'd0;
            act_pat_param        <= 16'd0;
            act_crtc_degamma_en  <= 1'b0;
            act_crtc_ctm_en      <= 1'b0;
            act_crtc_gamma_en    <= 1'b0;

            sh_wb_en             <= 1'b0;
            sh_wb_oneshot        <= 1'b0;
            sh_wb_format         <= 4'd0;
            sh_wb_addr           <= 48'd0;
            sh_wb_pitch          <= 16'd0;
            act_wb_en            <= 1'b0;
            act_wb_oneshot       <= 1'b0;
            act_wb_format        <= 4'd0;
            act_wb_addr          <= 48'd0;
            act_wb_pitch         <= 16'd0;

            sh_crtc_color_ctrl   <= 3'd0;
            plane_ctm_sel        <= 2'd0;
            degamma_lut_idx_reg  <= 32'd0;
            gamma_lut_idx_reg    <= 32'd0;
            sh_sc_ctrl           <= 32'd0;
            sh_sc_step_x         <= 20'h10000;
            sh_sc_step_y         <= 20'h10000;
            sc_coeff_idx_reg     <= 32'd0;

            act_sc_h_en          <= 1'b0;
            act_sc_v_en          <= 1'b0;
            act_sc_nearest       <= 1'b0;
            act_sc_init_phase_x  <= 8'd0;
            act_sc_init_phase_y  <= 8'd0;
            act_sc_step_x        <= 20'h10000;
            act_sc_step_y        <= 20'h10000;

            for (ci = 0; ci < 9; ci = ci + 1) begin
                sh_crtc_ctm[ci]  <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'h1000 : 16'h0000;
                act_crtc_ctm[ci] <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'sd4096 : 16'sd0;
            end

            act_p_en         <= 4'd0;
            act_p_csc_en     <= 4'd0;
            act_p_degamma_en <= 4'd0;
            act_p_ctm_en     <= 4'd0;
            act_p_gamma_en   <= 4'd0;
            act_p_scaler_en  <= 4'd0;

            for (pi = 0; pi < 4; pi = pi + 1) begin
                sh_p_ctrl[pi]      <= 6'd0;
                sh_p_fmt[pi]       <= 5'd0;
                sh_p_mod[pi]       <= 2'd0;
                sh_p_src_w[pi]     <= 16'd0;
                sh_p_src_h[pi]     <= 16'd0;
                sh_p_dst_x[pi]     <= 16'd0;
                sh_p_dst_y[pi]     <= 16'd0;
                sh_p_dst_w[pi]     <= 16'd0;
                sh_p_dst_h[pi]     <= 16'd0;
                sh_p_zpos[pi]      <= pi[3:0];
                sh_p_alpha[pi]     <= 8'hFF;
                sh_p_blend[pi]     <= 2'd0;
                sh_p_fb0_addr[pi]  <= 48'd0;
                sh_p_fb0_pitch[pi] <= 16'd0;
                sh_p_fb1_addr[pi]  <= 48'd0;
                sh_p_fb1_pitch[pi] <= 16'd0;

                act_p_fmt[pi]       <= 5'd0;
                act_p_mod[pi]       <= 2'd0;
                act_p_src_w[pi]     <= 16'd0;
                act_p_src_h[pi]     <= 16'd0;
                act_p_dst_x[pi]     <= 16'sd0;
                act_p_dst_y[pi]     <= 16'sd0;
                act_p_dst_w[pi]     <= 16'd0;
                act_p_dst_h[pi]     <= 16'd0;
                act_p_zpos[pi]      <= pi[3:0];
                act_p_alpha[pi]     <= 8'hFF;
                act_p_blend[pi]     <= 2'd0;
                act_p_fb0_addr[pi]  <= 48'd0;
                act_p_fb0_pitch[pi] <= 16'd0;
                act_p_fb1_addr[pi]  <= 48'd0;
                act_p_fb1_pitch[pi] <= 16'd0;

                for (ci = 0; ci < 9; ci = ci + 1) begin
                    sh_p_csc_coeff[pi][ci]  <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'h1000 : 16'h0000;
                    act_p_csc_coeff[pi][ci] <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'sd4096 : 16'sd0;
                    sh_p_ctm_coeff[pi][ci]  <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'h1000 : 16'h0000;
                    act_p_ctm_coeff[pi][ci] <= ((ci == 0) || (ci == 4) || (ci == 8)) ? 16'sd4096 : 16'sd0;
                end
                for (ci = 0; ci < 3; ci = ci + 1) begin
                    sh_p_csc_offset[pi][ci]  <= 16'd0;
                    act_p_csc_offset[pi][ci] <= 16'sd0;
                end
            end

            degamma_lut_wr_en     <= 1'b0;
            degamma_lut_wr_target <= 4'd0;
            degamma_lut_wr_chan   <= 2'd0;
            degamma_lut_wr_addr   <= 8'd0;
            degamma_lut_wr_data   <= 12'd0;
            gamma_lut_wr_en       <= 1'b0;
            gamma_lut_wr_target   <= 4'd0;
            gamma_lut_wr_chan     <= 2'd0;
            gamma_lut_wr_addr     <= 8'd0;
            gamma_lut_wr_data     <= 12'd0;
            sc_coeff_wr_en        <= 1'b0;
            sc_coeff_wr_axis      <= 1'b0;
            sc_coeff_wr_phase     <= 6'd0;
            sc_coeff_wr_tap       <= 3'd0;
            sc_coeff_wr_data      <= 16'd0;

            phy_ctrl_reg          <= NICODC_QSFP_HDMI_PHY_PHY_CTRL_RESET;
            phy_oversample_factor <= 3'd1;
            phy_i2c_ctrl_reg      <= NICODC_QSFP_HDMI_PHY_I2C_CTRL_RESET;
            phy_i2c_start_pulse   <= 1'b0;
            phy_i2c_addr_reg      <= NICODC_QSFP_HDMI_PHY_I2C_ADDR_RESET;
            phy_i2c_reg_reg       <= 32'd0;
            phy_i2c_wdata_reg     <= 32'd0;
            phy_recfg_ctrl_reg    <= 32'd0;
            phy_recfg_start_pulse  <= 1'b0;
            phy_recfg_addr_reg     <= 16'd0;
            phy_recfg_wdata_reg    <= 32'd0;
            disp_dpi_ctrl_reg      <= NICODC_QSFP_HDMI_PHY_DPI_CTRL_RESET;
            disp_i2c_recover_pulse <= 1'b0;
            disp_i2c_eddc_seg_reg  <= NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG_RESET;
        end else begin
            // Clear 1-cycle pulses
            soft_rst_core          <= 1'b0;
            soft_rst_phy           <= 1'b0;
            soft_fifo_flush        <= 1'b0;
            commit_imm_req         <= 1'b0;
            commit_applied_pulse   <= 1'b0;
            degamma_lut_wr_en      <= 1'b0;
            gamma_lut_wr_en        <= 1'b0;
            sc_coeff_wr_en         <= 1'b0;
            phy_i2c_start_pulse    <= 1'b0;
            phy_recfg_start_pulse  <= 1'b0;
            disp_i2c_recover_pulse <= 1'b0;

            prev_cur_line <= cur_line;

            // Event latching into IRQ status, bus error status & counters
            irq_status <= irq_status | irq_events;
            if (underflow_pulse) begin
                underflow_cnt <= underflow_cnt + 32'd1;
            end
            if (wb_done_pulse) begin
                wb_done_sticky <= 1'b1;
                if (act_wb_oneshot) begin
                    act_wb_en <= 1'b0;
                    sh_wb_en  <= 1'b0;
                end
            end
            if (wb_err_pulse) begin
                wb_err_sticky <= 1'b1;
                bus_err_wb    <= 1'b1;
            end
            if (rd_err_pulse) begin
                bus_err_rd    <= 1'b1;
                bus_err_plane <= bus_err_plane | rd_err_plane_mask;
            end
            if (wdog_err_pulse) begin
                bus_err_wdog  <= 1'b1;
            end

            // AXI4-Lite write channel latching
            if (s_axil_awvalid && s_axil_awready) begin
                aw_hold   <= 1'b1;
                aw_addr_r <= s_axil_awaddr;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_hold   <= 1'b1;
                w_data_r <= s_axil_wdata;
                w_strb_r <= s_axil_wstrb;
            end
            if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
            end

            // Execute register write
            if (wr_fire) begin
                aw_hold       <= 1'b0;
                w_hold        <= 1'b0;
                s_axil_bvalid <= 1'b1;

                if (is_plane_wr) begin
                    case ({24'd0, wr_poff})
                        NICODC_PLANE_OFF_CTRL:        sh_p_ctrl[wr_pidx]           <= wr_data[5:0];
                        NICODC_PLANE_OFF_FORMAT:      sh_p_fmt[wr_pidx]            <= wr_data[4:0];
                        NICODC_PLANE_OFF_MODIFIER:    sh_p_mod[wr_pidx]            <= wr_data[1:0];
                        NICODC_PLANE_OFF_SRC_SIZE:    begin sh_p_src_w[wr_pidx] <= wr_data[15:0]; sh_p_src_h[wr_pidx] <= wr_data[31:16]; end
                        NICODC_PLANE_OFF_DST_POS:     begin sh_p_dst_x[wr_pidx] <= wr_data[15:0]; sh_p_dst_y[wr_pidx] <= wr_data[31:16]; end
                        NICODC_PLANE_OFF_DST_SIZE:    begin sh_p_dst_w[wr_pidx] <= wr_data[15:0]; sh_p_dst_h[wr_pidx] <= wr_data[31:16]; end
                        NICODC_PLANE_OFF_ZPOS:        sh_p_zpos[wr_pidx]           <= wr_data[3:0];
                        NICODC_PLANE_OFF_ALPHA:       sh_p_alpha[wr_pidx]          <= wr_data[7:0];
                        NICODC_PLANE_OFF_BLEND_MODE:  sh_p_blend[wr_pidx]          <= wr_data[1:0];
                        NICODC_PLANE_OFF_FB_ADDR0_LO: sh_p_fb0_addr[wr_pidx][31:0]  <= apply_wstrb(sh_p_fb0_addr[wr_pidx][31:0], wr_data, wr_strb);
                        NICODC_PLANE_OFF_FB_ADDR0_HI: sh_p_fb0_addr[wr_pidx][47:32] <= wr_data[15:0];
                        NICODC_PLANE_OFF_FB_PITCH0:   sh_p_fb0_pitch[wr_pidx]      <= wr_data[15:0];
                        NICODC_PLANE_OFF_FB_ADDR1_LO: sh_p_fb1_addr[wr_pidx][31:0]  <= apply_wstrb(sh_p_fb1_addr[wr_pidx][31:0], wr_data, wr_strb);
                        NICODC_PLANE_OFF_FB_ADDR1_HI: sh_p_fb1_addr[wr_pidx][47:32] <= wr_data[15:0];
                        NICODC_PLANE_OFF_FB_PITCH1:   sh_p_fb1_pitch[wr_pidx]      <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF0:  sh_p_csc_coeff[wr_pidx][0]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF1:  sh_p_csc_coeff[wr_pidx][1]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF2:  sh_p_csc_coeff[wr_pidx][2]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF3:  sh_p_csc_coeff[wr_pidx][3]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF4:  sh_p_csc_coeff[wr_pidx][4]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF5:  sh_p_csc_coeff[wr_pidx][5]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF6:  sh_p_csc_coeff[wr_pidx][6]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF7:  sh_p_csc_coeff[wr_pidx][7]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_COEFF8:  sh_p_csc_coeff[wr_pidx][8]   <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_OFFSET0: sh_p_csc_offset[wr_pidx][0]  <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_OFFSET1: sh_p_csc_offset[wr_pidx][1]  <= wr_data[15:0];
                        NICODC_PLANE_OFF_CSC_OFFSET2: sh_p_csc_offset[wr_pidx][2]  <= wr_data[15:0];
                        NICODC_PLANE_OFF_SCALER_CTRL:   if (wr_pidx == 2'd2) sh_sc_ctrl   <= wr_data;
                        NICODC_PLANE_OFF_SCALER_STEP_X: if (wr_pidx == 2'd2) sh_sc_step_x <= wr_data[19:0];
                        NICODC_PLANE_OFF_SCALER_STEP_Y: if (wr_pidx == 2'd2) sh_sc_step_y <= wr_data[19:0];
                        NICODC_PLANE_OFF_SCALER_COEFF_IDX: if (wr_pidx == 2'd2) sc_coeff_idx_reg <= wr_data;
                        NICODC_PLANE_OFF_SCALER_COEFF_DATA: if (wr_pidx == 2'd2) begin
                            sc_coeff_wr_en    <= 1'b1;
                            sc_coeff_wr_axis  <= sc_coeff_idx_reg[12];
                            sc_coeff_wr_phase <= sc_coeff_idx_reg[9:4];
                            sc_coeff_wr_tap   <= sc_coeff_idx_reg[2:0];
                            sc_coeff_wr_data  <= wr_data[15:0];
                            if (sc_coeff_idx_reg[31]) begin
                                // Auto-increment tap (0..7 for H, 0..3 for V), then phase
                                if ((!sc_coeff_idx_reg[12] && (sc_coeff_idx_reg[2:0] == 3'd7)) ||
                                    ( sc_coeff_idx_reg[12] && (sc_coeff_idx_reg[2:0] == 3'd3))) begin
                                    sc_coeff_idx_reg[2:0] <= 3'd0;
                                    sc_coeff_idx_reg[9:4] <= sc_coeff_idx_reg[9:4] + 6'd1;
                                end else begin
                                    sc_coeff_idx_reg[2:0] <= sc_coeff_idx_reg[2:0] + 3'd1;
                                end
                            end
                        end
                        default: ;
                    endcase
                end else begin
                    case ({16'd0, wr_addr})
                        // GLOBAL
                        NICODC_GLOBAL_IRQ_STATUS: irq_status <= (irq_status & ~wr_data[9:0]) | irq_events;
                        NICODC_GLOBAL_IRQ_ENABLE: irq_enable <= wr_data[9:0];
                        NICODC_GLOBAL_SOFT_RESET: begin
                            soft_rst_core   <= wr_data[0];
                            soft_rst_phy    <= wr_data[1];
                            soft_fifo_flush <= wr_data[2];
                        end
                        NICODC_GLOBAL_BUS_ERR_STATUS: begin
                            bus_err_rd    <= (bus_err_rd   & ~wr_data[0]) | rd_err_pulse;
                            bus_err_wb    <= (bus_err_wb   & ~wr_data[1]) | wb_err_pulse;
                            bus_err_wdog  <= (bus_err_wdog & ~wr_data[2]) | wdog_err_pulse;
                            bus_err_plane <= (wr_data[0] ? 4'd0 : (bus_err_plane & ~wr_data[7:4])) |
                                             (rd_err_pulse ? rd_err_plane_mask : 4'd0);
                        end
                        NICODC_GLOBAL_CLKGATE_CTRL: clkgate_ctrl_reg <= wr_data[6:0];
                        // CRTC0
                        NICODC_CRTC0_CTRL: begin
                            sh_crtc_en      <= wr_data[0];
                            sh_crtc_out_bpc <= wr_data[5:4];
                            sh_crtc_wb_en   <= wr_data[8];
                        end
                        NICODC_CRTC0_COMMIT: begin
                            if (wr_data[1]) begin
                                commit_imm_req <= 1'b1;
                                commit_pending <= 1'b0;
                            end else if (wr_data[0]) begin
                                commit_pending <= 1'b1;
                            end
                        end
                        NICODC_CRTC0_COMMIT_SEQ:    sh_commit_seq  <= apply_wstrb(sh_commit_seq, wr_data, wr_strb);
                        NICODC_CRTC0_H_ACTIVE:      sh_h_active    <= wr_data[15:0];
                        NICODC_CRTC0_H_FP:          sh_h_fp        <= wr_data[15:0];
                        NICODC_CRTC0_H_SYNC:        sh_h_sync      <= wr_data[15:0];
                        NICODC_CRTC0_H_BP:          sh_h_bp        <= wr_data[15:0];
                        NICODC_CRTC0_V_ACTIVE:      sh_v_active    <= wr_data[15:0];
                        NICODC_CRTC0_V_FP:          sh_v_fp        <= wr_data[15:0];
                        NICODC_CRTC0_V_SYNC:        sh_v_sync      <= wr_data[15:0];
                        NICODC_CRTC0_V_BP:          sh_v_bp        <= wr_data[15:0];
                        NICODC_CRTC0_POLARITY:      sh_polarity    <= wr_data[2:0];
                        NICODC_CRTC0_BG_COLOR:      sh_bg_color    <= wr_data[29:0];
                        NICODC_CRTC0_VLINE_POS:     begin vline_pos <= wr_data[15:0]; vline_en <= wr_data[31]; end
                        NICODC_CRTC0_UNDERFLOW_CNT: if (|wr_data) underflow_cnt <= 32'd0;
                        NICODC_CRTC0_CRC_CTRL:      sh_crc_ctrl    <= wr_data[3:0];
                        NICODC_CRTC0_DITHER_CTRL:   sh_dither_ctrl <= wr_data[8:0];
                        NICODC_CRTC0_PATTERN_CTRL:  sh_pat_ctrl    <= apply_wstrb(sh_pat_ctrl, wr_data, wr_strb);
                        NICODC_CRTC0_VRR_CTRL:      begin sh_vrr_en <= wr_data[0]; sh_vfp_max <= wr_data[31:16]; end
                        // WRITEBACK
                        NICODC_WRITEBACK_WB_CTRL:    begin sh_wb_en <= wr_data[0]; sh_wb_oneshot <= wr_data[1]; end
                        NICODC_WRITEBACK_WB_FORMAT:  sh_wb_format        <= wr_data[3:0];
                        NICODC_WRITEBACK_WB_ADDR_LO: sh_wb_addr[31:0]    <= apply_wstrb(sh_wb_addr[31:0], wr_data, wr_strb);
                        NICODC_WRITEBACK_WB_ADDR_HI: sh_wb_addr[47:32]   <= wr_data[15:0];
                        NICODC_WRITEBACK_WB_PITCH:   sh_wb_pitch         <= wr_data[15:0];
                        NICODC_WRITEBACK_WB_STATUS:  begin
                            if (wr_data[1]) wb_done_sticky <= 1'b0;
                            if (wr_data[2]) wb_err_sticky  <= 1'b0;
                        end
                        // COLOR
                        NICODC_COLOR_CRTC_COLOR_CTRL: sh_crtc_color_ctrl <= wr_data[2:0];
                        NICODC_COLOR_DEGAMMA_LUT_IDX: degamma_lut_idx_reg <= wr_data;
                        NICODC_COLOR_DEGAMMA_LUT_DATA: begin
                            degamma_lut_wr_en     <= 1'b1;
                            degamma_lut_wr_addr   <= degamma_lut_idx_reg[7:0];
                            degamma_lut_wr_target <= degamma_lut_idx_reg[11:8];
                            degamma_lut_wr_chan   <= degamma_lut_idx_reg[13:12];
                            degamma_lut_wr_data   <= wr_data[11:0];
                            if (degamma_lut_idx_reg[31])
                                degamma_lut_idx_reg[7:0] <= degamma_lut_idx_reg[7:0] + 8'd1;
                        end
                        NICODC_COLOR_GAMMA_LUT_IDX: gamma_lut_idx_reg <= wr_data;
                        NICODC_COLOR_GAMMA_LUT_DATA: begin
                            gamma_lut_wr_en     <= 1'b1;
                            gamma_lut_wr_addr   <= gamma_lut_idx_reg[7:0];
                            gamma_lut_wr_target <= gamma_lut_idx_reg[11:8];
                            gamma_lut_wr_chan   <= gamma_lut_idx_reg[13:12];
                            gamma_lut_wr_data   <= wr_data[11:0];
                            if (gamma_lut_idx_reg[31])
                                gamma_lut_idx_reg[7:0] <= gamma_lut_idx_reg[7:0] + 8'd1;
                        end
                        NICODC_COLOR_CRTC_CTM_COEFF0: sh_crtc_ctm[0] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF1: sh_crtc_ctm[1] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF2: sh_crtc_ctm[2] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF3: sh_crtc_ctm[3] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF4: sh_crtc_ctm[4] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF5: sh_crtc_ctm[5] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF6: sh_crtc_ctm[6] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF7: sh_crtc_ctm[7] <= wr_data[15:0];
                        NICODC_COLOR_CRTC_CTM_COEFF8: sh_crtc_ctm[8] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_SEL:   plane_ctm_sel  <= wr_data[1:0];
                        NICODC_COLOR_PLANE_CTM_COEFF0: sh_p_ctm_coeff[plane_ctm_sel][0] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF1: sh_p_ctm_coeff[plane_ctm_sel][1] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF2: sh_p_ctm_coeff[plane_ctm_sel][2] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF3: sh_p_ctm_coeff[plane_ctm_sel][3] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF4: sh_p_ctm_coeff[plane_ctm_sel][4] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF5: sh_p_ctm_coeff[plane_ctm_sel][5] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF6: sh_p_ctm_coeff[plane_ctm_sel][6] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF7: sh_p_ctm_coeff[plane_ctm_sel][7] <= wr_data[15:0];
                        NICODC_COLOR_PLANE_CTM_COEFF8: sh_p_ctm_coeff[plane_ctm_sel][8] <= wr_data[15:0];
                        // QSFP_HDMI_PHY
                        NICODC_QSFP_HDMI_PHY_PHY_CTRL:       phy_ctrl_reg          <= apply_wstrb(phy_ctrl_reg, wr_data, wr_strb);
                        NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG: phy_oversample_factor <= wr_data[2:0];
                        NICODC_QSFP_HDMI_PHY_I2C_CTRL: begin
                            phy_i2c_ctrl_reg    <= apply_wstrb(phy_i2c_ctrl_reg, wr_data, wr_strb);
                            phy_i2c_start_pulse <= wr_data[0];
                        end
                        NICODC_QSFP_HDMI_PHY_I2C_ADDR:       phy_i2c_addr_reg      <= wr_data;
                        NICODC_QSFP_HDMI_PHY_I2C_REG:        phy_i2c_reg_reg       <= wr_data;
                        NICODC_QSFP_HDMI_PHY_I2C_WDATA:      phy_i2c_wdata_reg     <= wr_data;
                        NICODC_QSFP_HDMI_PHY_DPI_CTRL: begin
                            disp_dpi_ctrl_reg      <= apply_wstrb(disp_dpi_ctrl_reg, wr_data, wr_strb) & 32'h0000007F;
                            disp_i2c_recover_pulse <= wr_strb[1] ? wr_data[8] : 1'b0;
                        end
                        NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG:   disp_i2c_eddc_seg_reg <= apply_wstrb(disp_i2c_eddc_seg_reg, wr_data, wr_strb) & 32'h000071FF;
                        NICODC_QSFP_HDMI_PHY_RECFG_CTRL: begin
                            phy_recfg_ctrl_reg    <= wr_data;
                            phy_recfg_start_pulse <= wr_data[0];
                        end
                        NICODC_QSFP_HDMI_PHY_RECFG_ADDR:     phy_recfg_addr_reg    <= wr_data[15:0];
                        NICODC_QSFP_HDMI_PHY_RECFG_WDATA:    phy_recfg_wdata_reg   <= wr_data;
                        default: ;
                    endcase
                end
            end

            // Atomic shadow -> active latch
            if (do_commit) begin
                commit_pending       <= 1'b0;
                commit_applied_pulse <= 1'b1;
                active_seq           <= sh_commit_seq;

                act_crtc_en          <= sh_crtc_en;
                act_crtc_out_bpc     <= sh_crtc_out_bpc;
                act_crtc_wb_en       <= sh_crtc_wb_en;
                act_h_active         <= sh_h_active;
                act_h_fp             <= sh_h_fp;
                act_h_sync           <= sh_h_sync;
                act_h_bp             <= sh_h_bp;
                act_v_active         <= sh_v_active;
                act_v_fp             <= sh_v_fp;
                act_v_sync           <= sh_v_sync;
                act_v_bp             <= sh_v_bp;
                act_polarity         <= sh_polarity;
                act_vrr_en           <= sh_vrr_en;
                act_vfp_max          <= sh_vfp_max;
                act_bg_b10           <= sh_bg_color[9:0];
                act_bg_g10           <= sh_bg_color[19:10];
                act_bg_r10           <= sh_bg_color[29:20];
                act_crc_en           <= sh_crc_ctrl[0];
                act_dither_en        <= sh_dither_ctrl[0];
                act_dither_out_bpc   <= sh_dither_ctrl[5:4];
                act_pat_en           <= sh_pat_ctrl[0];
                act_pat_mode         <= sh_pat_ctrl[3:1];
                act_pat_param        <= sh_pat_ctrl[31:16];

                act_wb_en            <= sh_wb_en;
                act_wb_oneshot       <= sh_wb_oneshot;
                act_wb_format        <= sh_wb_format;
                act_wb_addr          <= sh_wb_addr;
                act_wb_pitch         <= sh_wb_pitch;

                act_crtc_degamma_en  <= sh_crtc_color_ctrl[0];
                act_crtc_ctm_en      <= sh_crtc_color_ctrl[1];
                act_crtc_gamma_en    <= sh_crtc_color_ctrl[2];
                for (ci = 0; ci < 9; ci = ci + 1)
                    act_crtc_ctm[ci] <= $signed(sh_crtc_ctm[ci]);

                act_sc_h_en          <= sh_sc_ctrl[0];
                act_sc_v_en          <= sh_sc_ctrl[1];
                act_sc_nearest       <= (sh_sc_ctrl[3:2] == 2'd1);
                act_sc_init_phase_x  <= sh_sc_ctrl[19:12];
                act_sc_init_phase_y  <= sh_sc_ctrl[27:20];
                act_sc_step_x        <= sh_sc_step_x;
                act_sc_step_y        <= sh_sc_step_y;

                for (pi = 0; pi < 4; pi = pi + 1) begin
                    act_p_en[pi]         <= sh_p_ctrl[pi][0];
                    act_p_csc_en[pi]     <= sh_p_ctrl[pi][1];
                    act_p_degamma_en[pi] <= sh_p_ctrl[pi][2];
                    act_p_ctm_en[pi]     <= sh_p_ctrl[pi][3];
                    act_p_gamma_en[pi]   <= sh_p_ctrl[pi][4];
                    act_p_scaler_en[pi]  <= sh_p_ctrl[pi][5];
                    act_p_fmt[pi]        <= sh_p_fmt[pi];
                    act_p_mod[pi]        <= sh_p_mod[pi];
                    act_p_src_w[pi]      <= sh_p_src_w[pi];
                    act_p_src_h[pi]      <= sh_p_src_h[pi];
                    act_p_dst_x[pi]      <= $signed(sh_p_dst_x[pi]);
                    act_p_dst_y[pi]      <= $signed(sh_p_dst_y[pi]);
                    act_p_dst_w[pi]      <= sh_p_dst_w[pi];
                    act_p_dst_h[pi]      <= sh_p_dst_h[pi];
                    act_p_zpos[pi]       <= sh_p_zpos[pi];
                    act_p_alpha[pi]      <= sh_p_alpha[pi];
                    act_p_blend[pi]      <= sh_p_blend[pi];
                    act_p_fb0_addr[pi]   <= sh_p_fb0_addr[pi];
                    act_p_fb0_pitch[pi]  <= sh_p_fb0_pitch[pi];
                    act_p_fb1_addr[pi]   <= sh_p_fb1_addr[pi];
                    act_p_fb1_pitch[pi]  <= sh_p_fb1_pitch[pi];
                    for (ci = 0; ci < 9; ci = ci + 1) begin
                        act_p_csc_coeff[pi][ci] <= $signed(sh_p_csc_coeff[pi][ci]);
                        act_p_ctm_coeff[pi][ci] <= $signed(sh_p_ctm_coeff[pi][ci]);
                    end
                    for (ci = 0; ci < 3; ci = ci + 1)
                        act_p_csc_offset[pi][ci] <= $signed(sh_p_csc_offset[pi][ci]);
                end
            end

            // AXI4-Lite read channel
            if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                s_axil_rdata  <= 32'd0;
                if (is_plane_rd) begin
                    case ({24'd0, rd_poff})
                        NICODC_PLANE_OFF_CTRL:        s_axil_rdata <= {26'd0, sh_p_ctrl[rd_pidx]};
                        NICODC_PLANE_OFF_FORMAT:      s_axil_rdata <= {27'd0, sh_p_fmt[rd_pidx]};
                        NICODC_PLANE_OFF_MODIFIER:    s_axil_rdata <= {30'd0, sh_p_mod[rd_pidx]};
                        NICODC_PLANE_OFF_SRC_SIZE:    s_axil_rdata <= {sh_p_src_h[rd_pidx], sh_p_src_w[rd_pidx]};
                        NICODC_PLANE_OFF_DST_POS:     s_axil_rdata <= {sh_p_dst_y[rd_pidx], sh_p_dst_x[rd_pidx]};
                        NICODC_PLANE_OFF_DST_SIZE:    s_axil_rdata <= {sh_p_dst_h[rd_pidx], sh_p_dst_w[rd_pidx]};
                        NICODC_PLANE_OFF_ZPOS:        s_axil_rdata <= {28'd0, sh_p_zpos[rd_pidx]};
                        NICODC_PLANE_OFF_ALPHA:       s_axil_rdata <= {24'd0, sh_p_alpha[rd_pidx]};
                        NICODC_PLANE_OFF_BLEND_MODE:  s_axil_rdata <= {30'd0, sh_p_blend[rd_pidx]};
                        NICODC_PLANE_OFF_FB_ADDR0_LO: s_axil_rdata <= sh_p_fb0_addr[rd_pidx][31:0];
                        NICODC_PLANE_OFF_FB_ADDR0_HI: s_axil_rdata <= {16'd0, sh_p_fb0_addr[rd_pidx][47:32]};
                        NICODC_PLANE_OFF_FB_PITCH0:   s_axil_rdata <= {16'd0, sh_p_fb0_pitch[rd_pidx]};
                        NICODC_PLANE_OFF_FB_ADDR1_LO: s_axil_rdata <= sh_p_fb1_addr[rd_pidx][31:0];
                        NICODC_PLANE_OFF_FB_ADDR1_HI: s_axil_rdata <= {16'd0, sh_p_fb1_addr[rd_pidx][47:32]};
                        NICODC_PLANE_OFF_FB_PITCH1:   s_axil_rdata <= {16'd0, sh_p_fb1_pitch[rd_pidx]};
                        NICODC_PLANE_OFF_CSC_COEFF0:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][0]};
                        NICODC_PLANE_OFF_CSC_COEFF1:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][1]};
                        NICODC_PLANE_OFF_CSC_COEFF2:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][2]};
                        NICODC_PLANE_OFF_CSC_COEFF3:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][3]};
                        NICODC_PLANE_OFF_CSC_COEFF4:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][4]};
                        NICODC_PLANE_OFF_CSC_COEFF5:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][5]};
                        NICODC_PLANE_OFF_CSC_COEFF6:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][6]};
                        NICODC_PLANE_OFF_CSC_COEFF7:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][7]};
                        NICODC_PLANE_OFF_CSC_COEFF8:  s_axil_rdata <= {16'd0, sh_p_csc_coeff[rd_pidx][8]};
                        NICODC_PLANE_OFF_CSC_OFFSET0: s_axil_rdata <= {16'd0, sh_p_csc_offset[rd_pidx][0]};
                        NICODC_PLANE_OFF_CSC_OFFSET1: s_axil_rdata <= {16'd0, sh_p_csc_offset[rd_pidx][1]};
                        NICODC_PLANE_OFF_CSC_OFFSET2: s_axil_rdata <= {16'd0, sh_p_csc_offset[rd_pidx][2]};
                        NICODC_PLANE_OFF_SCALER_CTRL:      if (rd_pidx == 2'd2) s_axil_rdata <= sh_sc_ctrl;
                        NICODC_PLANE_OFF_SCALER_STEP_X:    if (rd_pidx == 2'd2) s_axil_rdata <= {12'd0, sh_sc_step_x};
                        NICODC_PLANE_OFF_SCALER_STEP_Y:    if (rd_pidx == 2'd2) s_axil_rdata <= {12'd0, sh_sc_step_y};
                        NICODC_PLANE_OFF_SCALER_COEFF_IDX: if (rd_pidx == 2'd2) s_axil_rdata <= sc_coeff_idx_reg;
                        default: s_axil_rdata <= 32'd0;
                    endcase
                end else begin
                    case ({16'd0, s_axil_araddr})
                        NICODC_GLOBAL_ID:             s_axil_rdata <= NICODC_GLOBAL_ID_RESET;
                        NICODC_GLOBAL_VERSION:        s_axil_rdata <= NICODC_GLOBAL_VERSION_RESET;
                        NICODC_GLOBAL_CAPS:           s_axil_rdata <= CAPS_VAL;
                        NICODC_GLOBAL_IRQ_STATUS:     s_axil_rdata <= {22'd0, irq_status};
                        NICODC_GLOBAL_IRQ_ENABLE:     s_axil_rdata <= {22'd0, irq_enable};
                        NICODC_GLOBAL_BUS_ERR_STATUS: s_axil_rdata <= {24'd0, bus_err_plane, 1'b0, bus_err_wdog, bus_err_wb, bus_err_rd};
                        NICODC_GLOBAL_CLKGATE_CTRL:   s_axil_rdata <= {25'd0, clkgate_ctrl_reg};
                        NICODC_CRTC0_CTRL:            s_axil_rdata <= {23'd0, sh_crtc_wb_en, 2'd0, sh_crtc_out_bpc, 3'd0, sh_crtc_en};
                        NICODC_CRTC0_COMMIT_SEQ:      s_axil_rdata <= sh_commit_seq;
                        NICODC_CRTC0_ACTIVE_SEQ:      s_axil_rdata <= active_seq;
                        NICODC_CRTC0_STATUS:          s_axil_rdata <= {cur_line, 13'd0, scanout_active, commit_pending, vblank_in};
                        NICODC_CRTC0_H_ACTIVE:        s_axil_rdata <= {16'd0, sh_h_active};
                        NICODC_CRTC0_H_FP:            s_axil_rdata <= {16'd0, sh_h_fp};
                        NICODC_CRTC0_H_SYNC:          s_axil_rdata <= {16'd0, sh_h_sync};
                        NICODC_CRTC0_H_BP:            s_axil_rdata <= {16'd0, sh_h_bp};
                        NICODC_CRTC0_V_ACTIVE:        s_axil_rdata <= {16'd0, sh_v_active};
                        NICODC_CRTC0_V_FP:            s_axil_rdata <= {16'd0, sh_v_fp};
                        NICODC_CRTC0_V_SYNC:          s_axil_rdata <= {16'd0, sh_v_sync};
                        NICODC_CRTC0_V_BP:            s_axil_rdata <= {16'd0, sh_v_bp};
                        NICODC_CRTC0_POLARITY:        s_axil_rdata <= {29'd0, sh_polarity};
                        NICODC_CRTC0_BG_COLOR:        s_axil_rdata <= {2'd0, sh_bg_color};
                        NICODC_CRTC0_VLINE_POS:       s_axil_rdata <= {vline_en, 15'd0, vline_pos};
                        NICODC_CRTC0_UNDERFLOW_CNT:   s_axil_rdata <= underflow_cnt;
                        NICODC_CRTC0_CRC_CTRL:        s_axil_rdata <= {28'd0, sh_crc_ctrl};
                        NICODC_CRTC0_CRC_R:           s_axil_rdata <= crc_r_in;
                        NICODC_CRTC0_CRC_G:           s_axil_rdata <= crc_g_in;
                        NICODC_CRTC0_CRC_B:           s_axil_rdata <= crc_b_in;
                        NICODC_CRTC0_DITHER_CTRL:     s_axil_rdata <= {23'd0, sh_dither_ctrl};
                        NICODC_CRTC0_PATTERN_CTRL:    s_axil_rdata <= sh_pat_ctrl;
                        NICODC_CRTC0_VRR_CTRL:        s_axil_rdata <= {sh_vfp_max, 15'd0, sh_vrr_en};
                        NICODC_WRITEBACK_WB_CTRL:     s_axil_rdata <= {30'd0, sh_wb_oneshot, sh_wb_en};
                        NICODC_WRITEBACK_WB_FORMAT:   s_axil_rdata <= {28'd0, sh_wb_format};
                        NICODC_WRITEBACK_WB_ADDR_LO:  s_axil_rdata <= sh_wb_addr[31:0];
                        NICODC_WRITEBACK_WB_ADDR_HI:  s_axil_rdata <= {16'd0, sh_wb_addr[47:32]};
                        NICODC_WRITEBACK_WB_PITCH:    s_axil_rdata <= {16'd0, sh_wb_pitch};
                        NICODC_WRITEBACK_WB_STATUS:   s_axil_rdata <= {wb_lines_written, 13'd0, wb_err_sticky, wb_done_sticky, wb_busy};
                        NICODC_COLOR_CRTC_COLOR_CTRL: s_axil_rdata <= {29'd0, sh_crtc_color_ctrl};
                        NICODC_COLOR_DEGAMMA_LUT_IDX: s_axil_rdata <= degamma_lut_idx_reg;
                        NICODC_COLOR_GAMMA_LUT_IDX:   s_axil_rdata <= gamma_lut_idx_reg;
                        NICODC_COLOR_CRTC_CTM_COEFF0: s_axil_rdata <= {16'd0, sh_crtc_ctm[0]};
                        NICODC_COLOR_CRTC_CTM_COEFF1: s_axil_rdata <= {16'd0, sh_crtc_ctm[1]};
                        NICODC_COLOR_CRTC_CTM_COEFF2: s_axil_rdata <= {16'd0, sh_crtc_ctm[2]};
                        NICODC_COLOR_CRTC_CTM_COEFF3: s_axil_rdata <= {16'd0, sh_crtc_ctm[3]};
                        NICODC_COLOR_CRTC_CTM_COEFF4: s_axil_rdata <= {16'd0, sh_crtc_ctm[4]};
                        NICODC_COLOR_CRTC_CTM_COEFF5: s_axil_rdata <= {16'd0, sh_crtc_ctm[5]};
                        NICODC_COLOR_CRTC_CTM_COEFF6: s_axil_rdata <= {16'd0, sh_crtc_ctm[6]};
                        NICODC_COLOR_CRTC_CTM_COEFF7: s_axil_rdata <= {16'd0, sh_crtc_ctm[7]};
                        NICODC_COLOR_CRTC_CTM_COEFF8: s_axil_rdata <= {16'd0, sh_crtc_ctm[8]};
                        NICODC_COLOR_PLANE_CTM_SEL:   s_axil_rdata <= {30'd0, plane_ctm_sel};
                        NICODC_COLOR_PLANE_CTM_COEFF0: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][0]};
                        NICODC_COLOR_PLANE_CTM_COEFF1: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][1]};
                        NICODC_COLOR_PLANE_CTM_COEFF2: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][2]};
                        NICODC_COLOR_PLANE_CTM_COEFF3: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][3]};
                        NICODC_COLOR_PLANE_CTM_COEFF4: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][4]};
                        NICODC_COLOR_PLANE_CTM_COEFF5: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][5]};
                        NICODC_COLOR_PLANE_CTM_COEFF6: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][6]};
                        NICODC_COLOR_PLANE_CTM_COEFF7: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][7]};
                        NICODC_COLOR_PLANE_CTM_COEFF8: s_axil_rdata <= {16'd0, sh_p_ctm_coeff[plane_ctm_sel][8]};
                        NICODC_QSFP_HDMI_PHY_PHY_CTRL:       s_axil_rdata <= phy_ctrl_reg;
                        NICODC_QSFP_HDMI_PHY_PHY_STATUS:     s_axil_rdata <= phy_status_in;
                        NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG: s_axil_rdata <= {29'd0, phy_oversample_factor};
                        NICODC_QSFP_HDMI_PHY_TX_CLK_FREQ_HZ: s_axil_rdata <= phy_tx_clk_freq_hz;
                        NICODC_QSFP_HDMI_PHY_I2C_CTRL:       s_axil_rdata <= phy_i2c_ctrl_reg;
                        NICODC_QSFP_HDMI_PHY_I2C_STAT:       s_axil_rdata <= phy_i2c_stat_in;
                        NICODC_QSFP_HDMI_PHY_I2C_ADDR:       s_axil_rdata <= phy_i2c_addr_reg;
                        NICODC_QSFP_HDMI_PHY_I2C_REG:        s_axil_rdata <= phy_i2c_reg_reg;
                        NICODC_QSFP_HDMI_PHY_I2C_WDATA:      s_axil_rdata <= phy_i2c_wdata_reg;
                        NICODC_QSFP_HDMI_PHY_I2C_RDATA:      s_axil_rdata <= phy_i2c_rdata_in;
                        NICODC_QSFP_HDMI_PHY_DPI_CTRL:       s_axil_rdata <= disp_dpi_ctrl_reg;
                        NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG:   s_axil_rdata <= disp_i2c_eddc_seg_reg;
                        NICODC_QSFP_HDMI_PHY_RECFG_CTRL:     s_axil_rdata <= {13'd0, phy_recfg_stat_in, phy_recfg_ctrl_reg[15:0]};
                        NICODC_QSFP_HDMI_PHY_RECFG_ADDR:     s_axil_rdata <= {16'd0, phy_recfg_addr_reg};
                        NICODC_QSFP_HDMI_PHY_RECFG_WDATA:    s_axil_rdata <= phy_recfg_wdata_reg;
                        NICODC_QSFP_HDMI_PHY_RECFG_RDATA:    s_axil_rdata <= phy_recfg_rdata_in;
                        default: s_axil_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule
