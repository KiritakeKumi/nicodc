// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// Testbench wrapper instantiating all 5 nicodc DMA / untiler / arbiter / scaler / WB RTL modules

module nicodc_dma_tb_wrap (
  input  logic        clk,
  input  logic        rst_n,

  // ---- 1. Standalone t64k_addr DUT ----
  input  logic [1:0]  addr_modifier,
  input  logic [1:0]  addr_eb_log2,
  input  logic [13:0] addr_x,
  input  logic [13:0] addr_y,
  input  logic [13:0] addr_surf_w,
  input  logic [13:0] addr_surf_h,
  input  logic [15:0] addr_pitch,
  output logic [31:0] addr_byte_offset,

  // ---- 2 & 3. 4x nicodc_plane_fetch + nicodc_axi_rd_arb ----
  input  logic [3:0]  pf_line_start,
  input  logic [13:0] pf_src_y   [0:3],
  input  logic [13:0] pf_src_w   [0:3],
  input  logic [13:0] pf_src_h   [0:3],
  input  logic [4:0]  pf_fmt     [0:3],
  input  logic [1:0]  pf_mod     [0:3],
  input  logic [47:0] pf_fb0     [0:3],
  input  logic [15:0] pf_pitch0  [0:3],
  input  logic [47:0] pf_fb1     [0:3],
  input  logic [15:0] pf_pitch1  [0:3],
  input  logic [3:0]  pf_urgent,

  output logic [3:0]  pf_out_valid,
  input  logic [3:0]  pf_out_ready,
  output logic [31:0] pf_out_raw0 [0:3],
  output logic [31:0] pf_out_raw1 [0:3],
  output logic [3:0]  pf_out_eol,
  output logic [3:0]  pf_line_done,

  // Arbitrated 64-bit AXI4 Read Master (to C++ DRAM model)
  output logic        rd_arvalid,
  input  logic        rd_arready,
  output logic [1:0]  rd_arid,
  output logic [47:0] rd_araddr,
  output logic [7:0]  rd_arlen,
  output logic [2:0]  rd_arsize,
  output logic [1:0]  rd_arburst,
  output logic [3:0]  rd_arqos,

  input  logic        rd_rvalid,
  output logic        rd_rready,
  input  logic [1:0]  rd_rid,
  input  logic [63:0] rd_rdata,
  input  logic        rd_rlast,
  input  logic [1:0]  rd_rresp,

  // ---- 4. nicodc_scaler DUT ----
  input  logic        sc_coeff_wr_en,
  input  logic        sc_coeff_axis,
  input  logic [5:0]  sc_coeff_phase,
  input  logic [2:0]  sc_coeff_tap,
  input  logic [15:0] sc_coeff_data,

  input  logic        sc_frame_start,
  input  logic        sc_scaler_en,
  input  logic        sc_h_en,
  input  logic        sc_v_en,
  input  logic        sc_nearest,
  input  logic [13:0] sc_src_w,
  input  logic [13:0] sc_src_h,
  input  logic [13:0] sc_dst_w,
  input  logic [13:0] sc_dst_h,
  input  logic [19:0] sc_step_x,
  input  logic [19:0] sc_step_y,
  input  logic [7:0]  sc_init_phase_x,
  input  logic [7:0]  sc_init_phase_y,

  output logic        sc_req_line_valid,
  input  logic        sc_req_line_ready,
  output logic [13:0] sc_req_src_y,

  input  logic        sc_in_valid,
  output logic        sc_in_ready,
  input  logic [11:0] sc_in_r,
  input  logic [11:0] sc_in_g,
  input  logic [11:0] sc_in_b,
  input  logic [7:0]  sc_in_a,
  input  logic        sc_in_eol,

  input  logic        sc_dst_line_start,
  input  logic [13:0] sc_dst_y,

  output logic        sc_out_valid,
  input  logic        sc_out_ready,
  output logic [11:0] sc_out_r,
  output logic [11:0] sc_out_g,
  output logic [11:0] sc_out_b,
  output logic [7:0]  sc_out_a,
  output logic        sc_out_eol,

  // ---- 5. nicodc_wb_dma DUT ----
  input  logic        wb_frame_start,
  input  logic        wb_en,
  input  logic        wb_format,
  input  logic [1:0]  wb_out_bpc,
  input  logic [47:0] wb_addr,
  input  logic [15:0] wb_pitch,
  input  logic [13:0] wb_width,
  input  logic [13:0] wb_height,

  input  logic        wb_in_valid,
  output logic        wb_in_ready,
  input  logic [9:0]  wb_in_r,
  input  logic [9:0]  wb_in_g,
  input  logic [9:0]  wb_in_b,
  input  logic        wb_in_eol,
  input  logic        wb_in_eof,

  output logic        wb_busy,
  output logic        wb_done_pulse,
  output logic        wb_err,
  output logic [15:0] wb_lines_written,

  output logic        wb_awvalid,
  input  logic        wb_awready,
  output logic [47:0] wb_awaddr,
  output logic [7:0]  wb_awlen,
  output logic [2:0]  wb_awsize,
  output logic [1:0]  wb_awburst,

  output logic        wb_wvalid,
  input  logic        wb_wready,
  output logic [63:0] wb_wdata,
  output logic [7:0]  wb_wstrb,
  output logic        wb_wlast,

  input  logic        wb_bvalid,
  output logic        wb_bready,
  input  logic [1:0]  wb_bresp
);

  // 1. Standalone t64k address calculator
  nicodc_t64k_addr u_t64k_addr (
    .modifier    (addr_modifier),
    .eb_log2     (addr_eb_log2),
    .x           (addr_x),
    .y           (addr_y),
    .surf_w      (addr_surf_w),
    .surf_h      (addr_surf_h),
    .pitch       (addr_pitch),
    .byte_offset (addr_byte_offset)
  );

  // 2. Four plane fetch engines wired into 3. AXI4 Read Arbiter
  logic [3:0]       s_arvalid;
  logic [3:0]       s_arready;
  logic [3:0][47:0] s_araddr;
  logic [3:0][7:0]  s_arlen;
  logic [3:0][2:0]  s_arsize;
  logic [3:0][1:0]  s_arburst;
  logic [3:0][3:0]  s_arqos;

  logic [3:0]       s_rvalid;
  logic [3:0]       s_rready;
  logic [3:0][63:0] s_rdata;
  logic [3:0]       s_rlast;
  logic [3:0][1:0]  s_rresp;

  genvar i;
  generate
    for (i = 0; i < 4; i++) begin : gen_pf
      nicodc_plane_fetch u_pf (
        .clk        (clk),
        .rst_n      (rst_n),
        .line_start (pf_line_start[i]),
        .src_y      (pf_src_y[i]),
        .src_w      (pf_src_w[i]),
        .src_h      (pf_src_h[i]),
        .fmt        (pf_fmt[i]),
        .modifier   (pf_mod[i]),
        .fb0_addr   (pf_fb0[i]),
        .fb0_pitch  (pf_pitch0[i]),
        .fb1_addr   (pf_fb1[i]),
        .fb1_pitch  (pf_pitch1[i]),
        .urgent     (pf_urgent[i]),
        .out_valid  (pf_out_valid[i]),
        .out_ready  (pf_out_ready[i]),
        .out_raw0   (pf_out_raw0[i]),
        .out_raw1   (pf_out_raw1[i]),
        .out_eol    (pf_out_eol[i]),
        .line_done  (pf_line_done[i]),
        .arvalid    (s_arvalid[i]),
        .arready    (s_arready[i]),
        .araddr     (s_araddr[i]),
        .arlen      (s_arlen[i]),
        .arsize     (s_arsize[i]),
        .arburst    (s_arburst[i]),
        .arqos      (s_arqos[i]),
        .rvalid     (s_rvalid[i]),
        .rready     (s_rready[i]),
        .rdata      (s_rdata[i]),
        .rlast      (s_rlast[i]),
        .rresp      (s_rresp[i])
      );
    end
  endgenerate

  nicodc_axi_rd_arb #(
    .N               (4),
    .MAX_OUTSTANDING (8)
  ) u_rd_arb (
    .clk       (clk),
    .rst_n     (rst_n),
    .s_arvalid (s_arvalid),
    .s_arready (s_arready),
    .s_araddr  (s_araddr),
    .s_arlen   (s_arlen),
    .s_arsize  (s_arsize),
    .s_arburst (s_arburst),
    .s_arqos   (s_arqos),
    .s_rvalid  (s_rvalid),
    .s_rready  (s_rready),
    .s_rdata   (s_rdata),
    .s_rlast   (s_rlast),
    .s_rresp   (s_rresp),
    .m_arvalid (rd_arvalid),
    .m_arready (rd_arready),
    .m_arid    (rd_arid),
    .m_araddr  (rd_araddr),
    .m_arlen   (rd_arlen),
    .m_arsize  (rd_arsize),
    .m_arburst (rd_arburst),
    .m_arqos   (rd_arqos),
    .m_rvalid  (rd_rvalid),
    .m_rready  (rd_rready),
    .m_rid     (rd_rid),
    .m_rdata   (rd_rdata),
    .m_rlast   (rd_rlast),
    .m_rresp   (rd_rresp)
  );

  // 4. Polyphase scaler
  nicodc_scaler #(
    .MAX_DST_W (2048)
  ) u_scaler (
    .clk            (clk),
    .rst_n          (rst_n),
    .coeff_wr_en    (sc_coeff_wr_en),
    .coeff_axis     (sc_coeff_axis),
    .coeff_phase    (sc_coeff_phase),
    .coeff_tap      (sc_coeff_tap),
    .coeff_data     (sc_coeff_data),
    .frame_start    (sc_frame_start),
    .scaler_en      (sc_scaler_en),
    .h_en           (sc_h_en),
    .v_en           (sc_v_en),
    .nearest        (sc_nearest),
    .src_w          (sc_src_w),
    .src_h          (sc_src_h),
    .dst_w          (sc_dst_w),
    .dst_h          (sc_dst_h),
    .step_x         (sc_step_x),
    .step_y         (sc_step_y),
    .init_phase_x   (sc_init_phase_x),
    .init_phase_y   (sc_init_phase_y),
    .req_line_valid (sc_req_line_valid),
    .req_line_ready (sc_req_line_ready),
    .req_src_y      (sc_req_src_y),
    .in_valid       (sc_in_valid),
    .in_ready       (sc_in_ready),
    .in_r           (sc_in_r),
    .in_g           (sc_in_g),
    .in_b           (sc_in_b),
    .in_a           (sc_in_a),
    .in_eol         (sc_in_eol),
    .dst_line_start (sc_dst_line_start),
    .dst_y          (sc_dst_y),
    .out_valid      (sc_out_valid),
    .out_ready      (sc_out_ready),
    .out_r          (sc_out_r),
    .out_g          (sc_out_g),
    .out_b          (sc_out_b),
    .out_a          (sc_out_a),
    .out_eol        (sc_out_eol)
  );

  // 5. Writeback DMA
  nicodc_wb_dma u_wb_dma (
    .clk           (clk),
    .rst_n         (rst_n),
    .frame_start   (wb_frame_start),
    .wb_en         (wb_en),
    .wb_format     (wb_format),
    .out_bpc       (wb_out_bpc),
    .wb_addr       (wb_addr),
    .wb_pitch      (wb_pitch),
    .width         (wb_width),
    .height        (wb_height),
    .in_valid      (wb_in_valid),
    .in_ready      (wb_in_ready),
    .in_r          (wb_in_r),
    .in_g          (wb_in_g),
    .in_b          (wb_in_b),
    .in_eol        (wb_in_eol),
    .in_eof        (wb_in_eof),
    .busy          (wb_busy),
    .done_pulse    (wb_done_pulse),
    .err           (wb_err),
    .lines_written (wb_lines_written),
    .awvalid       (wb_awvalid),
    .awready       (wb_awready),
    .awaddr        (wb_awaddr),
    .awlen         (wb_awlen),
    .awsize        (wb_awsize),
    .awburst       (wb_awburst),
    .wvalid        (wb_wvalid),
    .wready        (wb_wready),
    .wdata         (wb_wdata),
    .wstrb         (wb_wstrb),
    .wlast         (wb_wlast),
    .bvalid        (wb_bvalid),
    .bready        (wb_bready),
    .bresp         (wb_bresp)
  );

endmodule
