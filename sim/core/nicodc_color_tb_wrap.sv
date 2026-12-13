// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// Testbench wrapper instantiating all 8 nicodc pixel/color RTL units
// for side-by-side bit-exact verification against model/src/pipeline.cpp.

module nicodc_color_tb_wrap (
  input  logic               clk,
  input  logic               rst_n,

  // 1. nicodc_unpack
  input  logic [4:0]         unp_fmt,
  input  logic [31:0]        unp_raw0,
  input  logic [31:0]        unp_raw1,
  output logic [11:0]        unp_r,
  output logic [11:0]        unp_g,
  output logic [11:0]        unp_b,
  output logic [7:0]         unp_a,

  // 2. nicodc_csc
  input  logic               csc_ce,
  input  logic               csc_en,
  input  logic               csc_in_valid,
  input  logic [11:0]        csc_in_r,
  input  logic [11:0]        csc_in_g,
  input  logic [11:0]        csc_in_b,
  input  logic [7:0]         csc_in_a,
  input  logic signed [15:0] csc_coeff  [0:8],
  input  logic signed [15:0] csc_offset [0:2],
  output logic               csc_out_valid,
  output logic [11:0]        csc_out_r,
  output logic [11:0]        csc_out_g,
  output logic [11:0]        csc_out_b,
  output logic [7:0]         csc_out_a,

  // 3. nicodc_lut1d
  input  logic               lut_ce,
  input  logic               lut_en,
  input  logic               lut_wr_en,
  input  logic [1:0]         lut_wr_chan,
  input  logic [7:0]         lut_wr_addr,
  input  logic [11:0]        lut_wr_data,
  input  logic               lut_in_valid,
  input  logic [11:0]        lut_in_r,
  input  logic [11:0]        lut_in_g,
  input  logic [11:0]        lut_in_b,
  input  logic [7:0]         lut_in_a,
  output logic               lut_out_valid,
  output logic [11:0]        lut_out_r,
  output logic [11:0]        lut_out_g,
  output logic [11:0]        lut_out_b,
  output logic [7:0]         lut_out_a,

  // 4. nicodc_ctm3x3
  input  logic               ctm_ce,
  input  logic               ctm_en,
  input  logic               ctm_in_valid,
  input  logic [11:0]        ctm_in_r,
  input  logic [11:0]        ctm_in_g,
  input  logic [11:0]        ctm_in_b,
  input  logic [7:0]         ctm_in_a,
  input  logic signed [15:0] ctm_coeff [0:8],
  output logic               ctm_out_valid,
  output logic [11:0]        ctm_out_r,
  output logic [11:0]        ctm_out_g,
  output logic [11:0]        ctm_out_b,
  output logic [7:0]         ctm_out_a,

  // 5. nicodc_compositor
  input  logic               cmp_ce,
  input  logic               cmp_in_valid,
  input  logic [9:0]         cmp_bg_r10,
  input  logic [9:0]         cmp_bg_g10,
  input  logic [9:0]         cmp_bg_b10,
  input  logic               cmp_p_cov   [0:3],
  input  logic [3:0]         cmp_p_zpos  [0:3],
  input  logic [7:0]         cmp_p_alpha [0:3],
  input  logic [1:0]         cmp_p_blend [0:3],
  input  logic [11:0]        cmp_p_r     [0:3],
  input  logic [11:0]        cmp_p_g     [0:3],
  input  logic [11:0]        cmp_p_b     [0:3],
  input  logic [7:0]         cmp_p_a     [0:3],
  output logic               cmp_out_valid,
  output logic [11:0]        cmp_out_r,
  output logic [11:0]        cmp_out_g,
  output logic [11:0]        cmp_out_b,

  // 6. nicodc_dither
  input  logic               dth_ce,
  input  logic               dth_en,
  input  logic [1:0]         dth_out_bpc,
  input  logic               dth_in_valid,
  input  logic [1:0]         dth_x,
  input  logic [1:0]         dth_y,
  input  logic [11:0]        dth_in_r,
  input  logic [11:0]        dth_in_g,
  input  logic [11:0]        dth_in_b,
  output logic               dth_out_valid,
  output logic [9:0]         dth_out_r,
  output logic [9:0]         dth_out_g,
  output logic [9:0]         dth_out_b,

  // 7. nicodc_crc32
  input  logic               crc_en,
  input  logic               crc_frame_start,
  input  logic               crc_pix_valid,
  input  logic [9:0]         crc_in_r,
  input  logic [9:0]         crc_in_g,
  input  logic [9:0]         crc_in_b,
  input  logic               crc_frame_end,
  output logic               crc_valid,
  output logic [31:0]        crc_r,
  output logic [31:0]        crc_g,
  output logic [31:0]        crc_b,

  // 8. nicodc_pattern_gen
  input  logic               pat_ce,
  input  logic               pat_in_valid,
  input  logic [1:0]         pat_mode,
  input  logic [15:0]        pat_param,
  input  logic [15:0]        pat_width,
  input  logic [15:0]        pat_height,
  input  logic [15:0]        pat_x,
  input  logic [15:0]        pat_y,
  input  logic [9:0]         pat_bg_r10,
  input  logic [9:0]         pat_bg_g10,
  input  logic [9:0]         pat_bg_b10,
  output logic               pat_out_valid,
  output logic [11:0]        pat_out_r,
  output logic [11:0]        pat_out_g,
  output logic [11:0]        pat_out_b,
  output logic [7:0]         pat_out_a
);

  nicodc_unpack u_unpack (
    .fmt   (unp_fmt),
    .raw0  (unp_raw0),
    .raw1  (unp_raw1),
    .out_r (unp_r),
    .out_g (unp_g),
    .out_b (unp_b),
    .out_a (unp_a)
  );

  nicodc_csc u_csc (
    .clk       (clk),
    .rst_n     (rst_n),
    .ce        (csc_ce),
    .en        (csc_en),
    .in_valid  (csc_in_valid),
    .in_r      (csc_in_r),
    .in_g      (csc_in_g),
    .in_b      (csc_in_b),
    .in_a      (csc_in_a),
    .coeff     (csc_coeff),
    .offset    (csc_offset),
    .out_valid (csc_out_valid),
    .out_r     (csc_out_r),
    .out_g     (csc_out_g),
    .out_b     (csc_out_b),
    .out_a     (csc_out_a)
  );

  nicodc_lut1d u_lut1d (
    .clk       (clk),
    .rst_n     (rst_n),
    .ce        (lut_ce),
    .en        (lut_en),
    .wr_en     (lut_wr_en),
    .wr_chan   (lut_wr_chan),
    .wr_addr   (lut_wr_addr),
    .wr_data   (lut_wr_data),
    .in_valid  (lut_in_valid),
    .in_r      (lut_in_r),
    .in_g      (lut_in_g),
    .in_b      (lut_in_b),
    .in_a      (lut_in_a),
    .out_valid (lut_out_valid),
    .out_r     (lut_out_r),
    .out_g     (lut_out_g),
    .out_b     (lut_out_b),
    .out_a     (lut_out_a)
  );

  nicodc_ctm3x3 u_ctm3x3 (
    .clk       (clk),
    .rst_n     (rst_n),
    .ce        (ctm_ce),
    .en        (ctm_en),
    .in_valid  (ctm_in_valid),
    .in_r      (ctm_in_r),
    .in_g      (ctm_in_g),
    .in_b      (ctm_in_b),
    .in_a      (ctm_in_a),
    .coeff     (ctm_coeff),
    .out_valid (ctm_out_valid),
    .out_r     (ctm_out_r),
    .out_g     (ctm_out_g),
    .out_b     (ctm_out_b),
    .out_a     (ctm_out_a)
  );

  nicodc_compositor u_compositor (
    .clk       (clk),
    .rst_n     (rst_n),
    .ce        (cmp_ce),
    .in_valid  (cmp_in_valid),
    .bg_r10    (cmp_bg_r10),
    .bg_g10    (cmp_bg_g10),
    .bg_b10    (cmp_bg_b10),
    .p_cov     (cmp_p_cov),
    .p_zpos    (cmp_p_zpos),
    .p_alpha   (cmp_p_alpha),
    .p_blend   (cmp_p_blend),
    .p_r       (cmp_p_r),
    .p_g       (cmp_p_g),
    .p_b       (cmp_p_b),
    .p_a       (cmp_p_a),
    .out_valid (cmp_out_valid),
    .out_r     (cmp_out_r),
    .out_g     (cmp_out_g),
    .out_b     (cmp_out_b)
  );

  nicodc_dither u_dither (
    .clk       (clk),
    .rst_n     (rst_n),
    .ce        (dth_ce),
    .en        (dth_en),
    .out_bpc   (dth_out_bpc),
    .in_valid  (dth_in_valid),
    .x         (dth_x),
    .y         (dth_y),
    .in_r      (dth_in_r),
    .in_g      (dth_in_g),
    .in_b      (dth_in_b),
    .out_valid (dth_out_valid),
    .out_r     (dth_out_r),
    .out_g     (dth_out_g),
    .out_b     (dth_out_b)
  );

  nicodc_crc32 u_crc32 (
    .clk         (clk),
    .rst_n       (rst_n),
    .en          (crc_en),
    .frame_start (crc_frame_start),
    .pix_valid   (crc_pix_valid),
    .in_r        (crc_in_r),
    .in_g        (crc_in_g),
    .in_b        (crc_in_b),
    .frame_end   (crc_frame_end),
    .crc_valid   (crc_valid),
    .crc_r       (crc_r),
    .crc_g       (crc_g),
    .crc_b       (crc_b)
  );

  nicodc_pattern_gen u_pattern_gen (
    .clk           (clk),
    .rst_n         (rst_n),
    .ce            (pat_ce),
    .in_valid      (pat_in_valid),
    .pattern_mode  (pat_mode),
    .pattern_param (pat_param),
    .width         (pat_width),
    .height        (pat_height),
    .x             (pat_x),
    .y             (pat_y),
    .bg_r10        (pat_bg_r10),
    .bg_g10        (pat_bg_g10),
    .bg_b10        (pat_bg_b10),
    .out_valid     (pat_out_valid),
    .out_r         (pat_out_r),
    .out_g         (pat_out_g),
    .out_b         (pat_out_b),
    .out_a         (pat_out_a)
  );

endmodule
