// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc shared pixel datapath types, constants, and fixed-point arithmetic helpers.
// Bit-exact match to spec/fixedpoint/nicodc_fixedpoint.yaml and model/src/pipeline.cpp.

package nicodc_pkg;

  // Pixel formats (matches spec/fixedpoint/nicodc_fixedpoint.yaml)
  localparam logic [4:0] NICODC_FMT_XRGB8888    = 5'd0;
  localparam logic [4:0] NICODC_FMT_ARGB8888    = 5'd1;
  localparam logic [4:0] NICODC_FMT_XBGR8888    = 5'd2;
  localparam logic [4:0] NICODC_FMT_ABGR8888    = 5'd3;
  localparam logic [4:0] NICODC_FMT_RGB565      = 5'd4;
  localparam logic [4:0] NICODC_FMT_XRGB2101010 = 5'd5;
  localparam logic [4:0] NICODC_FMT_ARGB2101010 = 5'd6;
  localparam logic [4:0] NICODC_FMT_NV12        = 5'd7;
  localparam logic [4:0] NICODC_FMT_P010        = 5'd8;

  // Alpha compositor blend modes
  localparam logic [1:0] NICODC_BLEND_PREMULTIPLIED = 2'd0;
  localparam logic [1:0] NICODC_BLEND_COVERAGE      = 2'd1;
  localparam logic [1:0] NICODC_BLEND_NONE          = 2'd2;

  // Output BPC modes
  localparam logic [1:0] NICODC_BPC_8  = 2'd0;
  localparam logic [1:0] NICODC_BPC_6  = 2'd1;
  localparam logic [1:0] NICODC_BPC_10 = 2'd2;

  // Test pattern modes
  localparam logic [1:0] NICODC_PAT_SOLID      = 2'd0;
  localparam logic [1:0] NICODC_PAT_COLOR_BARS = 2'd1;
  localparam logic [1:0] NICODC_PAT_CHECKER    = 2'd2;
  localparam logic [1:0] NICODC_PAT_RAMP       = 2'd3;

  // Exact two's-complement round-half-up arithmetic right shift:
  //   floor((val + 2^(shift-1)) / 2^shift)
  // Bit-exact match to round_half_up_arith() in model/src/pipeline.cpp for all signed values.
  function automatic logic signed [39:0] nicodc_round_half_up_s(
    input logic signed [39:0] val,
    input int unsigned        shift
  );
    logic signed [39:0] half;
    logic signed [39:0] num;
    if (shift == 0) begin
      return val;
    end else begin
      half = 40'sd1 <<< (shift - 1);
      num  = val + half;
      return num >>> shift;
    end
  endfunction

  // Clamp signed value to unsigned 12-bit U0.12 [0, 4095].
  function automatic logic [11:0] nicodc_clamp_u12(
    input logic signed [39:0] val
  );
    if (val < 40'sd0) begin
      return 12'd0;
    end else if (val > 40'sd4095) begin
      return 12'd4095;
    end else begin
      return val[11:0];
    end
  endfunction

  // Clamp signed value to unsigned 8-bit U0.8 [0, 255].
  function automatic logic [7:0] nicodc_clamp_u8(
    input logic signed [39:0] val
  );
    if (val < 40'sd0) begin
      return 8'd0;
    end else if (val > 40'sd255) begin
      return 8'd255;
    end else begin
      return val[7:0];
    end
  endfunction

  // Bit-replication helpers to U0.12 and U0.8 (matching nicodc_fixedpoint.yaml).
  function automatic logic [11:0] expand_5_to_12(input logic [4:0] v);
    return {v, v, v[4:3]};
  endfunction

  function automatic logic [11:0] expand_6_to_12(input logic [5:0] v);
    return {v, v};
  endfunction

  function automatic logic [11:0] expand_8_to_12(input logic [7:0] v);
    return {v, v[7:4]};
  endfunction

  function automatic logic [11:0] expand_10_to_12(input logic [9:0] v);
    return {v, v[9:8]};
  endfunction

  function automatic logic [7:0] expand_2_to_8(input logic [1:0] a);
    return {a, a, a, a};
  endfunction

endpackage
