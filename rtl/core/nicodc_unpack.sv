// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc pixel format unpacker (combinational).
// Unpacks all 9 supported formats (codes 0..8) into internal U0.12 RGB/YUV + U0.8 alpha.
// Bit-exact match to unpack_plane_pixel() in model/src/pipeline.cpp.

module nicodc_unpack (
  input  logic [4:0]  fmt,
  input  logic [31:0] raw0,
  input  logic [31:0] raw1,
  output logic [11:0] out_r,
  output logic [11:0] out_g,
  output logic [11:0] out_b,
  output logic [7:0]  out_a
);

  import nicodc_pkg::*;

  // raw1[21:16] are the 6 ignored LSBs of P010 V16 (MSB-aligned 10-bit in [31:22])
  logic _unused_raw1;
  assign _unused_raw1 = &{1'b0, raw1[21:16]};

  always_comb begin
    out_r = 12'd0;
    out_g = 12'd0;
    out_b = 12'd0;
    out_a = 8'd255;

    case (fmt)
      NICODC_FMT_XRGB8888: begin
        out_r = expand_8_to_12(raw0[23:16]);
        out_g = expand_8_to_12(raw0[15:8]);
        out_b = expand_8_to_12(raw0[7:0]);
        out_a = 8'd255;
      end

      NICODC_FMT_ARGB8888: begin
        out_r = expand_8_to_12(raw0[23:16]);
        out_g = expand_8_to_12(raw0[15:8]);
        out_b = expand_8_to_12(raw0[7:0]);
        out_a = raw0[31:24];
      end

      NICODC_FMT_XBGR8888: begin
        out_r = expand_8_to_12(raw0[7:0]);
        out_g = expand_8_to_12(raw0[15:8]);
        out_b = expand_8_to_12(raw0[23:16]);
        out_a = 8'd255;
      end

      NICODC_FMT_ABGR8888: begin
        out_r = expand_8_to_12(raw0[7:0]);
        out_g = expand_8_to_12(raw0[15:8]);
        out_b = expand_8_to_12(raw0[23:16]);
        out_a = raw0[31:24];
      end

      NICODC_FMT_RGB565: begin
        out_r = expand_5_to_12(raw0[15:11]);
        out_g = expand_6_to_12(raw0[10:5]);
        out_b = expand_5_to_12(raw0[4:0]);
        out_a = 8'd255;
      end

      NICODC_FMT_XRGB2101010: begin
        out_r = expand_10_to_12(raw0[29:20]);
        out_g = expand_10_to_12(raw0[19:10]);
        out_b = expand_10_to_12(raw0[9:0]);
        out_a = 8'd255;
      end

      NICODC_FMT_ARGB2101010: begin
        out_r = expand_10_to_12(raw0[29:20]);
        out_g = expand_10_to_12(raw0[19:10]);
        out_b = expand_10_to_12(raw0[9:0]);
        out_a = expand_2_to_8(raw0[31:30]);
      end

      NICODC_FMT_NV12: begin
        // Y8 in raw0[7:0], U8 in raw1[7:0], V8 in raw1[15:8], shifted left by 4
        out_r = {raw0[7:0],  4'd0};
        out_g = {raw1[7:0],  4'd0};
        out_b = {raw1[15:8], 4'd0};
        out_a = 8'd255;
      end

      NICODC_FMT_P010: begin
        // MSB-aligned 10-bit Y in raw0[15:6], U in raw1[15:6], V in raw1[31:22]
        out_r = {raw0[15:6],  2'd0};
        out_g = {raw1[15:6],  2'd0};
        out_b = {raw1[31:22], 2'd0};
        out_a = 8'd255;
      end

      default: begin
        out_r = 12'd0;
        out_g = 12'd0;
        out_b = 12'd0;
        out_a = 8'd255;
      end
    endcase
  end

endmodule
