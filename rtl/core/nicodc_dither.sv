// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 4x4 Bayer ordered dithering unit (1-cycle pipeline when ce=1).
// Supports BPC8 (code 0), BPC6 (code 1), and BPC10 (code 2).
// Bit-exact match to dither_channel() in model/src/pipeline.cpp.

module nicodc_dither (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        ce,
  input  logic        en,
  input  logic [1:0]  out_bpc,
  input  logic        in_valid,
  input  logic [1:0]  x,
  input  logic [1:0]  y,
  input  logic [11:0] in_r,
  input  logic [11:0] in_g,
  input  logic [11:0] in_b,
  output logic        out_valid,
  output logic [9:0]  out_r,
  output logic [9:0]  out_g,
  output logic [9:0]  out_b
);

  import nicodc_pkg::*;

  // 4x4 Bayer threshold lookup
  function automatic logic [3:0] bayer_val(
    input logic [1:0] px,
    input logic [1:0] py
  );
    case ({py, px})
      4'h0: return 4'd0;
      4'h1: return 4'd8;
      4'h2: return 4'd2;
      4'h3: return 4'd10;
      4'h4: return 4'd12;
      4'h5: return 4'd4;
      4'h6: return 4'd14;
      4'h7: return 4'd6;
      4'h8: return 4'd3;
      4'h9: return 4'd11;
      4'hA: return 4'd1;
      4'hB: return 4'd9;
      4'hC: return 4'd15;
      4'hD: return 4'd7;
      4'hE: return 4'd13;
      4'hF: return 4'd5;
    endcase
  endfunction

  // Single-channel dither matching pipeline.cpp lines 458-481
  function automatic logic [9:0] dither_ch(
    input logic [11:0] val12,
    input logic [3:0]  b,
    input logic        d_en,
    input logic [1:0]  bpc
  );
    logic [8:0]  q8;
    logic [7:0]  out8;
    logic [5:0]  b6;
    logic [6:0]  q6;
    logic [5:0]  out6;

    case (bpc)
      NICODC_BPC_8: begin
        if (d_en) begin
          q8   = 9'(({1'b0, val12} + {9'd0, b}) >> 4);
          out8 = (q8 > 9'd255) ? 8'd255 : q8[7:0];
          return {2'd0, out8};
        end else begin
          return {2'd0, val12[11:4]};
        end
      end

      NICODC_BPC_6: begin
        if (d_en) begin
          b6   = {b, b[3:2]};
          q6   = 7'(({1'b0, val12} + {7'd0, b6}) >> 6);
          out6 = (q6 > 7'd63) ? 6'd63 : q6[5:0];
        end else begin
          out6 = val12[11:6];
        end
        return {2'd0, out6, out6[5:4]};
      end

      NICODC_BPC_10: begin
        return val12[11:2];
      end

      default: begin
        return {2'd0, val12[11:4]};
      end
    endcase
  endfunction

  logic [3:0] b_cur;
  logic [9:0] nxt_r, nxt_g, nxt_b;

  always_comb begin
    b_cur = bayer_val(x, y);
    nxt_r = dither_ch(in_r, b_cur, en, out_bpc);
    nxt_g = dither_ch(in_g, b_cur, en, out_bpc);
    nxt_b = dither_ch(in_b, b_cur, en, out_bpc);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_valid <= 1'b0;
      out_r     <= 10'd0;
      out_g     <= 10'd0;
      out_b     <= 10'd0;
    end else if (ce) begin
      out_valid <= in_valid;
      out_r     <= nxt_r;
      out_g     <= nxt_g;
      out_b     <= nxt_b;
    end
  end

endmodule
