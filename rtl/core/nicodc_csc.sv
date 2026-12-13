// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc YUV-to-RGB Color Space Converter (2-cycle pipeline when ce=1).
// Implements signed S2.12 3x3 matrix with signed pre-offsets, round_half_up_arith(acc, 12),
// and clamp to U0.12 [0, 4095]. Passes pixel through (still 2-cycle aligned) when !en.
// Bit-exact match to apply_csc() in model/src/pipeline.cpp.

module nicodc_csc (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               ce,
  input  logic               en,
  input  logic               in_valid,
  input  logic [11:0]        in_r,
  input  logic [11:0]        in_g,
  input  logic [11:0]        in_b,
  input  logic [7:0]         in_a,
  input  logic signed [15:0] coeff  [0:8],
  input  logic signed [15:0] offset [0:2],
  output logic               out_valid,
  output logic [11:0]        out_r,
  output logic [11:0]        out_g,
  output logic [11:0]        out_b,
  output logic [7:0]         out_a
);

  import nicodc_pkg::*;

  // Stage 1: pre-offset adjustment and 9 signed multiplications (16b x 17b -> 33b)
  logic signed [16:0] v_adj [0:2];
  logic signed [32:0] s1_prod [0:2][0:2];
  logic               s1_valid;
  logic               s1_en;
  logic [11:0]        s1_r, s1_g, s1_b;
  logic [7:0]         s1_a;

  always_comb begin
    v_adj[0] = $signed({5'd0, in_r}) + $signed({offset[0][15], offset[0]});
    v_adj[1] = $signed({5'd0, in_g}) + $signed({offset[1][15], offset[1]});
    v_adj[2] = $signed({5'd0, in_b}) + $signed({offset[2][15], offset[2]});
  end

  // Stage 2 combinational accumulation, rounding, and clamping
  logic signed [39:0] s2_acc [0:2];
  logic [11:0]        s2_res [0:2];

  always_comb begin
    for (int r = 0; r < 3; r = r + 1) begin
      s2_acc[r] = {{7{s1_prod[r][0][32]}}, s1_prod[r][0]} +
                  {{7{s1_prod[r][1][32]}}, s1_prod[r][1]} +
                  {{7{s1_prod[r][2][32]}}, s1_prod[r][2]};
      s2_res[r] = nicodc_clamp_u12(nicodc_round_half_up_s(s2_acc[r], 12));
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid  <= 1'b0;
      s1_en     <= 1'b0;
      s1_r      <= 12'd0;
      s1_g      <= 12'd0;
      s1_b      <= 12'd0;
      s1_a      <= 8'd0;
      for (int r = 0; r < 3; r = r + 1) begin
        for (int c = 0; c < 3; c = c + 1) begin
          s1_prod[r][c] <= 33'sd0;
        end
      end
      out_valid <= 1'b0;
      out_r     <= 12'd0;
      out_g     <= 12'd0;
      out_b     <= 12'd0;
      out_a     <= 8'd0;
    end else if (ce) begin
      // Stage 1
      s1_valid <= in_valid;
      s1_en    <= en;
      s1_r     <= in_r;
      s1_g     <= in_g;
      s1_b     <= in_b;
      s1_a     <= in_a;
      for (int r = 0; r < 3; r = r + 1) begin
        for (int c = 0; c < 3; c = c + 1) begin
          s1_prod[r][c] <= $signed(coeff[r * 3 + c]) * v_adj[c];
        end
      end

      // Stage 2
      out_valid <= s1_valid;
      out_r     <= s1_en ? s2_res[0] : s1_r;
      out_g     <= s1_en ? s2_res[1] : s1_g;
      out_b     <= s1_en ? s2_res[2] : s1_b;
      out_a     <= s1_a;
    end
  end

endmodule
