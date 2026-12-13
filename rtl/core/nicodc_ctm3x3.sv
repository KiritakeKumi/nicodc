// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 3x3 Color Transformation Matrix (2-cycle pipeline when ce=1).
// Implements signed S3.12 3x3 matrix multiply with round_half_up_arith(acc, 12)
// and clamp to U0.12 [0, 4095]. Passes pixel through (2-cycle aligned) when !en.
// Bit-exact match to apply_ctm3x3() in model/src/pipeline.cpp.

module nicodc_ctm3x3 (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               ce,
  input  logic               en,
  input  logic               in_valid,
  input  logic [11:0]        in_r,
  input  logic [11:0]        in_g,
  input  logic [11:0]        in_b,
  input  logic [7:0]         in_a,
  input  logic signed [15:0] coeff [0:8],
  output logic               out_valid,
  output logic [11:0]        out_r,
  output logic [11:0]        out_g,
  output logic [11:0]        out_b,
  output logic [7:0]         out_a
);

  import nicodc_pkg::*;

  // Stage 1: 9 signed multiplications (16b signed x 13b signed -> 29b signed)
  logic signed [12:0] v_in [0:2];
  logic signed [28:0] s1_prod [0:2][0:2];
  logic               s1_valid;
  logic               s1_en;
  logic [11:0]        s1_r, s1_g, s1_b;
  logic [7:0]         s1_a;

  always_comb begin
    v_in[0] = $signed({1'b0, in_r});
    v_in[1] = $signed({1'b0, in_g});
    v_in[2] = $signed({1'b0, in_b});
  end

  // Stage 2: accumulate, round, and clamp
  logic signed [39:0] s2_acc [0:2];
  logic [11:0]        s2_res [0:2];

  always_comb begin
    for (int r = 0; r < 3; r = r + 1) begin
      s2_acc[r] = {{11{s1_prod[r][0][28]}}, s1_prod[r][0]} +
                  {{11{s1_prod[r][1][28]}}, s1_prod[r][1]} +
                  {{11{s1_prod[r][2][28]}}, s1_prod[r][2]};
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
          s1_prod[r][c] <= 29'sd0;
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
          s1_prod[r][c] <= $signed(coeff[r * 3 + c]) * v_in[c];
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
