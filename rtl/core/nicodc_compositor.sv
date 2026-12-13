// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 4-plane zpos-sorted alpha compositor (9-cycle pipeline when ce=1).
// Stage S (1 cyc): precomputes per-plane blend weights (ga256, eff_a256, inv weights)
//                  and sorts the 4 planes ascending by (zpos, plane_id).
// Stages 0..3 (2 cyc each = 8 cyc):
//   - Sub-stage M: single 12x9 DSP multiply (p_fg = fg * w_fg, p_bg = bg * w_bg)
//   - Sub-stage A: rounding shift + add + clamp to 12-bit
// Achieves >250 MHz Fmax on Arria 10 Slow corner; bit-exact to model/src/pipeline.cpp.

module nicodc_compositor (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        ce,
  input  logic        in_valid,
  input  logic [9:0]  bg_r10,
  input  logic [9:0]  bg_g10,
  input  logic [9:0]  bg_b10,
  input  logic        p_cov   [0:3],
  input  logic [3:0]  p_zpos  [0:3],
  input  logic [7:0]  p_alpha [0:3],
  input  logic [1:0]  p_blend [0:3],
  input  logic [11:0] p_r     [0:3],
  input  logic [11:0] p_g     [0:3],
  input  logic [11:0] p_b     [0:3],
  input  logic [7:0]  p_a     [0:3],
  output logic        out_valid,
  output logic [11:0] out_r,
  output logic [11:0] out_g,
  output logic [11:0] out_b
);

  import nicodc_pkg::*;

  typedef struct packed {
    logic        cov;
    logic        is_premul;
    logic [8:0]  w_fg;
    logic [8:0]  w_bg;
    logic [11:0] r;
    logic [11:0] g;
    logic [11:0] b;
  } plane_data_t;

  typedef struct packed {
    logic [5:0]  key;  // {zpos[3:0], plane_id[1:0]}
    plane_data_t data;
  } sort_item_t;

  // Stage S combinational: precompute blend weights & 4-element sorting network
  sort_item_t in_item [0:3];
  sort_item_t l1_0, l1_1, l1_2, l1_3;
  sort_item_t l2_0, l2_1, l2_2, l2_3;
  sort_item_t sorted  [0:3];

  always_comb begin
    for (int i = 0; i < 4; i = i + 1) begin
      logic [8:0] ga256, pa256, eff_a256, inv_eff_a256, inv_ga256;
      ga256        = {1'b0, p_alpha[i]} + {8'd0, p_alpha[i][7]};
      pa256        = {1'b0, p_a[i]}     + {8'd0, p_a[i][7]};
      eff_a256     = 9'((({8'd0, pa256} * {8'd0, ga256}) + 17'd128) >> 8);
      inv_eff_a256 = 9'd256 - eff_a256;
      inv_ga256    = 9'd256 - ga256;

      in_item[i].key      = {p_zpos[i], i[1:0]};
      in_item[i].data.cov = p_cov[i];
      in_item[i].data.r   = p_r[i];
      in_item[i].data.g   = p_g[i];
      in_item[i].data.b   = p_b[i];

      case (p_blend[i])
        NICODC_BLEND_PREMULTIPLIED: begin
          in_item[i].data.is_premul = 1'b1;
          in_item[i].data.w_fg      = ga256;
          in_item[i].data.w_bg      = inv_eff_a256;
        end
        NICODC_BLEND_COVERAGE: begin
          in_item[i].data.is_premul = 1'b0;
          in_item[i].data.w_fg      = eff_a256;
          in_item[i].data.w_bg      = inv_eff_a256;
        end
        NICODC_BLEND_NONE: begin
          in_item[i].data.is_premul = 1'b0;
          in_item[i].data.w_fg      = ga256;
          in_item[i].data.w_bg      = inv_ga256;
        end
        default: begin
          in_item[i].data.is_premul = 1'b0;
          in_item[i].data.w_fg      = ga256;
          in_item[i].data.w_bg      = inv_ga256;
        end
      endcase
    end

    if (in_item[0].key <= in_item[1].key) begin l1_0 = in_item[0]; l1_1 = in_item[1]; end
    else                                   begin l1_0 = in_item[1]; l1_1 = in_item[0]; end

    if (in_item[2].key <= in_item[3].key) begin l1_2 = in_item[2]; l1_3 = in_item[3]; end
    else                                   begin l1_2 = in_item[3]; l1_3 = in_item[2]; end

    if (l1_0.key <= l1_2.key) begin l2_0 = l1_0; l2_2 = l1_2; end
    else                      begin l2_0 = l1_2; l2_2 = l1_0; end

    if (l1_1.key <= l1_3.key) begin l2_1 = l1_1; l2_3 = l1_3; end
    else                      begin l2_1 = l1_3; l2_3 = l1_1; end

    sorted[0] = l2_0;
    if (l2_1.key <= l2_2.key) begin sorted[1] = l2_1; sorted[2] = l2_2; end
    else                      begin sorted[1] = l2_2; sorted[2] = l2_1; end
    sorted[3] = l2_3;
  end

  // Sub-stage A helper: combine registered products p_fg, p_bg (pure add + clamp)
  function automatic logic [11:0] finish_blend(
    input logic [11:0] bg_bypass,
    input logic [20:0] p_fg,
    input logic [20:0] p_bg,
    input logic        is_premul,
    input logic        cov
  );
    logic [12:0] fg_s, bg_s;
    logic [13:0] sum, q;
    if (!cov) begin
      return bg_bypass;
    end else if (is_premul) begin
      fg_s = 13'((p_fg + 21'd128) >> 8);
      bg_s = 13'((p_bg + 21'd128) >> 8);
      sum  = {1'b0, fg_s} + {1'b0, bg_s};
      return (sum > 14'd4095) ? 12'd4095 : sum[11:0];
    end else begin
      q = 14'(({1'b0, p_fg} + {1'b0, p_bg} + 22'd128) >> 8);
      return (q > 14'd4095) ? 12'd4095 : q[11:0];
    end
  endfunction

  // Stage S registers (sorted planes + expanded BG)
  logic        ss_valid;
  logic [11:0] ss_bg_r, ss_bg_g, ss_bg_b;
  plane_data_t ss_p0, ss_p1, ss_p2, ss_p3;

  // 4 identical 2-cycle blend stages (k = 0..3)
  logic        m_valid [0:3];
  logic        m_cov   [0:3];
  logic        m_prem  [0:3];
  logic [11:0] m_bg_r  [0:3], m_bg_g  [0:3], m_bg_b  [0:3];
  logic [20:0] m_pfg_r [0:3], m_pfg_g [0:3], m_pfg_b [0:3];
  logic [20:0] m_pbg_r [0:3], m_pbg_g [0:3], m_pbg_b [0:3];

  logic        a_valid [0:3];
  logic [11:0] a_r     [0:3], a_g     [0:3], a_b     [0:3];

  // Carried remaining planes through each M and A stage
  plane_data_t m0_p1, m0_p2, m0_p3;
  plane_data_t a0_p1, a0_p2, a0_p3;
  plane_data_t m1_p2, m1_p3;
  plane_data_t a1_p2, a1_p3;
  plane_data_t m2_p3;
  plane_data_t a2_p3;

  // Stage inputs muxed cleanly
  logic [11:0] in_bg_r [0:3], in_bg_g [0:3], in_bg_b [0:3];
  plane_data_t in_pl   [0:3];
  logic        in_vld  [0:3];

  always_comb begin
    in_vld[0]  = ss_valid;  in_bg_r[0] = ss_bg_r; in_bg_g[0] = ss_bg_g; in_bg_b[0] = ss_bg_b; in_pl[0] = ss_p0;
    in_vld[1]  = a_valid[0]; in_bg_r[1] = a_r[0];  in_bg_g[1] = a_g[0];  in_bg_b[1] = a_b[0];  in_pl[1] = a0_p1;
    in_vld[2]  = a_valid[1]; in_bg_r[2] = a_r[1];  in_bg_g[2] = a_g[1];  in_bg_b[2] = a_b[1];  in_pl[2] = a1_p2;
    in_vld[3]  = a_valid[2]; in_bg_r[3] = a_r[2];  in_bg_g[3] = a_g[2];  in_bg_b[3] = a_b[2];  in_pl[3] = a2_p3;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ss_valid <= 1'b0;
      ss_bg_r  <= 12'd0; ss_bg_g <= 12'd0; ss_bg_b <= 12'd0;
      ss_p0    <= '0;    ss_p1   <= '0;    ss_p2   <= '0; ss_p3 <= '0;
      m0_p1 <= '0; m0_p2 <= '0; m0_p3 <= '0;
      a0_p1 <= '0; a0_p2 <= '0; a0_p3 <= '0;
      m1_p2 <= '0; m1_p3 <= '0;
      a1_p2 <= '0; a1_p3 <= '0;
      m2_p3 <= '0;
      a2_p3 <= '0;
      for (int k = 0; k < 4; k++) begin
        m_valid[k] <= 1'b0;  m_cov[k]   <= 1'b0;  m_prem[k]  <= 1'b0;
        m_bg_r[k]  <= 12'd0; m_bg_g[k]  <= 12'd0; m_bg_b[k]  <= 12'd0;
        m_pfg_r[k] <= 21'd0; m_pfg_g[k] <= 21'd0; m_pfg_b[k] <= 21'd0;
        m_pbg_r[k] <= 21'd0; m_pbg_g[k] <= 21'd0; m_pbg_b[k] <= 21'd0;
        a_valid[k] <= 1'b0;
        a_r[k]     <= 12'd0; a_g[k]     <= 12'd0; a_b[k]     <= 12'd0;
      end
    end else if (ce) begin
      // Stage S: register sorted planes & background
      ss_valid <= in_valid;
      ss_bg_r  <= expand_10_to_12(bg_r10);
      ss_bg_g  <= expand_10_to_12(bg_g10);
      ss_bg_b  <= expand_10_to_12(bg_b10);
      ss_p0    <= sorted[0].data;
      ss_p1    <= sorted[1].data;
      ss_p2    <= sorted[2].data;
      ss_p3    <= sorted[3].data;

      // Carry remaining planes across M and A sub-stages
      m0_p1 <= ss_p1; m0_p2 <= ss_p2; m0_p3 <= ss_p3;
      a0_p1 <= m0_p1; a0_p2 <= m0_p2; a0_p3 <= m0_p3;
      m1_p2 <= a0_p2; m1_p3 <= a0_p3;
      a1_p2 <= m1_p2; a1_p3 <= m1_p3;
      m2_p3 <= a1_p3;
      a2_p3 <= m2_p3;

      for (int k = 0; k < 4; k++) begin
        // Sub-stage M: multiply only (maps directly to Arria 10 DSP)
        m_valid[k] <= in_vld[k];
        m_cov[k]   <= in_pl[k].cov;
        m_prem[k]  <= in_pl[k].is_premul;
        m_bg_r[k]  <= in_bg_r[k];
        m_bg_g[k]  <= in_bg_g[k];
        m_bg_b[k]  <= in_bg_b[k];
        m_pfg_r[k] <= {9'd0, in_pl[k].r}  * {12'd0, in_pl[k].w_fg};
        m_pfg_g[k] <= {9'd0, in_pl[k].g}  * {12'd0, in_pl[k].w_fg};
        m_pfg_b[k] <= {9'd0, in_pl[k].b}  * {12'd0, in_pl[k].w_fg};
        m_pbg_r[k] <= {9'd0, in_bg_r[k]}  * {12'd0, in_pl[k].w_bg};
        m_pbg_g[k] <= {9'd0, in_bg_g[k]}  * {12'd0, in_pl[k].w_bg};
        m_pbg_b[k] <= {9'd0, in_bg_b[k]}  * {12'd0, in_pl[k].w_bg};

        // Sub-stage A: add + round + clamp
        a_valid[k] <= m_valid[k];
        a_r[k]     <= finish_blend(m_bg_r[k], m_pfg_r[k], m_pbg_r[k], m_prem[k], m_cov[k]);
        a_g[k]     <= finish_blend(m_bg_g[k], m_pfg_g[k], m_pbg_g[k], m_prem[k], m_cov[k]);
        a_b[k]     <= finish_blend(m_bg_b[k], m_pfg_b[k], m_pbg_b[k], m_prem[k], m_cov[k]);
      end
    end
  end

  assign out_valid = a_valid[3];
  assign out_r     = a_r[3];
  assign out_g     = a_g[3];
  assign out_b     = a_b[3];

endmodule
