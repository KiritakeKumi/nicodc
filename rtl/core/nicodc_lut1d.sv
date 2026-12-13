// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 256-entry x 12-bit x 3-channel piecewise-linear 1D LUT (3-cycle pipeline when ce=1).
// Uses even/odd banked synchronous 2P RAM primitives (128x12 even + 128x12 odd per channel):
//   Stage 1: fetch lut[idx] and lut[min(255, idx+1)] synchronously from nicodc_prim_ram_2p
//   Stage 2: select (y0, y1) and register y0 + signed delta = y1 - y0
//   Stage 3: piecewise-linear interpolation y0 + round_half_up_arith(delta * frac, 4) + clamp
// Power-on identity is populated by a 128-cycle post-reset hardware init FSM with zero-latency
// identity read bypass for uninitialized addresses (zero `initial` blocks; 100% safe under
// randomized SRAM power-on states).
// Bit-exact match to apply_lut1d() in model/src/pipeline.cpp.

module nicodc_lut1d (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        ce,
  input  logic        en,
  input  logic        wr_en,
  input  logic [1:0]  wr_chan,  // 0=R, 1=G, 2=B, 3=ALL
  input  logic [7:0]  wr_addr,
  input  logic [11:0] wr_data,
  input  logic        in_valid,
  input  logic [11:0] in_r,
  input  logic [11:0] in_g,
  input  logic [11:0] in_b,
  input  logic [7:0]  in_a,
  output logic        out_valid,
  output logic [11:0] out_r,
  output logic [11:0] out_g,
  output logic [11:0] out_b,
  output logic [7:0]  out_a,
  input  logic        dft_mbist_en = 1'b0
);

  import nicodc_pkg::*;

  // =========================================================================
  // Post-reset 128-cycle hardware identity-init FSM (replaces non-synthesizable initial)
  // =========================================================================
  logic         init_done;
  logic [6:0]   init_cnt;
  logic [127:0] sw_touched;

  wire [6:0] wr_idx    = wr_addr[7:1];
  wire       wr_is_odd = wr_addr[0];
  wire       wr_r      = wr_en && (wr_chan == 2'd0 || wr_chan == 2'd3);
  wire       wr_g      = wr_en && (wr_chan == 2'd1 || wr_chan == 2'd3);
  wire       wr_b      = wr_en && (wr_chan == 2'd2 || wr_chan == 2'd3);

  wire sw_first_touch  = wr_en && !init_done && (wr_idx >= init_cnt) && !sw_touched[wr_idx];
  wire init_step_en    = !init_done && !wr_en;
  wire init_do_write   = init_step_en && !sw_touched[init_cnt];

  wire [6:0]  ram_wr_addr = wr_en ? wr_idx : init_cnt;
  wire [11:0] id_wr_even  = expand_8_to_12({ram_wr_addr, 1'b0});
  wire [11:0] id_wr_odd   = expand_8_to_12({ram_wr_addr, 1'b1});

  wire        re_we = (wr_r && !wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] re_wd = (wr_r && !wr_is_odd) ? wr_data : id_wr_even;
  wire        ro_we = (wr_r &&  wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] ro_wd = (wr_r &&  wr_is_odd) ? wr_data : id_wr_odd;

  wire        ge_we = (wr_g && !wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] ge_wd = (wr_g && !wr_is_odd) ? wr_data : id_wr_even;
  wire        go_we = (wr_g &&  wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] go_wd = (wr_g &&  wr_is_odd) ? wr_data : id_wr_odd;

  wire        be_we = (wr_b && !wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] be_wd = (wr_b && !wr_is_odd) ? wr_data : id_wr_even;
  wire        bo_we = (wr_b &&  wr_is_odd) || sw_first_touch || init_do_write;
  wire [11:0] bo_wd = (wr_b &&  wr_is_odd) ? wr_data : id_wr_odd;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      init_done  <= 1'b0;
      init_cnt   <= 7'd0;
      sw_touched <= 128'd0;
    end else begin
      if (sw_first_touch) begin
        sw_touched[wr_idx] <= 1'b1;
      end
      if (init_step_en) begin
        if (init_cnt == 7'd127) begin
          init_done <= 1'b1;
        end else begin
          init_cnt <= init_cnt + 7'd1;
        end
      end
    end
  end

  // =========================================================================
  // Bank read address computation for simultaneous lut[idx] and lut[min(255, idx+1)]
  // =========================================================================
  logic [7:0] r_idx, g_idx, b_idx;
  logic [6:0] r_addr_e, r_addr_o;
  logic [6:0] g_addr_e, g_addr_o;
  logic [6:0] b_addr_e, b_addr_o;

  always_comb begin
    r_idx    = in_r[11:4];
    g_idx    = in_g[11:4];
    b_idx    = in_b[11:4];

    r_addr_o = r_idx[7:1];
    r_addr_e = (!r_idx[0]) ? r_idx[7:1] : ((r_idx == 8'd255) ? 7'd127 : (r_idx[7:1] + 7'd1));

    g_addr_o = g_idx[7:1];
    g_addr_e = (!g_idx[0]) ? g_idx[7:1] : ((g_idx == 8'd255) ? 7'd127 : (g_idx[7:1] + 7'd1));

    b_addr_o = b_idx[7:1];
    b_addr_e = (!b_idx[0]) ? b_idx[7:1] : ((b_idx == 8'd255) ? 7'd127 : (b_idx[7:1] + 7'd1));
  end

  // =========================================================================
  // Even/odd banked LUT memories via vendor-neutral/ICS55 2P RAM primitive
  // =========================================================================
  logic [11:0] s1_r_e_ram, s1_r_o_ram;
  logic [11:0] s1_g_e_ram, s1_g_o_ram;
  logic [11:0] s1_b_e_ram, s1_b_o_ram;

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_r_even (
    .wr_clk       (clk),
    .wr_en        (re_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (re_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (r_addr_e),
    .rd_data      (s1_r_e_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_r_odd (
    .wr_clk       (clk),
    .wr_en        (ro_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (ro_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (r_addr_o),
    .rd_data      (s1_r_o_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_g_even (
    .wr_clk       (clk),
    .wr_en        (ge_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (ge_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (g_addr_e),
    .rd_data      (s1_g_e_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_g_odd (
    .wr_clk       (clk),
    .wr_en        (go_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (go_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (g_addr_o),
    .rd_data      (s1_g_o_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_b_even (
    .wr_clk       (clk),
    .wr_en        (be_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (be_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (b_addr_e),
    .rd_data      (s1_b_e_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (128),
    .DATA_W        (12),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_mem_b_odd (
    .wr_clk       (clk),
    .wr_en        (bo_we),
    .wr_addr      (ram_wr_addr),
    .wr_data      (bo_wd),
    .rd_clk       (clk),
    .rd_en        (ce),
    .rd_addr      (b_addr_o),
    .rd_data      (s1_b_o_ram),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  // Stage 1 metadata registers (including cycle-0 identity read override)
  logic        s1_valid, s1_en;
  logic        s1_r_odd, s1_r_last;
  logic        s1_g_odd, s1_g_last;
  logic        s1_b_odd, s1_b_last;
  logic [3:0]  s1_r_frac, s1_g_frac, s1_b_frac;
  logic [11:0] s1_in_r, s1_in_g, s1_in_b;
  logic [7:0]  s1_in_a;

  logic        s1_r_e_id_sel, s1_r_o_id_sel;
  logic        s1_g_e_id_sel, s1_g_o_id_sel;
  logic        s1_b_e_id_sel, s1_b_o_id_sel;
  logic [6:0]  s1_r_addr_e, s1_r_addr_o;
  logic [6:0]  s1_g_addr_e, s1_g_addr_o;
  logic [6:0]  s1_b_addr_e, s1_b_addr_o;

  // Stage 2 registers (breaks RAM Q -> multiplier path)
  logic               s2_valid, s2_en;
  logic [11:0]        s2_y0_r, s2_y0_g, s2_y0_b;
  logic signed [12:0] s2_delta_r, s2_delta_g, s2_delta_b;
  logic [3:0]         s2_r_frac, s2_g_frac, s2_b_frac;
  logic [11:0]        s2_in_r, s2_in_g, s2_in_b;
  logic [7:0]         s2_in_a;

  // Stage 2 combinational y0/y1/delta selection
  logic [11:0]        s1_r_e, s1_r_o;
  logic [11:0]        s1_g_e, s1_g_o;
  logic [11:0]        s1_b_e, s1_b_o;
  logic [11:0]        c_y0_r, c_y1_r, c_y0_g, c_y1_g, c_y0_b, c_y1_b;
  logic signed [12:0] c_delta_r, c_delta_g, c_delta_b;

  always_comb begin
    s1_r_e    = s1_r_e_id_sel ? expand_8_to_12({s1_r_addr_e, 1'b0}) : s1_r_e_ram;
    s1_r_o    = s1_r_o_id_sel ? expand_8_to_12({s1_r_addr_o, 1'b1}) : s1_r_o_ram;
    s1_g_e    = s1_g_e_id_sel ? expand_8_to_12({s1_g_addr_e, 1'b0}) : s1_g_e_ram;
    s1_g_o    = s1_g_o_id_sel ? expand_8_to_12({s1_g_addr_o, 1'b1}) : s1_g_o_ram;
    s1_b_e    = s1_b_e_id_sel ? expand_8_to_12({s1_b_addr_e, 1'b0}) : s1_b_e_ram;
    s1_b_o    = s1_b_o_id_sel ? expand_8_to_12({s1_b_addr_o, 1'b1}) : s1_b_o_ram;

    c_y0_r    = s1_r_odd  ? s1_r_o : s1_r_e;
    c_y1_r    = s1_r_last ? s1_r_o : (s1_r_odd ? s1_r_e : s1_r_o);
    c_delta_r = $signed({1'b0, c_y1_r}) - $signed({1'b0, c_y0_r});

    c_y0_g    = s1_g_odd  ? s1_g_o : s1_g_e;
    c_y1_g    = s1_g_last ? s1_g_o : (s1_g_odd ? s1_g_e : s1_g_o);
    c_delta_g = $signed({1'b0, c_y1_g}) - $signed({1'b0, c_y0_g});

    c_y0_b    = s1_b_odd  ? s1_b_o : s1_b_e;
    c_y1_b    = s1_b_last ? s1_b_o : (s1_b_odd ? s1_b_e : s1_b_o);
    c_delta_b = $signed({1'b0, c_y1_b}) - $signed({1'b0, c_y0_b});
  end

  // Stage 3 combinational interpolation (compact 18-bit arithmetic, bit-exact to model)
  function automatic logic [11:0] interp_from_delta(
    input logic [11:0]        y0,
    input logic signed [12:0] delta,
    input logic [3:0]         frac
  );
    logic signed [17:0] prod;
    logic signed [17:0] prod_rnd;
    logic signed [14:0] step;
    logic signed [14:0] sum;
    prod     = delta * $signed({1'b0, frac});
    prod_rnd = prod + 18'sd8;
    step     = 15'(prod_rnd >>> 4);
    sum      = $signed({3'd0, y0}) + step;
    if (sum < 15'sd0)         return 12'd0;
    else if (sum > 15'sd4095) return 12'd4095;
    else                      return sum[11:0];
  endfunction

  logic [11:0] s3_interp_r, s3_interp_g, s3_interp_b;
  always_comb begin
    s3_interp_r = interp_from_delta(s2_y0_r, s2_delta_r, s2_r_frac);
    s3_interp_g = interp_from_delta(s2_y0_g, s2_delta_g, s2_g_frac);
    s3_interp_b = interp_from_delta(s2_y0_b, s2_delta_b, s2_b_frac);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s1_valid      <= 1'b0;  s1_en      <= 1'b0;
      s1_r_odd      <= 1'b0;  s1_r_last  <= 1'b0;
      s1_g_odd      <= 1'b0;  s1_g_last  <= 1'b0;
      s1_b_odd      <= 1'b0;  s1_b_last  <= 1'b0;
      s1_r_frac     <= 4'd0;  s1_g_frac  <= 4'd0;  s1_b_frac <= 4'd0;
      s1_in_r       <= 12'd0; s1_in_g    <= 12'd0; s1_in_b   <= 12'd0; s1_in_a <= 8'd0;
      s1_r_e_id_sel <= 1'b1;  s1_r_o_id_sel <= 1'b1;
      s1_g_e_id_sel <= 1'b1;  s1_g_o_id_sel <= 1'b1;
      s1_b_e_id_sel <= 1'b1;  s1_b_o_id_sel <= 1'b1;
      s1_r_addr_e   <= 7'd0;  s1_r_addr_o   <= 7'd0;
      s1_g_addr_e   <= 7'd0;  s1_g_addr_o   <= 7'd0;
      s1_b_addr_e   <= 7'd0;  s1_b_addr_o   <= 7'd0;

      s2_valid      <= 1'b0;  s2_en      <= 1'b0;
      s2_y0_r       <= 12'd0; s2_y0_g    <= 12'd0; s2_y0_b    <= 12'd0;
      s2_delta_r    <= 13'sd0; s2_delta_g <= 13'sd0; s2_delta_b <= 13'sd0;
      s2_r_frac     <= 4'd0;  s2_g_frac  <= 4'd0;  s2_b_frac  <= 4'd0;
      s2_in_r       <= 12'd0; s2_in_g    <= 12'd0; s2_in_b    <= 12'd0; s2_in_a <= 8'd0;

      out_valid     <= 1'b0;
      out_r         <= 12'd0; out_g      <= 12'd0; out_b      <= 12'd0; out_a   <= 8'd0;
    end else if (ce) begin
      // Stage 1 metadata
      s1_valid      <= in_valid;
      s1_en         <= en;
      s1_r_odd      <= r_idx[0];
      s1_r_last     <= (r_idx == 8'd255);
      s1_g_odd      <= g_idx[0];
      s1_g_last     <= (g_idx == 8'd255);
      s1_b_odd      <= b_idx[0];
      s1_b_last     <= (b_idx == 8'd255);
      s1_r_frac     <= in_r[3:0];
      s1_g_frac     <= in_g[3:0];
      s1_b_frac     <= in_b[3:0];
      s1_in_r       <= in_r;
      s1_in_g       <= in_g;
      s1_in_b       <= in_b;
      s1_in_a       <= in_a;
      s1_r_e_id_sel <= !init_done && (r_addr_e >= init_cnt) && !sw_touched[r_addr_e];
      s1_r_o_id_sel <= !init_done && (r_addr_o >= init_cnt) && !sw_touched[r_addr_o];
      s1_g_e_id_sel <= !init_done && (g_addr_e >= init_cnt) && !sw_touched[g_addr_e];
      s1_g_o_id_sel <= !init_done && (g_addr_o >= init_cnt) && !sw_touched[g_addr_o];
      s1_b_e_id_sel <= !init_done && (b_addr_e >= init_cnt) && !sw_touched[b_addr_e];
      s1_b_o_id_sel <= !init_done && (b_addr_o >= init_cnt) && !sw_touched[b_addr_o];
      s1_r_addr_e   <= r_addr_e;
      s1_r_addr_o   <= r_addr_o;
      s1_g_addr_e   <= g_addr_e;
      s1_g_addr_o   <= g_addr_o;
      s1_b_addr_e   <= b_addr_e;
      s1_b_addr_o   <= b_addr_o;

      // Stage 2: y0 & delta registered
      s2_valid      <= s1_valid;
      s2_en         <= s1_en;
      s2_y0_r       <= c_y0_r;
      s2_y0_g       <= c_y0_g;
      s2_y0_b       <= c_y0_b;
      s2_delta_r    <= c_delta_r;
      s2_delta_g    <= c_delta_g;
      s2_delta_b    <= c_delta_b;
      s2_r_frac     <= s1_r_frac;
      s2_g_frac     <= s1_g_frac;
      s2_b_frac     <= s1_b_frac;
      s2_in_r       <= s1_in_r;
      s2_in_g       <= s1_in_g;
      s2_in_b       <= s1_in_b;
      s2_in_a       <= s1_in_a;

      // Stage 3: interpolated output
      out_valid     <= s2_valid;
      out_r         <= s2_en ? s3_interp_r : s2_in_r;
      out_g         <= s2_en ? s3_interp_g : s2_in_g;
      out_b         <= s2_en ? s3_interp_b : s2_in_b;
      out_a         <= s2_in_a;
    end
  end

endmodule
