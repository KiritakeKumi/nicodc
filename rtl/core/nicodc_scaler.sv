// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 2-pass separable polyphase FIR scaler (PLANE2)
// Horizontal 8-tap / 64-phase + Vertical 4-tap / 64-phase, S1.10 signed coefficients,
// U4.16 step, U0.8 initial phase, clamp-to-edge border handling, 4-line ring buffer.
// Bit-exact equivalent to scale_plane_surface() in model/src/pipeline.cpp.

module nicodc_scaler #(
  parameter int MAX_DST_W = 2048
) (
  input  logic        clk,
  input  logic        rst_n,

  // Polyphase coefficient RAM write port
  input  logic        coeff_wr_en,
  input  logic        coeff_axis,   // 0 = Horizontal (8 taps), 1 = Vertical (4 taps)
  input  logic [5:0]  coeff_phase,
  input  logic [2:0]  coeff_tap,
  input  logic [15:0] coeff_data,   // Signed S1.10 in [11:0]

  // Frame configuration
  input  logic        frame_start,
  input  logic        scaler_en,
  input  logic        h_en,
  input  logic        v_en,
  input  logic        nearest,
  input  logic [13:0] src_w,
  input  logic [13:0] src_h,
  input  logic [13:0] dst_w,
  input  logic [13:0] dst_h,
  input  logic [19:0] step_x,
  input  logic [19:0] step_y,
  input  logic [7:0]  init_phase_x,
  input  logic [7:0]  init_phase_y,

  // Upstream source-line request + pixel stream (U0.12 RGB + U0.8 A)
  output logic        req_line_valid,
  input  logic        req_line_ready,
  output logic [13:0] req_src_y,

  input  logic        in_valid,
  output logic        in_ready,
  input  logic [11:0] in_r,
  input  logic [11:0] in_g,
  input  logic [11:0] in_b,
  input  logic [7:0]  in_a,
  input  logic        in_eol,

  // Downstream scaled-line output
  input  logic        dst_line_start,
  input  logic [13:0] dst_y,

  output logic        out_valid,
  input  logic        out_ready,
  output logic [11:0] out_r,
  output logic [11:0] out_g,
  output logic [11:0] out_b,
  output logic [7:0]  out_a,
  output logic        out_eol,

  input  logic        dft_mbist_en = 1'b0
);

  localparam int DST_AW = (MAX_DST_W > 1) ? $clog2(MAX_DST_W) : 1;

  // Coefficient memories (8 x 64 x 12b for H, 4 x 64 x 12b for V)
  // Populated by a 64-cycle post-reset hardware init FSM with zero-latency default read bypass
  // (zero `initial` blocks; safe under randomized SRAM power-on states).
  logic signed [11:0] h_coeff_ram [0:7][0:63];
  logic signed [11:0] v_coeff_ram [0:3][0:63];

  logic        coeff_init_done;
  logic [5:0]  coeff_init_cnt;
  logic [63:0] h_sw_touched;
  logic [63:0] v_sw_touched;

  wire h_wr_en       = coeff_wr_en && !coeff_axis;
  wire v_wr_en       = coeff_wr_en &&  coeff_axis;
  wire h_first_touch = h_wr_en && !coeff_init_done && (coeff_phase >= coeff_init_cnt) && !h_sw_touched[coeff_phase];
  wire v_first_touch = v_wr_en && !coeff_init_done && (coeff_phase >= coeff_init_cnt) && !v_sw_touched[coeff_phase];
  wire c_init_step   = !coeff_init_done && !coeff_wr_en;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      coeff_init_done <= 1'b0;
      coeff_init_cnt  <= 6'd0;
      h_sw_touched    <= 64'd0;
      v_sw_touched    <= 64'd0;
    end else begin
      if (h_first_touch) h_sw_touched[coeff_phase] <= 1'b1;
      if (v_first_touch) v_sw_touched[coeff_phase] <= 1'b1;
      if (c_init_step) begin
        if (coeff_init_cnt == 6'd63) begin
          coeff_init_done <= 1'b1;
        end else begin
          coeff_init_cnt <= coeff_init_cnt + 6'd1;
        end
      end
    end
  end

  always_ff @(posedge clk) begin
    if (h_wr_en) begin
      if (h_first_touch) begin
        for (int t = 0; t < 8; t++) begin
          h_coeff_ram[t][coeff_phase] <= (t == int'(coeff_tap)) ? signed'(coeff_data[11:0])
                                       : ((t == 3) ? 12'sd1024 : 12'sd0);
        end
      end else begin
        h_coeff_ram[coeff_tap][coeff_phase] <= signed'(coeff_data[11:0]);
      end
    end else if (c_init_step && !h_sw_touched[coeff_init_cnt]) begin
      for (int t = 0; t < 8; t++) begin
        h_coeff_ram[t][coeff_init_cnt] <= (t == 3) ? 12'sd1024 : 12'sd0;
      end
    end

    if (v_wr_en) begin
      if (v_first_touch) begin
        for (int t = 0; t < 4; t++) begin
          v_coeff_ram[t][coeff_phase] <= (t == int'(coeff_tap[1:0])) ? signed'(coeff_data[11:0])
                                       : ((t == 1) ? 12'sd1024 : 12'sd0);
        end
      end else begin
        v_coeff_ram[coeff_tap[1:0]][coeff_phase] <= signed'(coeff_data[11:0]);
      end
    end else if (c_init_step && !v_sw_touched[coeff_init_cnt]) begin
      for (int t = 0; t < 4; t++) begin
        v_coeff_ram[t][coeff_init_cnt] <= (t == 1) ? 12'sd1024 : 12'sd0;
      end
    end
  end

  // Absorb unused upper coeff_data bits, informational in_eol, and discarded slice bits cleanly
  logic unused_sigs;
  assign unused_sigs = &{1'b0, coeff_data[15:12], in_eol, pos_y_q[9:0], y_t0[13:2], y_t2[13:2]};

  // Rounding and clamping helpers matching round_half_up_arith(acc, 10)
  function automatic logic [11:0] round_clamp_u12(input logic signed [28:0] acc);
    logic signed [28:0] shifted;
    shifted = (acc + 29'sd512) >>> 10;
    if (shifted < 29'sd0) begin
      round_clamp_u12 = 12'd0;
    end else if (shifted > 29'sd4095) begin
      round_clamp_u12 = 12'd4095;
    end else begin
      round_clamp_u12 = shifted[11:0];
    end
  endfunction

  function automatic logic [7:0] round_clamp_u8(input logic signed [28:0] acc);
    logic signed [28:0] shifted;
    shifted = (acc + 29'sd512) >>> 10;
    if (shifted < 29'sd0) begin
      round_clamp_u8 = 8'd0;
    end else if (shifted > 29'sd255) begin
      round_clamp_u8 = 8'd255;
    end else begin
      round_clamp_u8 = shifted[7:0];
    end
  endfunction

  // 4-line ring buffer (4 separate 1R1W synchronous RAMs via nicodc_prim_ram_2p for parallel 4-tap vertical reads)

  // FSM states
  typedef enum logic [3:0] {
    ST_IDLE          = 4'd0,
    ST_WAIT_DST_LINE = 4'd1,
    ST_CALC_Y        = 4'd2,
    ST_CHECK_ROWS    = 4'd3,
    ST_REQ_ROW       = 4'd4,
    ST_H_PRIME       = 4'd5,
    ST_H_RUN         = 4'd6,
    ST_H_DRAIN       = 4'd7,
    ST_V_OUT         = 4'd8
  } state_t;

  state_t state;
  logic [13:0] r_dst_y;
  logic [35:0] pos_y_q;

  // Latched frame configuration
  logic        r_scaler_en;
  logic        r_h_en;
  logic        r_v_en;
  logic        r_nearest;
  logic [13:0] r_src_w;
  logic [13:0] r_src_h;
  logic [13:0] r_dst_w;
  logic [13:0] r_dst_h;
  logic [19:0] r_step_x;
  logic [19:0] r_step_y;
  logic [7:0]  r_init_phase_x;
  logic [7:0]  r_init_phase_y;

  // Ring buffer row tracking
  logic        has_fetched;
  logic [13:0] fetched_src_y;
  logic [13:0] fetch_row;
  logic [13:0] sy_need;
  logic [1:0]  v_slot [0:3];
  logic [1:0]  v_single_slot;
  logic [5:0]  v_phase_q;
  logic signed [11:0] v_coeff_q [0:3];

  // Horizontal pass state
  logic [43:0] win [0:7];
  logic [43:0] last_px;
  logic [13:0] next_in_x;
  logic [14:0] win_center;
  logic [13:0] hx;
  logic [35:0] pos_x;

  // Horizontal pass 2-stage FIR pipeline (s1 = multiply, s2 = sum + round + RAM write)
  logic               h_s1_valid;
  logic               h_s1_bypass;
  logic [43:0]        h_s1_bypass_px;
  logic [DST_AW-1:0]  h_s1_x;
  logic [1:0]         h_s1_slot;
  logic signed [24:0] h_s1_pr [0:7];
  logic signed [24:0] h_s1_pg [0:7];
  logic signed [24:0] h_s1_pb [0:7];
  logic signed [20:0] h_s1_pa [0:7];

  logic [43:0]        h_s2_wdata;
  logic               h_s2_we;
  logic [1:0]         h_s2_slot;
  logic [DST_AW-1:0]  h_s2_waddr;

  always_comb begin
    logic signed [28:0] sum_r;
    logic signed [28:0] sum_g;
    logic signed [28:0] sum_b;
    logic signed [28:0] sum_a;

    sum_r = 29'sd0;
    sum_g = 29'sd0;
    sum_b = 29'sd0;
    sum_a = 29'sd0;
    for (int t = 0; t < 8; t++) begin
      sum_r = sum_r + {{4{h_s1_pr[t][24]}}, h_s1_pr[t]};
      sum_g = sum_g + {{4{h_s1_pg[t][24]}}, h_s1_pg[t]};
      sum_b = sum_b + {{4{h_s1_pb[t][24]}}, h_s1_pb[t]};
      sum_a = sum_a + {{8{h_s1_pa[t][20]}}, h_s1_pa[t]};
    end

    h_s2_we    = h_s1_valid;
    h_s2_slot  = h_s1_slot;
    h_s2_waddr = h_s1_x;
    if (h_s1_bypass) begin
      h_s2_wdata = h_s1_bypass_px;
    end else begin
      h_s2_wdata = {
        round_clamp_u12(sum_r),
        round_clamp_u12(sum_g),
        round_clamp_u12(sum_b),
        round_clamp_u8(sum_a)
      };
    end
  end

  // Vertical pass read pipeline (3 stages: s1 RAM read -> s2 ring-mux -> s3 V-FIR mult -> out sum)
  logic [13:0]        vx;
  logic               v_s1_valid, v_s1_eol;
  logic               v_s2_valid, v_s2_eol;
  logic [43:0]        v_s2_tap [0:3];
  logic [43:0]        v_s2_bypass_px;
  logic               v_s3_valid, v_s3_eol;
  logic [43:0]        v_s3_bypass_px;
  logic signed [24:0] v_s3_pr [0:3];
  logic signed [24:0] v_s3_pg [0:3];
  logic signed [24:0] v_s3_pb [0:3];
  logic signed [20:0] v_s3_pa [0:3];
  logic [43:0]        rb0_q;
  logic [43:0]        rb1_q;
  logic [43:0]        rb2_q;
  logic [43:0]        rb3_q;

  logic        v_can_adv;
  logic        v_ram_rd_en;
  logic [DST_AW-1:0] v_raddr;

  assign v_can_adv   = !out_valid || out_ready;
  assign v_ram_rd_en = (state == ST_V_OUT) && v_can_adv && (vx < r_dst_w);
  assign v_raddr     = vx[DST_AW-1:0];

  // Synchronous 4-line ring buffer via vendor-neutral/ICS55 2P RAM primitives
  nicodc_prim_ram_2p #(
    .DEPTH         (MAX_DST_W),
    .DATA_W        (44),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("M20K")
  ) u_line_buf0 (
    .wr_clk       (clk),
    .wr_en        (h_s2_we && (h_s2_slot == 2'd0)),
    .wr_addr      (h_s2_waddr),
    .wr_data      (h_s2_wdata),
    .rd_clk       (clk),
    .rd_en        (v_ram_rd_en),
    .rd_addr      (v_raddr),
    .rd_data      (rb0_q),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (MAX_DST_W),
    .DATA_W        (44),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("M20K")
  ) u_line_buf1 (
    .wr_clk       (clk),
    .wr_en        (h_s2_we && (h_s2_slot == 2'd1)),
    .wr_addr      (h_s2_waddr),
    .wr_data      (h_s2_wdata),
    .rd_clk       (clk),
    .rd_en        (v_ram_rd_en),
    .rd_addr      (v_raddr),
    .rd_data      (rb1_q),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (MAX_DST_W),
    .DATA_W        (44),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("M20K")
  ) u_line_buf2 (
    .wr_clk       (clk),
    .wr_en        (h_s2_we && (h_s2_slot == 2'd2)),
    .wr_addr      (h_s2_waddr),
    .wr_data      (h_s2_wdata),
    .rd_clk       (clk),
    .rd_en        (v_ram_rd_en),
    .rd_addr      (v_raddr),
    .rd_data      (rb2_q),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  nicodc_prim_ram_2p #(
    .DEPTH         (MAX_DST_W),
    .DATA_W        (44),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("M20K")
  ) u_line_buf3 (
    .wr_clk       (clk),
    .wr_en        (h_s2_we && (h_s2_slot == 2'd3)),
    .wr_addr      (h_s2_waddr),
    .wr_data      (h_s2_wdata),
    .rd_clk       (clk),
    .rd_en        (v_ram_rd_en),
    .rd_addr      (v_raddr),
    .rd_data      (rb3_q),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  // Effective coefficient reads with zero-latency post-reset default bypass
  logic signed [11:0] h_coeff_eff [0:7];
  logic signed [11:0] v_coeff_eff [0:3];
  wire h_use_def = !coeff_init_done && (pos_x[15:10] >= coeff_init_cnt) && !h_sw_touched[pos_x[15:10]];
  wire v_use_def = !coeff_init_done && (v_phase_q >= coeff_init_cnt) && !v_sw_touched[v_phase_q];

  always_comb begin
    for (int t = 0; t < 8; t++) begin
      h_coeff_eff[t] = h_use_def ? ((t == 3) ? 12'sd1024 : 12'sd0) : h_coeff_ram[t][pos_x[15:10]];
    end
    for (int t = 0; t < 4; t++) begin
      v_coeff_eff[t] = v_use_def ? ((t == 1) ? 12'sd1024 : 12'sd0) : v_coeff_ram[t][v_phase_q];
    end
  end

  // Helper to select from the 4 ring buffer read outputs
  function automatic logic [43:0] sel_ring(
    input logic [1:0]  slot,
    input logic [43:0] b0,
    input logic [43:0] b1,
    input logic [43:0] b2,
    input logic [43:0] b3
  );
    case (slot)
      2'd0: sel_ring = b0;
      2'd1: sel_ring = b1;
      2'd2: sel_ring = b2;
      2'd3: sel_ring = b3;
    endcase
  endfunction

  // Combinational V-FIR final sum & clamp on registered stage-3 products
  logic [43:0] v_out_px_comb;
  always_comb begin
    logic signed [28:0] vacc_r;
    logic signed [28:0] vacc_g;
    logic signed [28:0] vacc_b;
    logic signed [28:0] vacc_a;

    vacc_r = 29'sd0;
    vacc_g = 29'sd0;
    vacc_b = 29'sd0;
    vacc_a = 29'sd0;

    if (!r_scaler_en || !r_v_en || r_nearest) begin
      v_out_px_comb = v_s3_bypass_px;
    end else begin
      for (int t = 0; t < 4; t++) begin
        vacc_r = vacc_r + {{4{v_s3_pr[t][24]}}, v_s3_pr[t]};
        vacc_g = vacc_g + {{4{v_s3_pg[t][24]}}, v_s3_pg[t]};
        vacc_b = vacc_b + {{4{v_s3_pb[t][24]}}, v_s3_pb[t]};
        vacc_a = vacc_a + {{8{v_s3_pa[t][20]}}, v_s3_pa[t]};
      end
      v_out_px_comb = {
        round_clamp_u12(vacc_r),
        round_clamp_u12(vacc_g),
        round_clamp_u12(vacc_b),
        round_clamp_u8(vacc_a)
      };
    end
  end

  // Combinational target window center for ST_H_RUN
  logic [14:0] h_target_c;
  logic        h_need_shift;
  logic        h_need_in;

  always_comb begin
    logic [14:0] max_c;
    logic [19:0] base_x_u;
    max_c    = {1'b0, r_src_w} + 15'd3;
    base_x_u = pos_x[35:16];

    if (!r_scaler_en || !r_h_en) begin
      h_target_c = (hx < r_src_w) ? {1'b0, hx} : {1'b0, (r_src_w - 14'd1)};
    end else begin
      if (base_x_u > {5'd0, max_c}) begin
        h_target_c = max_c;
      end else begin
        h_target_c = base_x_u[14:0];
      end
    end

    h_need_shift = (win_center < h_target_c);
    h_need_in    = (next_in_x < r_src_w);
  end

  // Upstream pixel in_ready control
  always_comb begin
    case (state)
      ST_H_PRIME: in_ready = 1'b1;
      ST_H_RUN:   in_ready = h_need_shift && h_need_in;
      ST_H_DRAIN: in_ready = (next_in_x < r_src_w);
      default:    in_ready = 1'b0;
    endcase
  end

  // Combinational vertical tap calculation on registered pos_y_q & r_dst_y (ST_CALC_Y)
  logic [19:0] base_y_comb;
  logic [5:0]  phase_y_comb;
  logic [13:0] src_h_m1;
  logic [19:0] src_h_u20;
  logic [13:0] y_t0;
  logic [13:0] y_t1;
  logic [13:0] y_t2;
  logic [13:0] y_t3;
  logic [13:0] sy_need_comb;
  logic [1:0]  v_single_slot_comb;

  always_comb begin
    src_h_m1     = (r_src_h > 14'd0) ? (r_src_h - 14'd1) : 14'd0;
    src_h_u20    = {6'd0, r_src_h};
    base_y_comb  = pos_y_q[35:16];
    phase_y_comb = pos_y_q[15:10];

    // Clamp base_y + (t - 1) to [0, src_h - 1]
    if (base_y_comb == 20'd0) begin
      y_t0 = 14'd0;
    end else if ((base_y_comb - 20'd1) >= src_h_u20) begin
      y_t0 = src_h_m1;
    end else begin
      y_t0 = base_y_comb[13:0] - 14'd1;
    end

    if (base_y_comb >= src_h_u20) begin
      y_t1 = src_h_m1;
    end else begin
      y_t1 = base_y_comb[13:0];
    end

    if ((base_y_comb + 20'd1) >= src_h_u20) begin
      y_t2 = src_h_m1;
    end else begin
      y_t2 = base_y_comb[13:0] + 14'd1;
    end

    if ((base_y_comb + 20'd2) >= src_h_u20) begin
      y_t3 = src_h_m1;
    end else begin
      y_t3 = base_y_comb[13:0] + 14'd2;
    end

    if (!r_scaler_en || !r_v_en) begin
      sy_need_comb       = (r_dst_y < r_src_h) ? r_dst_y : src_h_m1;
      v_single_slot_comb = sy_need_comb[1:0];
    end else if (r_nearest) begin
      sy_need_comb       = y_t1;
      v_single_slot_comb = y_t1[1:0];
    end else begin
      sy_need_comb       = y_t3;
      v_single_slot_comb = y_t1[1:0];
    end
  end

  logic [43:0] px_in;
  assign px_in = {in_r, in_g, in_b, in_a};

  logic [13:0] prime_target;
  assign prime_target = (r_src_w < 14'd5) ? r_src_w : 14'd5;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state          <= ST_IDLE;
      r_dst_y        <= 14'd0;
      pos_y_q        <= 36'd0;
      r_scaler_en    <= 1'b0;
      r_h_en         <= 1'b0;
      r_v_en         <= 1'b0;
      r_nearest      <= 1'b0;
      r_src_w        <= 14'd0;
      r_src_h        <= 14'd0;
      r_dst_w        <= 14'd0;
      r_dst_h        <= 14'd0;
      r_step_x       <= 20'h10000;
      r_step_y       <= 20'h10000;
      r_init_phase_x <= 8'd0;
      r_init_phase_y <= 8'd0;
      has_fetched    <= 1'b0;
      fetched_src_y  <= 14'd0;
      fetch_row      <= 14'd0;
      sy_need        <= 14'd0;
      for (int t = 0; t < 4; t++) begin
        v_slot[t]    <= 2'd0;
        v_coeff_q[t] <= 12'sd0;
      end
      v_single_slot  <= 2'd0;
      v_phase_q      <= 6'd0;
      req_line_valid <= 1'b0;
      req_src_y      <= 14'd0;
      for (int t = 0; t < 8; t++) begin
        win[t]     <= 44'd0;
        h_s1_pr[t] <= 25'sd0;
        h_s1_pg[t] <= 25'sd0;
        h_s1_pb[t] <= 25'sd0;
        h_s1_pa[t] <= 21'sd0;
      end
      last_px        <= 44'd0;
      next_in_x      <= 14'd0;
      win_center     <= 15'd0;
      hx             <= 14'd0;
      pos_x          <= 36'd0;
      h_s1_valid     <= 1'b0;
      h_s1_bypass    <= 1'b0;
      h_s1_bypass_px <= 44'd0;
      h_s1_x         <= {DST_AW{1'b0}};
      h_s1_slot      <= 2'd0;
      vx             <= 14'd0;
      v_s1_valid     <= 1'b0;
      v_s1_eol       <= 1'b0;
      v_s2_valid     <= 1'b0;
      v_s2_eol       <= 1'b0;
      v_s2_bypass_px <= 44'd0;
      v_s3_valid     <= 1'b0;
      v_s3_eol       <= 1'b0;
      v_s3_bypass_px <= 44'd0;
      for (int t = 0; t < 4; t++) begin
        v_s2_tap[t] <= 44'd0;
        v_s3_pr[t]  <= 25'sd0;
        v_s3_pg[t]  <= 25'sd0;
        v_s3_pb[t]  <= 25'sd0;
        v_s3_pa[t]  <= 21'sd0;
      end
      out_valid      <= 1'b0;
      out_r          <= 12'd0;
      out_g          <= 12'd0;
      out_b          <= 12'd0;
      out_a          <= 8'd0;
      out_eol        <= 1'b0;
    end else begin
      // Default single-cycle H-FIR stage 1 valid deassertion
      h_s1_valid <= 1'b0;

      if (frame_start) begin
        r_scaler_en    <= scaler_en;
        r_h_en         <= h_en;
        r_v_en         <= v_en;
        r_nearest      <= nearest;
        r_src_w        <= src_w;
        r_src_h        <= src_h;
        r_dst_w        <= dst_w;
        r_dst_h        <= dst_h;
        r_step_x       <= step_x;
        r_step_y       <= step_y;
        r_init_phase_x <= init_phase_x;
        r_init_phase_y <= init_phase_y;
        has_fetched    <= 1'b0;
        fetched_src_y  <= 14'd0;
        req_line_valid <= 1'b0;
        v_s1_valid     <= 1'b0;
        v_s2_valid     <= 1'b0;
        v_s3_valid     <= 1'b0;
        out_valid      <= 1'b0;
        state          <= ST_WAIT_DST_LINE;
      end else begin
        case (state)
          ST_IDLE: begin
            // Wait for frame_start
          end

          ST_WAIT_DST_LINE: begin
            if (dst_line_start) begin
              if (r_src_w == 14'd0 || r_src_h == 14'd0 || r_dst_w == 14'd0 || r_dst_h == 14'd0) begin
                state <= ST_WAIT_DST_LINE;
              end else begin
                r_dst_y <= dst_y;
                pos_y_q <= ({22'd0, dst_y} * {16'd0, r_step_y}) + {20'd0, r_init_phase_y, 8'd0};
                state   <= ST_CALC_Y;
              end
            end
          end

          ST_CALC_Y: begin
            sy_need       <= sy_need_comb;
            v_slot[0]     <= y_t0[1:0];
            v_slot[1]     <= y_t1[1:0];
            v_slot[2]     <= y_t2[1:0];
            v_slot[3]     <= y_t3[1:0];
            v_single_slot <= v_single_slot_comb;
            v_phase_q     <= phase_y_comb;
            state         <= ST_CHECK_ROWS;
          end

          ST_CHECK_ROWS: begin
            if (!has_fetched || (fetched_src_y < sy_need)) begin
              fetch_row      <= has_fetched ? (fetched_src_y + 14'd1) : 14'd0;
              req_src_y      <= has_fetched ? (fetched_src_y + 14'd1) : 14'd0;
              req_line_valid <= 1'b1;
              state          <= ST_REQ_ROW;
            end else begin
              for (int t = 0; t < 4; t++) begin
                v_coeff_q[t] <= v_coeff_eff[t];
              end
              vx         <= 14'd0;
              v_s1_valid <= 1'b0;
              v_s1_eol   <= 1'b0;
              v_s2_valid <= 1'b0;
              v_s2_eol   <= 1'b0;
              v_s3_valid <= 1'b0;
              v_s3_eol   <= 1'b0;
              state      <= ST_V_OUT;
            end
          end

          ST_REQ_ROW: begin
            if (req_line_valid && req_line_ready) begin
              req_line_valid <= 1'b0;
              next_in_x      <= 14'd0;
              win_center     <= 15'd0;
              hx             <= 14'd0;
              pos_x          <= {20'd0, r_init_phase_x, 8'd0};
              state          <= ST_H_PRIME;
            end
          end

          ST_H_PRIME: begin
            if (in_valid) begin
              last_px <= px_in;
              case (next_in_x[2:0])
                3'd0: begin
                  for (int t = 0; t < 8; t++) win[t] <= px_in;
                end
                3'd1: begin
                  for (int t = 4; t < 8; t++) win[t] <= px_in;
                end
                3'd2: begin
                  for (int t = 5; t < 8; t++) win[t] <= px_in;
                end
                3'd3: begin
                  win[6] <= px_in;
                  win[7] <= px_in;
                end
                default: begin
                  win[7] <= px_in;
                end
              endcase
              next_in_x <= next_in_x + 14'd1;
              if ((next_in_x + 14'd1) == prime_target) begin
                state <= ST_H_RUN;
              end
            end
          end

          ST_H_RUN: begin
            if (h_need_shift) begin
              if (h_need_in) begin
                if (in_valid) begin
                  for (int t = 0; t < 7; t++) win[t] <= win[t + 1];
                  win[7]     <= px_in;
                  last_px    <= px_in;
                  next_in_x  <= next_in_x + 14'd1;
                  win_center <= win_center + 15'd1;
                end
              end else begin
                for (int t = 0; t < 7; t++) win[t] <= win[t + 1];
                win[7]     <= last_px;
                win_center <= win_center + 15'd1;
              end
            end else begin
              // Window is centered at target_c: launch H-FIR stage 1
              h_s1_valid <= 1'b1;
              h_s1_x     <= hx[DST_AW-1:0];
              h_s1_slot  <= fetch_row[1:0];
              if (!r_scaler_en || !r_h_en || r_nearest) begin
                h_s1_bypass    <= 1'b1;
                h_s1_bypass_px <= win[3];
              end else begin
                h_s1_bypass <= 1'b0;
                for (int t = 0; t < 8; t++) begin
                  h_s1_pr[t] <= h_coeff_eff[t] * signed'({1'b0, win[t][43:32]});
                  h_s1_pg[t] <= h_coeff_eff[t] * signed'({1'b0, win[t][31:20]});
                  h_s1_pb[t] <= h_coeff_eff[t] * signed'({1'b0, win[t][19:8]});
                  h_s1_pa[t] <= h_coeff_eff[t] * signed'({1'b0, win[t][7:0]});
                end
              end

              pos_x <= pos_x + {16'd0, r_step_x};
              if (hx == (r_dst_w - 14'd1)) begin
                state <= ST_H_DRAIN;
              end else begin
                hx <= hx + 14'd1;
              end
            end
          end

          ST_H_DRAIN: begin
            if ((next_in_x < r_src_w) && in_valid) begin
              next_in_x <= next_in_x + 14'd1;
            end
            if ((next_in_x >= r_src_w) && !h_s1_valid) begin
              has_fetched   <= 1'b1;
              fetched_src_y <= fetch_row;
              state         <= ST_CHECK_ROWS;
            end
          end

          ST_V_OUT: begin
            if (v_can_adv) begin
              // Stage 1: RAM read launch
              if (vx < r_dst_w) begin
                v_s1_valid <= 1'b1;
                v_s1_eol   <= (vx == (r_dst_w - 14'd1));
                vx         <= vx + 14'd1;
              end else begin
                v_s1_valid <= 1'b0;
                v_s1_eol   <= 1'b0;
              end

              // Stage 2: Register ring-mux tap selection (breaks M20K Q -> DSP path)
              v_s2_valid     <= v_s1_valid;
              v_s2_eol       <= v_s1_eol;
              v_s2_bypass_px <= sel_ring(v_single_slot, rb0_q, rb1_q, rb2_q, rb3_q);
              for (int t = 0; t < 4; t++) begin
                v_s2_tap[t] <= sel_ring(v_slot[t], rb0_q, rb1_q, rb2_q, rb3_q);
              end

              // Stage 3: Register 4-tap vertical FIR multiplies
              v_s3_valid     <= v_s2_valid;
              v_s3_eol       <= v_s2_eol;
              v_s3_bypass_px <= v_s2_bypass_px;
              for (int t = 0; t < 4; t++) begin
                v_s3_pr[t] <= v_coeff_q[t] * signed'({1'b0, v_s2_tap[t][43:32]});
                v_s3_pg[t] <= v_coeff_q[t] * signed'({1'b0, v_s2_tap[t][31:20]});
                v_s3_pb[t] <= v_coeff_q[t] * signed'({1'b0, v_s2_tap[t][19:8]});
                v_s3_pa[t] <= v_coeff_q[t] * signed'({1'b0, v_s2_tap[t][7:0]});
              end

              // Stage 4: Sum + round + clamp -> output register
              if (v_s3_valid) begin
                out_valid <= 1'b1;
                out_r     <= v_out_px_comb[43:32];
                out_g     <= v_out_px_comb[31:20];
                out_b     <= v_out_px_comb[19:8];
                out_a     <= v_out_px_comb[7:0];
                out_eol   <= v_s3_eol;
              end else begin
                out_valid <= 1'b0;
                if ((vx >= r_dst_w) && !v_s1_valid && !v_s2_valid) begin
                  state <= ST_WAIT_DST_LINE;
                end
              end
            end
          end

          default: state <= ST_IDLE;
        endcase
      end
    end
  end

endmodule
