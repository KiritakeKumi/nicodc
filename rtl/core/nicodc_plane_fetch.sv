// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc streaming scanline AXI4 read engine for 1 plane
// Supports Linear and t64k (full-tile and mip-tail), single-plane RGB and dual-plane NV12/P010.
//
// Two engines unified cleanly behind one AXI4 read master:
//   1. Linear Streaming Prefetch Engine (modifier==0 && !is_dual_plane):
//      - Parameterized PREFETCH_DEPTH x 64-bit (2 KiB @ 256 / 4 KiB @ 512) ring FIFO
//        backed by nicodc_prim_ram_2p, with pipelined 64-beat (512B) 4KiB-boundary-safe
//        AXI4 INCR bursts (up to PREFETCH_DEPTH/2 beats outstanding) and dynamic urgent
//        ARQoS watermark when fill < PREFETCH_DEPTH/4.
//      - Zero mid-line high-latency stalls -> sustained 1.00 pixel/cycle.
//   2. General Tile/Dual-Plane Cache Engine (t64k or NV12/P010):
//      - HAS_T64K_LINEBUF=0: Dual 64B flop mini-cache (Plane 0 + Plane 1).
//      - HAS_T64K_LINEBUF=1: Dual 16-entry x 64B (1 KiB P0 + 1 KiB P1 = 2 KiB) cache
//        backed by nicodc_prim_ram_2p with bijective t64k-aware XOR indexing so 8x8/16x8/16x16
//        micro-tiles hit across horizontal/vertical accesses and Y+UV never thrash.

module nicodc_plane_fetch #(
  parameter int PREFETCH_DEPTH   = 256,
  parameter bit HAS_T64K_LINEBUF = 1'b0
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        dft_mbist_en = 1'b0,

  // Scanline control
  input  logic        line_start,
  input  logic [13:0] src_y,
  input  logic [13:0] src_w,
  input  logic [13:0] src_h,
  input  logic [4:0]  fmt,
  input  logic [1:0]  modifier,
  input  logic [47:0] fb0_addr,
  input  logic [15:0] fb0_pitch,
  input  logic [47:0] fb1_addr,
  input  logic [15:0] fb1_pitch,
  input  logic        urgent,

  // Pixel output stream (1 pixel per beat for sx = 0 .. src_w - 1)
  output logic        out_valid,
  input  logic        out_ready,
  output logic [31:0] out_raw0,
  output logic [31:0] out_raw1,
  output logic        out_eol,
  output logic        line_done,

  // 64-bit AXI4 Read Master
  output logic        arvalid,
  input  logic        arready,
  output logic [47:0] araddr,
  output logic [7:0]  arlen,
  output logic [2:0]  arsize,
  output logic [1:0]  arburst,
  output logic [3:0]  arqos,

  input  logic        rvalid,
  output logic        rready,
  input  logic [63:0] rdata,
  input  logic        rlast,
  input  logic [1:0]  rresp
);

  typedef enum logic [2:0] {
    ST_IDLE     = 3'd0,
    ST_ADDR     = 3'd1,
    ST_LOOKUP   = 3'd2,
    ST_AR       = 3'd3,
    ST_R        = 3'd4,
    ST_DRAIN    = 3'd5,
    ST_LIN_INIT = 3'd6,
    ST_LIN_RUN  = 3'd7
  } state_t;

  state_t state;

  // Latched line configuration
  logic [13:0] r_src_y;
  logic [13:0] r_src_w;
  logic [13:0] r_src_h;
  logic [4:0]  r_fmt;
  logic [1:0]  r_modifier;
  logic [47:0] r_fb0_addr;
  logic [15:0] r_fb0_pitch;
  logic [47:0] r_fb1_addr;
  logic [15:0] r_fb1_pitch;

  // Derived format parameters
  logic        is_dual_plane;
  logic [1:0]  eb0_log2;
  logic [1:0]  eb1_log2;
  logic [13:0] uv_w;
  logic [13:0] uv_h;

  logic [14:0] src_w_p1;
  logic [14:0] src_h_p1;

  always_comb begin
    src_w_p1 = {1'b0, r_src_w} + 15'd1;
    src_h_p1 = {1'b0, r_src_h} + 15'd1;
    uv_w     = src_w_p1[14:1];
    uv_h     = src_h_p1[14:1];

    case (r_fmt)
      5'd4: begin // RGB565
        is_dual_plane = 1'b0;
        eb0_log2      = 2'd1;
        eb1_log2      = 2'd0;
      end
      5'd7: begin // NV12
        is_dual_plane = 1'b1;
        eb0_log2      = 2'd0;
        eb1_log2      = 2'd1;
      end
      5'd8: begin // P010
        is_dual_plane = 1'b1;
        eb0_log2      = 2'd1;
        eb1_log2      = 2'd2;
      end
      default: begin // 32bpp RGB formats
        is_dual_plane = 1'b0;
        eb0_log2      = 2'd2;
        eb1_log2      = 2'd0;
      end
    endcase
  end

  // =========================================================================
  // General Tile / Dual-Plane Address & Cache Path
  // =========================================================================
  logic [13:0] sx;
  logic [13:0] calc_x;
  logic [31:0] off0_comb;
  logic [31:0] off1_comb;
  logic [47:0] addr0_comb;
  logic [47:0] addr1_comb;
  logic [47:0] addr0_q;
  logic [47:0] addr1_q;

  assign calc_x = (state == ST_LOOKUP) ? (sx + 14'd1) : sx;

  nicodc_t64k_addr u_addr0 (
    .modifier    (r_modifier),
    .eb_log2     (eb0_log2),
    .x           (calc_x),
    .y           (r_src_y),
    .surf_w      (r_src_w),
    .surf_h      (r_src_h),
    .pitch       (r_fb0_pitch),
    .byte_offset (off0_comb)
  );

  nicodc_t64k_addr u_addr1 (
    .modifier    (r_modifier),
    .eb_log2     (eb1_log2),
    .x           ({1'b0, calc_x[13:1]}),
    .y           ({1'b0, r_src_y[13:1]}),
    .surf_w      (uv_w),
    .surf_h      (uv_h),
    .pitch       (r_fb1_pitch),
    .byte_offset (off1_comb)
  );

  assign addr0_comb = r_fb0_addr + {16'd0, off0_comb};
  assign addr1_comb = r_fb1_addr + {16'd0, off1_comb};

  logic        miss_plane;
  logic [2:0]  r_beat;
  logic        s0_done;
  logic        s1_valid;
  logic [2:0]  s1_boff0;
  logic [2:0]  s1_boff1;
  logic        s1_eol;

  logic        hit0, hit1;
  logic [63:0] c0_rd_word, c1_rd_word;

  // Invalidate cache lines on new frame (src_y == 0) or framebuffer/surface config change
  wire cache_geom_chg = (src_y == 14'd0) || (modifier != r_modifier) || (fmt != r_fmt) ||
                        (src_w != r_src_w) || (src_h != r_src_h);
  wire cache_inv0     = (state == ST_IDLE) && line_start &&
                        (cache_geom_chg || (fb0_addr != r_fb0_addr) || (fb0_pitch != r_fb0_pitch));
  wire cache_inv1     = (state == ST_IDLE) && line_start &&
                        (cache_geom_chg || (fb1_addr != r_fb1_addr) || (fb1_pitch != r_fb1_pitch));

  wire s1_can_drain   = (state == ST_LOOKUP) && s1_valid && (!out_valid || out_ready);
  wire s1_ready       = !s1_valid || s1_can_drain;
  wire cache_rd_en    = (state == ST_LOOKUP) && !s0_done && hit0 && hit1 && s1_ready;
  wire cache_wr_en    = (state == ST_R) && rvalid;
  wire cache_wr_done  = cache_wr_en && (rlast || (r_beat == 3'd7));

  generate
    if (HAS_T64K_LINEBUF) begin : g_t64k_linebuf
      // Bijective 4-bit cache line index for 16-entry x 64B cache (full utilization across linear & t64k)
      function automatic logic [3:0] calc_cache_idx(
        input logic [5:0] addr_11_6,
        input logic [1:0] eb_l2
      );
        if (eb_l2 == 2'd1) begin
          calc_cache_idx = {addr_11_6[3:2], addr_11_6[1] ^ addr_11_6[5], addr_11_6[0] ^ addr_11_6[4]};
        end else begin
          calc_cache_idx = {addr_11_6[3:2], addr_11_6[1] ^ addr_11_6[4], addr_11_6[0] ^ addr_11_6[5]};
        end
      endfunction

      // 16-entry x 64B (1 KiB) Plane 0 cache + 16-entry x 64B (1 KiB) Plane 1 cache
      // backed by nicodc_prim_ram_2p (128 x 64b each); zero Y/UV thrashing.
      logic [15:0] c0_valid_arr;
      logic [37:0] c0_tag_arr [0:15];
      logic [15:0] c1_valid_arr;
      logic [37:0] c1_tag_arr [0:15];

      wire [3:0] rd_idx0 = calc_cache_idx(addr0_q[11:6], eb0_log2);
      wire [3:0] rd_idx1 = calc_cache_idx(addr1_q[11:6], eb1_log2);
      wire [3:0] wr_idx0 = calc_cache_idx(araddr[11:6],  eb0_log2);
      wire [3:0] wr_idx1 = calc_cache_idx(araddr[11:6],  eb1_log2);

      assign hit0 = c0_valid_arr[rd_idx0] && (c0_tag_arr[rd_idx0] == addr0_q[47:10]);
      assign hit1 = (!is_dual_plane) ||
                    (c1_valid_arr[rd_idx1] && (c1_tag_arr[rd_idx1] == addr1_q[47:10]));

      nicodc_prim_ram_2p #(
        .DEPTH         (128),
        .DATA_W        (64),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("M20K")
      ) u_c0_ram (
        .wr_clk       (clk),
        .wr_en        (cache_wr_en && !miss_plane),
        .wr_addr      ({wr_idx0, r_beat}),
        .wr_data      (rdata),
        .rd_clk       (clk),
        .rd_en        (cache_rd_en),
        .rd_addr      ({rd_idx0, addr0_q[5:3]}),
        .rd_data      (c0_rd_word),
        .dft_mbist_en (dft_mbist_en),
        .dft_ema      (3'd0)
      );

      nicodc_prim_ram_2p #(
        .DEPTH         (128),
        .DATA_W        (64),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("M20K")
      ) u_c1_ram (
        .wr_clk       (clk),
        .wr_en        (cache_wr_en && miss_plane),
        .wr_addr      ({wr_idx1, r_beat}),
        .wr_data      (rdata),
        .rd_clk       (clk),
        .rd_en        (cache_rd_en && is_dual_plane),
        .rd_addr      ({rd_idx1, addr1_q[5:3]}),
        .rd_data      (c1_rd_word),
        .dft_mbist_en (dft_mbist_en),
        .dft_ema      (3'd0)
      );

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          c0_valid_arr <= 16'd0;
          c1_valid_arr <= 16'd0;
          for (int i = 0; i < 16; i++) begin
            c0_tag_arr[i] <= 38'd0;
            c1_tag_arr[i] <= 38'd0;
          end
        end else begin
          if (cache_inv0) begin
            c0_valid_arr <= 16'd0;
          end else if (cache_wr_done && !miss_plane) begin
            c0_valid_arr[wr_idx0] <= 1'b1;
            c0_tag_arr[wr_idx0]   <= araddr[47:10];
          end

          if (cache_inv1) begin
            c1_valid_arr <= 16'd0;
          end else if (cache_wr_done && miss_plane) begin
            c1_valid_arr[wr_idx1] <= 1'b1;
            c1_tag_arr[wr_idx1]   <= araddr[47:10];
          end
        end
      end
    end else begin : g_mini_cache
      // Compact 2 x 64B register mini-cache (MPW_BASIC / low-area profile)
      logic        c0_valid_r;
      logic [41:0] c0_tag_r;
      logic [63:0] c0_data_r [0:7];

      logic        c1_valid_r;
      logic [41:0] c1_tag_r;
      logic [63:0] c1_data_r [0:7];

      assign hit0 = c0_valid_r && (c0_tag_r == addr0_q[47:6]);
      assign hit1 = (!is_dual_plane) || (c1_valid_r && (c1_tag_r == addr1_q[47:6]));

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          c0_valid_r <= 1'b0;
          c0_tag_r   <= 42'd0;
          c1_valid_r <= 1'b0;
          c1_tag_r   <= 42'd0;
          c0_rd_word <= 64'd0;
          c1_rd_word <= 64'd0;
          for (int i = 0; i < 8; i++) begin
            c0_data_r[i] <= 64'd0;
            c1_data_r[i] <= 64'd0;
          end
        end else begin
          if (cache_inv0) begin
            c0_valid_r <= 1'b0;
          end else if (cache_wr_done && !miss_plane) begin
            c0_valid_r <= 1'b1;
            c0_tag_r   <= araddr[47:6];
          end

          if (cache_inv1) begin
            c1_valid_r <= 1'b0;
          end else if (cache_wr_done && miss_plane) begin
            c1_valid_r <= 1'b1;
            c1_tag_r   <= araddr[47:6];
          end

          if (cache_wr_en) begin
            if (!miss_plane) begin
              c0_data_r[r_beat] <= rdata;
            end else begin
              c1_data_r[r_beat] <= rdata;
            end
          end

          if (cache_rd_en) begin
            c0_rd_word <= c0_data_r[addr0_q[5:3]];
            if (is_dual_plane) begin
              c1_rd_word <= c1_data_r[addr1_q[5:3]];
            end
          end
        end
      end
    end
  endgenerate

  // Byte/word extraction helper
  function automatic logic [31:0] extract_elem(
    input logic [63:0] word64,
    input logic [2:0]  boff,
    input logic [1:0]  eb_l2
  );
    case (eb_l2)
      2'd0: begin
        case (boff)
          3'd0: extract_elem = {24'd0, word64[7:0]};
          3'd1: extract_elem = {24'd0, word64[15:8]};
          3'd2: extract_elem = {24'd0, word64[23:16]};
          3'd3: extract_elem = {24'd0, word64[31:24]};
          3'd4: extract_elem = {24'd0, word64[39:32]};
          3'd5: extract_elem = {24'd0, word64[47:40]};
          3'd6: extract_elem = {24'd0, word64[55:48]};
          3'd7: extract_elem = {24'd0, word64[63:56]};
        endcase
      end
      2'd1: begin
        case (boff[2:1])
          2'd0: extract_elem = {16'd0, word64[15:0]};
          2'd1: extract_elem = {16'd0, word64[31:16]};
          2'd2: extract_elem = {16'd0, word64[47:32]};
          2'd3: extract_elem = {16'd0, word64[63:48]};
        endcase
      end
      default: begin
        extract_elem = boff[2] ? word64[63:32] : word64[31:0];
      end
    endcase
  endfunction

  logic [31:0] raw0_comb, raw1_comb;
  assign raw0_comb = extract_elem(c0_rd_word, s1_boff0, eb0_log2);
  assign raw1_comb = is_dual_plane ? extract_elem(c1_rd_word, s1_boff1, eb1_log2) : 32'd0;

  // =========================================================================
  // Linear Streaming Prefetch Engine (PREFETCH_DEPTH x 64-bit 2P SRAM ring FIFO)
  // =========================================================================
  localparam int LIN_AW           = $clog2(PREFETCH_DEPTH);
  localparam int LIN_CNT_W        = LIN_AW + 1;
  localparam int LIN_MAX_INFLIGHT = PREFETCH_DEPTH / 2;
  localparam int LIN_URGENT_WM    = PREFETCH_DEPTH / 4;

  localparam logic [LIN_CNT_W-1:0] LIN_MAX_USED = LIN_CNT_W'(PREFETCH_DEPTH - 1);
  localparam logic [LIN_CNT_W-1:0] LIN_INFL_LIM = LIN_CNT_W'(LIN_MAX_INFLIGHT);
  localparam logic [LIN_CNT_W-1:0] LIN_URG_LIM  = LIN_CNT_W'(LIN_URGENT_WM);
  localparam logic [LIN_CNT_W-1:0] LIN_ONE      = LIN_CNT_W'(1);

  logic [LIN_CNT_W-1:0] lin_wr_ptr;
  logic [LIN_CNT_W-1:0] lin_rd_ptr;
  logic [LIN_CNT_W-1:0] lin_in_flight;  // AXI R beats reserved by issued ARs not yet written
  logic [47:0]          lin_req_addr;   // Next 8-byte aligned AXI AR address
  logic [13:0]          lin_words_rem;  // Remaining 64-bit words to request for this scanline
  logic [2:0]           lin_boff;       // Byte offset within current FWFT 64-bit word
  logic                 lin_rd_valid;
  logic [63:0]          lin_rd_data;
  logic                 lin_pix_done;
  logic [29:0]          lin_row_off_q;  // Registered src_y * fb0_pitch (cuts timing cleanly)

  wire                 lin_mode_en    = (state == ST_LIN_RUN);
  wire                 lin_fifo_empty = (lin_wr_ptr == lin_rd_ptr);
  wire [LIN_CNT_W-1:0] lin_fifo_used  = lin_wr_ptr - lin_rd_ptr;
  wire [LIN_CNT_W-1:0] lin_fill       = lin_fifo_used + (lin_rd_valid ? LIN_ONE : {LIN_CNT_W{1'b0}});
  wire [LIN_CNT_W-1:0] lin_reserved   = lin_fill + lin_in_flight;
  wire [LIN_CNT_W-1:0] lin_free       = (lin_reserved <= LIN_MAX_USED) ? (LIN_MAX_USED - lin_reserved) : {LIN_CNT_W{1'b0}};
  wire                 lin_low_wm     = (lin_fill < LIN_URG_LIM);

  // Compute next 4KiB-safe burst length (1..64 beats)
  logic [6:0]  lin_burst_beats;
  logic [9:0]  lin_words_to_4k;
  logic [13:0] lin_min_4k;
  always_comb begin
    lin_words_to_4k = 10'd512 - {1'b0, lin_req_addr[11:3]};
    lin_min_4k      = ({4'd0, lin_words_to_4k} < lin_words_rem) ? {4'd0, lin_words_to_4k} : lin_words_rem;
    lin_burst_beats = (lin_min_4k > 14'd64) ? 7'd64 : lin_min_4k[6:0];
  end

  wire [LIN_CNT_W-1:0] lin_burst_ext = LIN_CNT_W'(lin_burst_beats);
  wire lin_can_issue_ar = lin_mode_en && !arvalid && (lin_words_rem != 14'd0) &&
                          (lin_in_flight <= LIN_INFL_LIM) && (lin_free >= lin_burst_ext);

  // Linear consumer signals
  wire [2:0] lin_step      = (eb0_log2 == 2'd1) ? 3'd2 : 3'd4;
  wire       lin_can_emit  = lin_mode_en && !lin_pix_done && lin_rd_valid && (!out_valid || out_ready);
  wire       lin_last_pix  = (sx == (r_src_w - 14'd1));
  wire       lin_end_word  = (({1'b0, lin_boff} + {1'b0, lin_step}) >= 4'd8) || lin_last_pix;
  wire       lin_consume_w = lin_can_emit && lin_end_word;
  wire       lin_ram_rd_en = lin_mode_en && (!lin_fifo_empty) && (!lin_rd_valid || lin_consume_w);
  wire       lin_ram_wr_en = lin_mode_en && rvalid;

  nicodc_prim_ram_2p #(
    .DEPTH         (PREFETCH_DEPTH),
    .DATA_W        (64),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("M20K")
  ) u_lin_fifo (
    .wr_clk       (clk),
    .wr_en        (lin_ram_wr_en),
    .wr_addr      (lin_wr_ptr[LIN_AW-1:0]),
    .wr_data      (rdata),
    .rd_clk       (clk),
    .rd_en        (lin_ram_rd_en),
    .rd_addr      (lin_rd_ptr[LIN_AW-1:0]),
    .rd_data      (lin_rd_data),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  wire [31:0] lin_raw0_comb = extract_elem(lin_rd_data, lin_boff, eb0_log2);

  // Constant AXI4 burst parameters (arlen/arqos registered on AR launch for protocol stability)
  assign arsize  = 3'd3;
  assign arburst = 2'b01;
  assign rready  = (state == ST_R) || (state == ST_LIN_RUN);

  // Absorb unused signals cleanly
  logic unused_sigs;
  assign unused_sigs = &{1'b0, rresp, src_w_p1[0], src_h_p1[0], lin_init_words_full[16:14]};

  // Helper wire for linear init calculation
  logic [47:0] lin_init_addr;
  logic [16:0] lin_init_bytes;
  logic [16:0] lin_init_words_full;
  always_comb begin
    lin_init_addr = r_fb0_addr + {18'd0, lin_row_off_q};
    if (eb0_log2 == 2'd1)
      lin_init_bytes = {14'd0, lin_init_addr[2:0]} + {2'd0, r_src_w, 1'b0};
    else
      lin_init_bytes = {14'd0, lin_init_addr[2:0]} + {1'd0, r_src_w, 2'b00};
    lin_init_words_full = (lin_init_bytes + 17'd7) >> 3;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state         <= ST_IDLE;
      r_src_y       <= 14'd0;
      r_src_w       <= 14'd0;
      r_src_h       <= 14'd0;
      r_fmt         <= 5'd0;
      r_modifier    <= 2'd0;
      r_fb0_addr    <= 48'd0;
      r_fb0_pitch   <= 16'd0;
      r_fb1_addr    <= 48'd0;
      r_fb1_pitch   <= 16'd0;
      sx            <= 14'd0;
      addr0_q       <= 48'd0;
      addr1_q       <= 48'd0;
      miss_plane    <= 1'b0;
      r_beat        <= 3'd0;
      s0_done       <= 1'b0;
      s1_valid      <= 1'b0;
      s1_boff0      <= 3'd0;
      s1_boff1      <= 3'd0;
      s1_eol        <= 1'b0;
      arvalid       <= 1'b0;
      araddr        <= 48'd0;
      arlen         <= 8'd7;
      arqos         <= 4'h4;
      out_valid     <= 1'b0;
      out_raw0      <= 32'd0;
      out_raw1      <= 32'd0;
      out_eol       <= 1'b0;
      line_done     <= 1'b0;
      lin_wr_ptr    <= {LIN_CNT_W{1'b0}};
      lin_rd_ptr    <= {LIN_CNT_W{1'b0}};
      lin_in_flight <= {LIN_CNT_W{1'b0}};
      lin_req_addr  <= 48'd0;
      lin_words_rem <= 14'd0;
      lin_boff      <= 3'd0;
      lin_rd_valid  <= 1'b0;
      lin_pix_done  <= 1'b0;
      lin_row_off_q <= 30'd0;
    end else begin
      line_done <= 1'b0;

      // Consume output beat whenever downstream accepts
      if (out_valid && out_ready) begin
        out_valid <= 1'b0;
      end

      case (state)
        ST_IDLE: begin
          if (line_start) begin
            r_src_y     <= src_y;
            r_src_w     <= src_w;
            r_src_h     <= src_h;
            r_fmt       <= fmt;
            r_modifier  <= modifier;
            r_fb0_addr  <= fb0_addr;
            r_fb0_pitch <= fb0_pitch;
            r_fb1_addr  <= fb1_addr;
            r_fb1_pitch <= fb1_pitch;
            sx          <= 14'd0;
            s0_done     <= 1'b0;
            s1_valid    <= 1'b0;
            if (src_w == 14'd0) begin
              line_done <= 1'b1;
              state     <= ST_IDLE;
            end else if ((modifier == 2'd0) && (fmt != 5'd7) && (fmt != 5'd8)) begin
              // Fast streaming linear RGB prefetcher
              lin_row_off_q <= src_y * fb0_pitch;
              state         <= ST_LIN_INIT;
            end else begin
              // General t64k / dual-plane NV12/P010 cache path
              state <= ST_ADDR;
            end
          end
        end

        // -------------------------------------------------------------------
        // Linear Streaming Prefetch Engine (64-beat pipelined INCR bursts)
        // -------------------------------------------------------------------
        ST_LIN_INIT: begin
          lin_wr_ptr    <= {LIN_CNT_W{1'b0}};
          lin_rd_ptr    <= {LIN_CNT_W{1'b0}};
          lin_in_flight <= {LIN_CNT_W{1'b0}};
          lin_req_addr  <= {lin_init_addr[47:3], 3'd0};
          lin_words_rem <= lin_init_words_full[13:0];
          lin_boff      <= lin_init_addr[2:0];
          lin_rd_valid  <= 1'b0;
          lin_pix_done  <= 1'b0;
          state         <= ST_LIN_RUN;
        end

        ST_LIN_RUN: begin
          // 1. AXI4 AR channel (pipelined 64-beat bursts, never crossing 4 KiB)
          if (arvalid && arready) begin
            arvalid <= 1'b0;
          end else if (lin_can_issue_ar) begin
            arvalid       <= 1'b1;
            araddr        <= lin_req_addr;
            arlen         <= {1'b0, lin_burst_beats} - 8'd1;
            arqos         <= (urgent || lin_low_wm) ? 4'hF : 4'h4;
            lin_req_addr  <= lin_req_addr + {38'd0, lin_burst_beats, 3'b000};
            lin_words_rem <= lin_words_rem - {7'd0, lin_burst_beats};
          end

          // 2. Track in-flight beats accurately across simultaneous AR launch & R receive
          lin_in_flight <= lin_in_flight
                           + (lin_can_issue_ar ? lin_burst_ext : {LIN_CNT_W{1'b0}})
                           - (lin_ram_wr_en    ? LIN_ONE       : {LIN_CNT_W{1'b0}});

          // 3. AXI4 R channel -> 2P SRAM ring FIFO write
          if (lin_ram_wr_en) begin
            lin_wr_ptr <= lin_wr_ptr + LIN_ONE;
          end

          // 4. 2P SRAM ring FIFO read -> FWFT output register
          if (lin_ram_rd_en) begin
            lin_rd_ptr   <= lin_rd_ptr + LIN_ONE;
            lin_rd_valid <= 1'b1;
          end else if (lin_consume_w) begin
            lin_rd_valid <= 1'b0;
          end

          // 5. Pixel unpack & stream out (1.00 pixel/cycle)
          if (lin_can_emit) begin
            out_valid <= 1'b1;
            out_raw0  <= lin_raw0_comb;
            out_raw1  <= 32'd0;
            out_eol   <= lin_last_pix;
            if (lin_last_pix) begin
              lin_pix_done <= 1'b1;
            end else begin
              sx       <= sx + 14'd1;
              lin_boff <= lin_boff + lin_step;
            end
          end

          // 6. Complete scanline once all pixels emitted AND all in-flight AXI beats drained
          if (lin_pix_done && !arvalid && (lin_words_rem == 14'd0) && (lin_in_flight == {LIN_CNT_W{1'b0}})) begin
            if (!out_valid || out_ready) begin
              line_done <= 1'b1;
              state     <= ST_IDLE;
            end else begin
              state <= ST_DRAIN;
            end
          end
        end

        // -------------------------------------------------------------------
        // General t64k & Dual-Plane (NV12/P010) Cache Engine (1-stage read pipe)
        // -------------------------------------------------------------------
        ST_ADDR: begin
          addr0_q <= addr0_comb;
          addr1_q <= addr1_comb;
          state   <= ST_LOOKUP;
        end

        ST_LOOKUP: begin
          // Stage 1: emit fetched pixel to output register when downstream accepts
          if (s1_can_drain) begin
            out_valid <= 1'b1;
            out_raw0  <= raw0_comb;
            out_raw1  <= raw1_comb;
            out_eol   <= s1_eol;
          end

          // Stage 0: tag lookup / miss dispatch / SRAM read launch
          if (s0_done) begin
            if (!s1_valid || s1_can_drain) begin
              s1_valid <= 1'b0;
              state    <= ST_DRAIN;
            end
          end else if (!hit0) begin
            if (s1_ready) begin
              s1_valid   <= 1'b0;
              miss_plane <= 1'b0;
              araddr     <= {addr0_q[47:6], 6'd0};
              arlen      <= 8'd7;
              arqos      <= urgent ? 4'hF : 4'h4;
              arvalid    <= 1'b1;
              state      <= ST_AR;
            end
          end else if (!hit1) begin
            if (s1_ready) begin
              s1_valid   <= 1'b0;
              miss_plane <= 1'b1;
              araddr     <= {addr1_q[47:6], 6'd0};
              arlen      <= 8'd7;
              arqos      <= urgent ? 4'hF : 4'h4;
              arvalid    <= 1'b1;
              state      <= ST_AR;
            end
          end else if (s1_ready) begin
            s1_valid <= 1'b1;
            s1_boff0 <= addr0_q[2:0];
            s1_boff1 <= addr1_q[2:0];
            s1_eol   <= (sx == (r_src_w - 14'd1));
            if (sx == (r_src_w - 14'd1)) begin
              s0_done <= 1'b1;
            end else begin
              sx      <= sx + 14'd1;
              addr0_q <= addr0_comb;
              addr1_q <= addr1_comb;
            end
          end
        end

        ST_AR: begin
          if (arvalid && arready) begin
            arvalid <= 1'b0;
            r_beat  <= 3'd0;
            state   <= ST_R;
          end
        end

        ST_R: begin
          if (rvalid) begin
            r_beat <= r_beat + 3'd1;
            if (rlast || (r_beat == 3'd7)) begin
              state <= ST_LOOKUP;
            end
          end
        end

        ST_DRAIN: begin
          if (!out_valid || out_ready) begin
            line_done <= 1'b1;
            state     <= ST_IDLE;
          end
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule
