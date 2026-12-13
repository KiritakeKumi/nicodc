// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc Streaming AXI4 Writeback DMA (64-bit AXI4 Write Master)
// Packs post-dither pixels to XRGB8888 or ARGB2101010 matching model/src/pipeline.cpp,
// pairs 2 pixels per 64-bit beat (handling odd widths and 4B-aligned line pitches cleanly),
// buffers beats in a 32x72b nicodc_prim_ram_2p FIFO (with zero-bubble 1-cycle sync read prefetch),
// issues 64-bit INCR bursts (max 16 beats, never crossing 4 KiB boundaries),
// tracks B responses, and pulses done_pulse only after the final BVALID arrives.

module nicodc_wb_dma (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        dft_mbist_en = 1'b0,

  // Frame configuration
  input  logic        frame_start,
  input  logic        wb_en,
  input  logic        wb_format,     // 0 = XRGB8888, 1 = ARGB2101010
  input  logic [1:0]  out_bpc,       // 0 = BPC8, 1 = BPC6, 2 = BPC10
  input  logic [47:0] wb_addr,
  input  logic [15:0] wb_pitch,
  input  logic [13:0] width,
  input  logic [13:0] height,

  // Post-dither pixel input stream
  input  logic        in_valid,
  output logic        in_ready,
  input  logic [9:0]  in_r,
  input  logic [9:0]  in_g,
  input  logic [9:0]  in_b,
  input  logic        in_eol,
  input  logic        in_eof,

  // Status
  output logic        busy,
  output logic        done_pulse,
  output logic        err,
  output logic [15:0] lines_written,

  // 64-bit AXI4 Write Master
  output logic        awvalid,
  input  logic        awready,
  output logic [47:0] awaddr,
  output logic [7:0]  awlen,
  output logic [2:0]  awsize,
  output logic [1:0]  awburst,

  output logic        wvalid,
  input  logic        wready,
  output logic [63:0] wdata,
  output logic [7:0]  wstrb,
  output logic        wlast,

  input  logic        bvalid,
  output logic        bready,
  input  logic [1:0]  bresp
);

  // Absorb informational in_eol/in_eof cleanly (exact pixel counts track width/height)
  logic unused_in_flags;
  assign unused_in_flags = &{1'b0, in_eol, in_eof};

  // Latched frame configuration
  logic        r_wb_format;
  logic [1:0]  r_out_bpc;
  logic [15:0] r_wb_pitch;
  logic [13:0] r_width;
  logic [13:0] r_height;

  // Pixel packing matching model/src/pipeline.cpp lines 583-596
  logic [31:0] packed_px;
  always_comb begin
    logic [9:0] r10, g10, b10;
    logic [7:0] r8, g8, b8;
    r10 = (r_out_bpc == 2'd2) ? in_r : {in_r[7:0], in_r[7:6]};
    g10 = (r_out_bpc == 2'd2) ? in_g : {in_g[7:0], in_g[7:6]};
    b10 = (r_out_bpc == 2'd2) ? in_b : {in_b[7:0], in_b[7:6]};
    r8  = (r_out_bpc == 2'd2) ? in_r[9:2] : in_r[7:0];
    g8  = (r_out_bpc == 2'd2) ? in_g[9:2] : in_g[7:0];
    b8  = (r_out_bpc == 2'd2) ? in_b[9:2] : in_b[7:0];
    if (r_wb_format) begin
      packed_px = {2'b11, r10, g10, b10};
    end else begin
      packed_px = {8'hFF, r8, g8, b8};
    end
  end

  // 32-entry x 72-bit beat FIFO ({wstrb[7:0], wdata[63:0]}) backed by nicodc_prim_ram_2p
  localparam int FIFO_DEPTH = 32;
  localparam int FIFO_AW    = 5;

  logic [FIFO_AW-1:0] fifo_wr_ptr;
  logic [FIFO_AW-1:0] fifo_rd_ptr;
  logic [FIFO_AW:0]   fifo_cnt;
  logic [71:0]        fifo_rd_data;

  logic fifo_full;
  assign fifo_full = (fifo_cnt == FIFO_DEPTH[FIFO_AW:0]);

  // Front-end pixel packer state
  logic        fe_active;
  logic [13:0] fe_x;
  logic [13:0] fe_y;
  logic [47:0] fe_line_addr;
  logic        fe_lane_hi;   // 0 = next pixel goes to [31:0], 1 = next pixel goes to [63:32]
  logic        fe_have_lo;   // 1 = lo_px holds a valid lower pixel waiting for upper pixel
  logic [31:0] fe_lo_px;

  logic        fe_push;
  logic [63:0] fe_push_data;
  logic [7:0]  fe_push_strb;
  logic        fe_last_x;

  assign in_ready  = (!busy) ? 1'b1 : (fe_active && !fifo_full);
  assign fe_last_x = (fe_x == (r_width - 14'd1));

  always_comb begin
    fe_push      = 1'b0;
    fe_push_data = 64'd0;
    fe_push_strb = 8'd0;

    if (fe_active && in_valid && !fifo_full) begin
      if (!fe_lane_hi) begin
        if (fe_last_x) begin
          // Odd trailing pixel in lower lane
          fe_push      = 1'b1;
          fe_push_data = {32'd0, packed_px};
          fe_push_strb = 8'h0F;
        end
      end else begin
        // Upper lane: either paired with fe_lo_px (0xFF) or first pixel of 4B-odd line (0xF0)
        fe_push      = 1'b1;
        fe_push_data = {packed_px, fe_have_lo ? fe_lo_px : 32'd0};
        fe_push_strb = fe_have_lo ? 8'hFF : 8'hF0;
      end
    end
  end

  // Helper: number of 64-bit beats required for a line of width w starting at addr_bit2
  function automatic logic [13:0] calc_line_beats(
    input logic [13:0] w,
    input logic        addr_b2
  );
    calc_line_beats = {1'b0, w[13:1]} + {13'd0, (w[0] | addr_b2)};
  endfunction

  // Back-end AXI4 AW/W/B engine
  typedef enum logic [1:0] {
    BE_IDLE   = 2'd0,
    BE_PREP   = 2'd1,
    BE_AW     = 2'd2,
    BE_W      = 2'd3
  } be_state_t;

  be_state_t   be_state;
  logic [47:0] be_line_addr;
  logic [47:0] be_cur_addr;
  logic [13:0] be_y;
  logic [13:0] be_beats_rem;
  logic [4:0]  be_burst_beats;
  logic [4:0]  be_w_rem;
  logic        be_all_sent;
  logic [7:0]  b_outstanding;

  // Next burst size calculation (min(16, beats_to_4k, be_beats_rem))
  logic [9:0] beats_to_4k;
  logic [4:0] next_burst_beats;
  always_comb begin
    logic [13:0] lim_4k;
    logic [13:0] lim_min;
    beats_to_4k = 10'd512 - {1'b0, be_cur_addr[11:3]};
    lim_4k      = {4'd0, beats_to_4k};
    lim_min     = (be_beats_rem < lim_4k) ? be_beats_rem : lim_4k;
    if (lim_min >= 14'd16) begin
      next_burst_beats = 5'd16;
    end else begin
      next_burst_beats = lim_min[4:0];
    end
  end

  // Synchronous 2P RAM FIFO with 1-cycle lookahead prefetch:
  //   - Beat 0 prefetched on BE_AW handshake
  //   - Beats 1..K-1 prefetched on each BE_W handshake while be_w_rem > 1
  //   - Guaranteed wr_addr != rd_addr on every cycle (fifo_cnt in [2..31] when both active)
  logic fifo_pop;
  logic fifo_rd_en;
  assign wvalid     = (be_state == BE_W);
  assign wdata      = fifo_rd_data[63:0];
  assign wstrb      = fifo_rd_data[71:64];
  assign wlast      = (be_w_rem == 5'd1);
  assign fifo_pop   = wvalid && wready;
  assign fifo_rd_en = ((be_state == BE_AW) && awvalid && awready) ||
                      ((be_state == BE_W)  && wvalid  && wready && (be_w_rem > 5'd1));

  nicodc_prim_ram_2p #(
    .DEPTH         (FIFO_DEPTH),
    .DATA_W        (72),
    .INIT_ZERO     (1'b0),
    .FPGA_RAMSTYLE ("MLAB")
  ) u_wb_fifo (
    .wr_clk       (clk),
    .wr_en        (fe_push),
    .wr_addr      (fifo_wr_ptr),
    .wr_data      ({fe_push_strb, fe_push_data}),
    .rd_clk       (clk),
    .rd_en        (fifo_rd_en),
    .rd_addr      (fifo_rd_ptr),
    .rd_data      (fifo_rd_data),
    .dft_mbist_en (dft_mbist_en),
    .dft_ema      (3'd0)
  );

  // Constant AXI4 write burst parameters
  assign awsize  = 3'd3;   // 8 bytes per beat
  assign awburst = 2'b01;  // INCR
  assign bready  = 1'b1;

  logic aw_fire;
  logic b_fire;
  logic [47:0] next_fe_line;
  logic [47:0] next_be_line;
  assign aw_fire      = awvalid && awready;
  assign b_fire       = bvalid && bready;
  assign next_fe_line = fe_line_addr + {32'd0, r_wb_pitch};
  assign next_be_line = be_line_addr + {32'd0, r_wb_pitch};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy           <= 1'b0;
      done_pulse     <= 1'b0;
      err            <= 1'b0;
      lines_written  <= 16'd0;
      r_wb_format    <= 1'b0;
      r_out_bpc      <= 2'd0;
      r_wb_pitch     <= 16'd0;
      r_width        <= 14'd0;
      r_height       <= 14'd0;
      fifo_wr_ptr    <= {FIFO_AW{1'b0}};
      fifo_rd_ptr    <= {FIFO_AW{1'b0}};
      fifo_cnt       <= {(FIFO_AW+1){1'b0}};
      fe_active      <= 1'b0;
      fe_x           <= 14'd0;
      fe_y           <= 14'd0;
      fe_line_addr   <= 48'd0;
      fe_lane_hi     <= 1'b0;
      fe_have_lo     <= 1'b0;
      fe_lo_px       <= 32'd0;
      be_state       <= BE_IDLE;
      be_line_addr   <= 48'd0;
      be_cur_addr    <= 48'd0;
      be_y           <= 14'd0;
      be_beats_rem   <= 14'd0;
      be_burst_beats <= 5'd0;
      be_w_rem       <= 5'd0;
      be_all_sent    <= 1'b0;
      b_outstanding  <= 8'd0;
      awvalid        <= 1'b0;
      awaddr         <= 48'd0;
      awlen          <= 8'd0;
    end else begin
      done_pulse <= 1'b0;

      // Track B responses and errors
      case ({aw_fire, b_fire})
        2'b10:   b_outstanding <= b_outstanding + 8'd1;
        2'b01:   b_outstanding <= b_outstanding - 8'd1;
        default: ;
      endcase
      if (b_fire && (bresp != 2'b00)) begin
        err <= 1'b1;
      end

      // FIFO pointer & occupancy tracking
      if (fe_push) begin
        fifo_wr_ptr <= fifo_wr_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1};
      end
      if (fifo_rd_en) begin
        fifo_rd_ptr <= fifo_rd_ptr + {{(FIFO_AW-1){1'b0}}, 1'b1};
      end
      case ({fe_push, fifo_pop})
        2'b10:   fifo_cnt <= fifo_cnt + {{FIFO_AW{1'b0}}, 1'b1};
        2'b01:   fifo_cnt <= fifo_cnt - {{FIFO_AW{1'b0}}, 1'b1};
        default: ;
      endcase

      // Frame start
      if (frame_start && !busy) begin
        err           <= 1'b0;
        lines_written <= 16'd0;
        if (wb_en) begin
          if (width == 14'd0 || height == 14'd0) begin
            done_pulse <= 1'b1;
          end else begin
            busy          <= 1'b1;
            r_wb_format   <= wb_format;
            r_out_bpc     <= out_bpc;
            r_wb_pitch    <= wb_pitch;
            r_width       <= width;
            r_height      <= height;
            fifo_wr_ptr   <= {FIFO_AW{1'b0}};
            fifo_rd_ptr   <= {FIFO_AW{1'b0}};
            fifo_cnt      <= {(FIFO_AW+1){1'b0}};
            fe_active     <= 1'b1;
            fe_x          <= 14'd0;
            fe_y          <= 14'd0;
            fe_line_addr  <= wb_addr;
            fe_lane_hi    <= wb_addr[2];
            fe_have_lo    <= 1'b0;
            fe_lo_px      <= 32'd0;
            be_state      <= BE_PREP;
            be_line_addr  <= wb_addr;
            be_cur_addr   <= {wb_addr[47:3], 3'b000};
            be_y          <= 14'd0;
            be_beats_rem  <= calc_line_beats(width, wb_addr[2]);
            be_all_sent   <= 1'b0;
          end
        end
      end else if (busy) begin
        // Front-end pixel intake
        if (fe_active && in_valid && !fifo_full) begin
          if (fe_last_x) begin
            fe_x       <= 14'd0;
            fe_have_lo <= 1'b0;
            if (fe_y == (r_height - 14'd1)) begin
              fe_active <= 1'b0;
            end else begin
              fe_y         <= fe_y + 14'd1;
              fe_line_addr <= next_fe_line;
              fe_lane_hi   <= next_fe_line[2];
            end
          end else begin
            fe_x <= fe_x + 14'd1;
            if (!fe_lane_hi) begin
              fe_lo_px   <= packed_px;
              fe_have_lo <= 1'b1;
              fe_lane_hi <= 1'b1;
            end else begin
              fe_have_lo <= 1'b0;
              fe_lane_hi <= 1'b0;
            end
          end
        end

        // Back-end AXI4 burst state machine
        case (be_state)
          BE_PREP: begin
            if (!be_all_sent) begin
              if (fifo_cnt >= {1'b0, next_burst_beats}) begin
                awvalid        <= 1'b1;
                awaddr         <= {be_cur_addr[47:3], 3'b000};
                awlen          <= {3'd0, (next_burst_beats - 5'd1)};
                be_burst_beats <= next_burst_beats;
                be_w_rem       <= next_burst_beats;
                be_state       <= BE_AW;
              end
            end else if ((b_outstanding == 8'd0) && !aw_fire) begin
              busy       <= 1'b0;
              done_pulse <= 1'b1;
              be_state   <= BE_IDLE;
            end
          end

          BE_AW: begin
            if (awvalid && awready) begin
              awvalid  <= 1'b0;
              be_state <= BE_W;
            end
          end

          BE_W: begin
            if (wvalid && wready) begin
              if (be_w_rem == 5'd1) begin
                be_state <= BE_PREP;
                if (be_beats_rem == {9'd0, be_burst_beats}) begin
                  // Finished current scanline
                  lines_written <= lines_written + 16'd1;
                  if (be_y == (r_height - 14'd1)) begin
                    be_all_sent <= 1'b1;
                  end else begin
                    be_y         <= be_y + 14'd1;
                    be_line_addr <= next_be_line;
                    be_cur_addr  <= {next_be_line[47:3], 3'b000};
                    be_beats_rem <= calc_line_beats(r_width, next_be_line[2]);
                  end
                end else begin
                  be_cur_addr  <= be_cur_addr + {40'd0, be_burst_beats, 3'b000};
                  be_beats_rem <= be_beats_rem - {9'd0, be_burst_beats};
                end
              end else begin
                be_w_rem <= be_w_rem - 5'd1;
              end
            end
          end

          default: be_state <= BE_IDLE;
        endcase
      end
    end
  end

endmodule
