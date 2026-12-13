// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc 2D surface byte offset calculator (Linear + nicogpu t64k untiler)
// Bit-exact equivalent to nicodc::surface_2d_offset() in model/include/nicodc/t64k.hpp.
// Pure combinational; vendor-neutral synthesizable SystemVerilog.

module nicodc_t64k_addr (
  input  logic [1:0]  modifier,    // 0 = LINEAR, 1 = T64K
  input  logic [1:0]  eb_log2,     // 0 = 1B, 1 = 2B, 2 = 4B
  input  logic [13:0] x,
  input  logic [13:0] y,
  input  logic [13:0] surf_w,
  input  logic [13:0] surf_h,
  input  logic [15:0] pitch,
  output logic [31:0] byte_offset
);

  logic [31:0] lin_off;
  logic [31:0] t64k_off;

  // Linear address: y * pitch + (x << eb_log2)
  logic [31:0] x_scaled;
  always_comb begin
    case (eb_log2)
      2'd0:    x_scaled = {18'd0, x};
      2'd1:    x_scaled = {17'd0, x, 1'b0};
      default: x_scaled = {16'd0, x, 2'b00};
    endcase
    lin_off = ({18'd0, y} * {16'd0, pitch}) + x_scaled;
  end

  // t64k 2D address (both full-tile and mip-tail modes)
  logic        in_tail;
  logic [7:0]  inner_byte;
  logic [7:0]  mi_in_tile;
  logic [11:0] micro_grid_x;
  logic [10:0] mx;
  logic [10:0] my;
  logic [23:0] tail_mi;
  logic [7:0]  tile_grid_x;
  logic [6:0]  tx;
  logic [6:0]  ty;
  logic [15:0] tile_idx;

  logic [14:0] surf_w_p7;
  logic [14:0] surf_w_p15;
  logic [14:0] surf_w_p127;
  logic [14:0] surf_w_p255;
  logic        unused_low_bits;

  always_comb begin
    surf_w_p7       = {1'b0, surf_w} + 15'd7;
    surf_w_p15      = {1'b0, surf_w} + 15'd15;
    surf_w_p127     = {1'b0, surf_w} + 15'd127;
    surf_w_p255     = {1'b0, surf_w} + 15'd255;
    unused_low_bits = &{1'b0, surf_w_p7[2:0], surf_w_p15[3:0], surf_w_p127[6:0], surf_w_p255[7:0]};

    case (eb_log2)
      // eb = 1: tw=256 (8), th=256 (8), mw=16 (4), mh=16 (4)
      2'd0: begin
        in_tail      = (surf_w < 14'd256) || (surf_h < 14'd256);
        inner_byte   = {y[3], x[3], y[2], x[2], y[1], x[1], y[0], x[0]};
        mi_in_tile   = {y[7:4], x[7:4]};
        micro_grid_x = {1'b0, surf_w_p15[14:4]};
        mx           = {1'b0, x[13:4]};
        my           = {1'b0, y[13:4]};
        tile_grid_x  = {1'b0, surf_w_p255[14:8]};
        tx           = {1'b0, x[13:8]};
        ty           = {1'b0, y[13:8]};
      end

      // eb = 2: tw=256 (8), th=128 (7), mw=16 (4), mh=8 (3)
      2'd1: begin
        in_tail      = (surf_w < 14'd256) || (surf_h < 14'd128);
        inner_byte   = {x[3], y[2], x[2], y[1], x[1], y[0], x[0], 1'b0};
        mi_in_tile   = {y[6:3], x[7:4]};
        micro_grid_x = {1'b0, surf_w_p15[14:4]};
        mx           = {1'b0, x[13:4]};
        my           = y[13:3];
        tile_grid_x  = {1'b0, surf_w_p255[14:8]};
        tx           = {1'b0, x[13:8]};
        ty           = y[13:7];
      end

      // eb = 4: tw=128 (7), th=128 (7), mw=8 (3), mh=8 (3)
      default: begin
        in_tail      = (surf_w < 14'd128) || (surf_h < 14'd128);
        inner_byte   = {y[2], x[2], y[1], x[1], y[0], x[0], 2'b00};
        mi_in_tile   = {y[6:3], x[6:3]};
        micro_grid_x = surf_w_p7[14:3];
        mx           = x[13:3];
        my           = y[13:3];
        tile_grid_x  = surf_w_p127[14:7];
        tx           = x[13:7];
        ty           = y[13:7];
      end
    endcase

    tail_mi  = ({13'd0, my} * {12'd0, micro_grid_x}) + {13'd0, mx};
    tile_idx = ({9'd0, ty} * {8'd0, tile_grid_x}) + {9'd0, tx};

    if (in_tail) begin
      t64k_off = {tail_mi, inner_byte};
    end else begin
      t64k_off = {tile_idx, mi_in_tile, inner_byte};
    end
  end

  assign byte_offset = (modifier == 2'd1) ? t64k_off : lin_off;

endmodule
