// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_timing_gen_4p.sv
// Programmable 4-pixel-per-beat VESA/CTA timing generator + built-in test pattern generator.
// All horizontal timing parameters must be multiples of 4 (true for all standard VESA/CTA modes).
//
// Supported built-in patterns (pat_sel):
//   3'd0: 8-color SMPTE-like bars + 2px white frame border + moving white box (live-motion proof)
//   3'd1: Horizontal R / G / B 8-bit gradient bands (instant channel-order / bit-order check)
//   3'd2: 16x16 checkerboard (SI / equalization stress check)
//   3'd3: Solid Red   (0xFF0000)
//   3'd4: Solid Green (0x00FF00)
//   3'd5: Solid Blue  (0x0000FF)
//   3'd6: Solid White (0xFFFFFF)
//   3'd7: Solid Black (0x000000)

module nicodc_timing_gen_4p (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        pix_ready,
    // Mode timing (all H parameters must be multiples of 4)
    input  wire [13:0] h_active,
    input  wire [13:0] h_fp,
    input  wire [13:0] h_sync,
    input  wire [13:0] h_bp,
    input  wire [13:0] v_active,
    input  wire [13:0] v_fp,
    input  wire [13:0] v_sync,
    input  wire [13:0] v_bp,
    input  wire        hs_pol,      // 1 = active high, 0 = active low
    input  wire        vs_pol,      // 1 = active high, 0 = active low
    input  wire [2:0]  pat_sel,
    // 4-pixel output
    output reg  [3:0]  pix_de,
    output reg  [3:0]  pix_hs,
    output reg  [3:0]  pix_vs,
    output reg  [31:0] pix_r,
    output reg  [31:0] pix_g,
    output reg  [31:0] pix_b,
    output reg  [31:0] frame_cnt
);
    wire [13:0] h_sync_start = h_active + h_fp;
    wire [13:0] h_sync_end   = h_sync_start + h_sync;
    wire [13:0] h_total      = h_sync_end + h_bp;

    wire [13:0] v_sync_start = v_active + v_fp;
    wire [13:0] v_sync_end   = v_sync_start + v_sync;
    wire [13:0] v_total      = v_sync_end + v_bp;

    reg [13:0] hx;
    reg [13:0] vy;

    // Moving 64x64 indicator box (proves live refresh)
    reg [13:0] box_x, box_y;
    reg        box_dx, box_dy;

    wire [13:0] h_next = hx + 14'd4;
    wire        h_last = (h_next >= h_total);
    wire        v_last = (vy + 14'd1 >= v_total);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hx        <= 14'd0;
            vy        <= 14'd0;
            frame_cnt <= 32'd0;
            box_x     <= 14'd128;
            box_y     <= 14'd128;
            box_dx    <= 1'b0;
            box_dy    <= 1'b0;
        end else if (pix_ready) begin
            if (h_last) begin
                hx <= 14'd0;
                if (v_last) begin
                    vy        <= 14'd0;
                    frame_cnt <= frame_cnt + 32'd1;
                    // Update bouncing box once per frame
                    if (!box_dx) begin
                        if (box_x + 14'd72 >= h_active) begin
                            box_dx <= 1'b1;
                            box_x  <= (box_x >= 14'd4) ? (box_x - 14'd4) : 14'd0;
                        end else begin
                            box_x  <= box_x + 14'd4;
                        end
                    end else begin
                        if (box_x <= 14'd8) begin
                            box_dx <= 1'b0;
                            box_x  <= box_x + 14'd4;
                        end else begin
                            box_x  <= box_x - 14'd4;
                        end
                    end
                    if (!box_dy) begin
                        if (box_y + 14'd72 >= v_active) begin
                            box_dy <= 1'b1;
                            box_y  <= (box_y >= 14'd4) ? (box_y - 14'd4) : 14'd0;
                        end else begin
                            box_y  <= box_y + 14'd4;
                        end
                    end else begin
                        if (box_y <= 14'd8) begin
                            box_dy <= 1'b0;
                            box_y  <= box_y + 14'd4;
                        end else begin
                            box_y  <= box_y - 14'd4;
                        end
                    end
                end else begin
                    vy <= vy + 14'd1;
                end
            end else begin
                hx <= h_next;
            end
        end
    end

    // Pattern pixel generator
    function automatic [23:0] gen_pixel(
        input [13:0] x,
        input [13:0] y,
        input [13:0] w,
        input [13:0] h,
        input [13:0] bx,
        input [13:0] by,
        input [2:0]  sel
    );
        reg [7:0] r, g, b;
        reg       border;
        reg       in_box;
        reg [2:0] bar_idx;
        begin
            border = (x < 14'd2) || (x + 14'd2 >= w) || (y < 14'd2) || (y + 14'd2 >= h);
            in_box = (x >= bx) && (x < bx + 14'd64) && (y >= by) && (y < by + 14'd64);
            // 8 equal bars approximated by x*8 / w via shift-compare thresholds:
            // Compare against w/8 .. 7w/8 using simple shifts (exact for 640,800,1024,1280,1920,2560,3840)
            if      (x < (w >> 3))                         bar_idx = 3'd0;
            else if (x < (w >> 2))                         bar_idx = 3'd1;
            else if (x < ((w >> 2) + (w >> 3)))            bar_idx = 3'd2;
            else if (x < (w >> 1))                         bar_idx = 3'd3;
            else if (x < ((w >> 1) + (w >> 3)))            bar_idx = 3'd4;
            else if (x < ((w >> 1) + (w >> 2)))            bar_idx = 3'd5;
            else if (x < ((w >> 1) + (w >> 2) + (w >> 3))) bar_idx = 3'd6;
            else                                           bar_idx = 3'd7;

            case (sel)
                3'd0: begin // 8-color bars + white border + moving box
                    if (border) begin
                        {r, g, b} = 24'hFFFFFF;
                    end else if (in_box) begin
                        {r, g, b} = 24'hFFFFFF;
                    end else begin
                        case (bar_idx)
                            3'd0: {r, g, b} = 24'hEBEBEB; // White
                            3'd1: {r, g, b} = 24'hEBEB10; // Yellow
                            3'd2: {r, g, b} = 24'h10EBEB; // Cyan
                            3'd3: {r, g, b} = 24'h10EB10; // Green
                            3'd4: {r, g, b} = 24'hEB10EB; // Magenta
                            3'd5: {r, g, b} = 24'hEB1010; // Red
                            3'd6: {r, g, b} = 24'h1010EB; // Blue
                            3'd7: {r, g, b} = 24'h101010; // Black
                        endcase
                    end
                end
                3'd1: begin // Horizontal R / G / B / Gray ramp bands
                    if (y < (h >> 2))
                        {r, g, b} = {x[9:2], 8'h00, 8'h00};
                    else if (y < (h >> 1))
                        {r, g, b} = {8'h00, x[9:2], 8'h00};
                    else if (y < ((h >> 1) + (h >> 2)))
                        {r, g, b} = {8'h00, 8'h00, x[9:2]};
                    else
                        {r, g, b} = {x[9:2], x[9:2], x[9:2]};
                end
                3'd2: begin // 16x16 checkerboard
                    {r, g, b} = (x[4] ^ y[4]) ? 24'hFFFFFF : 24'h000000;
                end
                3'd3: {r, g, b} = 24'hFF0000;
                3'd4: {r, g, b} = 24'h00FF00;
                3'd5: {r, g, b} = 24'h0000FF;
                3'd6: {r, g, b} = 24'hFFFFFF;
                default: {r, g, b} = 24'h000000;
            endcase
            gen_pixel = {r, g, b};
        end
    endfunction

    wire v_act_now = (vy < v_active);
    wire vs_raw    = (vy >= v_sync_start) && (vy < v_sync_end);
    wire vs_out    = vs_pol ? vs_raw : ~vs_raw;

    wire h_act_now = (hx < h_active);
    wire hs_raw    = (hx >= h_sync_start) && (hx < h_sync_end);
    wire hs_out    = hs_pol ? hs_raw : ~hs_raw;

    wire [23:0] p0 = gen_pixel(hx + 14'd0, vy, h_active, v_active, box_x, box_y, pat_sel);
    wire [23:0] p1 = gen_pixel(hx + 14'd1, vy, h_active, v_active, box_x, box_y, pat_sel);
    wire [23:0] p2 = gen_pixel(hx + 14'd2, vy, h_active, v_active, box_x, box_y, pat_sel);
    wire [23:0] p3 = gen_pixel(hx + 14'd3, vy, h_active, v_active, box_x, box_y, pat_sel);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pix_de <= 4'd0;
            pix_hs <= 4'd0;
            pix_vs <= 4'd0;
            pix_r  <= 32'd0;
            pix_g  <= 32'd0;
            pix_b  <= 32'd0;
        end else if (pix_ready) begin
            pix_de <= {4{h_act_now & v_act_now}};
            pix_hs <= {4{hs_out}};
            pix_vs <= {4{vs_out}};
            if (h_act_now & v_act_now) begin
                pix_r <= {p3[23:16], p2[23:16], p1[23:16], p0[23:16]};
                pix_g <= {p3[15:8],  p2[15:8],  p1[15:8],  p0[15:8]};
                pix_b <= {p3[7:0],   p2[7:0],   p1[7:0],   p0[7:0]};
            end else begin
                pix_r <= 32'd0;
                pix_g <= 32'd0;
                pix_b <= 32'd0;
            end
        end
    end
endmodule
