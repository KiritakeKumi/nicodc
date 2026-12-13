// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_timing_gen_1p.sv
// Programmable 1-pixel-per-cycle VESA/CTA timing generator + VRR (Adaptive-Sync)
// + built-in test pattern generator for ICS55 55nm ASIC native DPI output (up to 148.5 MHz 1080p60).
//
// Features:
//   - Supports arbitrary pixel-accurate horizontal & vertical timings (no multiple-of-4 restriction).
//   - Full polarity control for HSYNC, VSYNC, and DE (1 = active high, 0 = active low).
//   - VRR / Adaptive-Sync: when vrr_en=1, extends vertical front porch up to vfp_max lines
//     until commit_pending asserts (at least v_fp lines are always emitted).
//   - Emits registered 1-cycle vblank_pulse at the exact start of vertical blanking,
//     in_vblank level, cur_line[15:0], and frame_cnt[31:0].
//   - Built-in 8-mode test pattern generator (pat_sel 0..7) matching nicodc_timing_gen_4p.

module nicodc_timing_gen_1p (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        en             = 1'b1,
    input  logic        reinit         = 1'b0,
    // Programmable VESA/CTA timing (arbitrary pixel counts)
    input  logic [15:0] h_active,
    input  logic [15:0] h_fp,
    input  logic [15:0] h_sync,
    input  logic [15:0] h_bp,
    input  logic [15:0] v_active,
    input  logic [15:0] v_fp,
    input  logic [15:0] v_sync,
    input  logic [15:0] v_bp,
    input  logic        hs_pol,        // 1 = active high, 0 = active low
    input  logic        vs_pol,        // 1 = active high, 0 = active low
    input  logic        de_pol,        // 1 = active high, 0 = active low
    // VRR (Adaptive-Sync)
    input  logic        vrr_en,
    input  logic [15:0] vfp_max,
    input  logic        commit_pending,
    // Built-in fallback test pattern selector
    input  logic [2:0]  pat_sel,
    // Registered 1-pixel/cycle output
    output logic        pix_de,
    output logic        pix_hs,
    output logic        pix_vs,
    output logic [7:0]  pix_r,
    output logic [7:0]  pix_g,
    output logic [7:0]  pix_b,
    // Registered VBLANK / line / frame telemetry
    output logic        vblank_pulse,  // 1-cycle pulse at start of vblank
    output logic        in_vblank,     // 1 during all vertical blanking lines
    output logic [15:0] cur_line,
    output logic [31:0] frame_cnt
);

    localparam logic [1:0]
        VP_ACT  = 2'd0,
        VP_FP   = 2'd1,
        VP_SYNC = 2'd2,
        VP_BP   = 2'd3;

    // Safe guarded timing bounds (avoid 0-length active/total deadlock)
    wire [15:0] h_act_eff    = (h_active != 16'd0) ? h_active : 16'd1;
    wire [15:0] h_sync_start = h_act_eff + h_fp;
    wire [15:0] h_sync_end   = h_sync_start + h_sync;
    wire [15:0] h_total_raw  = h_sync_end + h_bp;
    wire [15:0] h_total_eff  = (h_total_raw != 16'd0) ? h_total_raw : 16'd1;

    wire [15:0] v_act_eff    = (v_active != 16'd0) ? v_active : 16'd1;
    wire [15:0] v_fp_lim     = (vfp_max > v_fp) ? vfp_max : v_fp;

    logic [15:0] hx;
    logic [15:0] vy;
    logic [1:0]  v_phase;
    logic [15:0] v_cnt;

    // Moving 64x64 indicator box for pat_sel == 0
    logic [15:0] box_x, box_y;
    logic        box_dx, box_dy;

    wire [15:0] h_next = hx + 16'd1;
    wire        h_last = (h_next >= h_total_eff);

    // Determine vertical frame-wrap & next phase on h_last
    logic [1:0]  v_phase_next;
    logic [15:0] v_cnt_next;
    logic [15:0] vy_next;
    logic        frame_wrap;

    always_comb begin
        v_phase_next = v_phase;
        v_cnt_next   = v_cnt;
        vy_next      = vy;
        frame_wrap   = 1'b0;

        if (h_last) begin
            case (v_phase)
                VP_ACT: begin
                    if ((v_cnt + 16'd1) >= v_act_eff) begin
                        v_cnt_next = 16'd0;
                        if ((v_fp != 16'd0) || (vrr_en && (v_fp_lim != 16'd0) && !commit_pending)) begin
                            v_phase_next = VP_FP;
                            vy_next      = vy + 16'd1;
                        end else if (v_sync != 16'd0) begin
                            v_phase_next = VP_SYNC;
                            vy_next      = vy + 16'd1;
                        end else if (v_bp != 16'd0) begin
                            v_phase_next = VP_BP;
                            vy_next      = vy + 16'd1;
                        end else begin
                            v_phase_next = VP_ACT;
                            vy_next      = 16'd0;
                            frame_wrap   = 1'b1;
                        end
                    end else begin
                        v_cnt_next = v_cnt + 16'd1;
                        vy_next    = vy + 16'd1;
                    end
                end

                VP_FP: begin
                    if (((v_cnt + 16'd1) >= v_fp) &&
                        (!vrr_en || commit_pending || ((v_cnt + 16'd1) >= v_fp_lim))) begin
                        v_cnt_next = 16'd0;
                        if (v_sync != 16'd0) begin
                            v_phase_next = VP_SYNC;
                            vy_next      = vy + 16'd1;
                        end else if (v_bp != 16'd0) begin
                            v_phase_next = VP_BP;
                            vy_next      = vy + 16'd1;
                        end else begin
                            v_phase_next = VP_ACT;
                            vy_next      = 16'd0;
                            frame_wrap   = 1'b1;
                        end
                    end else begin
                        v_cnt_next = v_cnt + 16'd1;
                        vy_next    = vy + 16'd1;
                    end
                end

                VP_SYNC: begin
                    if ((v_cnt + 16'd1) >= v_sync) begin
                        v_cnt_next = 16'd0;
                        if (v_bp != 16'd0) begin
                            v_phase_next = VP_BP;
                            vy_next      = vy + 16'd1;
                        end else begin
                            v_phase_next = VP_ACT;
                            vy_next      = 16'd0;
                            frame_wrap   = 1'b1;
                        end
                    end else begin
                        v_cnt_next = v_cnt + 16'd1;
                        vy_next    = vy + 16'd1;
                    end
                end

                default: begin // VP_BP
                    if ((v_cnt + 16'd1) >= v_bp) begin
                        v_phase_next = VP_ACT;
                        v_cnt_next   = 16'd0;
                        vy_next      = 16'd0;
                        frame_wrap   = 1'b1;
                    end else begin
                        v_cnt_next = v_cnt + 16'd1;
                        vy_next    = vy + 16'd1;
                    end
                end
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hx        <= 16'd0;
            vy        <= 16'd0;
            v_phase   <= VP_ACT;
            v_cnt     <= 16'd0;
            frame_cnt <= 32'd0;
            box_x     <= 16'd128;
            box_y     <= 16'd128;
            box_dx    <= 1'b0;
            box_dy    <= 1'b0;
        end else if (reinit || !en) begin
            hx        <= 16'd0;
            vy        <= 16'd0;
            v_phase   <= VP_ACT;
            v_cnt     <= 16'd0;
        end else begin
            if (h_last) begin
                hx      <= 16'd0;
                vy      <= vy_next;
                v_phase <= v_phase_next;
                v_cnt   <= v_cnt_next;
                if (frame_wrap) begin
                    frame_cnt <= frame_cnt + 32'd1;
                    // Update bouncing indicator box once per frame
                    if (!box_dx) begin
                        if (box_x + 16'd72 >= h_act_eff) begin
                            box_dx <= 1'b1;
                            box_x  <= (box_x >= 16'd4) ? (box_x - 16'd4) : 16'd0;
                        end else begin
                            box_x  <= box_x + 16'd4;
                        end
                    end else begin
                        if (box_x <= 16'd8) begin
                            box_dx <= 1'b0;
                            box_x  <= box_x + 16'd4;
                        end else begin
                            box_x  <= box_x - 16'd4;
                        end
                    end
                    if (!box_dy) begin
                        if (box_y + 16'd72 >= v_act_eff) begin
                            box_dy <= 1'b1;
                            box_y  <= (box_y >= 16'd4) ? (box_y - 16'd4) : 16'd0;
                        end else begin
                            box_y  <= box_y + 16'd4;
                        end
                    end else begin
                        if (box_y <= 16'd8) begin
                            box_dy <= 1'b0;
                            box_y  <= box_y + 16'd4;
                        end else begin
                            box_y  <= box_y - 16'd4;
                        end
                    end
                end
            end else begin
                hx <= h_next;
            end
        end
    end

    // Pattern pixel generator (matches nicodc_timing_gen_4p)
    function automatic logic [23:0] gen_pixel(
        input logic [15:0] x,
        input logic [15:0] y,
        input logic [15:0] w,
        input logic [15:0] h,
        input logic [15:0] bx,
        input logic [15:0] by,
        input logic [2:0]  sel
    );
        logic [7:0] r, g, b;
        logic       border;
        logic       in_box;
        logic [2:0] bar_idx;
        begin
            border = (x < 16'd2) || (x + 16'd2 >= w) || (y < 16'd2) || (y + 16'd2 >= h);
            in_box = (x >= bx) && (x < bx + 16'd64) && (y >= by) && (y < by + 16'd64);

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
                    if (border || in_box) begin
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
            return {r, g, b};
        end
    endfunction

    wire v_act_now   = (v_phase == VP_ACT);
    wire vblank_now  = (v_phase != VP_ACT);
    wire vs_raw      = (v_phase == VP_SYNC);
    wire h_act_now   = (hx < h_act_eff);
    wire hs_raw      = (hx >= h_sync_start) && (hx < h_sync_end);
    wire de_raw      = h_act_now && v_act_now;

    wire hs_out      = hs_pol ? hs_raw : ~hs_raw;
    wire vs_out      = vs_pol ? vs_raw : ~vs_raw;
    wire de_out      = de_pol ? de_raw : ~de_raw;

    wire [23:0] pat_px = gen_pixel(hx, vy, h_act_eff, v_act_eff, box_x, box_y, pat_sel);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pix_de       <= 1'b0;
            pix_hs       <= 1'b0;
            pix_vs       <= 1'b0;
            pix_r        <= 8'd0;
            pix_g        <= 8'd0;
            pix_b        <= 8'd0;
            vblank_pulse <= 1'b0;
            in_vblank    <= 1'b0;
            cur_line     <= 16'd0;
        end else if (reinit || !en) begin
            pix_de       <= de_pol ? 1'b0 : 1'b1;
            pix_hs       <= hs_pol ? 1'b0 : 1'b1;
            pix_vs       <= vs_pol ? 1'b0 : 1'b1;
            pix_r        <= 8'd0;
            pix_g        <= 8'd0;
            pix_b        <= 8'd0;
            vblank_pulse <= 1'b0;
            in_vblank    <= 1'b0;
            cur_line     <= 16'd0;
        end else begin
            pix_de       <= de_out;
            pix_hs       <= hs_out;
            pix_vs       <= vs_out;
            vblank_pulse <= vblank_now && !in_vblank;
            in_vblank    <= vblank_now;
            cur_line     <= vy;

            if (de_raw) begin
                pix_r <= pat_px[23:16];
                pix_g <= pat_px[15:8];
                pix_b <= pat_px[7:0];
            end else begin
                pix_r <= 8'd0;
                pix_g <= 8'd0;
                pix_b <= 8'd0;
            end
        end
    end

endmodule
