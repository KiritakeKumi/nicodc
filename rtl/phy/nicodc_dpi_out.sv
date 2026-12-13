// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_dpi_out.sv
// ICS55 55nm ASIC 1080p60 parallel DPI output stage for external HDMI TX bridges
// (e.g. Sil9022A / ADV7513 / LT8618SXB).
//
// Input: 1 pixel/cycle in pix_clk domain with canonical active-high in_de, in_hs, in_vs.
// Polarity (de_pol, hs_pol, vs_pol: 1 = active high, 0 = active low) is applied at the
// final registered IO stage.
//
// Supported DPI output modes (dpi_mode[1:0]):
//   2'd0 (RGB24_SDR)     : 24-bit RGB SDR up to 148.5 MHz
//                          dpi_data_hi = {r, g, b}, dpi_data_lo = {r, g, b}, dpi_ddr_mode = 0
//   2'd1 (RGB12_DDR)     : 12-bit DDR RGB (half pin count)
//                          dpi_data_hi = {12'd0, r, g[7:4]} (rising edge)
//                          dpi_data_lo = {12'd0, g[3:0], b} (falling edge)
//                          dpi_ddr_mode = 1
//   2'd2 (YUV422_16_DDR) : BT.709 limited-range RGB -> YCbCr 4:2:2 2-pixel pair converter
//                          Even pixel: dpi_data_hi[15:0] = {Y0, Cb_avg}, dpi_data_lo[15:0] = {Y1, Cr_avg}
//                          Odd  pixel: dpi_data_hi[15:0] = {Y1, Cr_avg}, dpi_data_lo[15:0] = {Y1, Cr_avg}
//                          dpi_ddr_mode = 1
//                          Supports both 16-bit SDR (1 pix/clk on dpi_data_hi[15:0]) and
//                          16-bit DDR (2 pix/DDR-clk at 74.25 MHz via hi={Y0,Cb}, lo={Y1,Cr}).
//
// Pipeline latency: uniform 3 pix_clk cycles across all modes, fully registered IO outputs
// for 55nm 148.5 MHz+ timing closure.

module nicodc_dpi_out (
    input  logic        pix_clk,
    input  logic        pix_rst_n,
    input  logic        dpi_en,
    input  logic [1:0]  dpi_mode,     // 0=RGB24_SDR, 1=RGB12_DDR, 2=YUV422_16_DDR
    input  logic        pclk_inv,
    input  logic        de_pol,       // 1 = active high, 0 = active low
    input  logic        hs_pol,       // 1 = active high, 0 = active low
    input  logic        vs_pol,       // 1 = active high, 0 = active low
    input  logic [7:0]  in_r,
    input  logic [7:0]  in_g,
    input  logic [7:0]  in_b,
    input  logic        in_de,        // active-high internal DE
    input  logic        in_hs,        // active-high internal HSYNC
    input  logic        in_vs,        // active-high internal VSYNC
    // Cleanly registered IO outputs
    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,
    output logic [23:0] dpi_data_lo,
    output logic        dpi_ddr_mode,
    output logic        dpi_pclk_inv
);

    localparam logic [1:0]
        MODE_RGB24_SDR     = 2'd0,
        MODE_RGB12_DDR     = 2'd1,
        MODE_YUV422_16_DDR = 2'd2;

    // -------------------------------------------------------------------------
    // BT.709 Full-Range RGB [0..255] -> Limited-Range YCbCr [Y:16..235, C:16..240]
    //   Y  = (( 47*R + 157*G +  16*B + 128) >>> 8) + 16
    //   Cb = ((-26*R -  86*G + 112*B + 128) >>> 8) + 128
    //   Cr = ((112*R - 102*G -  10*B + 128) >>> 8) + 128
    // -------------------------------------------------------------------------
    function automatic logic [7:0] clamp_u8(
        input logic signed [16:0] val,
        input logic signed [16:0] lo,
        input logic signed [16:0] hi
    );
        if (val < lo)      return lo[7:0];
        else if (val > hi) return hi[7:0];
        else               return val[7:0];
    endfunction

    logic signed [16:0] r_s, g_s, b_s;
    logic signed [16:0] y_acc, cb_acc, cr_acc;
    logic signed [16:0] y_val, cb_val, cr_val;
    logic [7:0]         y_c, cb_c, cr_c;

    always_comb begin
        r_s    = $signed({9'd0, in_r});
        g_s    = $signed({9'd0, in_g});
        b_s    = $signed({9'd0, in_b});

        y_acc  = (17'sd47  * r_s) + (17'sd157 * g_s) + (17'sd16  * b_s) + 17'sd128;
        cb_acc = (-17'sd26 * r_s) - (17'sd86  * g_s) + (17'sd112 * b_s) + 17'sd128;
        cr_acc = (17'sd112 * r_s) - (17'sd102 * g_s) - (17'sd10  * b_s) + 17'sd128;

        y_val  = (y_acc  >>> 8) + 17'sd16;
        cb_val = (cb_acc >>> 8) + 17'sd128;
        cr_val = (cr_acc >>> 8) + 17'sd128;

        y_c    = clamp_u8(y_val,  17'sd16, 17'sd235);
        cb_c   = clamp_u8(cb_val, 17'sd16, 17'sd240);
        cr_c   = clamp_u8(cr_val, 17'sd16, 17'sd240);
    end

    // -------------------------------------------------------------------------
    // Stage 1: Register RGB + BT.709 YCbCr + even/odd active pixel parity
    // -------------------------------------------------------------------------
    logic       s1_de, s1_hs, s1_vs, s1_odd;
    logic [7:0] s1_r, s1_g, s1_b;
    logic [7:0] s1_y, s1_cb, s1_cr;
    logic       next_odd;

    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            s1_de    <= 1'b0;
            s1_hs    <= 1'b0;
            s1_vs    <= 1'b0;
            s1_odd   <= 1'b0;
            next_odd <= 1'b0;
            s1_r     <= 8'd0;
            s1_g     <= 8'd0;
            s1_b     <= 8'd0;
            s1_y     <= 8'd16;
            s1_cb    <= 8'd128;
            s1_cr    <= 8'd128;
        end else begin
            s1_de <= in_de;
            s1_hs <= in_hs;
            s1_vs <= in_vs;
            s1_r  <= in_r;
            s1_g  <= in_g;
            s1_b  <= in_b;
            s1_y  <= y_c;
            s1_cb <= cb_c;
            s1_cr <= cr_c;

            if (in_de) begin
                s1_odd   <= next_odd;
                next_odd <= ~next_odd;
            end else begin
                s1_odd   <= 1'b0;
                next_odd <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: 1-pixel lookahead shift register (s2 = pixel N, s1 = pixel N+1)
    // -------------------------------------------------------------------------
    logic       s2_de, s2_hs, s2_vs, s2_odd;
    logic [7:0] s2_r, s2_g, s2_b;
    logic [7:0] s2_y, s2_cb, s2_cr;

    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            s2_de  <= 1'b0;
            s2_hs  <= 1'b0;
            s2_vs  <= 1'b0;
            s2_odd <= 1'b0;
            s2_r   <= 8'd0;
            s2_g   <= 8'd0;
            s2_b   <= 8'd0;
            s2_y   <= 8'd16;
            s2_cb  <= 8'd128;
            s2_cr  <= 8'd128;
        end else begin
            s2_de  <= s1_de;
            s2_hs  <= s1_hs;
            s2_vs  <= s1_vs;
            s2_odd <= s1_odd;
            s2_r   <= s1_r;
            s2_g   <= s1_g;
            s2_b   <= s1_b;
            s2_y   <= s1_y;
            s2_cb  <= s1_cb;
            s2_cr  <= s1_cr;
        end
    end

    // 2-pixel horizontal chroma average for even pixel (s2) + odd neighbor (s1)
    wire [8:0] cb_sum = {1'b0, s2_cb} + {1'b0, s1_cb} + 9'd1;
    wire [8:0] cr_sum = {1'b0, s2_cr} + {1'b0, s1_cr} + 9'd1;
    wire [7:0] cb_avg = s1_de ? cb_sum[8:1] : s2_cb;
    wire [7:0] cr_avg = s1_de ? cr_sum[8:1] : s2_cr;
    wire [7:0] y1_eff = s1_de ? s1_y        : s2_y;

    logic unused_lsb;
    assign unused_lsb = &{1'b0, cb_sum[0], cr_sum[0]};

    logic [7:0] cr_pair_hold;

    // -------------------------------------------------------------------------
    // Stage 3: Registered IO Output Stage (polarity + mode formatting)
    // -------------------------------------------------------------------------
    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            dpi_de       <= 1'b0;
            dpi_hsync    <= 1'b0;
            dpi_vsync    <= 1'b0;
            dpi_data_hi  <= 24'd0;
            dpi_data_lo  <= 24'd0;
            dpi_ddr_mode <= 1'b0;
            dpi_pclk_inv <= 1'b0;
            cr_pair_hold <= 8'd128;
        end else begin
            dpi_pclk_inv <= pclk_inv;
            dpi_ddr_mode <= (dpi_mode == MODE_RGB12_DDR) || (dpi_mode == MODE_YUV422_16_DDR);

            if (!dpi_en) begin
                dpi_de       <= 1'b0;
                dpi_hsync    <= 1'b0;
                dpi_vsync    <= 1'b0;
                dpi_data_hi  <= 24'd0;
                dpi_data_lo  <= 24'd0;
                cr_pair_hold <= 8'd128;
            end else begin
                dpi_de    <= de_pol ? s2_de : ~s2_de;
                dpi_hsync <= hs_pol ? s2_hs : ~s2_hs;
                dpi_vsync <= vs_pol ? s2_vs : ~s2_vs;

                if (!s2_de) begin
                    dpi_data_hi <= 24'd0;
                    dpi_data_lo <= 24'd0;
                end else begin
                    case (dpi_mode)
                        MODE_RGB12_DDR: begin
                            dpi_data_hi <= {12'd0, s2_r, s2_g[7:4]};
                            dpi_data_lo <= {12'd0, s2_g[3:0], s2_b};
                        end

                        MODE_YUV422_16_DDR: begin
                            if (!s2_odd) begin
                                dpi_data_hi  <= {8'd0, s2_y, cb_avg};
                                dpi_data_lo  <= {8'd0, y1_eff, cr_avg};
                                cr_pair_hold <= cr_avg;
                            end else begin
                                dpi_data_hi  <= {8'd0, s2_y, cr_pair_hold};
                                dpi_data_lo  <= {8'd0, s2_y, cr_pair_hold};
                            end
                        end

                        MODE_RGB24_SDR: begin
                            dpi_data_hi <= {s2_r, s2_g, s2_b};
                            dpi_data_lo <= {s2_r, s2_g, s2_b};
                        end

                        default: begin // reserved 2'd3 fallback -> RGB24_SDR
                            dpi_data_hi <= {s2_r, s2_g, s2_b};
                            dpi_data_lo <= {s2_r, s2_g, s2_b};
                        end
                    endcase
                end
            end
        end
    end

endmodule
