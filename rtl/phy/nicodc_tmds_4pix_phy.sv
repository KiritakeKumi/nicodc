// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_tmds_4pix_phy.sv
// DVI 1.0 4-lane TMDS transmitter frontend with programmable bit-repetition oversampler
// targeting Arria 10 4x40-bit Standard PCS Native PHY (Plugcat QSFP-HDMI-OUT-NB7NQ621M).
//
// Lane mapping on Microsoft 1768 (Catapult v3 Longs Peak) + Plugcat QSFP-HDMI:
//   tx_data[ 39:  0] -> qsfp_tx[0] (R37) -> QSFP TX1 -> HDMI TMDS CK  (fixed 10'b0000011111)
//   tx_data[ 79: 40] -> qsfp_tx[1] (T39) -> QSFP TX2 -> HDMI TMDS D0  (Blue + HS/VS)
//   tx_data[119: 80] -> qsfp_tx[2] (U37) -> QSFP TX3 -> HDMI TMDS D1  (Green)
//   tx_data[159:120] -> qsfp_tx[3] (V39) -> QSFP TX4 -> HDMI TMDS D2  (Red)
//
// Oversampling modes (for pixel clocks whose 10x bit rate is below Arria 10 GX 1.0 Gbps PMA min):
//   os_mode = 2'd0 : 1x (e.g. 1080p60 @ 1485.00 Mbps, tx_clk = 37.125 MHz)
//   os_mode = 2'd1 : 2x (e.g.  720p60 @  742.50 Mbps -> wire 1485.00 Mbps, tx_clk = 37.125 MHz)
//   os_mode = 2'd2 : 4x (e.g.  800x600@60 @ 400 Mbps -> wire 1600.00 Mbps, tx_clk = 40.000 MHz)
//   os_mode = 2'd3 : 5x (e.g.  640x480@60 @ 251.75 Mbps -> wire 1258.75 Mbps, tx_clk = 31.469 MHz)
//
// Because DS250DF810 runs in CDR bypass mode and NB7NQ621M is a linear redriver, repeating each
// bit K times on both clock and data lanes produces an electrically identical 1/K-rate DVI signal.

module nicodc_tmds_4pix_phy (
    input  wire         tx_clk,
    input  wire         tx_rst_n,
    input  wire [1:0]   os_mode,      // 0=1x, 1=2x, 2=4x, 3=5x (sampled at phase 0)
    // 4-pixel-per-beat input (DVI 1.0: RGB888 + DE/HS/VS per pixel)
    output wire         pix_ready,
    input  wire [3:0]   pix_de,
    input  wire [3:0]   pix_hs,
    input  wire [3:0]   pix_vs,
    input  wire [31:0]  pix_r,        // {r3, r2, r1, r0}
    input  wire [31:0]  pix_g,        // {g3, g2, g1, g0}
    input  wire [31:0]  pix_b,        // {b3, b2, b1, b0}
    // 4x40-bit parallel output to Arria 10 Native PHY
    output reg  [159:0] tx_data
);
    // Phase counter: 0 .. (N_PH - 1)
    reg [1:0] os_latched;
    reg [2:0] ph;

    wire [2:0] ph_last = (os_latched == 2'd0) ? 3'd0 :
                         (os_latched == 2'd1) ? 3'd1 :
                         (os_latched == 2'd2) ? 3'd3 : 3'd4;

    wire step_pix = (ph == ph_last);
    assign pix_ready = step_pix;

    always @(posedge tx_clk or negedge tx_rst_n) begin
        if (!tx_rst_n) begin
            ph         <= 3'd0;
            os_latched <= 2'd0;
        end else if (step_pix) begin
            ph         <= 3'd0;
            os_latched <= os_mode;
        end else begin
            ph         <= ph + 3'd1;
        end
    end

    // DVI 1.0 control mapping: channel 0 (Blue) carries {VS, HS}; channels 1 & 2 carry 2'b00
    wire [7:0] ctrl_ch0 = {pix_vs[3], pix_hs[3], pix_vs[2], pix_hs[2],
                           pix_vs[1], pix_hs[1], pix_vs[0], pix_hs[0]};

    wire [39:0] sym_ch0, sym_ch1, sym_ch2;
    wire [39:0] sym_clk = {4{10'b0000011111}};

    nicodc_tmds_enc_4p u_enc_b (
        .clk   (tx_clk),
        .rst_n (tx_rst_n),
        .en    (step_pix),
        .de    (pix_de),
        .ctrl  (ctrl_ch0),
        .din   (pix_b),
        .dout  (sym_ch0)
    );

    nicodc_tmds_enc_4p u_enc_g (
        .clk   (tx_clk),
        .rst_n (tx_rst_n),
        .en    (step_pix),
        .de    (pix_de),
        .ctrl  (8'd0),
        .din   (pix_g),
        .dout  (sym_ch1)
    );

    nicodc_tmds_enc_4p u_enc_r (
        .clk   (tx_clk),
        .rst_n (tx_rst_n),
        .en    (step_pix),
        .de    (pix_de),
        .ctrl  (8'd0),
        .din   (pix_r),
        .dout  (sym_ch2)
    );

    // Oversampling bit-slice selector for a 40-bit lane word
    // Given 40 source bits (LSB first) and repeat factor K in {1,2,4,5},
    // returns the 40-bit output slice for phase `p` (0 .. K-1).
    function automatic [39:0] oversample_slice(
        input [39:0] w,
        input [1:0]  mode,
        input [2:0]  p
    );
        reg [39:0] out_w;
        integer    i;
        begin
            out_w = 40'd0;
            case (mode)
                2'd0: begin // 1x: 40 bits direct
                    out_w = w;
                end
                2'd1: begin // 2x: 20 source bits per phase, each repeated twice
                    for (i = 0; i < 20; i = i + 1) begin
                        out_w[i*2 +: 2] = {2{w[p*20 + i]}};
                    end
                end
                2'd2: begin // 4x: 10 source bits per phase, each repeated 4 times
                    for (i = 0; i < 10; i = i + 1) begin
                        out_w[i*4 +: 4] = {4{w[p*10 + i]}};
                    end
                end
                default: begin // 5x: 8 source bits per phase, each repeated 5 times
                    for (i = 0; i < 8; i = i + 1) begin
                        out_w[i*5 +: 5] = {5{w[p*8 + i]}};
                    end
                end
            endcase
            oversample_slice = out_w;
        end
    endfunction

    always @(posedge tx_clk or negedge tx_rst_n) begin
        if (!tx_rst_n) begin
            tx_data <= {
                {4{10'b1101010100}},
                {4{10'b1101010100}},
                {4{10'b1101010100}},
                {4{10'b0000011111}}
            };
        end else begin
            tx_data[ 39:  0] <= oversample_slice(sym_clk, os_latched, ph);
            tx_data[ 79: 40] <= oversample_slice(sym_ch0, os_latched, ph);
            tx_data[119: 80] <= oversample_slice(sym_ch1, os_latched, ph);
            tx_data[159:120] <= oversample_slice(sym_ch2, os_latched, ph);
        end
    end
endmodule
