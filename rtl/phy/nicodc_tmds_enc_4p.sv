// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_tmds_enc.sv
// Spec-compliant DVI 1.0 (Section 3.2.2, Figure 3-5) TMDS 8b/10b encoder.
// Vendor-neutral SystemVerilog; supports 4 consecutive pixels per clock cycle
// (matching Arria 10 40-bit Standard PCS parallel interface and future PPC=4).
//
// Pipeline:
//   - Stage 1 (registered): 4 parallel 8->9 bit transition-minimized encoders
//   - Stage 2 (registered): 4 chained 5-bit DC-balance disparity updates
//   Total latency: 2 accepted cycles (when `en` is asserted).
//   Bit order: dout[9:0] has LSB (bit 0) transmitted first on the serial wire.
//   Disparity resets to 0 on any pixel where de == 1'b0 (per DVI 1.0).

module nicodc_tmds_enc_4p (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire [3:0]  de,          // pixel 0..3 active video enable
    input  wire [7:0]  ctrl,        // {c3[1:0], c2[1:0], c1[1:0], c0[1:0]}
    input  wire [31:0] din,         // {p3[7:0], p2[7:0], p1[7:0], p0[7:0]}
    output reg  [39:0] dout         // {sym3[9:0], sym2[9:0], sym1[9:0], sym0[9:0]}
);
    // ---- Combinational Stage 1 helper: 8-bit data -> 9-bit transition-minimized q_m ----
    function automatic [8:0] tmds_stage1(input [7:0] d);
        reg [3:0] n1;
        reg       use_xnor;
        reg [8:0] qm;
        integer   i;
        begin
            n1 = {3'd0, d[0]} + {3'd0, d[1]} + {3'd0, d[2]} + {3'd0, d[3]} +
                 {3'd0, d[4]} + {3'd0, d[5]} + {3'd0, d[6]} + {3'd0, d[7]};
            use_xnor = (n1 > 4'd4) || ((n1 == 4'd4) && (d[0] == 1'b0));
            qm[0] = d[0];
            for (i = 1; i < 8; i = i + 1) begin
                if (use_xnor)
                    qm[i] = ~(qm[i-1] ^ d[i]);
                else
                    qm[i] =   qm[i-1] ^ d[i];
            end
            qm[8] = ~use_xnor;
            tmds_stage1 = qm;
        end
    endfunction

    // ---- Combinational Stage 2 helper: DVI 1.0 control token ----
    function automatic [9:0] tmds_ctrl_token(input [1:0] c);
        begin
            case (c)
                2'b00: tmds_ctrl_token = 10'b1101010100;
                2'b01: tmds_ctrl_token = 10'b0010101011;
                2'b10: tmds_ctrl_token = 10'b0101010100;
                2'b11: tmds_ctrl_token = 10'b1010101011;
            endcase
        end
    endfunction

    // ---- Combinational Stage 2 helper: 1-pixel DC balance step ----
    // Returns {next_cnt[4:0], sym[9:0]} = 15 bits
    function automatic [14:0] tmds_stage2_step(
        input              p_de,
        input [1:0]        p_ctrl,
        input [8:0]        qm,
        input signed [4:0] cnt_in
    );
        reg signed [4:0] n1_qm;
        reg signed [4:0] n0_qm;
        reg signed [4:0] diff;      // n1_qm - n0_qm
        reg signed [4:0] cnt_out;
        reg [9:0]        sym;
        begin
            if (!p_de) begin
                sym     = tmds_ctrl_token(p_ctrl);
                cnt_out = 5'sd0;
            end else begin
                n1_qm = $signed({4'd0, qm[0]} + {4'd0, qm[1]} + {4'd0, qm[2]} + {4'd0, qm[3]} +
                                {4'd0, qm[4]} + {4'd0, qm[5]} + {4'd0, qm[6]} + {4'd0, qm[7]});
                n0_qm = 5'sd8 - n1_qm;
                diff  = n1_qm - n0_qm;
                if ((cnt_in == 5'sd0) || (n1_qm == n0_qm)) begin
                    sym[9]   = ~qm[8];
                    sym[8]   =  qm[8];
                    sym[7:0] =  qm[8] ? qm[7:0] : ~qm[7:0];
                    if (qm[8] == 1'b0)
                        cnt_out = cnt_in - diff;
                    else
                        cnt_out = cnt_in + diff;
                end else if (((cnt_in > 5'sd0) && (n1_qm > n0_qm)) ||
                             ((cnt_in < 5'sd0) && (n0_qm > n1_qm))) begin
                    sym[9]   = 1'b1;
                    sym[8]   = qm[8];
                    sym[7:0] = ~qm[7:0];
                    cnt_out  = cnt_in + (qm[8] ? 5'sd2 : 5'sd0) - diff;
                end else begin
                    sym[9]   = 1'b0;
                    sym[8]   = qm[8];
                    sym[7:0] = qm[7:0];
                    cnt_out  = cnt_in - (qm[8] ? 5'sd0 : 5'sd2) + diff;
                end
            end
            tmds_stage2_step = {cnt_out, sym};
        end
    endfunction

    // ---- Stage 1 registers ----
    reg [3:0]  s1_de;
    reg [7:0]  s1_ctrl;
    reg [8:0]  s1_qm0, s1_qm1, s1_qm2, s1_qm3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_de   <= 4'd0;
            s1_ctrl <= 8'd0;
            s1_qm0  <= 9'd0;
            s1_qm1  <= 9'd0;
            s1_qm2  <= 9'd0;
            s1_qm3  <= 9'd0;
        end else if (en) begin
            s1_de   <= de;
            s1_ctrl <= ctrl;
            s1_qm0  <= tmds_stage1(din[7:0]);
            s1_qm1  <= tmds_stage1(din[15:8]);
            s1_qm2  <= tmds_stage1(din[23:16]);
            s1_qm3  <= tmds_stage1(din[31:24]);
        end
    end

    // ---- Stage 2 chained disparity update & output register ----
    reg signed [4:0] cnt_r;

    wire [14:0] st0 = tmds_stage2_step(s1_de[0], s1_ctrl[1:0], s1_qm0, cnt_r);
    wire [14:0] st1 = tmds_stage2_step(s1_de[1], s1_ctrl[3:2], s1_qm1, $signed(st0[14:10]));
    wire [14:0] st2 = tmds_stage2_step(s1_de[2], s1_ctrl[5:4], s1_qm2, $signed(st1[14:10]));
    wire [14:0] st3 = tmds_stage2_step(s1_de[3], s1_ctrl[7:6], s1_qm3, $signed(st2[14:10]));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_r <= 5'sd0;
            dout  <= {4{10'b1101010100}};
        end else if (en) begin
            cnt_r <= $signed(st3[14:10]);
            dout  <= {st3[9:0], st2[9:0], st1[9:0], st0[9:0]};
        end
    end
endmodule
