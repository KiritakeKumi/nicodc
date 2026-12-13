// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_i2c_master.sv
// General-purpose open-drain I2C master for MS1768 QSFP I2C Bus 1 (K20/L20):
//   - U17 DS250DF810 retimer (7'h22)
//   - Plugcat NB7NQ621M redriver (7'h5E)
//   - Monitor HDMI DDC / EDID (7'h50, segment 7'h30)
//
// Supports clock stretching and watchdog abort.
// Operations (op):
//   2'd0 (OP_PROBE_RD): S addr|R read(nrd bytes, 1..4) P
//   2'd1 (OP_WR_REG)  : S addr|W reg [wdata[7:0]] [wdata[15:8]] P   (nwr = 0..2)
//   2'd2 (OP_RD_REG)  : [if seg_en: S 0x60 seg_ptr Sr] S/Sr addr|W reg Sr addr|R read(nrd bytes, 1..4) P
//   2'd3 (OP_QUICK_WR): S addr|W P
//
// E-DDC & Recovery features:
//   - seg_en / seg_ptr: when seg_en=1 and op=OP_RD_REG, prepends E-DDC segment pointer
//     write (7-bit addr 7'h30 -> 0x60, data=seg_ptr) + repeated START before addr|W reg.
//     acks[3] records segment-write ACK status in OP_RD_REG+seg_en mode.
//   - recover_pulse: 1-cycle pulse (when idle or upon/after timeout) that emits 9 SCL
//     clock pulses with SDA released (Hi-Z) followed by STOP to unstick a slave holding SDA low.
//
// SCL frequency = clk_freq / (4 * CLK_DIV). Example: 100 MHz / (4 * 250) = 100 kHz.

module nicodc_i2c_master #(
    parameter integer CLK_DIV  = 250,       // quarter-period ticks (250 -> 100 kHz @ 100 MHz)
    parameter integer WDOG_MAX = 100_000_000 // ~1s timeout @ 100 MHz
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,               // 1-cycle pulse when !busy
    input  wire [1:0]  op,
    input  wire [6:0]  addr,
    input  wire [7:0]  reg_addr,
    input  wire [2:0]  nrd,                 // 1..4
    input  wire [1:0]  nwr,                 // 0..2
    input  wire [15:0] wdata,               // byte0 = [7:0], byte1 = [15:8]
    output reg         busy,
    output reg         done,                // 1-cycle pulse on completion
    output reg         timeout,
    output reg  [3:0]  acks,                // [0]=addr, [1]=reg, [2]=w0 or rs-addr, [3]=w1 or seg_ack
    output reg  [31:0] rdata,               // byte0 in [7:0]
    output reg  [15:0] done_cnt,
    output wire        scl_oe,              // 1 = drive low, 0 = release (Hi-Z)
    output wire        sda_oe,
    input  wire        scl_in,
    input  wire        sda_in,
    // Optional E-DDC segment pointer & 9-clock SDA recovery (defaulted for backward compat)
    input  wire        seg_en        = 1'b0,
    input  wire [7:0]  seg_ptr       = 8'd0,
    input  wire        recover_pulse = 1'b0
);
    localparam [2:0]
        P_IDLE    = 3'd0,
        P_START   = 3'd1,
        P_STOP    = 3'd2,
        P_WR      = 3'd3,
        P_RD      = 3'd4,
        P_RECOVER = 3'd5;

    localparam [4:0]
        S_IDLE      = 5'd0,  S_ST        = 5'd1,  S_AD        = 5'd2,  S_AD_A      = 5'd3,
        S_RG        = 5'd4,  S_RG_A      = 5'd5,  S_W0        = 5'd6,  S_W0_A      = 5'd7,
        S_W1        = 5'd8,  S_W1_A      = 5'd9,  S_RS        = 5'd10, S_ADR       = 5'd11,
        S_ADR_A     = 5'd12, S_RD        = 5'd13, S_SP        = 5'd14, S_FIN       = 5'd15,
        S_SEG_AD    = 5'd16, S_SEG_AD_A  = 5'd17, S_SEG_PTR   = 5'd18, S_SEG_PTR_A = 5'd19,
        S_SEG_RS    = 5'd20, S_REC       = 5'd21;

    // 2-FF input synchronizers via vendor-neutral primitive
    wire scl_i;
    wire sda_i;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b1)
    ) u_sync_scl (
        .clk   (clk),
        .rst_n (rst_n),
        .d     (scl_in),
        .q     (scl_i)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b1)
    ) u_sync_sda (
        .clk   (clk),
        .rst_n (rst_n),
        .d     (sda_in),
        .q     (sda_i)
    );

    reg        scl_oe_r, sda_oe_r;
    assign scl_oe = scl_oe_r;
    assign sda_oe = sda_oe_r;

    reg [2:0]  issue;
    reg [7:0]  issue_byte;
    reg        issue_nack;
    reg [2:0]  prim;
    reg [1:0]  q;
    reg [15:0] div;
    reg [3:0]  bitn;
    reg [7:0]  sh;
    reg        rd_nack, got_ack, pdone;
    reg [31:0] wdog;

    wire abort = busy && (wdog >= WDOG_MAX);
    wire tick  = ({16'd0, div} >= (CLK_DIV - 1));

    // ---- Bit-level primitive engine ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prim     <= P_IDLE;
            scl_oe_r <= 1'b0;
            sda_oe_r <= 1'b0;
            div      <= 16'd0;
            q        <= 2'd0;
            bitn     <= 4'd0;
            sh       <= 8'd0;
            rd_nack  <= 1'b0;
            got_ack  <= 1'b0;
            pdone    <= 1'b0;
        end else begin
            pdone <= 1'b0;
            if (abort) begin
                prim     <= P_IDLE;
                scl_oe_r <= 1'b0;
                sda_oe_r <= 1'b0;
                div      <= 16'd0;
                q        <= 2'd0;
            end else if (issue != P_IDLE) begin
                prim    <= issue;
                q       <= 2'd0;
                div     <= 16'd0;
                bitn    <= 4'd0;
                rd_nack <= issue_nack;
                if (issue == P_WR)
                    sh <= issue_byte;
            end else if (prim != P_IDLE) begin
                div <= tick ? 16'd0 : (div + 16'd1);
                // Clock stretching: hold at q==2 if slave holds SCL low
                if (tick && !(q == 2'd2 && !scl_i)) begin
                    q <= q + 2'd1;
                    case (prim)
                        P_START: case (q)
                            2'd0: sda_oe_r <= 1'b0;
                            2'd1: scl_oe_r <= 1'b0;
                            2'd2: sda_oe_r <= 1'b1;
                            2'd3: begin
                                scl_oe_r <= 1'b1;
                                prim     <= P_IDLE;
                                pdone    <= 1'b1;
                            end
                        endcase
                        P_STOP: case (q)
                            2'd0: begin sda_oe_r <= 1'b1; scl_oe_r <= 1'b1; end
                            2'd1: scl_oe_r <= 1'b0;
                            2'd2: sda_oe_r <= 1'b0;
                            2'd3: begin
                                prim  <= P_IDLE;
                                pdone <= 1'b1;
                            end
                        endcase
                        P_RECOVER: case (q) // 9 SCL clock pulses with SDA released (Hi-Z)
                            2'd0: begin
                                sda_oe_r <= 1'b0;
                                scl_oe_r <= 1'b1;
                            end
                            2'd1: scl_oe_r <= 1'b0;
                            2'd2: ; // hold SCL high
                            2'd3: begin
                                scl_oe_r <= 1'b1;
                                if (bitn < 4'd8) begin
                                    bitn <= bitn + 4'd1;
                                end else begin
                                    bitn     <= 4'd0;
                                    sda_oe_r <= 1'b0;
                                    prim     <= P_IDLE;
                                    pdone    <= 1'b1;
                                end
                            end
                        endcase
                        default: case (q) // P_WR / P_RD (9 bit slots: 8 data + 1 ACK)
                            2'd0: begin
                                if (bitn < 4'd8)
                                    sda_oe_r <= (prim == P_WR) ? !sh[7] : 1'b0;
                                else
                                    sda_oe_r <= (prim == P_RD) ? !rd_nack : 1'b0;
                            end
                            2'd1: scl_oe_r <= 1'b0;
                            2'd2: begin
                                if (bitn < 4'd8) begin
                                    if (prim == P_RD)
                                        sh <= {sh[6:0], sda_i};
                                end else begin
                                    got_ack <= !sda_i;
                                end
                            end
                            2'd3: begin
                                scl_oe_r <= 1'b1;
                                if (bitn < 4'd8) begin
                                    if (prim == P_WR)
                                        sh <= {sh[6:0], 1'b0};
                                    bitn <= bitn + 4'd1;
                                end else begin
                                    bitn     <= 4'd0;
                                    sda_oe_r <= 1'b0;
                                    prim     <= P_IDLE;
                                    pdone    <= 1'b1;
                                end
                            end
                        endcase
                    endcase
                end
            end
        end
    end

    // ---- Byte-level sequencer ----
    reg [4:0]  st;
    reg [1:0]  op_r;
    reg [6:0]  addr_r;
    reg [7:0]  reg_r;
    reg [2:0]  nrd_r;
    reg [1:0]  nwr_r;
    reg [15:0] wd_r;
    reg [2:0]  rcnt;
    reg        wait_p;
    reg        seg_en_r;
    reg [7:0]  seg_ptr_r;
    reg        rec_pending;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st          <= S_IDLE;
            busy        <= 1'b0;
            done        <= 1'b0;
            timeout     <= 1'b0;
            acks        <= 4'd0;
            rdata       <= 32'd0;
            done_cnt    <= 16'd0;
            issue       <= P_IDLE;
            issue_byte  <= 8'd0;
            issue_nack  <= 1'b0;
            wait_p      <= 1'b0;
            wdog        <= 32'd0;
            op_r        <= 2'd0;
            addr_r      <= 7'd0;
            reg_r       <= 8'd0;
            nrd_r       <= 3'd1;
            nwr_r       <= 2'd0;
            wd_r        <= 16'd0;
            rcnt        <= 3'd0;
            seg_en_r    <= 1'b0;
            seg_ptr_r   <= 8'd0;
            rec_pending <= 1'b0;
        end else begin
            issue <= P_IDLE;
            done  <= 1'b0;
            wdog  <= (busy && !abort) ? (wdog + 32'd1) : 32'd0;

            if (recover_pulse && (st != S_IDLE))
                rec_pending <= 1'b1;

            if (abort) begin
                st       <= S_IDLE;
                busy     <= 1'b0;
                wait_p   <= 1'b0;
                timeout  <= 1'b1;
                done     <= 1'b1;
                done_cnt <= done_cnt + 16'd1;
            end else if (wait_p) begin
                if (pdone)
                    wait_p <= 1'b0;
            end else begin
                case (st)
                    S_IDLE: begin
                        if (recover_pulse || rec_pending) begin
                            rec_pending <= 1'b0;
                            busy        <= 1'b1;
                            timeout     <= 1'b0;
                            acks        <= 4'd0;
                            st          <= S_REC;
                        end else if (start) begin
                            busy      <= 1'b1;
                            timeout   <= 1'b0;
                            acks      <= 4'd0;
                            rdata     <= 32'd0;
                            op_r      <= op;
                            addr_r    <= addr;
                            reg_r     <= reg_addr;
                            nrd_r     <= (nrd == 3'd0) ? 3'd1 : ((nrd > 3'd4) ? 3'd4 : nrd);
                            nwr_r     <= nwr;
                            wd_r      <= wdata;
                            rcnt      <= 3'd0;
                            seg_en_r  <= seg_en && (op == 2'd2);
                            seg_ptr_r <= seg_ptr;
                            st        <= S_ST;
                        end
                    end
                    S_REC: begin
                        issue  <= P_RECOVER;
                        wait_p <= 1'b1;
                        st     <= S_SP;
                    end
                    S_ST: begin
                        issue  <= P_START;
                        wait_p <= 1'b1;
                        st     <= seg_en_r ? S_SEG_AD : S_AD;
                    end
                    // ---- E-DDC Segment Pointer Write (7'h30 -> 0x60, seg_ptr, Sr) ----
                    S_SEG_AD: begin
                        issue      <= P_WR;
                        issue_byte <= 8'h60; // {7'h30, 1'b0}
                        wait_p     <= 1'b1;
                        st         <= S_SEG_AD_A;
                    end
                    S_SEG_AD_A: begin
                        acks[3] <= got_ack;
                        if (got_ack)
                            st <= S_SEG_PTR;
                        else if (seg_ptr_r == 8'd0)
                            // Legacy non-E-DDC monitor may NACK 0x60 for segment 0: continue via Sr
                            st <= S_SEG_RS;
                        else
                            st <= S_SP;
                    end
                    S_SEG_PTR: begin
                        issue      <= P_WR;
                        issue_byte <= seg_ptr_r;
                        wait_p     <= 1'b1;
                        st         <= S_SEG_PTR_A;
                    end
                    S_SEG_PTR_A: begin
                        acks[3] <= acks[3] & got_ack;
                        st      <= got_ack ? S_SEG_RS : S_SP;
                    end
                    S_SEG_RS: begin
                        issue  <= P_START;
                        wait_p <= 1'b1;
                        st     <= S_AD;
                    end
                    // ---- Standard I2C address / register / data phases ----
                    S_AD: begin
                        issue      <= P_WR;
                        issue_byte <= {addr_r, (op_r == 2'd0)};
                        wait_p     <= 1'b1;
                        st         <= S_AD_A;
                    end
                    S_AD_A: begin
                        acks[0] <= got_ack;
                        if (!got_ack)          st <= S_SP;
                        else if (op_r == 2'd0) st <= S_RD;
                        else if (op_r == 2'd3) st <= S_SP;
                        else                   st <= S_RG;
                    end
                    S_RG: begin
                        issue      <= P_WR;
                        issue_byte <= reg_r;
                        wait_p     <= 1'b1;
                        st         <= S_RG_A;
                    end
                    S_RG_A: begin
                        acks[1] <= got_ack;
                        if (!got_ack)           st <= S_SP;
                        else if (op_r == 2'd2)  st <= S_RS;
                        else if (nwr_r != 2'd0) st <= S_W0;
                        else                    st <= S_SP;
                    end
                    S_W0: begin
                        issue      <= P_WR;
                        issue_byte <= wd_r[7:0];
                        wait_p     <= 1'b1;
                        st         <= S_W0_A;
                    end
                    S_W0_A: begin
                        acks[2] <= got_ack;
                        st      <= (got_ack && (nwr_r == 2'd2)) ? S_W1 : S_SP;
                    end
                    S_W1: begin
                        issue      <= P_WR;
                        issue_byte <= wd_r[15:8];
                        wait_p     <= 1'b1;
                        st         <= S_W1_A;
                    end
                    S_W1_A: begin
                        acks[3] <= got_ack;
                        st      <= S_SP;
                    end
                    S_RS: begin
                        issue  <= P_START;
                        wait_p <= 1'b1;
                        st     <= S_ADR;
                    end
                    S_ADR: begin
                        issue      <= P_WR;
                        issue_byte <= {addr_r, 1'b1};
                        wait_p     <= 1'b1;
                        st         <= S_ADR_A;
                    end
                    S_ADR_A: begin
                        acks[2] <= got_ack;
                        st      <= got_ack ? S_RD : S_SP;
                    end
                    S_RD: begin
                        if (rcnt != 3'd0)
                            rdata[(rcnt - 3'd1)*8 +: 8] <= sh;
                        if (rcnt == nrd_r) begin
                            st <= S_SP;
                        end else begin
                            issue      <= P_RD;
                            issue_nack <= ((rcnt + 3'd1) == nrd_r);
                            wait_p     <= 1'b1;
                            rcnt       <= rcnt + 3'd1;
                        end
                    end
                    S_SP: begin
                        issue  <= P_STOP;
                        wait_p <= 1'b1;
                        st     <= S_FIN;
                    end
                    S_FIN: begin
                        busy     <= 1'b0;
                        done     <= 1'b1;
                        done_cnt <= done_cnt + 16'd1;
                        st       <= S_IDLE;
                    end
                    default: st <= S_IDLE;
                endcase
            end
        end
    end
endmodule
