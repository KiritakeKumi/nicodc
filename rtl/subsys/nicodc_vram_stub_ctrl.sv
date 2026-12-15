// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_vram_stub_ctrl.sv
// Lightweight Synthesizable Local VRAM Controller / AXI4 -> External ADMUX Burst PSRAM/SSRAM Bridge.
// Target: ICS55 55nm Standalone Tapeout (~23 pins for EXT_DATA_W=16, ~41 pins for EXT_DATA_W=32).
//
// Features:
//   - 64-bit AXI4 Slave (32-bit byte address, configurable ID width, burst length 1..256,
//     full 8-bit wstrb byte enables, urgent ARQOS[3] read priority over writes).
//   - External ADMUX synchronous burst memory interface:
//       * Address Phase : mem_cs_n=0, mem_adv_n=0, mem_dq_oe=1, mem_we_n=~is_wr
//                         (2 cycles for 16-bit: addr[15:0] then addr[31:16];
//                          1 cycle  for 32-bit: addr[31:0])
//       * Read Latency  : READ_LATENCY cycles with mem_cs_n=0, mem_adv_n=1, mem_oe_n=1, mem_dq_oe=0
//       * Read Data     : Beat transfers on posedge clk when !mem_cs_n && !mem_oe_n && !mem_wait
//       * Write Data    : Beat transfers on posedge clk when !mem_cs_n && !mem_we_n && !mem_wait
//                         with byte enables mem_be[EXT_DATA_W/8-1:0]
//   - Zero initial blocks, zero vendor attributes, 100% synthesizable.

module nicodc_vram_stub_ctrl #(
    parameter int ID_W         = 4,
    parameter int EXT_DATA_W   = 16, // 16 or 32
    parameter int READ_LATENCY = 2   // External memory initial read latency cycles (0..15)
) (
    input  logic                    clk,
    input  logic                    rst_n,

    // ---- 64-bit AXI4 Slave (from nicodc_chip_xbar m_vram) ----
    input  logic                    s_axi_arvalid,
    output logic                    s_axi_arready,
    input  logic [ID_W-1:0]         s_axi_arid,
    input  logic [31:0]             s_axi_araddr,
    input  logic [7:0]              s_axi_arlen,
    input  logic [2:0]              s_axi_arsize,
    input  logic [1:0]              s_axi_arburst,
    input  logic [3:0]              s_axi_arqos,
    output logic                    s_axi_rvalid,
    input  logic                    s_axi_rready,
    output logic [ID_W-1:0]         s_axi_rid,
    output logic [63:0]             s_axi_rdata,
    output logic [1:0]              s_axi_rresp,
    output logic                    s_axi_rlast,

    input  logic                    s_axi_awvalid,
    output logic                    s_axi_awready,
    input  logic [ID_W-1:0]         s_axi_awid,
    input  logic [31:0]             s_axi_awaddr,
    input  logic [7:0]              s_axi_awlen,
    input  logic [2:0]              s_axi_awsize,
    input  logic [1:0]              s_axi_awburst,
    input  logic                    s_axi_wvalid,
    output logic                    s_axi_wready,
    input  logic [63:0]             s_axi_wdata,
    input  logic [7:0]              s_axi_wstrb,
    input  logic                    s_axi_wlast,
    output logic                    s_axi_bvalid,
    input  logic                    s_axi_bready,
    output logic [ID_W-1:0]         s_axi_bid,
    output logic [1:0]              s_axi_bresp,

    // ---- External Pin-Efficient ADMUX Burst Memory Bus ----
    output logic                    mem_cs_n,
    output logic                    mem_adv_n,
    output logic                    mem_we_n,
    output logic                    mem_oe_n,
    input  logic [EXT_DATA_W-1:0]   mem_dq_in,
    output logic [EXT_DATA_W-1:0]   mem_dq_out,
    output logic                    mem_dq_oe,
    output logic [EXT_DATA_W/8-1:0] mem_be,
    input  logic                    mem_wait
);
    localparam int SUB_BEATS = 64 / EXT_DATA_W; // 4 for 16b, 2 for 32b
    localparam int BE_W      = EXT_DATA_W / 8;

    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_RD_ADDR0 = 4'd1,
        ST_RD_ADDR1 = 4'd2,
        ST_RD_LAT   = 4'd3,
        ST_RD_DATA  = 4'd4,
        ST_RD_FLUSH = 4'd5,
        ST_WR_ADDR0 = 4'd6,
        ST_WR_ADDR1 = 4'd7,
        ST_WR_DATA  = 4'd8,
        ST_WR_B     = 4'd9
    } state_t;

    state_t          state;
    logic            rd_pref; // Round-robin preference when non-urgent
    logic [ID_W-1:0] txn_id_q;
    logic [31:0]     txn_addr_q;
    logic [8:0]      beat_rem_q;
    logic [3:0]      lat_cnt_q;
    logic [1:0]      sub_idx_q;

    // Read assembly & output register
    logic [63:0]     rd_shift_q;
    logic            r_valid_q;
    logic [63:0]     r_data_q;
    logic            r_last_q;

    // Write holding register
    logic            wr_buf_valid_q;
    logic [63:0]     wr_buf_data_q;
    logic [7:0]      wr_buf_strb_q;
    logic            wr_buf_last_q;

    // Arbitration between AR and AW in ST_IDLE (urgent ARQOS[3] always wins)
    wire pick_rd = s_axi_arvalid && (!s_axi_awvalid || s_axi_arqos[3] || rd_pref);
    wire pick_wr = s_axi_awvalid && !pick_rd;

    assign s_axi_arready = (state == ST_IDLE) && pick_rd;
    assign s_axi_awready = (state == ST_IDLE) && pick_wr;

    assign s_axi_rvalid  = r_valid_q;
    assign s_axi_rid     = txn_id_q;
    assign s_axi_rdata   = r_data_q;
    assign s_axi_rresp   = 2'b00;
    assign s_axi_rlast   = r_last_q;

    wire wr_sub_last     = (sub_idx_q == (SUB_BEATS[1:0] - 2'd1));
    wire wr_beat_step    = (state == ST_WR_DATA) && wr_buf_valid_q && !mem_wait;
    wire wr_buf_done_now = wr_beat_step && wr_sub_last;

    assign s_axi_wready  = (state == ST_WR_DATA) && (!wr_buf_valid_q || (wr_buf_done_now && !wr_buf_last_q));
    assign s_axi_bvalid  = (state == ST_WR_B);
    assign s_axi_bid     = txn_id_q;
    assign s_axi_bresp   = 2'b00;

    // Read beat stepping: pause external read strobe if output reg is full & stalled
    wire rd_can_accept = (!r_valid_q || s_axi_rready);
    wire rd_sub_last   = (sub_idx_q == (SUB_BEATS[1:0] - 2'd1));
    wire rd_beat_step  = (state == ST_RD_DATA) && rd_can_accept && !mem_wait;

    // External Memory Bus Combinational Outputs
    always_comb begin
        mem_cs_n   = 1'b1;
        mem_adv_n  = 1'b1;
        mem_we_n   = 1'b1;
        mem_oe_n   = 1'b1;
        mem_dq_out = {EXT_DATA_W{1'b0}};
        mem_dq_oe  = 1'b0;
        mem_be     = {BE_W{1'b1}};

        case (state)
            ST_RD_ADDR0: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b0;
                mem_we_n   = 1'b1;
                mem_dq_oe  = 1'b1;
                mem_dq_out = txn_addr_q[EXT_DATA_W-1:0];
            end
            ST_RD_ADDR1: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b0;
                mem_we_n   = 1'b1;
                mem_dq_oe  = 1'b1;
                mem_dq_out = txn_addr_q[31 -: EXT_DATA_W];
            end
            ST_RD_LAT: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b1;
                mem_we_n   = 1'b1;
                mem_oe_n   = 1'b1;
                mem_dq_oe  = 1'b0;
            end
            ST_RD_DATA: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b1;
                mem_we_n   = 1'b1;
                mem_oe_n   = !rd_can_accept;
                mem_dq_oe  = 1'b0;
            end
            ST_WR_ADDR0: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b0;
                mem_we_n   = 1'b0;
                mem_dq_oe  = 1'b1;
                mem_dq_out = txn_addr_q[EXT_DATA_W-1:0];
            end
            ST_WR_ADDR1: begin
                mem_cs_n   = 1'b0;
                mem_adv_n  = 1'b0;
                mem_we_n   = 1'b0;
                mem_dq_oe  = 1'b1;
                mem_dq_out = txn_addr_q[31 -: EXT_DATA_W];
            end
            ST_WR_DATA: begin
                mem_cs_n  = 1'b0;
                mem_adv_n = 1'b1;
                mem_we_n  = !wr_buf_valid_q;
                mem_dq_oe = 1'b1;
                if (EXT_DATA_W == 16) begin
                    case (sub_idx_q)
                        2'd0:    begin mem_dq_out = EXT_DATA_W'(wr_buf_data_q[15:0]);  mem_be = BE_W'(wr_buf_strb_q[1:0]); end
                        2'd1:    begin mem_dq_out = EXT_DATA_W'(wr_buf_data_q[31:16]); mem_be = BE_W'(wr_buf_strb_q[3:2]); end
                        2'd2:    begin mem_dq_out = EXT_DATA_W'(wr_buf_data_q[47:32]); mem_be = BE_W'(wr_buf_strb_q[5:4]); end
                        default: begin mem_dq_out = EXT_DATA_W'(wr_buf_data_q[63:48]); mem_be = BE_W'(wr_buf_strb_q[7:6]); end
                    endcase
                end else begin
                    if (sub_idx_q[0] == 1'b0) begin
                        mem_dq_out = wr_buf_data_q[EXT_DATA_W-1:0];
                        mem_be     = wr_buf_strb_q[BE_W-1:0];
                    end else begin
                        mem_dq_out = wr_buf_data_q[63 -: EXT_DATA_W];
                        mem_be     = wr_buf_strb_q[7 -: BE_W];
                    end
                end
            end
            default: ;
        endcase
    end

    // Suppress unused signal warnings for Verilator -Wall
    wire unused_ok = &{1'b0,
        s_axi_arsize, s_axi_arburst, s_axi_arqos[2:0],
        s_axi_awsize, s_axi_awburst
    };

    // Sequential FSM
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            rd_pref        <= 1'b1;
            txn_id_q       <= '0;
            txn_addr_q     <= 32'd0;
            beat_rem_q     <= 9'd0;
            lat_cnt_q      <= 4'd0;
            sub_idx_q      <= 2'd0;
            rd_shift_q     <= 64'd0;
            r_valid_q      <= 1'b0;
            r_data_q       <= 64'd0;
            r_last_q       <= 1'b0;
            wr_buf_valid_q <= 1'b0;
            wr_buf_data_q  <= 64'd0;
            wr_buf_strb_q  <= 8'd0;
            wr_buf_last_q  <= 1'b0;
        end else begin
            // Clear R output register when accepted unless refilled below
            if (r_valid_q && s_axi_rready) begin
                r_valid_q <= 1'b0;
            end

            case (state)
                ST_IDLE: begin
                    if (pick_rd) begin
                        rd_pref    <= 1'b0;
                        txn_id_q   <= s_axi_arid;
                        txn_addr_q <= s_axi_araddr;
                        beat_rem_q <= {1'b0, s_axi_arlen} + 9'd1;
                        sub_idx_q  <= 2'd0;
                        state      <= ST_RD_ADDR0;
                    end else if (pick_wr) begin
                        rd_pref        <= 1'b1;
                        txn_id_q       <= s_axi_awid;
                        txn_addr_q     <= s_axi_awaddr;
                        beat_rem_q     <= {1'b0, s_axi_awlen} + 9'd1;
                        sub_idx_q      <= 2'd0;
                        wr_buf_valid_q <= 1'b0;
                        state          <= ST_WR_ADDR0;
                    end
                end

                // ---- Read Path ----
                ST_RD_ADDR0: begin
                    if (EXT_DATA_W == 16) begin
                        state <= ST_RD_ADDR1;
                    end else if (READ_LATENCY == 0) begin
                        state <= ST_RD_DATA;
                    end else begin
                        lat_cnt_q <= READ_LATENCY[3:0];
                        state     <= ST_RD_LAT;
                    end
                end
                ST_RD_ADDR1: begin
                    if (READ_LATENCY == 0) begin
                        state <= ST_RD_DATA;
                    end else begin
                        lat_cnt_q <= READ_LATENCY[3:0];
                        state     <= ST_RD_LAT;
                    end
                end
                ST_RD_LAT: begin
                    if (lat_cnt_q <= 4'd1) begin
                        state <= ST_RD_DATA;
                    end else begin
                        lat_cnt_q <= lat_cnt_q - 4'd1;
                    end
                end
                ST_RD_DATA: begin
                    if (rd_beat_step) begin
                        logic [63:0] next_rd_word;
                        next_rd_word = rd_shift_q;
                        if (EXT_DATA_W == 16) begin
                            case (sub_idx_q)
                                2'd0:    next_rd_word[15:0]  = mem_dq_in[15:0];
                                2'd1:    next_rd_word[31:16] = mem_dq_in[15:0];
                                2'd2:    next_rd_word[47:32] = mem_dq_in[15:0];
                                default: next_rd_word[63:48] = mem_dq_in[15:0];
                            endcase
                        end else begin
                            if (sub_idx_q[0] == 1'b0) next_rd_word[EXT_DATA_W-1:0]  = mem_dq_in;
                            else                      next_rd_word[63 -: EXT_DATA_W] = mem_dq_in;
                        end
                        rd_shift_q <= next_rd_word;

                        if (rd_sub_last) begin
                            sub_idx_q <= 2'd0;
                            r_valid_q <= 1'b1;
                            r_data_q  <= next_rd_word;
                            r_last_q  <= (beat_rem_q == 9'd1);
                            if (beat_rem_q == 9'd1) begin
                                beat_rem_q <= 9'd0;
                                state      <= ST_RD_FLUSH;
                            end else begin
                                beat_rem_q <= beat_rem_q - 9'd1;
                            end
                        end else begin
                            sub_idx_q <= sub_idx_q + 2'd1;
                        end
                    end
                end
                ST_RD_FLUSH: begin
                    if (!r_valid_q || s_axi_rready) begin
                        state <= ST_IDLE;
                    end
                end

                // ---- Write Path ----
                ST_WR_ADDR0: begin
                    if (EXT_DATA_W == 16) begin
                        state <= ST_WR_ADDR1;
                    end else begin
                        state <= ST_WR_DATA;
                    end
                end
                ST_WR_ADDR1: begin
                    state <= ST_WR_DATA;
                end
                ST_WR_DATA: begin
                    if (wr_beat_step) begin
                        if (wr_sub_last) begin
                            sub_idx_q <= 2'd0;
                            if (wr_buf_last_q || (beat_rem_q == 9'd1)) begin
                                wr_buf_valid_q <= 1'b0;
                                beat_rem_q     <= 9'd0;
                                state          <= ST_WR_B;
                            end else begin
                                beat_rem_q <= beat_rem_q - 9'd1;
                                if (s_axi_wvalid) begin
                                    wr_buf_valid_q <= 1'b1;
                                    wr_buf_data_q  <= s_axi_wdata;
                                    wr_buf_strb_q  <= s_axi_wstrb;
                                    wr_buf_last_q  <= s_axi_wlast;
                                end else begin
                                    wr_buf_valid_q <= 1'b0;
                                end
                            end
                        end else begin
                            sub_idx_q <= sub_idx_q + 2'd1;
                        end
                    end else if (!wr_buf_valid_q && s_axi_wvalid) begin
                        wr_buf_valid_q <= 1'b1;
                        wr_buf_data_q  <= s_axi_wdata;
                        wr_buf_strb_q  <= s_axi_wstrb;
                        wr_buf_last_q  <= s_axi_wlast;
                    end
                end
                ST_WR_B: begin
                    if (s_axi_bready) begin
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
