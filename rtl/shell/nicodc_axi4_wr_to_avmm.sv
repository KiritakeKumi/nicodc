// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_axi4_wr_to_avmm.sv
// Synchronous 64-bit AXI4 Write slave-side adapter to 64-bit Avalon-MM bursting write master.
// Connects nicodc_core's 64-bit AXI4 Writeback DMA Master directly to Intel Arria 10 EMIF / DDR4
// Avalon-MM interconnect.
//
// Key design properties:
//   - Holds constant avm_address and avm_burstcount across every beat of the Avalon-MM write burst.
//   - Uses a 2-entry registered W-beat skid buffer so all Avalon-MM master outputs are registered
//     and s_axi_wready has zero combinational dependency on avm_waitrequest while sustaining
//     100% 1-beat/cycle streaming throughput.
//   - Emits s_axi_bvalid (bresp=2'b00) after the final beat (wlast) is accepted by Avalon-MM
//     (avm_write && !avm_waitrequest), supporting up to 4 queued B responses.

module nicodc_axi4_wr_to_avmm (
    input  logic        clk,
    input  logic        rst_n,

    // ---- 64-bit AXI4 Write Slave (connected to nicodc_core m_axi_wr_*) ----
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [47:0] s_axi_awaddr,
    input  logic [7:0]  s_axi_awlen,
    input  logic [2:0]  s_axi_awsize,
    input  logic [1:0]  s_axi_awburst,

    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    input  logic [63:0] s_axi_wdata,
    input  logic [7:0]  s_axi_wstrb,
    input  logic        s_axi_wlast,

    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    output logic [1:0]  s_axi_bresp,

    // ---- 64-bit Avalon-MM Bursting Write Master (32-bit BYTE address) ----
    output logic [31:0] avm_address,
    output logic        avm_write,
    output logic [6:0]  avm_burstcount,
    output logic [63:0] avm_writedata,
    output logic [7:0]  avm_byteenable,
    input  logic        avm_waitrequest
);

    // Absorb unused upper address and AXI attribute bits cleanly
    logic unused_axi;
    assign unused_axi = &{1'b0, s_axi_awaddr[47:32], s_axi_awlen[7], s_axi_awsize, s_axi_awburst};

    typedef enum logic {
        ST_IDLE = 1'b0,
        ST_DATA = 1'b1
    } state_t;

    state_t      st;
    logic [31:0] cur_addr;
    logic [6:0]  cur_burstcount;
    logic        w_seen_last;

    // 2-entry W beat skid buffer: {wlast, wstrb[7:0], wdata[63:0]}
    logic [72:0] beat_mem [0:1];
    logic        beat_wr_ptr;
    logic        beat_rd_ptr;
    logic [1:0]  beat_cnt;

    // Pending B-response counter (supports up to 4 outstanding responses)
    logic [2:0]  b_pending;

    assign s_axi_awready = (st == ST_IDLE) && (b_pending < 3'd4);
    assign s_axi_wready  = (st == ST_DATA) && !w_seen_last && (beat_cnt < 2'd2);

    assign s_axi_bvalid  = (b_pending != 3'd0);
    assign s_axi_bresp   = 2'b00; // OKAY

    assign avm_address    = cur_addr;
    assign avm_burstcount = cur_burstcount;
    assign avm_write      = (st == ST_DATA) && (beat_cnt != 2'd0);
    assign avm_writedata  = beat_mem[beat_rd_ptr][63:0];
    assign avm_byteenable = beat_mem[beat_rd_ptr][71:64];
    wire   avm_wlast_head = beat_mem[beat_rd_ptr][72];

    wire aw_hs      = s_axi_awvalid && s_axi_awready;
    wire w_hs       = s_axi_wvalid  && s_axi_wready;
    wire avm_hs     = avm_write     && !avm_waitrequest;
    wire b_hs       = s_axi_bvalid  && s_axi_bready;
    wire burst_done = avm_hs        && avm_wlast_head;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st             <= ST_IDLE;
            cur_addr       <= 32'd0;
            cur_burstcount <= 7'd1;
            w_seen_last    <= 1'b0;
            beat_mem[0]    <= 73'd0;
            beat_mem[1]    <= 73'd0;
            beat_wr_ptr    <= 1'b0;
            beat_rd_ptr    <= 1'b0;
            beat_cnt       <= 2'd0;
            b_pending      <= 3'd0;
        end else begin
            // Burst control FSM
            if (aw_hs) begin
                cur_addr       <= s_axi_awaddr[31:0];
                cur_burstcount <= s_axi_awlen[6:0] + 7'd1;
                w_seen_last    <= 1'b0;
                beat_wr_ptr    <= 1'b0;
                beat_rd_ptr    <= 1'b0;
                beat_cnt       <= 2'd0;
                st             <= ST_DATA;
            end else if (st == ST_DATA) begin
                if (w_hs) begin
                    beat_mem[beat_wr_ptr] <= {s_axi_wlast, s_axi_wstrb, s_axi_wdata};
                    beat_wr_ptr           <= ~beat_wr_ptr;
                    if (s_axi_wlast) begin
                        w_seen_last <= 1'b1;
                    end
                end
                if (avm_hs) begin
                    beat_rd_ptr <= ~beat_rd_ptr;
                end
                case ({w_hs, avm_hs})
                    2'b10:   beat_cnt <= beat_cnt + 2'd1;
                    2'b01:   beat_cnt <= beat_cnt - 2'd1;
                    default: ;
                endcase

                if (burst_done) begin
                    st <= ST_IDLE;
                end
            end

            // Pending B response counter
            case ({burst_done, b_hs})
                2'b10:   b_pending <= b_pending + 3'd1;
                2'b01:   b_pending <= b_pending - 3'd1;
                default: ;
            endcase
        end
    end

endmodule
