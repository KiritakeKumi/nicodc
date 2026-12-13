// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_axi4_rd_to_avmm.sv
// Synchronous 64-bit AXI4 Read slave-side adapter to 64-bit Avalon-MM bursting read master.
// Connects nicodc_core's 64-bit AXI4 Read Master directly to Intel Arria 10 EMIF / DDR4
// Avalon-MM interconnect.
//
// Key design properties:
//   - Credit-based burst throttling: tracks total committed beats (buffered + in-flight)
//     against DATA_FIFO_DEPTH (default 128) so avm_readdatavalid can NEVER overflow even
//     if s_axi_rready is stalled low indefinitely.
//   - 2-entry registered AR->AVM command queue breaks the avm_waitrequest -> s_axi_arready
//     combinational path while sustaining 100% back-to-back burst issue throughput.
//   - 128x64 simple dual-port synchronous data FIFO with 1-stage FWFT output register
//     (zero read-during-write hazards, infers cleanly into Arria 10 M20K/MLAB).
//   - 16-entry outstanding-burst metadata FIFO reconstructs exact s_axi_rid and s_axi_rlast.

module nicodc_axi4_rd_to_avmm #(
    parameter int DATA_FIFO_DEPTH = 512,
    parameter int META_FIFO_DEPTH = 32
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- 64-bit AXI4 Read Slave (connected to nicodc_core m_axi_rd_*) ----
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    input  logic [1:0]  s_axi_arid,
    input  logic [47:0] s_axi_araddr,
    input  logic [7:0]  s_axi_arlen,
    input  logic [2:0]  s_axi_arsize,
    input  logic [1:0]  s_axi_arburst,
    input  logic [3:0]  s_axi_arqos,

    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,
    output logic [1:0]  s_axi_rid,
    output logic [63:0] s_axi_rdata,
    output logic        s_axi_rlast,
    output logic [1:0]  s_axi_rresp,

    // ---- 64-bit Avalon-MM Bursting Read Master (32-bit BYTE address) ----
    output logic [31:0] avm_address,
    output logic        avm_read,
    output logic [6:0]  avm_burstcount,
    input  logic        avm_waitrequest,
    input  logic [63:0] avm_readdata,
    input  logic        avm_readdatavalid
);

    localparam int DATA_AW = $clog2(DATA_FIFO_DEPTH);
    localparam int META_AW = $clog2(META_FIFO_DEPTH);

    // Absorb unused upper address and AXI attribute bits cleanly
    logic unused_axi;
    assign unused_axi = &{1'b0, s_axi_araddr[47:32], s_axi_arlen[7], s_axi_arsize, s_axi_arburst, s_axi_arqos};

    // =========================================================================
    // 1. 2-Entry Registered AR -> Avalon-MM Command Queue
    // =========================================================================
    logic [31:0] cmd_addr [0:1];
    logic [6:0]  cmd_bcnt [0:1];
    logic        cmd_wr_ptr;
    logic        cmd_rd_ptr;
    logic [1:0]  cmd_cnt;

    assign avm_read       = (cmd_cnt != 2'd0);
    assign avm_address    = cmd_addr[cmd_rd_ptr];
    assign avm_burstcount = cmd_bcnt[cmd_rd_ptr];

    // =========================================================================
    // 2. Outstanding-Burst Metadata FIFO (depth 16: stores {arid[1:0], arlen[6:0]})
    // =========================================================================
    logic [1:0]         meta_id  [0:META_FIFO_DEPTH-1];
    logic [6:0]         meta_len [0:META_FIFO_DEPTH-1];
    logic [META_AW-1:0] meta_wr_ptr;
    logic [META_AW-1:0] meta_rd_ptr;
    logic [META_AW:0]   meta_cnt;

    wire meta_full  = (meta_cnt == META_FIFO_DEPTH[META_AW:0]);
    wire meta_empty = (meta_cnt == {(META_AW+1){1'b0}});

    // =========================================================================
    // 3. Credit Tracking (committed = data in FIFO + beats in flight on AVM)
    // =========================================================================
    logic [DATA_AW:0] committed;
    wire  [DATA_AW:0] free_slots = DATA_FIFO_DEPTH[DATA_AW:0] - committed;
    wire  [6:0]       ar_beats   = s_axi_arlen[6:0] + 7'd1; // 1..64 beats (arlen 0..63)

    wire has_credit = ({1'b0, free_slots} >= {{(DATA_AW+2-7){1'b0}}, ar_beats});

    assign s_axi_arready = (cmd_cnt < 2'd2) && !meta_full && has_credit;

    wire ar_hs  = s_axi_arvalid && s_axi_arready;
    wire avm_hs = avm_read && !avm_waitrequest;

    // =========================================================================
    // 4. 128x64 Simple Dual-Port Data FIFO + 1-Stage FWFT Output Register
    // =========================================================================
    logic [63:0]        ram [0:DATA_FIFO_DEPTH-1];
    logic [DATA_AW-1:0] ram_wr_ptr;
    logic [DATA_AW-1:0] ram_rd_ptr;
    logic [DATA_AW:0]   ram_cnt;

    logic               out_valid;
    logic [63:0]        out_data;

    wire ram_empty  = (ram_cnt == {(DATA_AW+1){1'b0}});
    wire r_hs       = out_valid && s_axi_rready;
    wire out_accept = (!out_valid) || s_axi_rready;

    // Bypass directly into out_data when RAM is empty and output stage can accept
    wire bypass_to_out = ram_empty && avm_readdatavalid && out_accept;
    wire ram_wr_en     = avm_readdatavalid && !bypass_to_out;
    wire ram_rd_en     = (!ram_empty) && out_accept;

    // Synchronous simple dual-port RAM (no reset for clean M20K/MLAB inference)
    // Because committed <= DATA_FIFO_DEPTH and bypass prevents ram_cnt from ever
    // reaching DATA_FIFO_DEPTH, ram_wr_ptr and ram_rd_ptr never collide when ram_rd_en=1.
    always_ff @(posedge clk) begin
        if (ram_wr_en) begin
            ram[ram_wr_ptr] <= avm_readdata;
        end
        if (bypass_to_out) begin
            out_data <= avm_readdata;
        end else if (ram_rd_en) begin
            out_data <= ram[ram_rd_ptr];
        end
    end

    // =========================================================================
    // 5. AXI4 R-Channel Outputs & Beat Counter
    // =========================================================================
    logic [6:0] r_beat_idx;

    wire [1:0] head_id  = meta_id[meta_rd_ptr];
    wire [6:0] head_len = meta_len[meta_rd_ptr];
    wire       is_last  = (r_beat_idx == head_len);
    wire       meta_pop = r_hs && is_last && !meta_empty;

    assign s_axi_rvalid = out_valid;
    assign s_axi_rdata  = out_data;
    assign s_axi_rid    = head_id;
    assign s_axi_rlast  = is_last;
    assign s_axi_rresp  = 2'b00; // OKAY

    // =========================================================================
    // 6. Sequential Control State
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_wr_ptr  <= 1'b0;
            cmd_rd_ptr  <= 1'b0;
            cmd_cnt     <= 2'd0;
            cmd_addr[0] <= 32'd0;
            cmd_addr[1] <= 32'd0;
            cmd_bcnt[0] <= 7'd0;
            cmd_bcnt[1] <= 7'd0;

            meta_wr_ptr <= {META_AW{1'b0}};
            meta_rd_ptr <= {META_AW{1'b0}};
            meta_cnt    <= {(META_AW+1){1'b0}};

            committed   <= {(DATA_AW+1){1'b0}};

            ram_wr_ptr  <= {DATA_AW{1'b0}};
            ram_rd_ptr  <= {DATA_AW{1'b0}};
            ram_cnt     <= {(DATA_AW+1){1'b0}};
            out_valid   <= 1'b0;
            r_beat_idx  <= 7'd0;
        end else begin
            // Command queue push/pop
            if (ar_hs) begin
                cmd_addr[cmd_wr_ptr] <= s_axi_araddr[31:0];
                cmd_bcnt[cmd_wr_ptr] <= ar_beats;
                cmd_wr_ptr           <= ~cmd_wr_ptr;
            end
            if (avm_hs) begin
                cmd_rd_ptr <= ~cmd_rd_ptr;
            end
            case ({ar_hs, avm_hs})
                2'b10:   cmd_cnt <= cmd_cnt + 2'd1;
                2'b01:   cmd_cnt <= cmd_cnt - 2'd1;
                default: ;
            endcase

            // Metadata FIFO push/pop
            if (ar_hs) begin
                meta_id[meta_wr_ptr]  <= s_axi_arid;
                meta_len[meta_wr_ptr] <= s_axi_arlen[6:0];
                meta_wr_ptr           <= meta_wr_ptr + {{(META_AW-1){1'b0}}, 1'b1};
            end
            if (meta_pop) begin
                meta_rd_ptr <= meta_rd_ptr + {{(META_AW-1){1'b0}}, 1'b1};
            end
            case ({ar_hs, meta_pop})
                2'b10:   meta_cnt <= meta_cnt + {{META_AW{1'b0}}, 1'b1};
                2'b01:   meta_cnt <= meta_cnt - {{META_AW{1'b0}}, 1'b1};
                default: ;
            endcase

            // Committed credit counter (+ar_beats on AR accept, -1 on R accept)
            case ({ar_hs, r_hs})
                2'b10:   committed <= committed + {{(DATA_AW+1-7){1'b0}}, ar_beats};
                2'b01:   committed <= committed - {{DATA_AW{1'b0}}, 1'b1};
                2'b11:   committed <= committed + {{(DATA_AW+1-7){1'b0}}, ar_beats} - {{DATA_AW{1'b0}}, 1'b1};
                default: ;
            endcase

            // Data RAM pointers & occupancy
            if (ram_wr_en) begin
                ram_wr_ptr <= ram_wr_ptr + {{(DATA_AW-1){1'b0}}, 1'b1};
            end
            if (ram_rd_en) begin
                ram_rd_ptr <= ram_rd_ptr + {{(DATA_AW-1){1'b0}}, 1'b1};
            end
            case ({ram_wr_en, ram_rd_en})
                2'b10:   ram_cnt <= ram_cnt + {{DATA_AW{1'b0}}, 1'b1};
                2'b01:   ram_cnt <= ram_cnt - {{DATA_AW{1'b0}}, 1'b1};
                default: ;
            endcase

            // FWFT output stage valid
            if (bypass_to_out || ram_rd_en) begin
                out_valid <= 1'b1;
            end else if (r_hs) begin
                out_valid <= 1'b0;
            end

            // Per-burst beat index for s_axi_rlast
            if (r_hs) begin
                if (is_last) begin
                    r_beat_idx <= 7'd0;
                end else begin
                    r_beat_idx <= r_beat_idx + 7'd1;
                end
            end
        end
    end

endmodule
