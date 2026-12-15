// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_ext_vram_model.sv
// Behavioral External 16-bit / 32-bit ADMUX Synchronous Burst PSRAM/SSRAM Model for Simulation.
// Connects directly to nicodc_vram_stub_ctrl's external pins and supports deterministic
// wait-state (mem_wait) injection plus direct testbench peek/poke inspection.

module nicodc_ext_vram_model #(
    parameter int MEM_BYTES  = 262144, // 256 KiB behavioral local VRAM
    parameter int EXT_DATA_W = 16      // 16 or 32
) (
    input  logic                    clk,
    input  logic                    rst_n,

    // External 16-bit or 32-bit ADMUX Burst Memory Bus
    input  logic                    mem_cs_n,
    input  logic                    mem_adv_n,
    input  logic                    mem_we_n,
    input  logic                    mem_oe_n,
    output logic [EXT_DATA_W-1:0]   mem_dq_in,
    input  logic [EXT_DATA_W-1:0]   mem_dq_out,
    input  logic                    mem_dq_oe,
    input  logic [EXT_DATA_W/8-1:0] mem_be,
    output logic                    mem_wait,

    // Wait-state injection control (0 = no wait, 1 = inject periodic stalls)
    input  logic                    inject_wait_en,

    // Direct TB Peek/Poke Port (for fast memory pre-load & verification)
    input  logic                    tb_wr_en,
    input  logic [31:0]             tb_addr,
    input  logic [63:0]             tb_wdata,
    output logic [63:0]             tb_rdata
);
    localparam int MEM_AW = $clog2(MEM_BYTES);
    localparam int BE_W   = EXT_DATA_W / 8;

    logic [7:0]  mem [0:MEM_BYTES-1];
    logic [31:0] cur_addr;
    logic        addr_hi_phase;
    logic [3:0]  wait_lfsr;

    // Periodic wait injection during data phases
    assign mem_wait = inject_wait_en && !mem_cs_n && mem_adv_n && (wait_lfsr[1:0] == 2'b11);

    logic [EXT_DATA_W-1:0] rd_word_comb;
    always_comb begin
        rd_word_comb = {EXT_DATA_W{1'b0}};
        for (int bi = 0; bi < BE_W; bi = bi + 1) begin
            rd_word_comb[bi*8 +: 8] = mem[cur_addr[MEM_AW-1:0] + MEM_AW'(bi)];
        end
    end

    assign mem_dq_in = (!mem_cs_n && mem_adv_n && !mem_dq_oe)
                     ? rd_word_comb
                     : {EXT_DATA_W{1'b0}};

    // Direct 64-bit little-endian TB readback
    wire [MEM_AW-1:0] tb_a0 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd0};
    wire [MEM_AW-1:0] tb_a1 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd1};
    wire [MEM_AW-1:0] tb_a2 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd2};
    wire [MEM_AW-1:0] tb_a3 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd3};
    wire [MEM_AW-1:0] tb_a4 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd4};
    wire [MEM_AW-1:0] tb_a5 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd5};
    wire [MEM_AW-1:0] tb_a6 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd6};
    wire [MEM_AW-1:0] tb_a7 = tb_addr[MEM_AW-1:0] + {{(MEM_AW-3){1'b0}}, 3'd7};

    wire unused_ok = &{1'b0, cur_addr[31:MEM_AW], tb_addr[31:MEM_AW]};

    assign tb_rdata = {
        mem[tb_a7], mem[tb_a6], mem[tb_a5], mem[tb_a4],
        mem[tb_a3], mem[tb_a2], mem[tb_a1], mem[tb_a0]
    };

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cur_addr      <= 32'd0;
            addr_hi_phase <= 1'b0;
            wait_lfsr     <= 4'hA;
        end else begin
            wait_lfsr <= {wait_lfsr[2:0], wait_lfsr[3] ^ wait_lfsr[2]};

            if (tb_wr_en) begin
                mem[tb_a0] <= tb_wdata[7:0];
                mem[tb_a1] <= tb_wdata[15:8];
                mem[tb_a2] <= tb_wdata[23:16];
                mem[tb_a3] <= tb_wdata[31:24];
                mem[tb_a4] <= tb_wdata[39:32];
                mem[tb_a5] <= tb_wdata[47:40];
                mem[tb_a6] <= tb_wdata[55:48];
                mem[tb_a7] <= tb_wdata[63:56];
            end

            if (mem_cs_n) begin
                addr_hi_phase <= 1'b0;
            end else if (!mem_adv_n) begin
                if (EXT_DATA_W == 16) begin
                    if (!addr_hi_phase) begin
                        cur_addr[15:0] <= mem_dq_out[15:0];
                        addr_hi_phase  <= 1'b1;
                    end else begin
                        cur_addr[31:16] <= mem_dq_out[15:0];
                        addr_hi_phase   <= 1'b0;
                    end
                end else begin
                    cur_addr      <= 32'(mem_dq_out);
                    addr_hi_phase <= 1'b0;
                end
            end else begin
                addr_hi_phase <= 1'b0;
                if (!mem_we_n && !mem_wait) begin
                    for (int bi = 0; bi < BE_W; bi = bi + 1) begin
                        if (mem_be[bi]) begin
                            mem[cur_addr[MEM_AW-1:0] + MEM_AW'(bi)] <= mem_dq_out[bi*8 +: 8];
                        end
                    end
                    cur_addr <= cur_addr + 32'(BE_W);
                end else if (!mem_oe_n && !mem_wait) begin
                    cur_addr <= cur_addr + 32'(BE_W);
                end
            end
        end
    end
endmodule
