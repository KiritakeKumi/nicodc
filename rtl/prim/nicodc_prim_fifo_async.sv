// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_fifo_async.sv
// Gray-coded dual-clock asynchronous FIFO with First-Word Fall-Through (FWFT) output,
// built strictly on nicodc_prim_ram_2p and nicodc_prim_sync.
//
// Notes:
//   - DEPTH must be a power of 2 >= 4.
//   - Read side implements a 0-bubble 1-word output prefetch stage using nicodc_prim_ram_2p's
//     synchronous read register: when rd_valid_fwft == 1 (rd_empty == 0), rd_data already
//     presents the head word; asserting rd_en pops it and simultaneously prefetches the next word.
//   - The consumed read pointer (cons_rd_gray) is synchronized back to wr_clk so wr_fill accurately
//     reflects all unconsumed entries (0..DEPTH) and capacity is exactly DEPTH words.

module nicodc_prim_fifo_async #(
    parameter int    DEPTH         = 512,
    parameter int    DATA_W        = 64,
    parameter string FPGA_RAMSTYLE = "M20K",
    parameter bit    USE_REGFILE   = 1'b0   // 1 = standard-cell DFF storage (ICS55 1RW-only CDC mode)
) (
    input  logic                        wr_clk,
    input  logic                        wr_rst_n,
    input  logic                        wr_en,
    input  logic [DATA_W-1:0]           wr_data,
    output logic                        wr_full,
    output logic [$clog2(DEPTH):0]      wr_fill,

    input  logic                        rd_clk,
    input  logic                        rd_rst_n,
    input  logic                        rd_en,
    output logic [DATA_W-1:0]           rd_data,
    output logic                        rd_empty,
    output logic                        rd_valid_fwft,

    input  logic                        dft_mbist_en = 1'b0,
    input  logic [2:0]                  dft_ema      = 3'd0
);

    localparam int AW = $clog2(DEPTH);
    localparam int PW = AW + 1;

    function automatic logic [PW-1:0] bin2gray(input logic [PW-1:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [PW-1:0] gray2bin(input logic [PW-1:0] g);
        logic [PW-1:0] b;
        b[PW-1] = g[PW-1];
        for (int i = PW - 2; i >= 0; i = i - 1) begin
            b[i] = b[i + 1] ^ g[i];
        end
        return b;
    endfunction

    // -------------------------------------------------------------------------
    // Write Clock Domain
    // -------------------------------------------------------------------------
    logic [PW-1:0] wr_bin;
    logic [PW-1:0] wr_gray;
    logic [PW-1:0] cons_rd_gray;
    logic [PW-1:0] rd_gray_sync;
    logic          wr_full_r;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (PW),
        .RST_VAL ({PW{1'b0}})
    ) u_sync_rd2wr (
        .clk   (wr_clk),
        .rst_n (wr_rst_n),
        .d     (cons_rd_gray),
        .q     (rd_gray_sync)
    );

    wire          wr_fire      = wr_en && !wr_full_r;
    wire [PW-1:0] wr_bin_next  = wr_bin + (wr_fire ? {{(PW-1){1'b0}}, 1'b1} : {PW{1'b0}});
    wire [PW-1:0] wr_gray_next = bin2gray(wr_bin_next);
    wire          wr_full_next = (wr_gray_next == {~rd_gray_sync[PW-1:PW-2], rd_gray_sync[PW-3:0]});

    always_ff @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin    <= {PW{1'b0}};
            wr_gray   <= {PW{1'b0}};
            wr_full_r <= 1'b0;
        end else begin
            wr_bin    <= wr_bin_next;
            wr_gray   <= wr_gray_next;
            wr_full_r <= wr_full_next;
        end
    end

    wire [PW-1:0] rd_bin_sync = gray2bin(rd_gray_sync);
    assign wr_full = wr_full_r;
    assign wr_fill = wr_bin - rd_bin_sync;

    // -------------------------------------------------------------------------
    // Read Clock Domain (0-Bubble FWFT over Synchronous 2P SRAM)
    // -------------------------------------------------------------------------
    logic [PW-1:0] wr_gray_sync;
    logic [PW-1:0] ram_rd_bin;
    logic [PW-1:0] ram_rd_gray;
    logic [PW-1:0] cons_rd_bin;
    logic          out_valid;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (PW),
        .RST_VAL ({PW{1'b0}})
    ) u_sync_wr2rd (
        .clk   (rd_clk),
        .rst_n (rd_rst_n),
        .d     (wr_gray),
        .q     (wr_gray_sync)
    );

    wire          ram_empty        = (ram_rd_gray == wr_gray_sync);
    wire          ram_rd_en        = (!ram_empty) && (!out_valid || rd_en);
    wire          rd_pop           = rd_en && out_valid;
    wire [PW-1:0] ram_rd_bin_next  = ram_rd_bin  + {{(PW-1){1'b0}}, 1'b1};
    wire [PW-1:0] cons_rd_bin_next = cons_rd_bin + {{(PW-1){1'b0}}, 1'b1};

    always_ff @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            ram_rd_bin   <= {PW{1'b0}};
            ram_rd_gray  <= {PW{1'b0}};
            cons_rd_bin  <= {PW{1'b0}};
            cons_rd_gray <= {PW{1'b0}};
            out_valid    <= 1'b0;
        end else begin
            if (ram_rd_en) begin
                ram_rd_bin  <= ram_rd_bin_next;
                ram_rd_gray <= bin2gray(ram_rd_bin_next);
                out_valid   <= 1'b1;
            end else if (rd_pop) begin
                out_valid   <= 1'b0;
            end

            if (rd_pop) begin
                cons_rd_bin  <= cons_rd_bin_next;
                cons_rd_gray <= bin2gray(cons_rd_bin_next);
            end
        end
    end

    assign rd_valid_fwft = out_valid;
    assign rd_empty      = !out_valid;

    // -------------------------------------------------------------------------
    // Storage Backend: Standard-Cell DFF Regfile (USE_REGFILE=1) or 2P SRAM (0)
    // -------------------------------------------------------------------------
    generate
        if (USE_REGFILE) begin : g_dff_storage
            // Synthesizable standard-cell DFF array for small CDC FIFOs (e.g. DEPTH <= 32)
            // when targeting 1RW-only SRAM libraries (such as open-source ics55_ecos_sram).
            logic [DATA_W-1:0] mem_dff [0:DEPTH-1];
`ifndef SYNTHESIS
            logic              unused_dff_dft;
            assign unused_dff_dft = &{1'b0, dft_mbist_en, dft_ema, (FPGA_RAMSTYLE.len() != 0)};
`else
            logic              unused_dff_dft;
            assign unused_dff_dft = &{1'b0, dft_mbist_en, dft_ema};
`endif

            always_ff @(posedge wr_clk) begin
                if (wr_fire) begin
                    mem_dff[wr_bin[AW-1:0]] <= wr_data;
                end
            end

            always_ff @(posedge rd_clk) begin
                if (ram_rd_en) begin
                    rd_data <= mem_dff[ram_rd_bin[AW-1:0]];
                end
            end
        end else begin : g_sram_2p_storage
            nicodc_prim_ram_2p #(
                .DEPTH         (DEPTH),
                .DATA_W        (DATA_W),
                .INIT_ZERO     (1'b0),
                .FPGA_RAMSTYLE (FPGA_RAMSTYLE)
            ) u_ram (
                .wr_clk       (wr_clk),
                .wr_en        (wr_fire),
                .wr_addr      (wr_bin[AW-1:0]),
                .wr_data      (wr_data),
                .rd_clk       (rd_clk),
                .rd_en        (ram_rd_en),
                .rd_addr      (ram_rd_bin[AW-1:0]),
                .rd_data      (rd_data),
                .dft_mbist_en (dft_mbist_en),
                .dft_ema      (dft_ema)
            );
        end
    endgenerate

endmodule
