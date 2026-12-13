// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_tb_wrap.sv
// Testbench wrapper instantiating all 8 nicodc_prim_* primitives for Verilator verification.

module nicodc_prim_tb_wrap (
    // ---- 1a. nicodc_prim_ram_2p (256 x 64, INIT_ZERO=0) ----
    input  logic        ram2p_wr_clk,
    input  logic        ram2p_wr_en,
    input  logic [7:0]  ram2p_wr_addr,
    input  logic [63:0] ram2p_wr_data,
    input  logic        ram2p_rd_clk,
    input  logic        ram2p_rd_en,
    input  logic [7:0]  ram2p_rd_addr,
    output logic [63:0] ram2p_rd_data,
    input  logic        ram2p_dft_mbist_en,
    input  logic [2:0]  ram2p_dft_ema,

    // ---- 1b. nicodc_prim_ram_2p (16 x 32, INIT_ZERO=1, default DFT pins) ----
    input  logic        ram2pz_clk,
    input  logic        ram2pz_wr_en,
    input  logic [3:0]  ram2pz_wr_addr,
    input  logic [31:0] ram2pz_wr_data,
    input  logic        ram2pz_rd_en,
    input  logic [3:0]  ram2pz_rd_addr,
    output logic [31:0] ram2pz_rd_data,

    // ---- 2. nicodc_prim_ram_1p (128 x 36) ----
    input  logic        ram1p_clk,
    input  logic        ram1p_ce,
    input  logic        ram1p_we,
    input  logic [6:0]  ram1p_addr,
    input  logic [35:0] ram1p_wdata,
    output logic [35:0] ram1p_rdata,

    // ---- 3. nicodc_prim_icg ----
    input  logic        icg_clk_in,
    input  logic        icg_rst_n,
    input  logic        icg_en,
    input  logic        icg_test_en,
    output logic        icg_clk_out,
    output logic [15:0] icg_pulse_cnt,

    // ---- 4. nicodc_prim_sync (STAGES=2, WIDTH=4, RST_VAL=4'h5) ----
    input  logic        sync_clk,
    input  logic        sync_rst_n,
    input  logic [3:0]  sync_d,
    output logic [3:0]  sync_q,

    // ---- 5a. nicodc_prim_mcp (fast -> slow) ----
    input  logic        mcp_f2s_src_clk,
    input  logic        mcp_f2s_src_rst_n,
    input  logic        mcp_f2s_src_send,
    input  logic [31:0] mcp_f2s_src_data,
    output logic        mcp_f2s_src_ready,
    input  logic        mcp_f2s_dst_clk,
    input  logic        mcp_f2s_dst_rst_n,
    output logic        mcp_f2s_dst_valid,
    output logic [31:0] mcp_f2s_dst_data,

    // ---- 5b. nicodc_prim_mcp (slow -> fast) ----
    input  logic        mcp_s2f_src_clk,
    input  logic        mcp_s2f_src_rst_n,
    input  logic        mcp_s2f_src_send,
    input  logic [31:0] mcp_s2f_src_data,
    output logic        mcp_s2f_src_ready,
    input  logic        mcp_s2f_dst_clk,
    input  logic        mcp_s2f_dst_rst_n,
    output logic        mcp_s2f_dst_valid,
    output logic [31:0] mcp_s2f_dst_data,

    // ---- 6. nicodc_prim_rst_sync (STAGES=3) ----
    input  logic        rsts_clk,
    input  logic        rsts_arst_n,
    input  logic        rsts_test_mode,
    output logic        rsts_rst_n_out,

    // ---- 7. nicodc_prim_clk_mux ----
    input  logic        mux_clk0,
    input  logic        mux_clk1,
    input  logic        mux_rst0_n,
    input  logic        mux_rst1_n,
    input  logic        mux_sel,
    input  logic        mux_test_mode,
    output logic        mux_clk_out,
    output logic        mux_active_sel,

    // ---- 8a. nicodc_prim_fifo_async (512 x 64, fast wr -> slow rd) ----
    input  logic        ff1_wr_clk,
    input  logic        ff1_wr_rst_n,
    input  logic        ff1_wr_en,
    input  logic [63:0] ff1_wr_data,
    output logic        ff1_wr_full,
    output logic [9:0]  ff1_wr_fill,
    input  logic        ff1_rd_clk,
    input  logic        ff1_rd_rst_n,
    input  logic        ff1_rd_en,
    output logic [63:0] ff1_rd_data,
    output logic        ff1_rd_empty,
    output logic        ff1_rd_valid_fwft,
    input  logic        ff1_dft_mbist_en,

    // ---- 8b. nicodc_prim_fifo_async (32 x 64, slow wr -> fast rd) ----
    input  logic        ff2_wr_clk,
    input  logic        ff2_wr_rst_n,
    input  logic        ff2_wr_en,
    input  logic [63:0] ff2_wr_data,
    output logic        ff2_wr_full,
    output logic [5:0]  ff2_wr_fill,
    input  logic        ff2_rd_clk,
    input  logic        ff2_rd_rst_n,
    input  logic        ff2_rd_en,
    output logic [63:0] ff2_rd_data,
    output logic        ff2_rd_empty,
    output logic        ff2_rd_valid_fwft
);

    // 1a. 2P RAM (256x64, INIT_ZERO=0)
    nicodc_prim_ram_2p #(
        .DEPTH         (256),
        .DATA_W        (64),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("M20K")
    ) u_ram_2p (
        .wr_clk       (ram2p_wr_clk),
        .wr_en        (ram2p_wr_en),
        .wr_addr      (ram2p_wr_addr),
        .wr_data      (ram2p_wr_data),
        .rd_clk       (ram2p_rd_clk),
        .rd_en        (ram2p_rd_en),
        .rd_addr      (ram2p_rd_addr),
        .rd_data      (ram2p_rd_data),
        .dft_mbist_en (ram2p_dft_mbist_en),
        .dft_ema      (ram2p_dft_ema)
    );

    // 1b. 2P RAM (16x32, INIT_ZERO=1, DFT pins left at default)
    nicodc_prim_ram_2p #(
        .DEPTH         (16),
        .DATA_W        (32),
        .INIT_ZERO     (1'b1),
        .FPGA_RAMSTYLE ("MLAB")
    ) u_ram_2p_z (
        .wr_clk  (ram2pz_clk),
        .wr_en   (ram2pz_wr_en),
        .wr_addr (ram2pz_wr_addr),
        .wr_data (ram2pz_wr_data),
        .rd_clk  (ram2pz_clk),
        .rd_en   (ram2pz_rd_en),
        .rd_addr (ram2pz_rd_addr),
        .rd_data (ram2pz_rd_data)
    );

    // 2. 1P RAM (128x36)
    nicodc_prim_ram_1p #(
        .DEPTH         (128),
        .DATA_W        (36),
        .FPGA_RAMSTYLE ("M20K")
    ) u_ram_1p (
        .clk   (ram1p_clk),
        .ce    (ram1p_ce),
        .we    (ram1p_we),
        .addr  (ram1p_addr),
        .wdata (ram1p_wdata),
        .rdata (ram1p_rdata)
    );

    // 3. ICG + gated pulse counter
    nicodc_prim_icg u_icg (
        .clk_in  (icg_clk_in),
        .en      (icg_en),
        .test_en (icg_test_en),
        .clk_out (icg_clk_out)
    );

    always_ff @(posedge icg_clk_out or negedge icg_rst_n) begin
        if (!icg_rst_n) begin
            icg_pulse_cnt <= 16'd0;
        end else begin
            icg_pulse_cnt <= icg_pulse_cnt + 16'd1;
        end
    end

    // 4. Sync (STAGES=2, WIDTH=4, RST_VAL=4'h5)
    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (4),
        .RST_VAL (4'h5)
    ) u_sync (
        .clk   (sync_clk),
        .rst_n (sync_rst_n),
        .d     (sync_d),
        .q     (sync_q)
    );

    // 5a. MCP fast -> slow
    nicodc_prim_mcp #(
        .WIDTH   (32),
        .RST_VAL (32'hCAFE_BABE)
    ) u_mcp_f2s (
        .src_clk   (mcp_f2s_src_clk),
        .src_rst_n (mcp_f2s_src_rst_n),
        .src_send  (mcp_f2s_src_send),
        .src_data  (mcp_f2s_src_data),
        .src_ready (mcp_f2s_src_ready),
        .dst_clk   (mcp_f2s_dst_clk),
        .dst_rst_n (mcp_f2s_dst_rst_n),
        .dst_valid (mcp_f2s_dst_valid),
        .dst_data  (mcp_f2s_dst_data)
    );

    // 5b. MCP slow -> fast
    nicodc_prim_mcp #(
        .WIDTH   (32),
        .RST_VAL (32'h1234_5678)
    ) u_mcp_s2f (
        .src_clk   (mcp_s2f_src_clk),
        .src_rst_n (mcp_s2f_src_rst_n),
        .src_send  (mcp_s2f_src_send),
        .src_data  (mcp_s2f_src_data),
        .src_ready (mcp_s2f_src_ready),
        .dst_clk   (mcp_s2f_dst_clk),
        .dst_rst_n (mcp_s2f_dst_rst_n),
        .dst_valid (mcp_s2f_dst_valid),
        .dst_data  (mcp_s2f_dst_data)
    );

    // 6. Reset synchronizer (STAGES=3)
    nicodc_prim_rst_sync #(
        .STAGES (3)
    ) u_rst_sync (
        .clk       (rsts_clk),
        .arst_n    (rsts_arst_n),
        .test_mode (rsts_test_mode),
        .rst_n_out (rsts_rst_n_out)
    );

    // 7. Glitch-free 2:1 clock mux
    nicodc_prim_clk_mux u_clk_mux (
        .clk0       (mux_clk0),
        .clk1       (mux_clk1),
        .rst0_n     (mux_rst0_n),
        .rst1_n     (mux_rst1_n),
        .sel        (mux_sel),
        .test_mode  (mux_test_mode),
        .clk_out    (mux_clk_out),
        .active_sel (mux_active_sel)
    );

    // 8a. Async FIFO (512 x 64)
    nicodc_prim_fifo_async #(
        .DEPTH  (512),
        .DATA_W (64)
    ) u_fifo_f2s (
        .wr_clk        (ff1_wr_clk),
        .wr_rst_n      (ff1_wr_rst_n),
        .wr_en         (ff1_wr_en),
        .wr_data       (ff1_wr_data),
        .wr_full       (ff1_wr_full),
        .wr_fill       (ff1_wr_fill),
        .rd_clk        (ff1_rd_clk),
        .rd_rst_n      (ff1_rd_rst_n),
        .rd_en         (ff1_rd_en),
        .rd_data       (ff1_rd_data),
        .rd_empty      (ff1_rd_empty),
        .rd_valid_fwft (ff1_rd_valid_fwft),
        .dft_mbist_en  (ff1_dft_mbist_en)
    );

    // 8b. Async FIFO (32 x 64)
    nicodc_prim_fifo_async #(
        .DEPTH  (32),
        .DATA_W (64)
    ) u_fifo_s2f (
        .wr_clk        (ff2_wr_clk),
        .wr_rst_n      (ff2_wr_rst_n),
        .wr_en         (ff2_wr_en),
        .wr_data       (ff2_wr_data),
        .wr_full       (ff2_wr_full),
        .wr_fill       (ff2_wr_fill),
        .rd_clk        (ff2_rd_clk),
        .rd_rst_n      (ff2_rd_rst_n),
        .rd_en         (ff2_rd_en),
        .rd_data       (ff2_rd_data),
        .rd_empty      (ff2_rd_empty),
        .rd_valid_fwft (ff2_rd_valid_fwft)
    );

endmodule
