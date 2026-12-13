// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_ics55_pll_wrap.sv
// Wrapper for the silicon-verified ICS55 55nm ECOS PLL (PLL_TOP: 5-40 MHz refclk,
// 500-1200 MHz VCO) with deterministic behavioral simulation model and foundry
// black-box hook under `NICODC_TARGET_ICS55` + `SYNTHESIS`.
//
// Notes:
//   - Behavioral model locks after LOCK_CYCLES rising edges of refclk once
//     (por_n && pll_en && !pll_rst).
//   - Setting USE_SIM_VCO_CLK=1 allows a testbench to feed a higher-frequency
//     modeled VCO clock on sim_vco_clk; default USE_SIM_VCO_CLK=0 cleanly tracks
//     refclk so standard Verilator integration requires zero extra clock wiring.
//   - When test_mode==1 (DFT scan), clk_out cleanly bypasses refclk via ICG.

module nicodc_ics55_pll_wrap #(
    parameter int unsigned LOCK_CYCLES     = 16,
    parameter bit          USE_SIM_VCO_CLK = 1'b0
) (
    input  logic        refclk,
    input  logic        por_n,
    input  logic        pll_en,
    input  logic        pll_rst,
    input  logic        bypass      = 1'b0,
    input  logic [5:0]  refdiv      = 6'd1,
    input  logic [11:0] fbdiv       = 12'd24,
    input  logic [23:0] frac        = 24'd0,
    input  logic        frac_en     = 1'b0,
    input  logic [2:0]  postdiv1    = 3'd1,
    input  logic [2:0]  postdiv2    = 3'd1,
    input  logic        test_mode   = 1'b0,
    input  logic        sim_vco_clk = 1'b0,
    output logic        clk_out,
    output logic        pll_lock
);

`ifdef NICODC_TARGET_ICS55
`ifdef SYNTHESIS
    // =========================================================================
    // Silicon-verified ICS55 ECOS PLL hard macro instantiation (black-box)
    // =========================================================================
    logic pll_macro_clk;
    logic pll_macro_lock;
    wire  pll_macro_rst = pll_rst || (!por_n);
    wire  pll_macro_pd  = ~pll_en;
    wire  unused_sim_vco = sim_vco_clk;

    (* dont_touch = "true" *)
    PLL_TOP u_ics55_ecos_pll (
        .REFCLK   (refclk),
        .RST      (pll_macro_rst),
        .PD       (pll_macro_pd),
        .BYPASS   (bypass || test_mode),
        .REFDIV   (refdiv),
        .FBDIV    (fbdiv),
        .FRAC     (frac),
        .FRAC_EN  (frac_en),
        .POSTDIV1 (postdiv1),
        .POSTDIV2 (postdiv2),
        .CLKOUT   (pll_macro_clk),
        .LOCK     (pll_macro_lock)
    );

    assign clk_out  = test_mode ? refclk : pll_macro_clk;
    assign pll_lock = pll_macro_lock;

`else
    // =========================================================================
    // ICS55 target behavioral simulation model (non-synthesis)
    // =========================================================================
    localparam int unsigned CNT_W = (LOCK_CYCLES <= 2) ? 2 : $clog2(LOCK_CYCLES + 1);

    logic [CNT_W-1:0] lock_cnt;
    logic             pll_lock_q;
    logic             clk_en_sync;

    wire unused_cfg = &{1'b0, refdiv, fbdiv, frac, frac_en, postdiv1, postdiv2, sim_vco_clk};

    always_ff @(posedge refclk or negedge por_n) begin
        if (!por_n) begin
            lock_cnt   <= '0;
            pll_lock_q <= 1'b0;
        end else if (!pll_en || pll_rst) begin
            lock_cnt   <= '0;
            pll_lock_q <= 1'b0;
        end else if (lock_cnt < CNT_W'(LOCK_CYCLES - 1)) begin
            lock_cnt   <= lock_cnt + CNT_W'(1);
            pll_lock_q <= 1'b0;
        end else begin
            pll_lock_q <= 1'b1;
        end
    end

    wire raw_clk = (test_mode || bypass) ? refclk :
                   (USE_SIM_VCO_CLK      ? sim_vco_clk : refclk);

    wire clk_en_req = bypass || pll_lock_q;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_clk_en (
        .clk   (raw_clk),
        .rst_n (por_n),
        .d     (clk_en_req),
        .q     (clk_en_sync)
    );

    nicodc_prim_icg u_pll_out_icg (
        .clk_in  (raw_clk),
        .en      (clk_en_sync),
        .test_en (test_mode),
        .clk_out (clk_out)
    );

    assign pll_lock = pll_lock_q & (~unused_cfg | 1'b1);
`endif

`else
    // =========================================================================
    // Default Simulation / FPGA Behavioral Model
    // =========================================================================
    localparam int unsigned CNT_W = (LOCK_CYCLES <= 2) ? 2 : $clog2(LOCK_CYCLES + 1);

    logic [CNT_W-1:0] lock_cnt;
    logic             pll_lock_q;
    logic             clk_en_sync;

    wire unused_cfg = &{1'b0, refdiv, fbdiv, frac, frac_en, postdiv1, postdiv2, sim_vco_clk};

    always_ff @(posedge refclk or negedge por_n) begin
        if (!por_n) begin
            lock_cnt   <= '0;
            pll_lock_q <= 1'b0;
        end else if (!pll_en || pll_rst) begin
            lock_cnt   <= '0;
            pll_lock_q <= 1'b0;
        end else if (lock_cnt < CNT_W'(LOCK_CYCLES - 1)) begin
            lock_cnt   <= lock_cnt + CNT_W'(1);
            pll_lock_q <= 1'b0;
        end else begin
            pll_lock_q <= 1'b1;
        end
    end

    wire raw_clk = (test_mode || bypass) ? refclk :
                   (USE_SIM_VCO_CLK      ? sim_vco_clk : refclk);

    wire clk_en_req = bypass || pll_lock_q;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_clk_en (
        .clk   (raw_clk),
        .rst_n (por_n),
        .d     (clk_en_req),
        .q     (clk_en_sync)
    );

    nicodc_prim_icg u_pll_out_icg (
        .clk_in  (raw_clk),
        .en      (clk_en_sync),
        .test_en (test_mode),
        .clk_out (clk_out)
    );

    assign pll_lock = pll_lock_q & (~unused_cfg | 1'b1);
`endif

endmodule
