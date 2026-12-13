// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_clk_mux.sv
// Glitch-free 2:1 clock multiplexer for switching between two unrelated / asynchronous clocks.
//
// Architecture:
//   - Cross-coupled break-before-make enable handshaking:
//       * req0 = (~eff_sel) & (~en1_gated) -> 2-stage posedge clk0 sync -> negedge clk0 FF en0_gated
//       * req1 = ( eff_sel) & (~en0_gated) -> 2-stage posedge clk1 sync -> negedge clk1 FF en1_gated
//   - Because en0_gated / en1_gated only change on negedge of their respective clocks (when the
//     clock is low), gating clk0 & en0_gated and clk1 & en1_gated never produces runt pulses.
//   - When test_mode == 1, clk_out is forced to clk0 and active_sel is forced to 0 for DFT scan.

module nicodc_prim_clk_mux (
    input  logic clk0,
    input  logic clk1,
    input  logic rst0_n,
    input  logic rst1_n,
    input  logic sel,
    input  logic test_mode = 1'b0,
    output logic clk_out,
    output logic active_sel
);

    wire eff_sel = test_mode ? 1'b0 : sel;

`ifdef NICODC_TARGET_ICS55
    (* dont_touch = "true" *) logic en0_gated;
    (* dont_touch = "true" *) logic en1_gated;
`elsif NICODC_TARGET_FPGA
    (* keep = "true" *) logic en0_gated;
    (* keep = "true" *) logic en1_gated;
`else
    logic en0_gated;
    logic en1_gated;
`endif

    logic en0_sync;
    logic en1_sync;

    // Cross-coupled break-before-make requests
    wire req0 = (~eff_sel) & (~en1_gated);
    wire req1 = ( eff_sel) & (~en0_gated);

    // Synchronize requests into each clock domain (2-stage posedge FFs)
    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_en0 (
        .clk   (clk0),
        .rst_n (rst0_n),
        .d     (req0),
        .q     (en0_sync)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_en1 (
        .clk   (clk1),
        .rst_n (rst1_n),
        .d     (req1),
        .q     (en1_sync)
    );

    // Negedge-registered enables guarantee transitions occur strictly while each clock is low
    always_ff @(negedge clk0 or negedge rst0_n) begin
        if (!rst0_n) begin
            en0_gated <= 1'b0;
        end else begin
            en0_gated <= en0_sync;
        end
    end

    always_ff @(negedge clk1 or negedge rst1_n) begin
        if (!rst1_n) begin
            en1_gated <= 1'b0;
        end else begin
            en1_gated <= en1_sync;
        end
    end

`ifdef NICODC_TARGET_ICS55
    (* dont_touch = "true" *) wire clk0_g = clk0 & en0_gated;
    (* dont_touch = "true" *) wire clk1_g = clk1 & en1_gated;
    (* dont_touch = "true" *) wire clk_or = clk0_g | clk1_g;
`else
    wire clk0_g = clk0 & en0_gated;
    wire clk1_g = clk1 & en1_gated;
    wire clk_or = clk0_g | clk1_g;
`endif

    assign clk_out    = test_mode ? clk0 : clk_or;
    assign active_sel = test_mode ? 1'b0 : en1_gated;

endmodule
