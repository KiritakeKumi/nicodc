// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_rst_sync.sv
// Asynchronous-assert, synchronous-deassert reset synchronizer with DFT scan bypass.
//
// - When arst_n == 0, rst_n_out asserts low asynchronously.
// - When arst_n releases high, rst_n_out deasserts cleanly after STAGES rising edges of clk.
// - When test_mode == 1, rst_n_out directly bypasses arst_n for DFT scan testing.

module nicodc_prim_rst_sync #(
    parameter int STAGES = 3
) (
    input  logic clk,
    input  logic arst_n,
    input  logic test_mode = 1'b0,
    output logic rst_n_out
);

`ifdef NICODC_TARGET_FPGA
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
    logic [STAGES-1:0] rst_pipe;
`elsif NICODC_TARGET_ICS55
    (* dont_touch = "true" *)
    logic [STAGES-1:0] rst_pipe;
`else
    logic [STAGES-1:0] rst_pipe;
`endif

    always_ff @(posedge clk or negedge arst_n) begin
        if (!arst_n) begin
            for (int i = 0; i < STAGES; i++) begin
                rst_pipe[i] <= 1'b0;
            end
        end else begin
            rst_pipe[0] <= 1'b1;
            for (int i = 1; i < STAGES; i++) begin
                rst_pipe[i] <= rst_pipe[i-1];
            end
        end
    end

    assign rst_n_out = test_mode ? arst_n : rst_pipe[STAGES-1];

endmodule
