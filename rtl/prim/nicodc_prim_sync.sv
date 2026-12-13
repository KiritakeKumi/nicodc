// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_sync.sv
// Multi-stage CDC synchronizer for single-bit control signals or Gray-coded buses.
// Do NOT pass multi-bit binary buses directly through this primitive; use nicodc_prim_mcp.

module nicodc_prim_sync #(
    parameter int               STAGES  = 2,
    parameter int               WIDTH   = 1,
    parameter logic [WIDTH-1:0] RST_VAL = '0
) (
    input  logic             clk,
    input  logic             rst_n,
    input  logic [WIDTH-1:0] d,
    output logic [WIDTH-1:0] q
);

`ifdef NICODC_TARGET_FPGA
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
    logic [WIDTH-1:0] sync_pipe [0:STAGES-1];
`elsif NICODC_TARGET_ICS55
    (* dont_touch = "true" *)
    logic [WIDTH-1:0] sync_pipe [0:STAGES-1];
`else
    logic [WIDTH-1:0] sync_pipe [0:STAGES-1];
`endif

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < STAGES; i++) begin
                sync_pipe[i] <= RST_VAL;
            end
        end else begin
            sync_pipe[0] <= d;
            for (int i = 1; i < STAGES; i++) begin
                sync_pipe[i] <= sync_pipe[i-1];
            end
        end
    end

    assign q = sync_pipe[STAGES-1];

endmodule
