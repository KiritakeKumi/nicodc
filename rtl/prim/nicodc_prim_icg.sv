// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_icg.sv
// Glitch-free Integrated Clock Gating (ICG) cell primitive.
//
// - Latches (en | test_en) while clk_in is low so clk_out never glitches when en changes
//   during clk_in high phase.
// - test_en == 1 forces the gate open for DFT scan shift/capture.
// - Under NICODC_TARGET_ICS55 + SYNTHESIS: instantiates the 9T ICS55 ICG standard cell wrapper.

module nicodc_prim_icg (
    input  logic clk_in,
    input  logic en,
    input  logic test_en = 1'b0,
    output logic clk_out
);

`ifdef NICODC_TARGET_ICS55
`ifdef SYNTHESIS
    // ICS55 9T SVT Integrated Clock Gating standard cell (negative-level latch + AND)
    (* dont_touch = "true" *)
    ics55_9tsvt_icg_x4 u_icg_cell (
        .CK  (clk_in),
        .E   (en),
        .SE  (test_en),
        .ECK (clk_out)
    );
`else
    logic en_latched;

    always_latch begin
        if (!clk_in) begin
            en_latched = en || test_en;
        end
    end

    assign clk_out = clk_in & en_latched;
`endif

`elsif NICODC_TARGET_FPGA
    (* keep = "true" *) logic en_latched;

    always_latch begin
        if (!clk_in) begin
            en_latched = en || test_en;
        end
    end

    assign clk_out = clk_in & en_latched;

`else
    logic en_latched;

    always_latch begin
        if (!clk_in) begin
            en_latched = en || test_en;
        end
    end

    assign clk_out = clk_in & en_latched;

`endif

endmodule
