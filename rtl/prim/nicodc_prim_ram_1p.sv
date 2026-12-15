// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_ram_1p.sv
// Vendor-neutral / ICS55 55nm ASIC / FPGA single-port synchronous RAM primitive.
//
// Target macros:
//   - NICODC_TARGET_ICS55 : ICS55 55nm compiled 1P SRAM macro wrapper (MBIST/EMA pins preserved,
//                           no initial block in synthesis; behavioral model under `ifndef SYNTHESIS).
//   - NICODC_TARGET_FPGA  : FPGA M20K/MLAB inference via `(* ramstyle = FPGA_RAMSTYLE *)`.
//   - Default (SIM)       : Behavioral single-port RAM. Define `NICODC_SIM_RAND_SRAM` to initialize
//                           memory with deterministic non-zero pattern (0xA5A5... ^ addr) to catch
//                           uninitialized reads; otherwise zero-initializes only when INIT_ZERO=1.

module nicodc_prim_ram_1p #(
    parameter int    DEPTH         = 128,
    parameter int    DATA_W        = 36,
    parameter bit    INIT_ZERO     = 1'b0,
    parameter string FPGA_RAMSTYLE = "M20K",
    parameter bit    HAS_WBE       = 1'b0,
    parameter int    WBE_W         = (DATA_W + 7) / 8
) (
    input  logic                        clk,
    input  logic                        ce,
    input  logic                        we,
    input  logic [$clog2(DEPTH)-1:0]    addr,
    input  logic [DATA_W-1:0]           wdata,
    output logic [DATA_W-1:0]           rdata,
    input  logic [WBE_W-1:0]            wbe          = {WBE_W{1'b1}},
    input  logic                        dft_mbist_en = 1'b0,
    input  logic [2:0]                  dft_ema      = 3'd0
);

`ifndef SYNTHESIS
    function automatic logic [DATA_W-1:0] rand_init_word(input int idx);
        logic [DATA_W-1:0] pat;
        logic [DATA_W-1:0] res;
        logic [7:0]        a5;
        logic              unused_idx;
        a5         = 8'hA5;
        unused_idx = ^idx;
        for (int b = 0; b < DATA_W; b++) begin
            pat[b] = a5[b & 7];
        end
        res = pat ^ DATA_W'(idx) ^ {{(DATA_W-1){1'b0}}, unused_idx & 1'b0};
        return (res == '0) ? pat : res;
    endfunction
`endif

`ifdef NICODC_TARGET_ICS55
    // =========================================================================
    // ICS55 55nm ASIC 1P SRAM Macro Wrapper
    // =========================================================================
`ifdef SYNTHESIS
    (* keep = "true" *) logic       mbist_en_keep;
    (* keep = "true" *) logic [2:0] ema_keep;
    assign mbist_en_keep = dft_mbist_en;
    assign ema_keep      = dft_ema;

    // Compiled ICS55 55nm 1P SRAM macro placeholder (replaced by foundry SRAM netlist at P&R)
    generate
        if (HAS_WBE) begin : g_ics55_1p_wbe
            ics55_sram_1p_wbe_macro #(
                .DEPTH  (DEPTH),
                .DATA_W (DATA_W),
                .WBE_W  (WBE_W)
            ) u_ics55_sram_1p_wbe (
                .CLK      (clk),
                .CEN      (~ce),
                .WEN      (~we),
                .WBE      (wbe),
                .A        (addr),
                .D        (wdata),
                .Q        (rdata),
                .MBIST_EN (mbist_en_keep),
                .EMA      (ema_keep)
            );
        end else begin : g_ics55_1p_plain
            wire unused_wbe = &{1'b0, wbe};
            ics55_sram_1p_macro #(
                .DEPTH  (DEPTH),
                .DATA_W (DATA_W)
            ) u_ics55_sram_1p (
                .CLK      (clk),
                .CEN      (~ce),
                .WEN      (~we),
                .A        (addr),
                .D        (wdata),
                .Q        (rdata),
                .MBIST_EN (mbist_en_keep),
                .EMA      (ema_keep)
            );
        end
    endgenerate
`else
    logic [DATA_W-1:0] mem [0:DEPTH-1];
    logic              unused_pins;
    assign unused_pins = &{1'b0, INIT_ZERO, dft_mbist_en, dft_ema, (FPGA_RAMSTYLE.len() != 0),
                           (HAS_WBE ? 1'b0 : (&{1'b0, wbe}))};

`ifdef NICODC_SIM_RAND_SRAM
    initial begin
        for (int i = 0; i < DEPTH; i++) begin
            mem[i] = rand_init_word(i);
        end
    end
`else
    if (INIT_ZERO) begin : g_ics55_sim_init_zero
        initial begin
            for (int i = 0; i < DEPTH; i++) begin
                mem[i] = '0;
            end
        end
    end
`endif

    logic [DATA_W-1:0] bit_wmask_ics55;
    always_comb begin
        for (int bi = 0; bi < DATA_W; bi = bi + 1) begin
            bit_wmask_ics55[bi] = HAS_WBE ? wbe[bi / 8] : 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (HAS_WBE)
                    mem[addr] <= (mem[addr] & ~bit_wmask_ics55) | (wdata & bit_wmask_ics55);
                else
                    mem[addr] <= wdata;
            end else begin
                rdata <= mem[addr];
            end
        end
    end
`endif

`elsif NICODC_TARGET_FPGA
    // =========================================================================
    // FPGA Backend (Arria 10 M20K / MLAB Inference)
    // =========================================================================
    (* ramstyle = FPGA_RAMSTYLE *) logic [DATA_W-1:0] mem [0:DEPTH-1];

`ifndef SYNTHESIS
    logic unused_pins;
    assign unused_pins = &{1'b0, INIT_ZERO, dft_mbist_en, dft_ema, (FPGA_RAMSTYLE.len() != 0),
                           (HAS_WBE ? 1'b0 : (&{1'b0, wbe}))};
`ifdef NICODC_SIM_RAND_SRAM
    initial begin
        for (int i = 0; i < DEPTH; i++) begin
            mem[i] = rand_init_word(i);
        end
    end
`else
    if (INIT_ZERO) begin : g_fpga_sim_init_zero
        initial begin
            for (int i = 0; i < DEPTH; i++) begin
                mem[i] = '0;
            end
        end
    end
`endif
`endif

    logic [DATA_W-1:0] bit_wmask_fpga;
    always_comb begin
        for (int bi = 0; bi < DATA_W; bi = bi + 1) begin
            bit_wmask_fpga[bi] = HAS_WBE ? wbe[bi / 8] : 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (HAS_WBE)
                    mem[addr] <= (mem[addr] & ~bit_wmask_fpga) | (wdata & bit_wmask_fpga);
                else
                    mem[addr] <= wdata;
            end else begin
                rdata <= mem[addr];
            end
        end
    end

`else
    // =========================================================================
    // Default Simulation Backend
    // =========================================================================
    logic [DATA_W-1:0] mem [0:DEPTH-1];

`ifndef SYNTHESIS
    logic unused_pins;
    assign unused_pins = &{1'b0, INIT_ZERO, dft_mbist_en, dft_ema, (FPGA_RAMSTYLE.len() != 0),
                           (HAS_WBE ? 1'b0 : (&{1'b0, wbe}))};
`ifdef NICODC_SIM_RAND_SRAM
    initial begin
        for (int i = 0; i < DEPTH; i++) begin
            mem[i] = rand_init_word(i);
        end
    end
`else
    if (INIT_ZERO) begin : g_sim_init_zero
        initial begin
            for (int i = 0; i < DEPTH; i++) begin
                mem[i] = '0;
            end
        end
    end
`endif
`endif

    logic [DATA_W-1:0] bit_wmask_sim;
    always_comb begin
        for (int bi = 0; bi < DATA_W; bi = bi + 1) begin
            bit_wmask_sim[bi] = HAS_WBE ? wbe[bi / 8] : 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (HAS_WBE)
                    mem[addr] <= (mem[addr] & ~bit_wmask_sim) | (wdata & bit_wmask_sim);
                else
                    mem[addr] <= wdata;
            end else begin
                rdata <= mem[addr];
            end
        end
    end

`endif

endmodule
