// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_dft_ctrl.sv
// ICS55 55nm ASIC Top-Level DFT Control & March-C- MBIST Scheduler.
//
// Responsibilities:
//   - Aggregates top-level DFT pins (dft_scan_mode, dft_scan_en, dft_mbist_start)
//   - Distributes scan/ICG test-enable controls and SRAM EMA margin settings
//   - Runs a clean 6-element March-C- MBIST scheduler driving mbist_en across all
//     SRAM wrappers (or cleanly delegates to an external ATE MBIST engine when
//     ext_mbist_bypass == 1'b1)
//   - Reports mbist_done, mbist_pass, and scan_active to CHIP_SYS.DFT_STATUS

module nicodc_dft_ctrl #(
    parameter int unsigned NUM_SRAM_BANKS   = 8,
    parameter int unsigned MBIST_ADDR_DEPTH = 32,  // Steps per March-C element
    parameter int unsigned MBIST_ADDR_W     = (MBIST_ADDR_DEPTH <= 256) ? 8 : $clog2(MBIST_ADDR_DEPTH)
) (
    input  logic                       clk,
    input  logic                       rst_n,

    // ---- Top-Level Chip DFT Pins ----
    input  logic                       dft_scan_mode,
    input  logic                       dft_scan_en,
    input  logic                       dft_mbist_start,
    input  logic [2:0]                 dft_ema_cfg      = 3'd0,

    // ---- SRAM Wrapper / External ATE MBIST Hooks ----
    input  logic [NUM_SRAM_BANKS-1:0]  sram_mbist_fail_i = '0,
    input  logic                       ext_mbist_bypass  = 1'b0,
    input  logic                       ext_mbist_done_i  = 1'b0,
    input  logic                       ext_mbist_pass_i  = 1'b0,

    // ---- Distributed DFT & MBIST Controls ----
    output logic                       dft_scan_mode_o,
    output logic                       dft_scan_en_o,
    output logic                       dft_icg_test_en_o,
    output logic                       mbist_en_o,
    output logic [NUM_SRAM_BANKS-1:0]  mbist_bank_en_o,
    output logic [2:0]                 dft_ema_o,
    output logic [2:0]                 mbist_phase_o,
    output logic [MBIST_ADDR_W-1:0]    mbist_addr_o,
    output logic [1:0]                 mbist_pattern_o,

    // ---- Telemetry to CHIP_SYS.DFT_STATUS ----
    output logic                       mbist_done_o,
    output logic                       mbist_pass_o,
    output logic                       scan_active_o
);

    // =========================================================================
    // 1. Scan & ICG Test-Enable Distribution (combinational for zero-clock scan)
    // =========================================================================
    assign dft_scan_mode_o   = dft_scan_mode;
    assign dft_scan_en_o     = dft_scan_en;
    assign dft_icg_test_en_o = dft_scan_mode | dft_scan_en;
    assign dft_ema_o         = dft_ema_cfg;
    assign scan_active_o     = dft_scan_mode;

    // =========================================================================
    // 2. Synchronize Asynchronous MBIST Start Pin
    // =========================================================================
    logic mbist_start_sync;
    logic mbist_start_d;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_mbist_start (
        .clk   (clk),
        .rst_n (rst_n),
        .d     (dft_mbist_start),
        .q     (mbist_start_sync)
    );

    wire mbist_start_rise = mbist_start_sync & (~mbist_start_d);

    // =========================================================================
    // 3. March-C- MBIST Controller Scheduler FSM
    //    Elements:
    //      M0: up(w0)
    //      M1: up(r0, w1)
    //      M2: up(r1, w0)
    //      M3: dn(r0, w1)
    //      M4: dn(r1, w0)
    //      M5: dn(r0)
    // =========================================================================
    typedef enum logic [2:0] {
        MBIST_IDLE     = 3'd0,
        MBIST_M0_W0_UP = 3'd1,
        MBIST_M1_R0W1  = 3'd2,
        MBIST_M2_R1W0  = 3'd3,
        MBIST_M3_R0W1  = 3'd4,
        MBIST_M4_R1W0  = 3'd5,
        MBIST_M5_R0_DN = 3'd6,
        MBIST_DONE     = 3'd7
    } mbist_state_t;

    localparam logic [MBIST_ADDR_W-1:0] MAX_ADDR = MBIST_ADDR_W'(MBIST_ADDR_DEPTH - 1);
    localparam logic [MBIST_ADDR_W-1:0] ADDR_ZERO = {MBIST_ADDR_W{1'b0}};
    localparam logic [MBIST_ADDR_W-1:0] ADDR_ONE  = {{(MBIST_ADDR_W-1){1'b0}}, 1'b1};

    mbist_state_t           mbist_st;
    logic [MBIST_ADDR_W-1:0] addr_q;
    logic                   fail_latched_q;
    logic                   int_done_q;
    logic                   int_pass_q;

    wire any_bank_fail = |sram_mbist_fail_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mbist_start_d  <= 1'b0;
            mbist_st       <= MBIST_IDLE;
            addr_q         <= ADDR_ZERO;
            fail_latched_q <= 1'b0;
            int_done_q     <= 1'b0;
            int_pass_q     <= 1'b0;
        end else begin
            mbist_start_d <= mbist_start_sync;

            if (dft_scan_mode || ext_mbist_bypass) begin
                mbist_st       <= MBIST_IDLE;
                addr_q         <= ADDR_ZERO;
                fail_latched_q <= 1'b0;
                int_done_q     <= 1'b0;
                int_pass_q     <= 1'b0;
            end else begin
                case (mbist_st)
                    MBIST_IDLE: begin
                        if (mbist_start_rise) begin
                            mbist_st       <= MBIST_M0_W0_UP;
                            addr_q         <= ADDR_ZERO;
                            fail_latched_q <= 1'b0;
                            int_done_q     <= 1'b0;
                            int_pass_q     <= 1'b0;
                        end
                    end

                    MBIST_M0_W0_UP: begin
                        if (addr_q == MAX_ADDR) begin
                            addr_q   <= ADDR_ZERO;
                            mbist_st <= MBIST_M1_R0W1;
                        end else begin
                            addr_q <= addr_q + ADDR_ONE;
                        end
                    end

                    MBIST_M1_R0W1: begin
                        if (any_bank_fail) fail_latched_q <= 1'b1;
                        if (addr_q == MAX_ADDR) begin
                            addr_q   <= ADDR_ZERO;
                            mbist_st <= MBIST_M2_R1W0;
                        end else begin
                            addr_q <= addr_q + ADDR_ONE;
                        end
                    end

                    MBIST_M2_R1W0: begin
                        if (any_bank_fail) fail_latched_q <= 1'b1;
                        if (addr_q == MAX_ADDR) begin
                            addr_q   <= MAX_ADDR;
                            mbist_st <= MBIST_M3_R0W1;
                        end else begin
                            addr_q <= addr_q + ADDR_ONE;
                        end
                    end

                    MBIST_M3_R0W1: begin
                        if (any_bank_fail) fail_latched_q <= 1'b1;
                        if (addr_q == ADDR_ZERO) begin
                            addr_q   <= MAX_ADDR;
                            mbist_st <= MBIST_M4_R1W0;
                        end else begin
                            addr_q <= addr_q - ADDR_ONE;
                        end
                    end

                    MBIST_M4_R1W0: begin
                        if (any_bank_fail) fail_latched_q <= 1'b1;
                        if (addr_q == ADDR_ZERO) begin
                            addr_q   <= MAX_ADDR;
                            mbist_st <= MBIST_M5_R0_DN;
                        end else begin
                            addr_q <= addr_q - ADDR_ONE;
                        end
                    end

                    MBIST_M5_R0_DN: begin
                        automatic logic next_fail = fail_latched_q | any_bank_fail;
                        fail_latched_q <= next_fail;
                        if (addr_q == ADDR_ZERO) begin
                            int_done_q <= 1'b1;
                            int_pass_q <= ~next_fail;
                            mbist_st   <= MBIST_DONE;
                        end else begin
                            addr_q <= addr_q - ADDR_ONE;
                        end
                    end

                    MBIST_DONE: begin
                        // Hold done/pass status until a new rising edge restarts MBIST
                        if (mbist_start_rise) begin
                            mbist_st       <= MBIST_M0_W0_UP;
                            addr_q         <= ADDR_ZERO;
                            fail_latched_q <= 1'b0;
                            int_done_q     <= 1'b0;
                            int_pass_q     <= 1'b0;
                        end
                    end

                    default: begin
                        mbist_st <= MBIST_IDLE;
                    end
                endcase
            end
        end
    end

    wire int_mbist_active = (mbist_st != MBIST_IDLE) && (mbist_st != MBIST_DONE);

    assign mbist_en_o      = ext_mbist_bypass ? dft_mbist_start : int_mbist_active;
    assign mbist_bank_en_o = {NUM_SRAM_BANKS{mbist_en_o}};
    assign mbist_phase_o   = mbist_st;
    assign mbist_addr_o    = addr_q;

    always_comb begin
        case (mbist_st)
            MBIST_M0_W0_UP: mbist_pattern_o = 2'b00; // write 0
            MBIST_M1_R0W1:  mbist_pattern_o = 2'b01; // read 0, write 1
            MBIST_M2_R1W0:  mbist_pattern_o = 2'b10; // read 1, write 0
            MBIST_M3_R0W1:  mbist_pattern_o = 2'b01; // read 0, write 1
            MBIST_M4_R1W0:  mbist_pattern_o = 2'b10; // read 1, write 0
            MBIST_M5_R0_DN: mbist_pattern_o = 2'b11; // final read 0 verify
            default:        mbist_pattern_o = 2'b00;
        endcase
    end

    assign mbist_done_o = ext_mbist_bypass ? ext_mbist_done_i : int_done_q;
    assign mbist_pass_o = ext_mbist_bypass ? ext_mbist_pass_i : int_pass_q;

endmodule
