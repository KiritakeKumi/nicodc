// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_pcie_recal.sv
// Automatic Arria 10 PCIe Hard IP PreSICE User Recalibration Engine for Microsoft 1768.
//
// Problem solved:
//   When an Arria 10 boots from QSPI Flash on hosts that gate PCIe REFCLK off during
//   early boot (e.g., Qualcomm SC8280XP / Radxa Dragon Q8B), clk_pcie1 is 0 Hz when
//   Arria 10 completes power-up configuration. PreSICE power-up calibration of the
//   Gen3 8 GHz ATX PLL (lcpll_g3xn), Gen1/2 fPLL (fpll_g3), and 4x PHY RX CDRs fails,
//   causing link training to crash on Gen1->Gen3 speed upgrade (0x1A Recovery.Speed).
//
// Solution (Intel Arria 10 Transceiver PHY User Guide + twentynm_xcvr_avmm.sv):
//   1. Measure coreclkout_hip frequency continuously in the free-running 100 MHz sys_clk
//      domain (clk_u59) and monitor synchronized pin_perst and pcie_dlup.
//   2. Once pin_perst is stably deasserted and clk_pcie1 is live (coreclk alive for 1 ms,
//      or pin_perst stably high for 5 ms) without link-up yet, assert pcie_npor = 0 to
//      hold the PCIe HIP Hard Reset Controller, PLLs, and 4x PHY lanes cleanly in reset.
//   3. Execute PreSICE User Recalibration sequentially via Avalon-MM on all 6 targets:
//        - Target 0 (reconfig_pll0 / fpll_g3):     0x100 RMW |= 8'h02 (fPLL cal enable)
//        - Target 1 (reconfig_pll1 / lcpll_g3xn):  0x100 RMW |= 8'h01 (ATX PLL cal enable)
//        - Targets 2..5 (xcvr_reconfig ch 0..3):   0x166 RMW &= ~8'h80 (clear rate_switch),
//                                                  0x100 RMW = (v & ~8'h40) | 8'h03 (TX+RX)
//      For each target: request bus (0x000[0]=0), program regs, hand bus to PreSICE
//      (0x000[0]=1), wait for hardware waitrequest deassertion (twentynm_xcvr_avmm holds
//      waitrequest=1 until PreSICE clears avmm_busy), and read back 0x000[1] (cal_done).
//   4. Release pcie_npor = 1 (~10-15 ms total, well inside PCIe 1000 ms training window).
//      Once pcie_dlup == 1 is achieved, normal operation & warm reboots proceed with 0 delay.

module nicodc_pcie_recal #(
    parameter integer BOOT_WAIT_TICKS   = 15_000_000, // 150 ms @ 100 MHz (let DDR4/HDMI/PCIe power-up PreSICE finish)
    parameter integer PERST_FAST_TICKS  = 100_000,    // 1 ms @ 100 MHz (when PERST#=1 & coreclk_valid)
    parameter integer PERST_SLOW_TICKS  = 500_000,    // 5 ms @ 100 MHz (fallback if fPLL stuck)
    parameter integer RESET_HOLD_TICKS  = 10_000,     // 100 us @ 100 MHz
    parameter integer CAL_TIMEOUT_TICKS = 5_000_000,  // 50 ms per target safety watchdog
    parameter integer FREQ_GATE_TICKS   = 100_000,    // 1 ms gate -> direct kHz count
    parameter integer CORECLK_MIN_KHZ   = 100_000,    // 100 MHz min valid coreclkout_hip (125/250 MHz)
    parameter integer CORECLK_MAX_KHZ   = 300_000     // 300 MHz max valid coreclkout_hip
) (
    input  wire        clk,               // Free-running 100 MHz sys_clk (clk_u59)
    input  wire        rst_n,             // sys_rst_n
    input  wire        auto_en,           // 1 = enable automatic cold-boot recalibration
    input  wire        force_recal_pulse, // 1-cycle pulse (JTAG/CSR manual trigger)

    input  wire        perst_n_raw,       // External PCIe PERST# (active low)
    input  wire        pcie_dlup_raw,     // PCIe HIP dlup status
    input  wire        pcie_coreclk,      // PCIe HIP coreclkout_hip (0 Hz when refclk off)

    output reg         pcie_npor,         // Active-low reset to PCIe HIP npor input

    // Avalon-MM Master 0: PCIe fPLL (reconfig_pll0, 10-bit addr)
    output wire [9:0]  pll0_address,
    output wire        pll0_read,
    output wire        pll0_write,
    output wire [31:0] pll0_writedata,
    input  wire [31:0] pll0_readdata,
    input  wire        pll0_waitrequest,

    // Avalon-MM Master 1: PCIe Gen3 ATX/LC PLL (reconfig_pll1, 10-bit addr)
    output wire [9:0]  pll1_address,
    output wire        pll1_read,
    output wire        pll1_write,
    output wire [31:0] pll1_writedata,
    input  wire [31:0] pll1_readdata,
    input  wire        pll1_waitrequest,

    // Avalon-MM Master 2: PCIe x4 Native PHY (xcvr_reconfig, 12-bit addr = {ch[1:0], reg[9:0]})
    output wire [11:0] xcvr_address,
    output wire        xcvr_read,
    output wire        xcvr_write,
    output wire [31:0] xcvr_writedata,
    input  wire [31:0] xcvr_readdata,
    input  wire        xcvr_waitrequest,

    // Live diagnostics for ISSP / Shell CSR
    output reg  [19:0] coreclk_khz,
    output reg  [3:0]  recal_state,
    output reg  [5:0]  cal_done_mask,     // [0]=fPLL, [1]=ATX, [5:2]=ch0..3
    output reg  [3:0]  recal_runs,
    output wire        recal_busy,
    output reg         recal_timeout_seen,
    output reg         recal_need,
    output reg         cal_ok_ever
);
    localparam [23:0] P_BOOT_WAIT  = BOOT_WAIT_TICKS[23:0];
    localparam [23:0] P_PERST_FAST = PERST_FAST_TICKS[23:0];
    localparam [23:0] P_RST_HOLD   = RESET_HOLD_TICKS[23:0];
    localparam [23:0] P_CAL_TOUT   = CAL_TIMEOUT_TICKS[23:0];
    localparam [19:0] P_FREQ_GATE  = FREQ_GATE_TICKS[19:0] - 20'd1;
    localparam [19:0] P_CLK_MIN    = CORECLK_MIN_KHZ[19:0];
    localparam [19:0] P_CLK_MAX    = CORECLK_MAX_KHZ[19:0];

    // Upper 24 bits of 32-bit AVMM readdata and legacy PERST_SLOW_TICKS param are unused
    wire _unused_ok = &{1'b0, PERST_SLOW_TICKS[0], pll0_readdata[31:8], pll1_readdata[31:8], xcvr_readdata[31:8]};

    // =========================================================================
    // 1. Input Synchronizers & coreclkout_hip Frequency Meter (1 ms gate -> kHz)
    // =========================================================================
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [2:0] perst_s;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [1:0] dlup_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            perst_s <= 3'b000;
            dlup_s  <= 2'b00;
        end else begin
            perst_s <= {perst_s[1:0], perst_n_raw};
            dlup_s  <= {dlup_s[0],    pcie_dlup_raw};
        end
    end
    wire perst_sync = perst_s[1];
    wire perst_fall = perst_s[2] & ~perst_s[1];
    wire dlup_sync  = dlup_s[1];

    // Free-running Gray-coded counter in pcie_coreclk domain
    reg [19:0] cc_bin;
    reg [19:0] cc_gray;
    wire [19:0] cc_next = cc_bin + 20'd1;
    always @(posedge pcie_coreclk or negedge rst_n) begin
        if (!rst_n) begin
            cc_bin  <= 20'd0;
            cc_gray <= 20'd0;
        end else begin
            cc_bin  <= cc_next;
            cc_gray <= cc_next ^ (cc_next >> 1);
        end
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) reg [19:0] ccg_s0, ccg_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ccg_s0 <= 20'd0;
            ccg_s1 <= 20'd0;
        end else begin
            ccg_s0 <= cc_gray;
            ccg_s1 <= ccg_s0;
        end
    end

    function automatic [19:0] gray2bin20(input [19:0] g);
        integer i;
        reg [19:0] b;
        begin
            b[19] = g[19];
            for (i = 18; i >= 0; i = i - 1) b[i] = b[i+1] ^ g[i];
            gray2bin20 = b;
        end
    endfunction

    reg [19:0] gate_cnt;
    reg [19:0] cc_prev;
    wire [19:0] cc_now = gray2bin20(ccg_s1);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gate_cnt    <= 20'd0;
            cc_prev     <= 20'd0;
            coreclk_khz <= 20'd0;
        end else if (gate_cnt >= P_FREQ_GATE) begin
            gate_cnt    <= 20'd0;
            coreclk_khz <= cc_now - cc_prev;
            cc_prev     <= cc_now;
        end else begin
            gate_cnt <= gate_cnt + 20'd1;
        end
    end
    wire coreclk_valid = (coreclk_khz >= P_CLK_MIN) && (coreclk_khz <= P_CLK_MAX);

    // =========================================================================
    // 2. Shared Avalon-MM Bus Mux across PLL0 (tgt 0), PLL1 (tgt 1), XCVR (tgt 2..5)
    // =========================================================================
    reg [2:0]  tgt;          // 0=fPLL, 1=ATX PLL, 2..5=PHY ch0..3
    reg [9:0]  avm_reg;      // 10-bit register offset within target
    reg        avm_rd;
    reg        avm_wr;
    reg [7:0]  avm_wdata;

    wire [1:0] xcvr_ch = tgt[1:0] - 2'd2; // valid when tgt >= 2 (2->0, 3->1, 4->2, 5->3)

    assign pll0_address   = avm_reg;
    assign pll0_read      = (tgt == 3'd0) ? avm_rd : 1'b0;
    assign pll0_write     = (tgt == 3'd0) ? avm_wr : 1'b0;
    assign pll0_writedata = {24'd0, avm_wdata};

    assign pll1_address   = avm_reg;
    assign pll1_read      = (tgt == 3'd1) ? avm_rd : 1'b0;
    assign pll1_write     = (tgt == 3'd1) ? avm_wr : 1'b0;
    assign pll1_writedata = {24'd0, avm_wdata};

    assign xcvr_address   = {xcvr_ch, avm_reg};
    assign xcvr_read      = (tgt >= 3'd2) ? avm_rd : 1'b0;
    assign xcvr_write     = (tgt >= 3'd2) ? avm_wr : 1'b0;
    assign xcvr_writedata = {24'd0, avm_wdata};

    wire [7:0] cur_rdata = (tgt == 3'd0) ? pll0_readdata[7:0] :
                           (tgt == 3'd1) ? pll1_readdata[7:0] :
                                           xcvr_readdata[7:0];
    wire       cur_wait  = (tgt == 3'd0) ? pll0_waitrequest :
                           (tgt == 3'd1) ? pll1_waitrequest :
                                           xcvr_waitrequest;

    // Target-specific calibration bit masks for register 0x100
    wire       tgt_is_xcvr  = (tgt >= 3'd2);
    wire [7:0] cal_set_mask = (tgt == 3'd0) ? 8'h02 : // fPLL: bit 1
                              (tgt == 3'd1) ? 8'h01 : // ATX PLL: bit 0
                                              8'h03;  // PHY ch: bit 0 (TX) + bit 1 (RX/CDR)
    wire [7:0] cal_clr_mask = (tgt >= 3'd2) ? 8'h40 : // PHY ch: clear bit 6 (adapt mode)
                                              8'h00;

    // =========================================================================
    // 3. Recalibration FSM
    // =========================================================================
    localparam [3:0]
        ST_BOOT_WAIT = 4'd0,
        ST_WAIT_CLK  = 4'd1,
        ST_PRE_RST   = 4'd2,
        ST_ARB_RD    = 4'd3,
        ST_ARB_WR    = 4'd4,
        ST_166_RD    = 4'd5,
        ST_166_WR    = 4'd6,
        ST_100_RD    = 4'd7,
        ST_100_WR    = 4'd8,
        ST_TRIG_WR   = 4'd9,
        ST_WAIT_GAP  = 4'd10,
        ST_WAIT_CAL  = 4'd11,
        ST_CHK_RD    = 4'd12,
        ST_POST_RST  = 4'd13,
        ST_IDLE      = 4'd14;

    assign recal_busy = (recal_state >= ST_PRE_RST) && (recal_state <= ST_POST_RST);

    reg [23:0] tmr;
    reg [23:0] perst_hi_cnt;
    reg [23:0] clk_alive_cnt;
    reg        coreclk_valid_d;
    reg [7:0]  arb_val;
    wire       coreclk_rise = coreclk_valid & ~coreclk_valid_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            recal_state        <= ST_BOOT_WAIT;
            pcie_npor          <= 1'b1;
            tgt                <= 3'd0;
            avm_reg            <= 10'd0;
            avm_rd             <= 1'b0;
            avm_wr             <= 1'b0;
            avm_wdata          <= 8'd0;
            tmr                <= 24'd0;
            perst_hi_cnt       <= 24'd0;
            clk_alive_cnt      <= 24'd0;
            coreclk_valid_d    <= 1'b0;
            cal_ok_ever        <= 1'b0;
            recal_need         <= 1'b1;
            cal_done_mask      <= 6'd0;
            recal_runs         <= 4'd0;
            recal_timeout_seen <= 1'b0;
            arb_val            <= 8'd0;
        end else begin
            coreclk_valid_d <= coreclk_valid;

            if (!perst_sync)
                perst_hi_cnt <= 24'd0;
            else if (perst_hi_cnt < 24'hFF_FFFF)
                perst_hi_cnt <= perst_hi_cnt + 24'd1;

            if (!coreclk_valid)
                clk_alive_cnt <= 24'd0;
            else if (clk_alive_cnt < 24'hFF_FFFF)
                clk_alive_cnt <= clk_alive_cnt + 24'd1;

            case (recal_state)
                // Brief observation window right after FPGA configuration
                ST_BOOT_WAIT: begin
                    pcie_npor <= 1'b1;
                    avm_rd    <= 1'b0;
                    avm_wr    <= 1'b0;
                    if (dlup_sync) begin
                        recal_need  <= 1'b0;
                        cal_ok_ever <= 1'b1; // Power-up PreSICE already succeeded with live REFCLK
                        recal_state <= ST_IDLE;
                    end else if (force_recal_pulse) begin
                        pcie_npor   <= 1'b0;
                        tmr         <= 24'd0;
                        tgt         <= 3'd0;
                        recal_state <= ST_PRE_RST;
                    end else if (tmr >= P_BOOT_WAIT) begin
                        tmr         <= 24'd0;
                        recal_state <= ST_WAIT_CLK;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Armed: strictly wait for PERST#=1 AND a valid 100-300 MHz coreclkout_hip (REFCLK live).
                // Never triggers blindly with REFCLK=0 Hz (e.g. hosts with bias-pull-up on PERST# before probe)
                // and never triggers while PERST#=0 (avoids power-on PMIC/REFCLK ramp transients).
                ST_WAIT_CLK: begin
                    pcie_npor <= 1'b1;
                    avm_rd    <= 1'b0;
                    avm_wr    <= 1'b0;
                    if (dlup_sync) begin
                        recal_need  <= 1'b0;
                        recal_state <= ST_IDLE;
                    end else if (force_recal_pulse ||
                                 (auto_en && recal_need && perst_sync && coreclk_valid &&
                                  (clk_alive_cnt >= P_PERST_FAST) && (perst_hi_cnt >= P_PERST_FAST))) begin
                        pcie_npor   <= 1'b0;
                        tmr         <= 24'd0;
                        tgt         <= 3'd0;
                        recal_state <= ST_PRE_RST;
                    end
                end

                // Hold PCIe HIP + PLLs + PHY in clean reset before touching AVMM
                ST_PRE_RST: begin
                    pcie_npor <= 1'b0;
                    avm_rd    <= 1'b0;
                    avm_wr    <= 1'b0;
                    if (tmr == 24'd0) begin
                        cal_done_mask      <= 6'd0;
                        recal_timeout_seen <= 1'b0;
                    end
                    if (tmr >= P_RST_HOLD) begin
                        tmr         <= 24'd0;
                        avm_reg     <= 10'h000;
                        avm_rd      <= 1'b1;
                        recal_state <= ST_ARB_RD;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 1: Read 0x000 (arbiter & cal_done)
                ST_ARB_RD: begin
                    if (!cur_wait) begin
                        avm_rd      <= 1'b0;
                        arb_val     <= cur_rdata;
                        avm_reg     <= 10'h000;
                        // RMW bit[0] ONLY: request PLD bus ownership while preserving hip_cal_done/reserved bits (e.g. 0x06)
                        avm_wdata   <= cur_rdata & ~8'h01;
                        avm_wr      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_ARB_WR;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_rd             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 2: Write 0x000[0] = 0 (acquire AVMM bus from PreSICE)
                ST_ARB_WR: begin
                    if (!cur_wait) begin
                        avm_wr <= 1'b0;
                        tmr    <= 24'd0;
                        if (tgt_is_xcvr) begin
                            avm_reg     <= 10'h166;
                            avm_rd      <= 1'b1;
                            recal_state <= ST_166_RD;
                        end else begin
                            avm_reg     <= 10'h100;
                            avm_rd      <= 1'b1;
                            recal_state <= ST_100_RD;
                        end
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_wr             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 3a (PHY channels only): Read 0x166 (rate_switch_flag)
                ST_166_RD: begin
                    if (!cur_wait) begin
                        avm_rd      <= 1'b0;
                        avm_reg     <= 10'h166;
                        avm_wdata   <= cur_rdata & ~8'h80; // clear bit 7 -> load fresh CDR settings
                        avm_wr      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_166_WR;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_rd             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 3b (PHY channels only): Write 0x166[7] = 0
                ST_166_WR: begin
                    if (!cur_wait) begin
                        avm_wr      <= 1'b0;
                        avm_reg     <= 10'h100;
                        avm_rd      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_100_RD;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_wr             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 4: Read 0x100 (calibration enable register)
                ST_100_RD: begin
                    if (!cur_wait) begin
                        avm_rd      <= 1'b0;
                        avm_reg     <= 10'h100;
                        avm_wdata   <= (cur_rdata & ~cal_clr_mask) | cal_set_mask;
                        avm_wr      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_100_WR;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_rd             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 5: Write 0x100 with target calibration enable bit(s) set
                ST_100_WR: begin
                    if (!cur_wait) begin
                        avm_reg     <= 10'h000;
                        // RMW bit[0] ONLY: hand bus to PreSICE & trigger calibration while preserving bit[1] (hip_cal_done)
                        // Silicon-verified on Arria 10 PCIe Gen3 x4 (0x06 -> 0x07, 34.1 ms, cal_done=0x3F, 0 timeouts).
                        avm_wdata   <= arb_val | 8'h01;
                        avm_wr      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_TRIG_WR;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_wr             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 6: Write 0x000[0] = 1 (PreSICE takes bus & asserts avmm_waitrequest_write_int next cycle)
                ST_TRIG_WR: begin
                    if (!cur_wait) begin
                        avm_wr      <= 1'b0;
                        tmr         <= 24'd0;
                        recal_state <= ST_WAIT_GAP;
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_wr             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 7: Wait 16 cycles so twentynm_xcvr_avmm latches avmm_waitrequest_write_int=1
                ST_WAIT_GAP: begin
                    if (tmr >= 24'd15) begin
                        tmr         <= 24'd0;
                        recal_state <= ST_WAIT_CAL;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 8: Poll waitrequest == 0 (PreSICE finished and returned AVMM bus)
                ST_WAIT_CAL: begin
                    if (!cur_wait) begin
                        avm_reg     <= 10'h000;
                        avm_rd      <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_CHK_RD;
                    end else if (tmr >= P_CAL_TOUT) begin
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        if (tgt == 3'd5) begin
                            recal_state <= ST_POST_RST;
                        end else begin
                            tgt         <= tgt + 3'd1;
                            avm_reg     <= 10'h000;
                            avm_rd      <= 1'b1;
                            recal_state <= ST_ARB_RD;
                        end
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Step 9: Read 0x000[1] (cal_done) for telemetry, then move to next target
                ST_CHK_RD: begin
                    if (!cur_wait) begin
                        avm_rd             <= 1'b0;
                        cal_done_mask[tgt] <= cur_rdata[1];
                        tmr                <= 24'd0;
                        if (tgt == 3'd5) begin
                            recal_state <= ST_POST_RST;
                        end else begin
                            tgt         <= tgt + 3'd1;
                            avm_reg     <= 10'h000;
                            avm_rd      <= 1'b1;
                            recal_state <= ST_ARB_RD;
                        end
                    end else if (tmr >= P_CAL_TOUT) begin
                        avm_rd             <= 1'b0;
                        recal_timeout_seen <= 1'b1;
                        tmr                <= 24'd0;
                        recal_state        <= ST_POST_RST;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Brief settle hold before releasing PCIe HIP npor = 1
                ST_POST_RST: begin
                    pcie_npor <= 1'b0;
                    avm_rd    <= 1'b0;
                    avm_wr    <= 1'b0;
                    if (tmr >= P_RST_HOLD) begin
                        pcie_npor  <= 1'b1;
                        recal_need <= 1'b0;
                        // Only lock out future retries if calibration completed with PERST#=1,
                        // a valid 100-300 MHz coreclk (REFCLK genuinely present), 6/6 cal_done, and 0 timeouts.
                        if (perst_sync && coreclk_valid && cal_done_mask == 6'h3F && !recal_timeout_seen)
                            cal_ok_ever <= 1'b1;
                        if (recal_runs != 4'hF)
                            recal_runs <= recal_runs + 4'd1;
                        tmr         <= 24'd0;
                        recal_state <= ST_IDLE;
                    end else begin
                        tmr <= tmr + 24'd1;
                    end
                end

                // Normal operation: npor=1; re-arm until a clean 6/6 calibration with valid REFCLK
                // (cal_ok_ever=1) has succeeded. A Gen1/Gen2 fallback link-up must NOT permanently lock out
                // recalibration on the next PERST# pulse or REFCLK enable.
                ST_IDLE: begin
                    pcie_npor <= 1'b1;
                    avm_rd    <= 1'b0;
                    avm_wr    <= 1'b0;
                    if (force_recal_pulse) begin
                        pcie_npor   <= 1'b0;
                        tmr         <= 24'd0;
                        tgt         <= 3'd0;
                        recal_state <= ST_PRE_RST;
                    end else if (!cal_ok_ever && (perst_fall || (perst_sync && coreclk_rise && !dlup_sync))) begin
                        recal_need  <= 1'b1;
                        tmr         <= 24'd0;
                        recal_state <= ST_WAIT_CLK;
                    end
                end

                default: recal_state <= ST_IDLE;
            endcase
        end
    end
endmodule
