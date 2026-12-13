// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_qsfp_hdmi_init.sv
// Automatic bring-up sequencer + shared I2C Bus 1 controller for Microsoft 1768
// (Catapult v3 Longs Peak) + Plugcat QSFP-HDMI-OUT-NB7NQ621M.
//
// Sequence (when auto_en = 1):
//   1. After reset, program onboard U17 DS250DF810 retimer (7'h22) into raw/CDR-bypass mode:
//        0xFC = 0x0F (select TX channels 0..3)
//        0xFF = 0x01 (enable channel SMBus access)
//        0x00 = 0x04 (reset channel registers)
//        0x1E = 0x09 (PFD_SEL_DATA_MUX = 0b000 -> raw data bypass)
//   2. Debounce HPD (~modprsl). When HPD is stably asserted, program Plugcat NB7NQ621M (7'h5E):
//        0x0A = 0x0C, 0x0B = 0x0F, 0x0C = 0x00, 0x0D = 0x30, 0x0E = 0x03,
//        0x0F = 0x30, 0x10 = 0x03, 0x11 = 0x0F, 0x12 = 0xAA
//      (Strict DVI 1.0 mode: does NOT write HDMI 2.0 SCDC 0x54.)
//   3. Yield I2C Bus 1 cleanly to the host/ISSP port for DDC/EDID reads (7'h50) or diagnostics.
//      If HPD drops, nb7_ready clears and re-runs NB7NQ621M init upon next hot-plug.

module nicodc_qsfp_hdmi_init #(
    parameter integer CLK_DIV       = 250,         // 100 kHz @ 100 MHz
    parameter integer WDOG_MAX      = 100_000_000, // 1 s @ 100 MHz
    parameter integer DEBOUNCE_TICKS = 5_000_000,  // 50 ms @ 100 MHz
    parameter integer RETRY_TICKS    = 10_000_000  // 100 ms @ 100 MHz
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        auto_en,       // 1 = run auto DS250 + NB7 init; 0 = manual host I2C only
    input  wire        reinit_pulse,  // 1-cycle pulse to re-run DS250 + NB7 init
    input  wire        modprsl_n,     // raw QSFP ModPrsL pin (0 = HDMI cable connected)
    // Host / ISSP shared I2C port (active whenever sequencer is idle/ready or auto_en == 0)
    input  wire        host_start,
    input  wire [1:0]  host_op,
    input  wire [6:0]  host_addr,
    input  wire [7:0]  host_reg,
    input  wire [2:0]  host_nrd,
    input  wire [1:0]  host_nwr,
    input  wire [15:0] host_wdata,
    output wire        host_busy,
    output wire        host_timeout,
    output wire [3:0]  host_acks,
    output wire [31:0] host_rdata,
    output wire [15:0] host_done_cnt,
    // Status outputs
    output reg         hpd_debounced,
    output reg         ds250_ready,
    output reg         nb7_ready,
    output reg  [3:0]  init_state,
    output reg  [7:0]  init_err_cnt,
    // Physical open-drain I2C Bus 1
    output wire        scl_oe,
    output wire        sda_oe,
    input  wire        scl_in,
    input  wire        sda_in
);
    localparam [6:0] ADDR_DS250 = 7'h22;
    localparam [6:0] ADDR_NB7   = 7'h5E;

    localparam [3:0]
        ST_DS250_ISSUE = 4'd0,
        ST_DS250_WAIT  = 4'd1,
        ST_DS250_RETRY = 4'd2,
        ST_WAIT_HPD    = 4'd3,
        ST_NB7_ISSUE   = 4'd4,
        ST_NB7_WAIT    = 4'd5,
        ST_NB7_RETRY   = 4'd6,
        ST_READY       = 4'd7;

    // ---- Synchronize and debounce HPD = ~modprsl_n ----
    wire modprsl_sync;
    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b1)
    ) u_sync_modprsl (
        .clk   (clk),
        .rst_n (rst_n),
        .d     (modprsl_n),
        .q     (modprsl_sync)
    );

    reg [25:0] db_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hpd_debounced <= 1'b0;
            db_cnt        <= 26'd0;
        end else begin
            if (~modprsl_sync == hpd_debounced) begin
                db_cnt <= 26'd0;
            end else if (db_cnt >= DEBOUNCE_TICKS) begin
                hpd_debounced <= ~modprsl_sync;
                db_cnt        <= 26'd0;
            end else begin
                db_cnt <= db_cnt + 26'd1;
            end
        end
    end

    // ---- Register tables ----
    function automatic [15:0] ds250_table(input [2:0] idx);
        case (idx)
            3'd0: ds250_table = {8'hFC, 8'h0F}; // Select TX channels 0..3
            3'd1: ds250_table = {8'hFF, 8'h01}; // Enable channel SMBus access
            3'd2: ds250_table = {8'h00, 8'h04}; // Reset channel registers
            3'd3: ds250_table = {8'h1E, 8'h09}; // PFD_SEL_DATA_MUX = 0b000 (CDR bypass)
            default: ds250_table = 16'h0000;
        endcase
    endfunction

    function automatic [15:0] nb7_table(input [3:0] idx);
        case (idx)
            4'd0: nb7_table = {8'h0A, 8'b0000_1100}; // Functional Controls 0
            4'd1: nb7_table = {8'h0B, 8'b0000_1111}; // Functional Controls 1
            4'd2: nb7_table = {8'h0C, 8'b0000_0000}; // Termination Controls
            4'd3: nb7_table = {8'h0D, 8'b0011_0000}; // CLK Controls 0
            4'd4: nb7_table = {8'h0E, 8'b0000_0011}; // CLK Controls 1
            4'd5: nb7_table = {8'h0F, 8'b0011_0000}; // Data Controls 0
            4'd6: nb7_table = {8'h10, 8'b0000_0011}; // Data Controls 1
            4'd7: nb7_table = {8'h11, 8'b0000_1111}; // Channel Enable
            4'd8: nb7_table = {8'h12, 8'b1010_1010}; // Signal Detect Threshold
            default: nb7_table = 16'h0000;
        endcase
    endfunction

    // ---- Sequencer I2C request signals ----
    reg        seq_start;
    reg [6:0]  seq_addr;
    reg [7:0]  seq_reg;
    reg [7:0]  seq_wdata;
    reg [3:0]  idx;
    reg [25:0] retry_cnt;

    wire seq_owns_bus = auto_en && ((init_state == ST_DS250_ISSUE) ||
                                    (init_state == ST_DS250_WAIT)  ||
                                    (init_state == ST_NB7_ISSUE)   ||
                                    (init_state == ST_NB7_WAIT));

    wire        m_start = seq_owns_bus ? seq_start       : host_start;
    wire [1:0]  m_op    = seq_owns_bus ? 2'd1            : host_op;
    wire [6:0]  m_addr  = seq_owns_bus ? seq_addr        : host_addr;
    wire [7:0]  m_reg   = seq_owns_bus ? seq_reg         : host_reg;
    wire [2:0]  m_nrd   = seq_owns_bus ? 3'd1            : host_nrd;
    wire [1:0]  m_nwr   = seq_owns_bus ? 2'd1            : host_nwr;
    wire [15:0] m_wdata = seq_owns_bus ? {8'd0, seq_wdata} : host_wdata;

    wire        m_busy, m_done, m_timeout;
    wire [3:0]  m_acks;
    wire [31:0] m_rdata;
    wire [15:0] m_done_cnt;

    nicodc_i2c_master #(
        .CLK_DIV  (CLK_DIV),
        .WDOG_MAX (WDOG_MAX)
    ) u_i2c (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (m_start),
        .op       (m_op),
        .addr     (m_addr),
        .reg_addr (m_reg),
        .nrd      (m_nrd),
        .nwr      (m_nwr),
        .wdata    (m_wdata),
        .busy     (m_busy),
        .done     (m_done),
        .timeout  (m_timeout),
        .acks     (m_acks),
        .rdata    (m_rdata),
        .done_cnt (m_done_cnt),
        .scl_oe        (scl_oe),
        .sda_oe        (sda_oe),
        .scl_in        (scl_in),
        .sda_in        (sda_in),
        .seg_en        (1'b0),
        .seg_ptr       (8'd0),
        .recover_pulse (1'b0)
    );

    assign host_busy     = m_busy | seq_owns_bus;
    assign host_timeout  = m_timeout;
    assign host_acks     = m_acks;
    assign host_rdata    = m_rdata;
    assign host_done_cnt = m_done_cnt;

    wire [15:0] ds_entry  = ds250_table(idx[2:0]);
    wire [15:0] nb7_entry = nb7_table(idx);
    wire        wr_ok     = (!m_timeout) && (m_acks[2:0] == 3'b111);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init_state   <= ST_DS250_ISSUE;
            ds250_ready  <= 1'b0;
            nb7_ready    <= 1'b0;
            init_err_cnt <= 8'd0;
            seq_start    <= 1'b0;
            seq_addr     <= ADDR_DS250;
            seq_reg      <= 8'd0;
            seq_wdata    <= 8'd0;
            idx          <= 4'd0;
            retry_cnt    <= 26'd0;
        end else begin
            seq_start <= 1'b0;

            if (reinit_pulse) begin
                init_state  <= ST_DS250_ISSUE;
                ds250_ready <= 1'b0;
                nb7_ready   <= 1'b0;
                idx         <= 4'd0;
                retry_cnt   <= 26'd0;
            end else if (!auto_en) begin
                // Manual mode: do not interfere with host I2C
                retry_cnt <= 26'd0;
            end else begin
                case (init_state)
                    ST_DS250_ISSUE: begin
                        if (!m_busy) begin
                            seq_addr   <= ADDR_DS250;
                            seq_reg    <= ds_entry[15:8];
                            seq_wdata  <= ds_entry[7:0];
                            seq_start  <= 1'b1;
                            init_state <= ST_DS250_WAIT;
                        end
                    end
                    ST_DS250_WAIT: begin
                        if (m_done) begin
                            if (!wr_ok) begin
                                init_err_cnt <= init_err_cnt + 8'd1;
                                retry_cnt    <= 26'd0;
                                init_state   <= ST_DS250_RETRY;
                            end else if (idx == 4'd3) begin
                                ds250_ready <= 1'b1;
                                idx         <= 4'd0;
                                init_state  <= ST_WAIT_HPD;
                            end else begin
                                idx        <= idx + 4'd1;
                                init_state <= ST_DS250_ISSUE;
                            end
                        end
                    end
                    ST_DS250_RETRY: begin
                        if (retry_cnt >= RETRY_TICKS) begin
                            idx        <= 4'd0;
                            init_state <= ST_DS250_ISSUE;
                        end else begin
                            retry_cnt <= retry_cnt + 26'd1;
                        end
                    end
                    ST_WAIT_HPD: begin
                        nb7_ready <= 1'b0;
                        if (hpd_debounced && !m_busy) begin
                            idx        <= 4'd0;
                            init_state <= ST_NB7_ISSUE;
                        end
                    end
                    ST_NB7_ISSUE: begin
                        if (!hpd_debounced) begin
                            nb7_ready  <= 1'b0;
                            init_state <= ST_WAIT_HPD;
                        end else if (!m_busy) begin
                            seq_addr   <= ADDR_NB7;
                            seq_reg    <= nb7_entry[15:8];
                            seq_wdata  <= nb7_entry[7:0];
                            seq_start  <= 1'b1;
                            init_state <= ST_NB7_WAIT;
                        end
                    end
                    ST_NB7_WAIT: begin
                        if (m_done) begin
                            if (!wr_ok) begin
                                init_err_cnt <= init_err_cnt + 8'd1;
                                retry_cnt    <= 26'd0;
                                init_state   <= ST_NB7_RETRY;
                            end else if (idx == 4'd8) begin
                                nb7_ready  <= 1'b1;
                                init_state <= ST_READY;
                            end else begin
                                idx        <= idx + 4'd1;
                                init_state <= ST_NB7_ISSUE;
                            end
                        end
                    end
                    ST_NB7_RETRY: begin
                        if (!hpd_debounced) begin
                            init_state <= ST_WAIT_HPD;
                        end else if (retry_cnt >= RETRY_TICKS) begin
                            idx        <= 4'd0;
                            init_state <= ST_NB7_ISSUE;
                        end else begin
                            retry_cnt <= retry_cnt + 26'd1;
                        end
                    end
                    ST_READY: begin
                        if (!hpd_debounced) begin
                            nb7_ready  <= 1'b0;
                            init_state <= ST_WAIT_HPD;
                        end
                    end
                    default: init_state <= ST_DS250_ISSUE;
                endcase
            end
        end
    end
endmodule
