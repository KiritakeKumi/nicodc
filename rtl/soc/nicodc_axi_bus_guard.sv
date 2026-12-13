// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_axi_bus_guard.sv
// AXI4 Master safety & QoS guard sitting between nicodc_core read/write masters and a
// partner SoC's shared AXI4 interconnect (e.g., ICS55 MPW shared SDRAM / PSRAM bus).
//
// Features:
//   1. Programmable burst-length cap (parameter MAX_BURST_LEN & runtime cfg_max_burst_len,
//      default 15 => 16 beats = 128 B on 64-bit bus):
//      - Automatically splits long AXI4 INCR read/write bursts into compliant sub-bursts
//        (<= cap+1 beats) so display scanout never starves partner CPU cache fills.
//      - Masks intermediate RLAST on reads and generates sub-burst WLAST / consolidates
//        sticky BRESP on writes transparently to nicodc_core.
//   2. Configurable urgent_boost / ARQOS mapping:
//      - Drives m_rd_arqos = 4'hF when upstream ARQOS is urgent (arqos[3]==1), disp_urgent==1,
//        or urgent_boost==1; otherwise 4'h8 for normal display scanout traffic.
//   3. Hardware AXI transaction watchdog (wdog_en, wdog_timeout_shift):
//      - Monitors ARREADY/RVALID stalls on reads and AWREADY/WREADY/BVALID stalls on writes.
//      - If the partner SoC bus hangs for 2^wdog_timeout_shift cycles without progress:
//          * Pulses wdog_err_pulse (and wdog_rd_timeout / wdog_wr_timeout).
//          * Synthesizes SLVERR (2'b10) completion beats (with proper RLAST on final beat)
//            for reads, or drains remaining upstream W beats and returns SLVERR on B for writes.
//          * Harmlessly drains any late/zombie R or B beats once aborted, preventing lockup.

module nicodc_axi_bus_guard #(
    parameter int unsigned ADDR_W        = 48,
    parameter int unsigned DATA_W        = 64,
    parameter int unsigned ID_W          = 2,
    parameter int unsigned MAX_BURST_LEN = 15,
    parameter bit          HAS_WRITE_CH  = 1'b1
) (
    input  logic                  clk,
    input  logic                  rst_n,

    // ---- Runtime Control & Watchdog Telemetry ----
    input  logic [7:0]            cfg_max_burst_len  = MAX_BURST_LEN[7:0],
    input  logic                  urgent_boost       = 1'b0,
    input  logic                  disp_urgent        = 1'b0,
    input  logic                  wdog_en            = 1'b1,
    input  logic [4:0]            wdog_timeout_shift = 5'd15,

    output logic                  wdog_err_pulse,
    output logic                  wdog_rd_timeout,
    output logic                  wdog_wr_timeout,

    // ---- Upstream 64-bit AXI4 Read Slave (from nicodc_core) ----
    input  logic                  s_rd_arvalid,
    output logic                  s_rd_arready,
    input  logic [ID_W-1:0]       s_rd_arid,
    input  logic [ADDR_W-1:0]     s_rd_araddr,
    input  logic [7:0]            s_rd_arlen,
    input  logic [2:0]            s_rd_arsize,
    input  logic [1:0]            s_rd_arburst,
    input  logic [3:0]            s_rd_arqos,

    output logic                  s_rd_rvalid,
    input  logic                  s_rd_rready,
    output logic [ID_W-1:0]       s_rd_rid,
    output logic [DATA_W-1:0]     s_rd_rdata,
    output logic                  s_rd_rlast,
    output logic [1:0]            s_rd_rresp,

    // ---- Downstream 64-bit AXI4 Read Master (to Partner SoC Interconnect) ----
    output logic                  m_rd_arvalid,
    input  logic                  m_rd_arready,
    output logic [ID_W-1:0]       m_rd_arid,
    output logic [ADDR_W-1:0]     m_rd_araddr,
    output logic [7:0]            m_rd_arlen,
    output logic [2:0]            m_rd_arsize,
    output logic [1:0]            m_rd_arburst,
    output logic [3:0]            m_rd_arqos,

    input  logic                  m_rd_rvalid,
    output logic                  m_rd_rready,
    input  logic [ID_W-1:0]       m_rd_rid,
    input  logic [DATA_W-1:0]     m_rd_rdata,
    input  logic                  m_rd_rlast,
    input  logic [1:0]            m_rd_rresp,

    // ---- Upstream 64-bit AXI4 Write Slave (from nicodc_core) ----
    input  logic                  s_wr_awvalid,
    output logic                  s_wr_awready,
    input  logic [ADDR_W-1:0]     s_wr_awaddr,
    input  logic [7:0]            s_wr_awlen,
    input  logic [2:0]            s_wr_awsize,
    input  logic [1:0]            s_wr_awburst,

    input  logic                  s_wr_wvalid,
    output logic                  s_wr_wready,
    input  logic [DATA_W-1:0]     s_wr_wdata,
    input  logic [(DATA_W/8)-1:0] s_wr_wstrb,
    input  logic                  s_wr_wlast,

    output logic                  s_wr_bvalid,
    input  logic                  s_wr_bready,
    output logic [1:0]            s_wr_bresp,

    // ---- Downstream 64-bit AXI4 Write Master (to Partner SoC Interconnect) ----
    output logic                  m_wr_awvalid,
    input  logic                  m_wr_awready,
    output logic [ADDR_W-1:0]     m_wr_awaddr,
    output logic [7:0]            m_wr_awlen,
    output logic [2:0]            m_wr_awsize,
    output logic [1:0]            m_wr_awburst,

    output logic                  m_wr_wvalid,
    input  logic                  m_wr_wready,
    output logic [DATA_W-1:0]     m_wr_wdata,
    output logic [(DATA_W/8)-1:0] m_wr_wstrb,
    output logic                  m_wr_wlast,

    input  logic                  m_wr_bvalid,
    output logic                  m_wr_bready,
    input  logic [1:0]            m_wr_bresp
);

    localparam logic [1:0] AXI_BURST_INCR = 2'b01;
    localparam logic [1:0] AXI_RESP_OKAY  = 2'b00;
    localparam logic [1:0] AXI_RESP_SLVERR = 2'b10;

    // Watchdog cycle threshold: triggers after exactly 2^wdog_timeout_shift stalled cycles
    wire [31:0] wdog_limit = (32'd1 << wdog_timeout_shift) - 32'd1;

    // Effective cap in beats (1..256)
    wire [8:0] cap_beats = {1'b0, cfg_max_burst_len} + 9'd1;

    // Absorb downstream RID (we track single in-flight read burst and restore rd_id)
    logic unused_rd_meta;
    assign unused_rd_meta = &{1'b0, m_rd_rid, s_rd_arqos[2:0]};

    // =========================================================================
    // 1. AXI4 Read Channel Guard (Burst Splitting + QoS Mapping + Watchdog)
    // =========================================================================
    typedef enum logic [1:0] {
        RD_IDLE      = 2'd0,
        RD_AR        = 2'd1,
        RD_DATA      = 2'd2,
        RD_SYNTH_ERR = 2'd3
    } rd_state_t;

    rd_state_t        rd_st;
    logic [ID_W-1:0]  rd_id;
    logic [ADDR_W-1:0] rd_addr;
    logic [2:0]       rd_size;
    logic [1:0]       rd_burst;
    logic             rd_orig_urgent;
    logic [3:0]       rd_qos;
    logic [8:0]       rd_rem_beats;   // Remaining beats in original upstream burst (1..256)
    logic [8:0]       rd_sub_beats;   // Total beats in current downstream sub-burst (1..256)
    logic [8:0]       rd_sub_rem;     // Remaining beats in current downstream sub-burst
    logic [7:0]       rd_sub_len;     // AXI ARLEN (rd_sub_beats - 1)
    logic [31:0]      rd_wdog_cnt;

    wire [8:0] rd_in_total = {1'b0, s_rd_arlen} + 9'd1;
    wire [8:0] rd_first_sub = (rd_in_total > cap_beats) ? cap_beats : rd_in_total;
    wire [8:0] rd_next_rem  = rd_rem_beats - 9'd1;
    wire [8:0] rd_next_sub  = (rd_next_rem > cap_beats) ? cap_beats : rd_next_rem;
    wire [ADDR_W-1:0] rd_addr_inc = ({{(ADDR_W-9){1'b0}}, rd_sub_beats} << rd_size);

    always_comb begin
        s_rd_arready = (rd_st == RD_IDLE);

        m_rd_arvalid = (rd_st == RD_AR);
        m_rd_arid    = rd_id;
        m_rd_araddr  = rd_addr;
        m_rd_arlen   = rd_sub_len;
        m_rd_arsize  = rd_size;
        m_rd_arburst = rd_burst;
        m_rd_arqos   = rd_qos;

        s_rd_rvalid  = 1'b0;
        s_rd_rid     = rd_id;
        s_rd_rdata   = {DATA_W{1'b0}};
        s_rd_rlast   = 1'b0;
        s_rd_rresp   = AXI_RESP_OKAY;
        m_rd_rready  = 1'b1; // Harmlessly drain any late/zombie R beats when not in RD_DATA

        case (rd_st)
            RD_DATA: begin
                s_rd_rvalid = m_rd_rvalid;
                m_rd_rready = s_rd_rready;
                s_rd_rid    = rd_id;
                s_rd_rdata  = m_rd_rdata;
                s_rd_rresp  = m_rd_rresp;
                s_rd_rlast  = (rd_rem_beats == 9'd1);
            end

            RD_SYNTH_ERR: begin
                s_rd_rvalid = 1'b1;
                s_rd_rid    = rd_id;
                s_rd_rdata  = {DATA_W{1'b0}};
                s_rd_rresp  = AXI_RESP_SLVERR;
                s_rd_rlast  = (rd_rem_beats == 9'd1);
                m_rd_rready = 1'b1;
            end

            default: begin
                // IDLE / AR defaults above
            end
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_st           <= RD_IDLE;
            rd_id           <= {ID_W{1'b0}};
            rd_addr         <= {ADDR_W{1'b0}};
            rd_size         <= 3'd3;
            rd_burst        <= AXI_BURST_INCR;
            rd_orig_urgent  <= 1'b0;
            rd_qos          <= 4'h8;
            rd_rem_beats    <= 9'd0;
            rd_sub_beats    <= 9'd0;
            rd_sub_rem      <= 9'd0;
            rd_sub_len      <= 8'd0;
            rd_wdog_cnt     <= 32'd0;
            wdog_rd_timeout <= 1'b0;
        end else begin
            wdog_rd_timeout <= 1'b0;

            case (rd_st)
                RD_IDLE: begin
                    rd_wdog_cnt <= 32'd0;
                    if (s_rd_arvalid) begin
                        rd_id          <= s_rd_arid;
                        rd_addr        <= s_rd_araddr;
                        rd_size        <= s_rd_arsize;
                        rd_burst       <= s_rd_arburst;
                        rd_orig_urgent <= s_rd_arqos[3];
                        rd_qos         <= (urgent_boost || disp_urgent || s_rd_arqos[3]) ? 4'hF : 4'h8;
                        rd_rem_beats   <= rd_in_total;
                        rd_sub_beats   <= rd_first_sub;
                        rd_sub_len     <= rd_first_sub[7:0] - 8'd1;
                        rd_st          <= RD_AR;
                    end
                end

                RD_AR: begin
                    if (m_rd_arready) begin
                        rd_sub_rem  <= rd_sub_beats;
                        rd_wdog_cnt <= 32'd0;
                        rd_st       <= RD_DATA;
                    end else if (wdog_en && (rd_wdog_cnt >= wdog_limit)) begin
                        wdog_rd_timeout <= 1'b1;
                        rd_wdog_cnt     <= 32'd0;
                        rd_st           <= RD_SYNTH_ERR;
                    end else begin
                        rd_wdog_cnt <= wdog_en ? (rd_wdog_cnt + 32'd1) : 32'd0;
                    end
                end

                RD_DATA: begin
                    if (m_rd_rvalid && s_rd_rready) begin
                        rd_wdog_cnt  <= 32'd0;
                        rd_rem_beats <= rd_next_rem;
                        rd_sub_rem   <= rd_sub_rem - 9'd1;

                        if (rd_rem_beats == 9'd1) begin
                            rd_st <= RD_IDLE;
                        end else if ((rd_sub_rem == 9'd1) || m_rd_rlast) begin
                            if (rd_burst == AXI_BURST_INCR) begin
                                rd_addr <= rd_addr + rd_addr_inc;
                            end
                            rd_sub_beats <= rd_next_sub;
                            rd_sub_len   <= rd_next_sub[7:0] - 8'd1;
                            rd_qos       <= (urgent_boost || disp_urgent || rd_orig_urgent) ? 4'hF : 4'h8;
                            rd_st        <= RD_AR;
                        end
                    end else if (!m_rd_rvalid) begin
                        if (wdog_en && (rd_wdog_cnt >= wdog_limit)) begin
                            wdog_rd_timeout <= 1'b1;
                            rd_wdog_cnt     <= 32'd0;
                            rd_st           <= RD_SYNTH_ERR;
                        end else begin
                            rd_wdog_cnt <= wdog_en ? (rd_wdog_cnt + 32'd1) : 32'd0;
                        end
                    end else begin
                        // Downstream has valid data; upstream is backpressuring
                        rd_wdog_cnt <= 32'd0;
                    end
                end

                RD_SYNTH_ERR: begin
                    if (s_rd_rready) begin
                        if (rd_rem_beats <= 9'd1) begin
                            rd_rem_beats <= 9'd0;
                            rd_st        <= RD_IDLE;
                        end else begin
                            rd_rem_beats <= rd_rem_beats - 9'd1;
                        end
                    end
                end

                default: begin
                    rd_st <= RD_IDLE;
                end
            endcase
        end
    end

    // =========================================================================
    // 2. AXI4 Write Channel Guard (Optional via HAS_WRITE_CH)
    // =========================================================================
    generate
        if (HAS_WRITE_CH) begin : gen_wr_guard
            typedef enum logic [2:0] {
                WR_IDLE    = 3'd0,
                WR_AW      = 3'd1,
                WR_W       = 3'd2,
                WR_B       = 3'd3,
                WR_DRAIN_W = 3'd4,
                WR_RESP    = 3'd5
            } wr_state_t;

            wr_state_t        wr_st;
            logic [ADDR_W-1:0] wr_addr;
            logic [2:0]       wr_size;
            logic [1:0]       wr_burst;
            logic [8:0]       wr_rem_beats;
            logic [8:0]       wr_sub_beats;
            logic [8:0]       wr_sub_rem;
            logic [7:0]       wr_sub_len;
            logic [1:0]       wr_err_resp;
            logic [31:0]      wr_wdog_cnt;

            wire [8:0] wr_in_total  = {1'b0, s_wr_awlen} + 9'd1;
            wire [8:0] wr_first_sub = (wr_in_total > cap_beats) ? cap_beats : wr_in_total;
            wire [8:0] wr_next_sub  = (wr_rem_beats > cap_beats) ? cap_beats : wr_rem_beats;
            wire [ADDR_W-1:0] wr_addr_inc = ({{(ADDR_W-9){1'b0}}, wr_sub_beats} << wr_size);

            always_comb begin
                s_wr_awready = (wr_st == WR_IDLE);
                s_wr_wready  = 1'b0;
                s_wr_bvalid  = (wr_st == WR_RESP);
                s_wr_bresp   = wr_err_resp;

                m_wr_awvalid = (wr_st == WR_AW);
                m_wr_awaddr  = wr_addr;
                m_wr_awlen   = wr_sub_len;
                m_wr_awsize  = wr_size;
                m_wr_awburst = wr_burst;

                m_wr_wvalid  = 1'b0;
                m_wr_wdata   = s_wr_wdata;
                m_wr_wstrb   = s_wr_wstrb;
                m_wr_wlast   = 1'b0;
                m_wr_bready  = 1'b1; // Drain any late/zombie B responses cleanly

                case (wr_st)
                    WR_W: begin
                        m_wr_wvalid = s_wr_wvalid;
                        s_wr_wready = m_wr_wready;
                        m_wr_wlast  = (wr_sub_rem == 9'd1);
                    end

                    WR_DRAIN_W: begin
                        s_wr_wready = 1'b1;
                    end

                    default: begin
                        // Safe defaults above
                    end
                endcase
            end

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    wr_st           <= WR_IDLE;
                    wr_addr         <= {ADDR_W{1'b0}};
                    wr_size         <= 3'd3;
                    wr_burst        <= AXI_BURST_INCR;
                    wr_rem_beats    <= 9'd0;
                    wr_sub_beats    <= 9'd0;
                    wr_sub_rem      <= 9'd0;
                    wr_sub_len      <= 8'd0;
                    wr_err_resp     <= AXI_RESP_OKAY;
                    wr_wdog_cnt     <= 32'd0;
                    wdog_wr_timeout <= 1'b0;
                end else begin
                    wdog_wr_timeout <= 1'b0;

                    case (wr_st)
                        WR_IDLE: begin
                            wr_wdog_cnt <= 32'd0;
                            if (s_wr_awvalid) begin
                                wr_addr      <= s_wr_awaddr;
                                wr_size      <= s_wr_awsize;
                                wr_burst     <= s_wr_awburst;
                                wr_rem_beats <= wr_in_total;
                                wr_sub_beats <= wr_first_sub;
                                wr_sub_len   <= wr_first_sub[7:0] - 8'd1;
                                wr_err_resp  <= AXI_RESP_OKAY;
                                wr_st        <= WR_AW;
                            end
                        end

                        WR_AW: begin
                            if (m_wr_awready) begin
                                wr_sub_rem  <= wr_sub_beats;
                                wr_wdog_cnt <= 32'd0;
                                wr_st       <= WR_W;
                            end else if (wdog_en && (wr_wdog_cnt >= wdog_limit)) begin
                                wdog_wr_timeout <= 1'b1;
                                wr_wdog_cnt     <= 32'd0;
                                wr_err_resp     <= AXI_RESP_SLVERR;
                                wr_st           <= WR_DRAIN_W;
                            end else begin
                                wr_wdog_cnt <= wdog_en ? (wr_wdog_cnt + 32'd1) : 32'd0;
                            end
                        end

                        WR_W: begin
                            if (s_wr_wvalid && m_wr_wready) begin
                                wr_wdog_cnt  <= 32'd0;
                                wr_rem_beats <= wr_rem_beats - 9'd1;
                                wr_sub_rem   <= wr_sub_rem - 9'd1;
                                if (wr_sub_rem == 9'd1) begin
                                    wr_st <= WR_B;
                                end
                            end else if (s_wr_wvalid && !m_wr_wready) begin
                                if (wdog_en && (wr_wdog_cnt >= wdog_limit)) begin
                                    wdog_wr_timeout <= 1'b1;
                                    wr_wdog_cnt     <= 32'd0;
                                    wr_err_resp     <= AXI_RESP_SLVERR;
                                    wr_st           <= WR_DRAIN_W;
                                end else begin
                                    wr_wdog_cnt <= wdog_en ? (wr_wdog_cnt + 32'd1) : 32'd0;
                                end
                            end else begin
                                wr_wdog_cnt <= 32'd0;
                            end
                        end

                        WR_B: begin
                            if (m_wr_bvalid) begin
                                wr_wdog_cnt <= 32'd0;
                                if (wr_err_resp == AXI_RESP_OKAY) begin
                                    wr_err_resp <= m_wr_bresp;
                                end
                                if (wr_rem_beats == 9'd0) begin
                                    wr_st <= WR_RESP;
                                end else begin
                                    if (wr_burst == AXI_BURST_INCR) begin
                                        wr_addr <= wr_addr + wr_addr_inc;
                                    end
                                    wr_sub_beats <= wr_next_sub;
                                    wr_sub_len   <= wr_next_sub[7:0] - 8'd1;
                                    wr_st        <= WR_AW;
                                end
                            end else if (wdog_en && (wr_wdog_cnt >= wdog_limit)) begin
                                wdog_wr_timeout <= 1'b1;
                                wr_wdog_cnt     <= 32'd0;
                                wr_err_resp     <= AXI_RESP_SLVERR;
                                if (wr_rem_beats == 9'd0) begin
                                    wr_st <= WR_RESP;
                                end else begin
                                    wr_st <= WR_DRAIN_W;
                                end
                            end else begin
                                wr_wdog_cnt <= wdog_en ? (wr_wdog_cnt + 32'd1) : 32'd0;
                            end
                        end

                        WR_DRAIN_W: begin
                            if (wr_rem_beats == 9'd0) begin
                                wr_st <= WR_RESP;
                            end else if (s_wr_wvalid) begin
                                if ((wr_rem_beats <= 9'd1) || s_wr_wlast) begin
                                    wr_rem_beats <= 9'd0;
                                    wr_st        <= WR_RESP;
                                end else begin
                                    wr_rem_beats <= wr_rem_beats - 9'd1;
                                end
                            end
                        end

                        WR_RESP: begin
                            if (s_wr_bready) begin
                                wr_st <= WR_IDLE;
                            end
                        end

                        default: begin
                            wr_st <= WR_IDLE;
                        end
                    endcase
                end
            end
        end else begin : gen_no_wr_guard
            logic unused_wr_in;
            assign unused_wr_in = &{
                1'b0,
                s_wr_awvalid, s_wr_awaddr, s_wr_awlen, s_wr_awsize, s_wr_awburst,
                s_wr_wvalid, s_wr_wdata, s_wr_wstrb, s_wr_wlast, s_wr_bready,
                m_wr_awready, m_wr_wready, m_wr_bvalid, m_wr_bresp
            };

            assign s_wr_awready    = 1'b0;
            assign s_wr_wready     = 1'b0;
            assign s_wr_bvalid     = 1'b0;
            assign s_wr_bresp      = AXI_RESP_OKAY;

            assign m_wr_awvalid    = 1'b0;
            assign m_wr_awaddr     = {ADDR_W{1'b0}};
            assign m_wr_awlen      = 8'd0;
            assign m_wr_awsize     = 3'd3;
            assign m_wr_awburst    = AXI_BURST_INCR;

            assign m_wr_wvalid     = 1'b0;
            assign m_wr_wdata      = {DATA_W{1'b0}};
            assign m_wr_wstrb      = {(DATA_W/8){1'b0}};
            assign m_wr_wlast      = 1'b0;
            assign m_wr_bready     = 1'b0;

            assign wdog_wr_timeout = 1'b0;
        end
    endgenerate

    assign wdog_err_pulse = wdog_rd_timeout || wdog_wr_timeout;

endmodule
