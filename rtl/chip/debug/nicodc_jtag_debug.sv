// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_jtag_debug.sv
// IEEE 1149.1 JTAG TAP Controller + Async CDC (nicodc_prim_mcp) + 32-bit AXI4-Lite Debug Master.
// Replaces FPGA ISSP on real ICS55 silicon, allowing peek/poke of any chip register
// (CRU, Core, SG_DMA, CHIP_SYS) over 5-pin JTAG across asynchronous tck <-> sys_clk domains.
//
// JTAG Instruction Register (5-bit IR):
//   - 5'h01 : IDCODE     (32-bit RO = 32'h0550_DC01, default after TAP reset)
//   - 5'h02 : DEBUG_ADDR (32-bit RW, [15:0] = AXI4-Lite byte address)
//   - 5'h03 : DEBUG_DATA (32-bit RW, write payload on UPDATE_DR / read result on CAPTURE_DR)
//   - 5'h04 : DEBUG_CTRL (32-bit RW):
//       Write (UPDATE_DR): [0]=START, [1]=WRITE(1=WR,0=RD), [5:2]=WSTRB(0->4'hF), [6]=AUTO_INC
//       Read (CAPTURE_DR): [0]=BUSY, [1]=DONE, [2]=ERR, [4:3]=AXI_RESP, [16]=REQ_READY
//   - 5'h1F : BYPASS     (1-bit IEEE 1149.1 bypass register; also default for unmapped IR)

module nicodc_jtag_debug #(
    parameter logic [31:0] IDCODE_VAL = 32'h0550_DC01
) (
    // ---- IEEE 1149.1 JTAG TAP Interface (tck domain) ----
    input  logic        tck,
    input  logic        trst_n,
    input  logic        tms,
    input  logic        tdi,
    output logic        tdo,
    output logic        tdo_oe,

    // ---- 32-bit AXI4-Lite Debug Master Interface (sys_clk domain) ----
    input  logic        sys_clk,
    input  logic        sys_rst_n,
    output logic        m_dbg_axil_awvalid,
    input  logic        m_dbg_axil_awready,
    output logic [15:0] m_dbg_axil_awaddr,
    output logic        m_dbg_axil_wvalid,
    input  logic        m_dbg_axil_wready,
    output logic [31:0] m_dbg_axil_wdata,
    output logic [3:0]  m_dbg_axil_wstrb,
    input  logic        m_dbg_axil_bvalid,
    output logic        m_dbg_axil_bready,
    input  logic [1:0]  m_dbg_axil_bresp,
    output logic        m_dbg_axil_arvalid,
    input  logic        m_dbg_axil_arready,
    output logic [15:0] m_dbg_axil_araddr,
    input  logic        m_dbg_axil_rvalid,
    output logic        m_dbg_axil_rready,
    input  logic [31:0] m_dbg_axil_rdata,
    input  logic [1:0]  m_dbg_axil_rresp
);

    // =========================================================================
    // 1. JTAG Instructions & 16-State IEEE 1149.1 TAP FSM (tck domain)
    // =========================================================================
    localparam logic [4:0] IR_IDCODE     = 5'b00001; // 5'h01
    localparam logic [4:0] IR_DEBUG_ADDR = 5'b00010; // 5'h02
    localparam logic [4:0] IR_DEBUG_DATA = 5'b00011; // 5'h03
    localparam logic [4:0] IR_DEBUG_CTRL = 5'b00100; // 5'h04
    localparam logic [4:0] IR_BYPASS     = 5'b11111; // 5'h1F

    typedef enum logic [3:0] {
        TAP_TLR        = 4'd0,  // Test-Logic-Reset
        TAP_RTI        = 4'd1,  // Run-Test/Idle
        TAP_SEL_DR     = 4'd2,  // Select-DR-Scan
        TAP_CAP_DR     = 4'd3,  // Capture-DR
        TAP_SHIFT_DR   = 4'd4,  // Shift-DR
        TAP_EXIT1_DR   = 4'd5,  // Exit1-DR
        TAP_PAUSE_DR   = 4'd6,  // Pause-DR
        TAP_EXIT2_DR   = 4'd7,  // Exit2-DR
        TAP_UPDATE_DR  = 4'd8,  // Update-DR
        TAP_SEL_IR     = 4'd9,  // Select-IR-Scan
        TAP_CAP_IR     = 4'd10, // Capture-IR
        TAP_SHIFT_IR   = 4'd11, // Shift-IR
        TAP_EXIT1_IR   = 4'd12, // Exit1-IR
        TAP_PAUSE_IR   = 4'd13, // Pause-IR
        TAP_EXIT2_IR   = 4'd14, // Exit2-IR
        TAP_UPDATE_IR  = 4'd15  // Update-IR
    } tap_state_t;

    tap_state_t tap_st, tap_nxt;

    always_comb begin
        case (tap_st)
            TAP_TLR:       tap_nxt = tms ? TAP_TLR      : TAP_RTI;
            TAP_RTI:       tap_nxt = tms ? TAP_SEL_DR   : TAP_RTI;
            TAP_SEL_DR:    tap_nxt = tms ? TAP_SEL_IR   : TAP_CAP_DR;
            TAP_CAP_DR:    tap_nxt = tms ? TAP_EXIT1_DR : TAP_SHIFT_DR;
            TAP_SHIFT_DR:  tap_nxt = tms ? TAP_EXIT1_DR : TAP_SHIFT_DR;
            TAP_EXIT1_DR:  tap_nxt = tms ? TAP_UPDATE_DR: TAP_PAUSE_DR;
            TAP_PAUSE_DR:  tap_nxt = tms ? TAP_EXIT2_DR : TAP_PAUSE_DR;
            TAP_EXIT2_DR:  tap_nxt = tms ? TAP_UPDATE_DR: TAP_SHIFT_DR;
            TAP_UPDATE_DR: tap_nxt = tms ? TAP_SEL_DR   : TAP_RTI;
            TAP_SEL_IR:    tap_nxt = tms ? TAP_TLR      : TAP_CAP_IR;
            TAP_CAP_IR:    tap_nxt = tms ? TAP_EXIT1_IR : TAP_SHIFT_IR;
            TAP_SHIFT_IR:  tap_nxt = tms ? TAP_EXIT1_IR : TAP_SHIFT_IR;
            TAP_EXIT1_IR:  tap_nxt = tms ? TAP_UPDATE_IR: TAP_PAUSE_IR;
            TAP_PAUSE_IR:  tap_nxt = tms ? TAP_EXIT2_IR : TAP_PAUSE_IR;
            TAP_EXIT2_IR:  tap_nxt = tms ? TAP_UPDATE_IR: TAP_SHIFT_IR;
            TAP_UPDATE_IR: tap_nxt = tms ? TAP_SEL_DR   : TAP_RTI;
            default:       tap_nxt = TAP_TLR;
        endcase
    end

    always_ff @(posedge tck or negedge trst_n) begin
        if (!trst_n) begin
            tap_st <= TAP_TLR;
        end else begin
            tap_st <= tap_nxt;
        end
    end

    // =========================================================================
    // 2. IR & DR Shift / Holding Registers (tck domain)
    // =========================================================================
    logic [4:0]  ir_reg;
    logic [4:0]  ir_shift;
    logic [31:0] dr_shift;
    logic        bypass_shift;

    // Debug Master Shadow Registers in tck domain
    logic [15:0] dbg_addr_tck;
    logic [31:0] dbg_wdata_tck;
    logic [31:0] dbg_rdata_tck;
    logic        dbg_busy_tck;
    logic        dbg_done_tck;
    logic        dbg_err_tck;
    logic [1:0]  dbg_resp_tck;

    // Pending MCP request latch (if req_mcp_ready was momentarily low on UPDATE_DR)
    logic        cmd_pending_tck;
    logic [52:0] cmd_payload_q;

    // CDC MCP signals (tck side)
    logic        req_mcp_send;
    logic [52:0] req_mcp_data;
    logic        req_mcp_ready;
    logic        rsp_mcp_valid;
    logic [33:0] rsp_mcp_data;

    wire is_32bit_dr = (ir_reg == IR_IDCODE)     ||
                       (ir_reg == IR_DEBUG_ADDR) ||
                       (ir_reg == IR_DEBUG_DATA) ||
                       (ir_reg == IR_DEBUG_CTRL);

    // Immediate launch on UPDATE_DR rising edge if MCP is ready
    wire update_ctrl_start = (tap_st == TAP_UPDATE_DR) &&
                             (ir_reg == IR_DEBUG_CTRL) &&
                             dr_shift[0] &&
                             (!dbg_busy_tck);

    wire [3:0] eff_wstrb_upd = (dr_shift[5:2] == 4'h0) ? 4'hF : dr_shift[5:2];
    wire [52:0] imm_payload  = {dr_shift[1], eff_wstrb_upd, dbg_addr_tck, dbg_wdata_tck};

    assign req_mcp_send = cmd_pending_tck || update_ctrl_start;
    assign req_mcp_data = cmd_pending_tck ? cmd_payload_q : imm_payload;

    always_ff @(posedge tck or negedge trst_n) begin
        if (!trst_n) begin
            ir_reg          <= IR_IDCODE;
            ir_shift        <= 5'b00001;
            dr_shift        <= IDCODE_VAL;
            bypass_shift    <= 1'b0;

            dbg_addr_tck    <= 16'd0;
            dbg_wdata_tck   <= 32'd0;
            dbg_rdata_tck   <= 32'd0;
            dbg_busy_tck    <= 1'b0;
            dbg_done_tck    <= 1'b0;
            dbg_err_tck     <= 1'b0;
            dbg_resp_tck    <= 2'b00;

            cmd_pending_tck <= 1'b0;
            cmd_payload_q   <= 53'd0;
        end else begin
            // Clear pending request once accepted by forward MCP
            if (cmd_pending_tck && req_mcp_ready) begin
                cmd_pending_tck <= 1'b0;
            end

            // Capture response returning from sys_clk domain via return MCP
            if (rsp_mcp_valid) begin
                dbg_rdata_tck <= rsp_mcp_data[31:0];
                dbg_resp_tck  <= rsp_mcp_data[33:32];
                dbg_err_tck   <= (rsp_mcp_data[33:32] != 2'b00);
                dbg_done_tck  <= 1'b1;
                dbg_busy_tck  <= 1'b0;
            end

            // TAP state actions on posedge tck
            case (tap_st)
                TAP_TLR: begin
                    ir_reg <= IR_IDCODE;
                end

                TAP_CAP_IR: begin
                    ir_shift <= 5'b00001; // IEEE 1149.1 mandates LSBs = 2'b01
                end

                TAP_SHIFT_IR: begin
                    ir_shift <= {tdi, ir_shift[4:1]};
                end

                TAP_UPDATE_IR: begin
                    ir_reg <= ir_shift;
                end

                TAP_CAP_DR: begin
                    case (ir_reg)
                        IR_IDCODE: begin
                            dr_shift <= IDCODE_VAL;
                        end
                        IR_DEBUG_ADDR: begin
                            dr_shift <= {16'd0, dbg_addr_tck};
                        end
                        IR_DEBUG_DATA: begin
                            dr_shift <= dbg_rdata_tck;
                        end
                        IR_DEBUG_CTRL: begin
                            dr_shift <= {15'd0, req_mcp_ready, 11'd0,
                                         dbg_resp_tck, dbg_err_tck, dbg_done_tck, dbg_busy_tck};
                        end
                        IR_BYPASS: begin
                            bypass_shift <= 1'b0; // IEEE 1149.1 mandates BYPASS captures 0
                        end
                        default: begin
                            bypass_shift <= 1'b0; // Unmapped opcodes default to BYPASS
                        end
                    endcase
                end

                TAP_SHIFT_DR: begin
                    if (is_32bit_dr) begin
                        dr_shift <= {tdi, dr_shift[31:1]};
                    end else begin
                        bypass_shift <= tdi;
                    end
                end

                TAP_UPDATE_DR: begin
                    case (ir_reg)
                        IR_DEBUG_ADDR: begin
                            dbg_addr_tck <= dr_shift[15:0];
                        end
                        IR_DEBUG_DATA: begin
                            dbg_wdata_tck <= dr_shift;
                        end
                        IR_DEBUG_CTRL: begin
                            if (dr_shift[0] && !dbg_busy_tck) begin
                                dbg_busy_tck <= 1'b1;
                                dbg_done_tck <= 1'b0;
                                dbg_err_tck  <= 1'b0;
                                if (!req_mcp_ready) begin
                                    cmd_pending_tck <= 1'b1;
                                    cmd_payload_q   <= imm_payload;
                                end
                                if (dr_shift[6]) begin
                                    dbg_addr_tck <= dbg_addr_tck + 16'd4;
                                end
                            end
                        end
                        default: begin
                            // IDCODE and BYPASS have no write side-effects
                        end
                    endcase
                end

                default: begin
                    // RTI, SEL_*, EXIT*, PAUSE*
                end
            endcase
        end
    end

    // IEEE 1149.1: TDO and TDO_OE update strictly on negedge tck
    always_ff @(negedge tck or negedge trst_n) begin
        if (!trst_n) begin
            tdo    <= 1'b0;
            tdo_oe <= 1'b0;
        end else begin
            if (tap_st == TAP_SHIFT_IR) begin
                tdo    <= ir_shift[0];
                tdo_oe <= 1'b1;
            end else if (tap_st == TAP_SHIFT_DR) begin
                tdo    <= is_32bit_dr ? dr_shift[0] : bypass_shift;
                tdo_oe <= 1'b1;
            end else begin
                tdo    <= 1'b0;
                tdo_oe <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 3. Closed-Loop Async CDC via nicodc_prim_mcp (tck <-> sys_clk)
    // =========================================================================
    logic        req_sys_valid;
    logic [52:0] req_sys_data;

    logic        rsp_sys_send;
    logic [33:0] rsp_sys_data;
    logic        rsp_sys_ready;

    nicodc_prim_mcp #(
        .WIDTH   (53),
        .RST_VAL (53'd0)
    ) u_mcp_req (
        .src_clk   (tck),
        .src_rst_n (trst_n),
        .src_send  (req_mcp_send),
        .src_data  (req_mcp_data),
        .src_ready (req_mcp_ready),
        .dst_clk   (sys_clk),
        .dst_rst_n (sys_rst_n),
        .dst_valid (req_sys_valid),
        .dst_data  (req_sys_data)
    );

    nicodc_prim_mcp #(
        .WIDTH   (34),
        .RST_VAL (34'd0)
    ) u_mcp_rsp (
        .src_clk   (sys_clk),
        .src_rst_n (sys_rst_n),
        .src_send  (rsp_sys_send),
        .src_data  (rsp_sys_data),
        .src_ready (rsp_sys_ready),
        .dst_clk   (tck),
        .dst_rst_n (trst_n),
        .dst_valid (rsp_mcp_valid),
        .dst_data  (rsp_mcp_data)
    );

    // =========================================================================
    // 4. 32-bit AXI4-Lite Debug Master FSM (sys_clk domain)
    // =========================================================================
    typedef enum logic [2:0] {
        AXI_IDLE     = 3'd0,
        AXI_WR_ISSUE = 3'd1,
        AXI_WR_RESP  = 3'd2,
        AXI_RD_ADDR  = 3'd3,
        AXI_RD_DATA  = 3'd4,
        AXI_SEND_RSP = 3'd5
    } axi_dbg_state_t;

    axi_dbg_state_t axi_st;

    logic        aw_sent_q;
    logic        w_sent_q;
    logic [15:0] axi_addr_q;
    logic [31:0] axi_wdata_q;
    logic [3:0]  axi_wstrb_q;
    logic [31:0] axi_rdata_q;
    logic [1:0]  axi_resp_q;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            axi_st      <= AXI_IDLE;
            aw_sent_q   <= 1'b0;
            w_sent_q    <= 1'b0;
            axi_addr_q  <= 16'd0;
            axi_wdata_q <= 32'd0;
            axi_wstrb_q <= 4'hF;
            axi_rdata_q <= 32'd0;
            axi_resp_q  <= 2'b00;
        end else begin
            case (axi_st)
                AXI_IDLE: begin
                    aw_sent_q <= 1'b0;
                    w_sent_q  <= 1'b0;
                    if (req_sys_valid) begin
                        axi_wdata_q <= req_sys_data[31:0];
                        axi_addr_q  <= req_sys_data[47:32];
                        axi_wstrb_q <= req_sys_data[51:48];
                        if (req_sys_data[52]) begin
                            axi_st <= AXI_WR_ISSUE;
                        end else begin
                            axi_st <= AXI_RD_ADDR;
                        end
                    end
                end

                AXI_WR_ISSUE: begin
                    automatic logic next_aw = aw_sent_q || (m_dbg_axil_awvalid && m_dbg_axil_awready);
                    automatic logic next_w  = w_sent_q  || (m_dbg_axil_wvalid  && m_dbg_axil_wready);
                    aw_sent_q <= next_aw;
                    w_sent_q  <= next_w;
                    if (next_aw && next_w) begin
                        axi_st <= AXI_WR_RESP;
                    end
                end

                AXI_WR_RESP: begin
                    if (m_dbg_axil_bvalid && m_dbg_axil_bready) begin
                        axi_resp_q  <= m_dbg_axil_bresp;
                        axi_rdata_q <= axi_wdata_q;
                        axi_st      <= AXI_SEND_RSP;
                    end
                end

                AXI_RD_ADDR: begin
                    if (m_dbg_axil_arvalid && m_dbg_axil_arready) begin
                        axi_st <= AXI_RD_DATA;
                    end
                end

                AXI_RD_DATA: begin
                    if (m_dbg_axil_rvalid && m_dbg_axil_rready) begin
                        axi_rdata_q <= m_dbg_axil_rdata;
                        axi_resp_q  <= m_dbg_axil_rresp;
                        axi_st      <= AXI_SEND_RSP;
                    end
                end

                AXI_SEND_RSP: begin
                    if (rsp_sys_ready) begin
                        axi_st <= AXI_IDLE;
                    end
                end

                default: begin
                    axi_st <= AXI_IDLE;
                end
            endcase
        end
    end

    assign m_dbg_axil_awvalid = (axi_st == AXI_WR_ISSUE) && (!aw_sent_q);
    assign m_dbg_axil_awaddr  = axi_addr_q;
    assign m_dbg_axil_wvalid  = (axi_st == AXI_WR_ISSUE) && (!w_sent_q);
    assign m_dbg_axil_wdata   = axi_wdata_q;
    assign m_dbg_axil_wstrb   = axi_wstrb_q;
    assign m_dbg_axil_bready  = (axi_st == AXI_WR_RESP);

    assign m_dbg_axil_arvalid = (axi_st == AXI_RD_ADDR);
    assign m_dbg_axil_araddr  = axi_addr_q;
    assign m_dbg_axil_rready  = (axi_st == AXI_RD_DATA);

    assign rsp_sys_send       = (axi_st == AXI_SEND_RSP);
    assign rsp_sys_data       = {axi_resp_q, axi_rdata_q};

endmodule
