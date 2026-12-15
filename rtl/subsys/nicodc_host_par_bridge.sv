// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_host_par_bridge.sv
// ICS55-Ready Pin-Efficient 16-bit Source-Synchronous Host Parallel Bus Bridge (~24 pins).
// Enables standalone 55nm ASIC tapeout without PCIe SerDes while supporting:
//   1. Host -> Chip 32-bit AXI4-Lite CSR access (m_axil_csr_*, 0x0000..0xFFFF)
//   2. Host -> Chip 64-bit AXI4 VRAM burst access (m_axi_vram_*, 32-bit addr)
//   3. Chip -> Host 64-bit AXI4 Direct System Memory R/W (s_axi_sys_*, 48-bit addr)
//   4. Active-low interrupt output (hb_irq_n) combining chip IRQ & pending sys-mem requests.
//
// Clock Domain Crossing:
//   - External bus runs on hb_clk / hb_rst_n; internal AXI ports run on clk / rst_n.
//   - All cross-domain transfers pass through nicodc_prim_fifo_async and nicodc_prim_sync.
//   - Works identically whether hb_clk is synchronous or asynchronous to clk.
//
// Packet Framing Protocol (16-bit half-words, little-endian):
//   Transfer handshake on hb_clk: !hb_cs_n && hb_valid && hb_ready
//   Direction: hb_wr=1 (Host->Chip, hb_oe=0), hb_wr=0 (Chip->Host, hb_oe=1)
//
//   OP_CSR_WR (4'h0):
//     TX(H->C): [0]={4'h0, wstrb[3:0], 8'h00}, [1]=addr[15:0], [2]=wdata[15:0], [3]=wdata[31:16]
//   OP_CSR_RD (4'h1):
//     TX(H->C): [0]={4'h1, 12'h000}, [1]=addr[15:0]
//     RX(C->H): [0]=rdata[15:0], [1]=rdata[31:16]
//   OP_VRAM_WR (4'h2):
//     TX(H->C): [0]={4'h2, 4'h0, awlen[7:0]}, [1]=addr[15:0], [2]=addr[31:16],
//               followed by (awlen+1)*4 half-words (64-bit little-endian per beat)
//   OP_VRAM_RD (4'h3):
//     TX(H->C): [0]={4'h3, 4'h0, arlen[7:0]}, [1]=addr[15:0], [2]=addr[31:16]
//     RX(C->H): (arlen+1)*4 half-words (64-bit little-endian per beat)
//   OP_SYS_POLL (4'h4):
//     TX(H->C): [0]={4'h4, 12'h000}
//     RX(C->H):
//       * None pending: [0]={4'h0, 10'd0, ext_irq_i, irq_in}
//       * SYS_RD_REQ  : [0]={4'h1, arid[3:0], arlen[7:0]}, [1]=addr[15:0], [2]=addr[31:16], [3]=addr[47:32]
//       * SYS_WR_REQ  : [0]={4'h2, awid[3:0], awlen[7:0]}, [1]=addr[15:0], [2]=addr[31:16], [3]=addr[47:32],
//                       followed by (awlen+1)*5 half-words: wdata[15:0],[31:16],[47:32],[63:48],{8'h00,wstrb[7:0]}
//   OP_SYS_RD_CPL (4'h5):
//     TX(H->C): [0]={4'h5, rresp[1:0], 2'b00, rlen[7:0]},
//               followed by (rlen+1)*4 half-words (64-bit little-endian per beat)

module nicodc_host_par_bridge #(
    parameter int CDC_FIFO_DEPTH  = 32,
    parameter bit CDC_USE_REGFILE = 1'b0  // 1 = DFF CDC FIFOs (ICS55 1RW-only SRAM compatibility)
) (
    // ---- Internal Subsystem Clock & Reset ----
    input  logic        clk,
    input  logic        rst_n,

    // ---- DFT Controls ----
    input  logic        dft_mbist_en,
    input  logic [2:0]  dft_ema,

    // ---- External 16-bit Source-Synchronous Host Parallel Bus (~24 pins) ----
    input  logic        hb_clk,
    input  logic        hb_rst_n,
    input  logic        hb_cs_n,
    input  logic        hb_wr,
    input  logic        hb_valid,
    output logic        hb_ready,
    input  logic        hb_last,
    input  logic [15:0] hb_addr_or_data_in,
    output logic [15:0] hb_data_out,
    output logic        hb_oe,
    output logic        hb_irq_n,

    // ---- Chip Interrupt Inputs (clk domain) ----
    input  logic        irq_in,
    input  logic        ext_irq_i = 1'b0, // Optional external GPU (nicogpu) IRQ aggregation

    // ---- 32-bit AXI4-Lite CSR Master (Host -> Chip CSR, clk domain) ----
    output logic        m_axil_csr_awvalid,
    input  logic        m_axil_csr_awready,
    output logic [15:0] m_axil_csr_awaddr,
    output logic        m_axil_csr_wvalid,
    input  logic        m_axil_csr_wready,
    output logic [31:0] m_axil_csr_wdata,
    output logic [3:0]  m_axil_csr_wstrb,
    input  logic        m_axil_csr_bvalid,
    output logic        m_axil_csr_bready,
    input  logic [1:0]  m_axil_csr_bresp,
    output logic        m_axil_csr_arvalid,
    input  logic        m_axil_csr_arready,
    output logic [15:0] m_axil_csr_araddr,
    input  logic        m_axil_csr_rvalid,
    output logic        m_axil_csr_rready,
    input  logic [31:0] m_axil_csr_rdata,
    input  logic [1:0]  m_axil_csr_rresp,

    // ---- 64-bit AXI4 VRAM Master (Host -> Chip VRAM, clk domain) ----
    output logic        m_axi_vram_arvalid,
    input  logic        m_axi_vram_arready,
    output logic [1:0]  m_axi_vram_arid,
    output logic [31:0] m_axi_vram_araddr,
    output logic [7:0]  m_axi_vram_arlen,
    output logic [2:0]  m_axi_vram_arsize,
    output logic [1:0]  m_axi_vram_arburst,
    input  logic        m_axi_vram_rvalid,
    output logic        m_axi_vram_rready,
    input  logic [1:0]  m_axi_vram_rid,
    input  logic [63:0] m_axi_vram_rdata,
    input  logic [1:0]  m_axi_vram_rresp,
    input  logic        m_axi_vram_rlast,

    output logic        m_axi_vram_awvalid,
    input  logic        m_axi_vram_awready,
    output logic [1:0]  m_axi_vram_awid,
    output logic [31:0] m_axi_vram_awaddr,
    output logic [7:0]  m_axi_vram_awlen,
    output logic [2:0]  m_axi_vram_awsize,
    output logic [1:0]  m_axi_vram_awburst,
    output logic        m_axi_vram_wvalid,
    input  logic        m_axi_vram_wready,
    output logic [63:0] m_axi_vram_wdata,
    output logic [7:0]  m_axi_vram_wstrb,
    output logic        m_axi_vram_wlast,
    input  logic        m_axi_vram_bvalid,
    output logic        m_axi_vram_bready,
    input  logic [1:0]  m_axi_vram_bid,
    input  logic [1:0]  m_axi_vram_bresp,

    // ---- 64-bit AXI4 System Memory Slave (Chip -> Host Direct SysMem, clk domain) ----
    input  logic        s_axi_sys_arvalid,
    output logic        s_axi_sys_arready,
    input  logic [3:0]  s_axi_sys_arid,
    input  logic [47:0] s_axi_sys_araddr,
    input  logic [7:0]  s_axi_sys_arlen,
    input  logic [2:0]  s_axi_sys_arsize,
    input  logic [1:0]  s_axi_sys_arburst,
    input  logic [3:0]  s_axi_sys_arqos,
    output logic        s_axi_sys_rvalid,
    input  logic        s_axi_sys_rready,
    output logic [3:0]  s_axi_sys_rid,
    output logic [63:0] s_axi_sys_rdata,
    output logic [1:0]  s_axi_sys_rresp,
    output logic        s_axi_sys_rlast,

    input  logic        s_axi_sys_awvalid,
    output logic        s_axi_sys_awready,
    input  logic [3:0]  s_axi_sys_awid,
    input  logic [47:0] s_axi_sys_awaddr,
    input  logic [7:0]  s_axi_sys_awlen,
    input  logic [2:0]  s_axi_sys_awsize,
    input  logic [1:0]  s_axi_sys_awburst,
    input  logic        s_axi_sys_wvalid,
    output logic        s_axi_sys_wready,
    input  logic [63:0] s_axi_sys_wdata,
    input  logic [7:0]  s_axi_sys_wstrb,
    input  logic        s_axi_sys_wlast,
    output logic        s_axi_sys_bvalid,
    input  logic        s_axi_sys_bready,
    output logic [3:0]  s_axi_sys_bid,
    output logic [1:0]  s_axi_sys_bresp
);
    localparam int CDC_PW = $clog2(CDC_FIFO_DEPTH) + 1;

    localparam logic [3:0] OP_CSR_WR     = 4'h0;
    localparam logic [3:0] OP_CSR_RD     = 4'h1;
    localparam logic [3:0] OP_VRAM_WR    = 4'h2;
    localparam logic [3:0] OP_VRAM_RD    = 4'h3;
    localparam logic [3:0] OP_SYS_POLL   = 4'h4;
    localparam logic [3:0] OP_SYS_RD_CPL = 4'h5;

    // =========================================================================
    // 1. CDC Layer: hb_clk <-> clk via nicodc_prim_fifo_async & nicodc_prim_sync
    // =========================================================================
    logic              rx_wr_full;
    logic [CDC_PW-1:0] rx_wr_fill_unused;
    logic              rx_rd_en;
    logic [31:0]       rx_rd_data;
    logic              rx_rd_empty_unused;
    logic              rx_valid;

    logic              tx_wr_en;
    logic [16:0]       tx_wr_data;
    logic              tx_wr_full;
    logic [CDC_PW-1:0] tx_wr_fill_unused;
    logic              tx_rd_en;
    logic [31:0]       tx_rd_data;
    logic              tx_rd_empty_unused;
    logic              tx_valid_hb;

    // hb_clk side pin interface
    wire hb_rx_fire = !hb_cs_n &&  hb_wr && hb_valid && !rx_wr_full;
    wire hb_tx_fire = !hb_cs_n && !hb_wr && hb_valid && tx_valid_hb;

    assign hb_oe       = !hb_cs_n && !hb_wr;
    assign hb_ready    = hb_cs_n ? 1'b0 : (hb_wr ? !rx_wr_full : tx_valid_hb);
    assign hb_data_out = tx_rd_data[15:0];
    assign tx_rd_en    = hb_tx_fire;

    nicodc_prim_fifo_async #(
        .DEPTH         (CDC_FIFO_DEPTH),
        .DATA_W        (32),
        .FPGA_RAMSTYLE ("MLAB"),
        .USE_REGFILE   (CDC_USE_REGFILE)
    ) u_rx_fifo (
        .wr_clk        (hb_clk),
        .wr_rst_n      (hb_rst_n),
        .wr_en         (hb_rx_fire),
        .wr_data       ({15'd0, hb_last, hb_addr_or_data_in}),
        .wr_full       (rx_wr_full),
        .wr_fill       (rx_wr_fill_unused),
        .rd_clk        (clk),
        .rd_rst_n      (rst_n),
        .rd_en         (rx_rd_en),
        .rd_data       (rx_rd_data),
        .rd_empty      (rx_rd_empty_unused),
        .rd_valid_fwft (rx_valid),
        .dft_mbist_en  (dft_mbist_en),
        .dft_ema       (dft_ema)
    );

    nicodc_prim_fifo_async #(
        .DEPTH         (CDC_FIFO_DEPTH),
        .DATA_W        (32),
        .FPGA_RAMSTYLE ("MLAB"),
        .USE_REGFILE   (CDC_USE_REGFILE)
    ) u_tx_fifo (
        .wr_clk        (clk),
        .wr_rst_n      (rst_n),
        .wr_en         (tx_wr_en),
        .wr_data       ({15'd0, tx_wr_data}),
        .wr_full       (tx_wr_full),
        .wr_fill       (tx_wr_fill_unused),
        .rd_clk        (hb_clk),
        .rd_rst_n      (hb_rst_n),
        .rd_en         (tx_rd_en),
        .rd_data       (tx_rd_data),
        .rd_empty      (tx_rd_empty_unused),
        .rd_valid_fwft (tx_valid_hb),
        .dft_mbist_en  (dft_mbist_en),
        .dft_ema       (dft_ema)
    );

    // Interrupt synchronizer (clk -> hb_clk)
    logic sys_rd_outstanding;
    wire  irq_combined_clk = irq_in || ext_irq_i || (s_axi_sys_arvalid && !sys_rd_outstanding) || s_axi_sys_awvalid;
    logic irq_combined_hb;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_irq_sync (
        .clk   (hb_clk),
        .rst_n (hb_rst_n),
        .d     (irq_combined_clk),
        .q     (irq_combined_hb)
    );

    assign hb_irq_n = ~irq_combined_hb;

    // =========================================================================
    // 2. Internal clk-Domain Packet Protocol FSM
    // =========================================================================
    typedef enum logic [4:0] {
        ST_IDLE          = 5'd0,
        // CSR Write
        ST_CSR_WR_ADDR   = 5'd1,
        ST_CSR_WR_D0     = 5'd2,
        ST_CSR_WR_D1     = 5'd3,
        ST_CSR_WR_AXI    = 5'd4,
        // CSR Read
        ST_CSR_RD_ADDR   = 5'd5,
        ST_CSR_RD_AXI    = 5'd6,
        ST_CSR_RD_TX     = 5'd7,
        // VRAM Write
        ST_VRAM_WR_A0    = 5'd8,
        ST_VRAM_WR_A1    = 5'd9,
        ST_VRAM_WR_DATA  = 5'd10,
        ST_VRAM_WR_B     = 5'd11,
        // VRAM Read
        ST_VRAM_RD_A0    = 5'd12,
        ST_VRAM_RD_A1    = 5'd13,
        ST_VRAM_RD_AR    = 5'd14,
        ST_VRAM_RD_R     = 5'd15,
        ST_VRAM_RD_TX    = 5'd16,
        // SYS Poll & Sys-Mem Write Relay
        ST_SYS_POLL_HDR  = 5'd17,
        ST_SYS_WR_WBEAT  = 5'd18,
        ST_SYS_WR_TX     = 5'd19,
        ST_SYS_WR_B      = 5'd20,
        // SYS Read Completion Injection
        ST_SYS_RD_CPL    = 5'd21
    } fsm_t;

    fsm_t        state;
    logic [15:0] csr_addr_q;
    logic [31:0] csr_data_q;
    logic [3:0]  csr_strb_q;
    logic        csr_aw_v, csr_w_v, csr_ar_v;

    logic [31:0] vram_addr_q;
    logic [7:0]  vram_len_q;
    logic [8:0]  beat_rem_q;
    logic [2:0]  hw_idx_q;
    logic [63:0] buf64_q;
    logic [7:0]  buf_strb_q;
    logic        buf_last_q;
    logic        vram_aw_v, vram_w_v, vram_ar_v;

    // Sys-Mem slave latched request state
    logic [3:0]  sys_rd_id_q;
    logic [1:0]  sys_rd_resp_q;
    logic        sys_r_v;
    logic [3:0]  sys_wr_id_q;
    logic [47:0] sys_addr_q;
    logic [7:0]  sys_len_q;
    logic [3:0]  sys_poll_type_q; // 0=NONE, 1=RD, 2=WR
    logic        sys_b_v;

    wire [15:0] rx_word = rx_rd_data[15:0];

    // Fixed AXI4 attributes
    assign m_axil_csr_awvalid = csr_aw_v;
    assign m_axil_csr_awaddr  = csr_addr_q;
    assign m_axil_csr_wvalid  = csr_w_v;
    assign m_axil_csr_wdata   = csr_data_q;
    assign m_axil_csr_wstrb   = csr_strb_q;
    assign m_axil_csr_bready  = (state == ST_CSR_WR_AXI);
    assign m_axil_csr_arvalid = csr_ar_v;
    assign m_axil_csr_araddr  = csr_addr_q;
    assign m_axil_csr_rready  = (state == ST_CSR_RD_AXI);

    assign m_axi_vram_awvalid = vram_aw_v;
    assign m_axi_vram_awid    = 2'b00;
    assign m_axi_vram_awaddr  = vram_addr_q;
    assign m_axi_vram_awlen   = vram_len_q;
    assign m_axi_vram_awsize  = 3'b011; // 8 bytes
    assign m_axi_vram_awburst = 2'b01;  // INCR
    assign m_axi_vram_wvalid  = vram_w_v;
    assign m_axi_vram_wdata   = buf64_q;
    assign m_axi_vram_wstrb   = 8'hFF;
    assign m_axi_vram_wlast   = (beat_rem_q == 9'd1);
    assign m_axi_vram_bready  = (state == ST_VRAM_WR_B);

    assign m_axi_vram_arvalid = vram_ar_v;
    assign m_axi_vram_arid    = 2'b00;
    assign m_axi_vram_araddr  = vram_addr_q;
    assign m_axi_vram_arlen   = vram_len_q;
    assign m_axi_vram_arsize  = 3'b011; // 8 bytes
    assign m_axi_vram_arburst = 2'b01;  // INCR
    assign m_axi_vram_rready  = (state == ST_VRAM_RD_R);

    // s_axi_sys outputs
    assign s_axi_sys_arready = (state == ST_IDLE) && rx_valid && (rx_word[15:12] == OP_SYS_POLL) &&
                               s_axi_sys_arvalid && !sys_rd_outstanding;
    assign s_axi_sys_awready = (state == ST_IDLE) && rx_valid && (rx_word[15:12] == OP_SYS_POLL) &&
                               !(s_axi_sys_arvalid && !sys_rd_outstanding) && s_axi_sys_awvalid;
    assign s_axi_sys_wready  = (state == ST_SYS_WR_WBEAT);
    assign s_axi_sys_bvalid  = sys_b_v;
    assign s_axi_sys_bid     = sys_wr_id_q;
    assign s_axi_sys_bresp   = 2'b00;

    assign s_axi_sys_rvalid  = sys_r_v;
    assign s_axi_sys_rid     = sys_rd_id_q;
    assign s_axi_sys_rdata   = buf64_q;
    assign s_axi_sys_rresp   = sys_rd_resp_q;
    assign s_axi_sys_rlast   = (beat_rem_q == 9'd1);

    // Combinational RX pop & TX push controls
    always_comb begin
        rx_rd_en   = 1'b0;
        tx_wr_en   = 1'b0;
        tx_wr_data = 17'd0;

        case (state)
            ST_IDLE: begin
                rx_rd_en = rx_valid;
            end
            ST_CSR_WR_ADDR, ST_CSR_WR_D0, ST_CSR_WR_D1,
            ST_CSR_RD_ADDR,
            ST_VRAM_WR_A0, ST_VRAM_WR_A1,
            ST_VRAM_RD_A0, ST_VRAM_RD_A1: begin
                rx_rd_en = rx_valid;
            end
            ST_VRAM_WR_DATA: begin
                rx_rd_en = rx_valid && !vram_w_v;
            end
            ST_SYS_RD_CPL: begin
                rx_rd_en = rx_valid && !sys_r_v;
            end
            ST_CSR_RD_TX: begin
                tx_wr_en = !tx_wr_full;
                if (hw_idx_q == 3'd0) tx_wr_data = {1'b0, csr_data_q[15:0]};
                else                  tx_wr_data = {1'b1, csr_data_q[31:16]};
            end
            ST_VRAM_RD_TX: begin
                tx_wr_en = !tx_wr_full;
                case (hw_idx_q[1:0])
                    2'd0: tx_wr_data = {1'b0, buf64_q[15:0]};
                    2'd1: tx_wr_data = {1'b0, buf64_q[31:16]};
                    2'd2: tx_wr_data = {1'b0, buf64_q[47:32]};
                    default: tx_wr_data = {buf_last_q, buf64_q[63:48]};
                endcase
            end
            ST_SYS_POLL_HDR: begin
                tx_wr_en = !tx_wr_full;
                if (sys_poll_type_q == 4'h0) begin
                    tx_wr_data = {1'b1, 4'h0, 10'd0, ext_irq_i, irq_in};
                end else begin
                    case (hw_idx_q[1:0])
                        2'd0: tx_wr_data = {1'b0, sys_poll_type_q,
                                            (sys_poll_type_q == 4'h1 ? sys_rd_id_q : sys_wr_id_q),
                                            sys_len_q};
                        2'd1: tx_wr_data = {1'b0, sys_addr_q[15:0]};
                        2'd2: tx_wr_data = {1'b0, sys_addr_q[31:16]};
                        default: tx_wr_data = {(sys_poll_type_q == 4'h1), sys_addr_q[47:32]};
                    endcase
                end
            end
            ST_SYS_WR_TX: begin
                tx_wr_en = !tx_wr_full;
                case (hw_idx_q)
                    3'd0: tx_wr_data = {1'b0, buf64_q[15:0]};
                    3'd1: tx_wr_data = {1'b0, buf64_q[31:16]};
                    3'd2: tx_wr_data = {1'b0, buf64_q[47:32]};
                    3'd3: tx_wr_data = {1'b0, buf64_q[63:48]};
                    default: tx_wr_data = {buf_last_q, 8'h00, buf_strb_q};
                endcase
            end
            default: ;
        endcase
    end

    // Suppress unused signal warnings for Verilator -Wall
    wire unused_ok = &{1'b0,
        rx_wr_fill_unused, rx_rd_empty_unused, rx_rd_data[31:16],
        tx_wr_fill_unused, tx_rd_empty_unused, tx_rd_data[31:16],
        m_axil_csr_bresp, m_axil_csr_rresp,
        m_axi_vram_rid, m_axi_vram_rresp, m_axi_vram_bid, m_axi_vram_bresp,
        s_axi_sys_arsize, s_axi_sys_arburst, s_axi_sys_arqos,
        s_axi_sys_awsize, s_axi_sys_awburst
    };

    // Sequential FSM
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state              <= ST_IDLE;
            csr_addr_q         <= 16'd0;
            csr_data_q         <= 32'd0;
            csr_strb_q         <= 4'hF;
            csr_aw_v           <= 1'b0;
            csr_w_v            <= 1'b0;
            csr_ar_v           <= 1'b0;
            vram_addr_q        <= 32'd0;
            vram_len_q         <= 8'd0;
            beat_rem_q         <= 9'd0;
            hw_idx_q           <= 3'd0;
            buf64_q            <= 64'd0;
            buf_strb_q         <= 8'd0;
            buf_last_q         <= 1'b0;
            vram_aw_v          <= 1'b0;
            vram_w_v           <= 1'b0;
            vram_ar_v          <= 1'b0;
            sys_rd_outstanding <= 1'b0;
            sys_rd_id_q        <= 4'd0;
            sys_rd_resp_q      <= 2'b00;
            sys_r_v            <= 1'b0;
            sys_wr_id_q        <= 4'd0;
            sys_addr_q         <= 48'd0;
            sys_len_q          <= 8'd0;
            sys_poll_type_q    <= 4'h0;
            sys_b_v            <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (rx_valid) begin
                        case (rx_word[15:12])
                            OP_CSR_WR: begin
                                csr_strb_q <= rx_word[11:8];
                                state      <= ST_CSR_WR_ADDR;
                            end
                            OP_CSR_RD: begin
                                state <= ST_CSR_RD_ADDR;
                            end
                            OP_VRAM_WR: begin
                                vram_len_q <= rx_word[7:0];
                                beat_rem_q <= {1'b0, rx_word[7:0]} + 9'd1;
                                state      <= ST_VRAM_WR_A0;
                            end
                            OP_VRAM_RD: begin
                                vram_len_q <= rx_word[7:0];
                                state      <= ST_VRAM_RD_A0;
                            end
                            OP_SYS_POLL: begin
                                hw_idx_q <= 3'd0;
                                if (s_axi_sys_arvalid && !sys_rd_outstanding) begin
                                    sys_poll_type_q    <= 4'h1;
                                    sys_rd_outstanding <= 1'b1;
                                    sys_rd_id_q        <= s_axi_sys_arid;
                                    sys_addr_q         <= s_axi_sys_araddr;
                                    sys_len_q          <= s_axi_sys_arlen;
                                end else if (s_axi_sys_awvalid) begin
                                    sys_poll_type_q <= 4'h2;
                                    sys_wr_id_q     <= s_axi_sys_awid;
                                    sys_addr_q      <= s_axi_sys_awaddr;
                                    sys_len_q       <= s_axi_sys_awlen;
                                    beat_rem_q      <= {1'b0, s_axi_sys_awlen} + 9'd1;
                                end else begin
                                    sys_poll_type_q <= 4'h0;
                                end
                                state <= ST_SYS_POLL_HDR;
                            end
                            OP_SYS_RD_CPL: begin
                                sys_rd_resp_q <= rx_word[11:10];
                                beat_rem_q    <= {1'b0, rx_word[7:0]} + 9'd1;
                                hw_idx_q      <= 3'd0;
                                sys_r_v       <= 1'b0;
                                state         <= ST_SYS_RD_CPL;
                            end
                            default: ;
                        endcase
                    end
                end

                // ---- CSR Write ----
                ST_CSR_WR_ADDR: begin
                    if (rx_valid) begin
                        csr_addr_q <= rx_word;
                        state      <= ST_CSR_WR_D0;
                    end
                end
                ST_CSR_WR_D0: begin
                    if (rx_valid) begin
                        csr_data_q[15:0] <= rx_word;
                        state            <= ST_CSR_WR_D1;
                    end
                end
                ST_CSR_WR_D1: begin
                    if (rx_valid) begin
                        csr_data_q[31:16] <= rx_word;
                        csr_aw_v          <= 1'b1;
                        csr_w_v           <= 1'b1;
                        state             <= ST_CSR_WR_AXI;
                    end
                end
                ST_CSR_WR_AXI: begin
                    if (csr_aw_v && m_axil_csr_awready) csr_aw_v <= 1'b0;
                    if (csr_w_v  && m_axil_csr_wready)  csr_w_v  <= 1'b0;
                    if (m_axil_csr_bvalid) begin
                        state <= ST_IDLE;
                    end
                end

                // ---- CSR Read ----
                ST_CSR_RD_ADDR: begin
                    if (rx_valid) begin
                        csr_addr_q <= rx_word;
                        csr_ar_v   <= 1'b1;
                        state      <= ST_CSR_RD_AXI;
                    end
                end
                ST_CSR_RD_AXI: begin
                    if (csr_ar_v && m_axil_csr_arready) csr_ar_v <= 1'b0;
                    if (m_axil_csr_rvalid) begin
                        csr_data_q <= m_axil_csr_rdata;
                        hw_idx_q   <= 3'd0;
                        state      <= ST_CSR_RD_TX;
                    end
                end
                ST_CSR_RD_TX: begin
                    if (!tx_wr_full) begin
                        if (hw_idx_q == 3'd1) begin
                            state <= ST_IDLE;
                        end else begin
                            hw_idx_q <= 3'd1;
                        end
                    end
                end

                // ---- VRAM Burst Write ----
                ST_VRAM_WR_A0: begin
                    if (rx_valid) begin
                        vram_addr_q[15:0] <= rx_word;
                        state             <= ST_VRAM_WR_A1;
                    end
                end
                ST_VRAM_WR_A1: begin
                    if (rx_valid) begin
                        vram_addr_q[31:16] <= rx_word;
                        vram_aw_v          <= 1'b1;
                        vram_w_v           <= 1'b0;
                        hw_idx_q           <= 3'd0;
                        state              <= ST_VRAM_WR_DATA;
                    end
                end
                ST_VRAM_WR_DATA: begin
                    if (vram_aw_v && m_axi_vram_awready) begin
                        vram_aw_v <= 1'b0;
                    end

                    if (vram_w_v) begin
                        if (m_axi_vram_wready) begin
                            vram_w_v <= 1'b0;
                            if (beat_rem_q == 9'd1) begin
                                beat_rem_q <= 9'd0;
                                state      <= ST_VRAM_WR_B;
                            end else begin
                                beat_rem_q <= beat_rem_q - 9'd1;
                            end
                        end
                    end else if (rx_valid) begin
                        case (hw_idx_q[1:0])
                            2'd0: begin
                                buf64_q[15:0] <= rx_word;
                                hw_idx_q      <= 3'd1;
                            end
                            2'd1: begin
                                buf64_q[31:16] <= rx_word;
                                hw_idx_q       <= 3'd2;
                            end
                            2'd2: begin
                                buf64_q[47:32] <= rx_word;
                                hw_idx_q       <= 3'd3;
                            end
                            default: begin
                                buf64_q[63:48] <= rx_word;
                                hw_idx_q       <= 3'd0;
                                vram_w_v       <= 1'b1;
                            end
                        endcase
                    end
                end
                ST_VRAM_WR_B: begin
                    if (vram_aw_v && m_axi_vram_awready) begin
                        vram_aw_v <= 1'b0;
                    end
                    if (m_axi_vram_bvalid) begin
                        state <= ST_IDLE;
                    end
                end

                // ---- VRAM Burst Read ----
                ST_VRAM_RD_A0: begin
                    if (rx_valid) begin
                        vram_addr_q[15:0] <= rx_word;
                        state             <= ST_VRAM_RD_A1;
                    end
                end
                ST_VRAM_RD_A1: begin
                    if (rx_valid) begin
                        vram_addr_q[31:16] <= rx_word;
                        vram_ar_v          <= 1'b1;
                        state              <= ST_VRAM_RD_AR;
                    end
                end
                ST_VRAM_RD_AR: begin
                    if (vram_ar_v && m_axi_vram_arready) begin
                        vram_ar_v <= 1'b0;
                        state     <= ST_VRAM_RD_R;
                    end
                end
                ST_VRAM_RD_R: begin
                    if (m_axi_vram_rvalid) begin
                        buf64_q    <= m_axi_vram_rdata;
                        buf_last_q <= m_axi_vram_rlast;
                        hw_idx_q   <= 3'd0;
                        state      <= ST_VRAM_RD_TX;
                    end
                end
                ST_VRAM_RD_TX: begin
                    if (!tx_wr_full) begin
                        if (hw_idx_q == 3'd3) begin
                            if (buf_last_q) state <= ST_IDLE;
                            else            state <= ST_VRAM_RD_R;
                        end else begin
                            hw_idx_q <= hw_idx_q + 3'd1;
                        end
                    end
                end

                // ---- Direct System Memory Poll & Write Relay ----
                ST_SYS_POLL_HDR: begin
                    if (!tx_wr_full) begin
                        if (sys_poll_type_q == 4'h0) begin
                            state <= ST_IDLE;
                        end else if (hw_idx_q == 3'd3) begin
                            if (sys_poll_type_q == 4'h1) begin
                                state <= ST_IDLE;
                            end else begin
                                state <= ST_SYS_WR_WBEAT;
                            end
                        end else begin
                            hw_idx_q <= hw_idx_q + 3'd1;
                        end
                    end
                end
                ST_SYS_WR_WBEAT: begin
                    if (s_axi_sys_wvalid) begin
                        buf64_q    <= s_axi_sys_wdata;
                        buf_strb_q <= s_axi_sys_wstrb;
                        buf_last_q <= s_axi_sys_wlast || (beat_rem_q == 9'd1);
                        hw_idx_q   <= 3'd0;
                        state      <= ST_SYS_WR_TX;
                    end
                end
                ST_SYS_WR_TX: begin
                    if (!tx_wr_full) begin
                        if (hw_idx_q == 3'd4) begin
                            if (buf_last_q) begin
                                sys_b_v <= 1'b1;
                                state   <= ST_SYS_WR_B;
                            end else begin
                                beat_rem_q <= beat_rem_q - 9'd1;
                                state      <= ST_SYS_WR_WBEAT;
                            end
                        end else begin
                            hw_idx_q <= hw_idx_q + 3'd1;
                        end
                    end
                end
                ST_SYS_WR_B: begin
                    if (sys_b_v && s_axi_sys_bready) begin
                        sys_b_v <= 1'b0;
                        state   <= ST_IDLE;
                    end
                end

                // ---- Direct System Memory Read Completion Injection ----
                ST_SYS_RD_CPL: begin
                    if (sys_r_v) begin
                        if (s_axi_sys_rready) begin
                            sys_r_v <= 1'b0;
                            if (beat_rem_q == 9'd1) begin
                                beat_rem_q         <= 9'd0;
                                sys_rd_outstanding <= 1'b0;
                                state              <= ST_IDLE;
                            end else begin
                                beat_rem_q <= beat_rem_q - 9'd1;
                            end
                        end
                    end else if (rx_valid) begin
                        case (hw_idx_q[1:0])
                            2'd0: begin
                                buf64_q[15:0] <= rx_word;
                                hw_idx_q      <= 3'd1;
                            end
                            2'd1: begin
                                buf64_q[31:16] <= rx_word;
                                hw_idx_q       <= 3'd2;
                            end
                            2'd2: begin
                                buf64_q[47:32] <= rx_word;
                                hw_idx_q       <= 3'd3;
                            end
                            default: begin
                                buf64_q[63:48] <= rx_word;
                                hw_idx_q       <= 3'd0;
                                sys_r_v        <= 1'b1;
                            end
                        endcase
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
