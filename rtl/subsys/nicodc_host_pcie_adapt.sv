// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_host_pcie_adapt.sv
// Vendor-neutral PCIe Endpoint Controller IP Adapter for nicodc ICS55 / FPGA / Simulation.
//
// Adapts standard PCIe EP AXI4 interfaces to the nicodc standalone subsystem:
//   1. PCIe BAR2 Slave (64-bit AXI4) -> 32-bit AXI4-Lite CSR Master (supports 32b & 64b ops)
//   2. PCIe BAR4 Slave (64-bit AXI4) -> 64-bit AXI4 VRAM Master (with full ID preservation)
//   3. Chip Host Masters (128-bit dma_host + 64-bit sys_mem) -> 128-bit PCIe EP Master
//      (strict urgent priority for sys_mem scanout, native AXI4 64b narrow transfer support)
//   4. MSI/MSI-X IRQ vector aggregation (DC, SG_DMA, WDOG, MISC) + FLR pulse extraction.

module nicodc_host_pcie_adapt #(
    parameter int    OUTSTANDING_DEPTH = 16,
    parameter logic [31:0] VRAM_ADDR_MASK = 32'hFFFF_FFFF,
    parameter int    FLR_DRAIN_CYCLES  = 16
) (
    input  logic         clk,
    input  logic         rst_n,

    // ---- PCIe EP BAR2 Slave (64-bit AXI4 -> 32-bit AXI4-Lite CSR) ----
    input  logic         s_pcie_bar2_awvalid,
    output logic         s_pcie_bar2_awready,
    input  logic [3:0]   s_pcie_bar2_awid,
    input  logic [15:0]  s_pcie_bar2_awaddr,
    input  logic [7:0]   s_pcie_bar2_awlen,
    input  logic [2:0]   s_pcie_bar2_awsize,
    input  logic [1:0]   s_pcie_bar2_awburst,
    input  logic         s_pcie_bar2_wvalid,
    output logic         s_pcie_bar2_wready,
    input  logic [63:0]  s_pcie_bar2_wdata,
    input  logic [7:0]   s_pcie_bar2_wstrb,
    input  logic         s_pcie_bar2_wlast,
    output logic         s_pcie_bar2_bvalid,
    input  logic         s_pcie_bar2_bready,
    output logic [3:0]   s_pcie_bar2_bid,
    output logic [1:0]   s_pcie_bar2_bresp,

    input  logic         s_pcie_bar2_arvalid,
    output logic         s_pcie_bar2_arready,
    input  logic [3:0]   s_pcie_bar2_arid,
    input  logic [15:0]  s_pcie_bar2_araddr,
    input  logic [7:0]   s_pcie_bar2_arlen,
    input  logic [2:0]   s_pcie_bar2_arsize,
    input  logic [1:0]   s_pcie_bar2_arburst,
    output logic         s_pcie_bar2_rvalid,
    input  logic         s_pcie_bar2_rready,
    output logic [3:0]   s_pcie_bar2_rid,
    output logic [63:0]  s_pcie_bar2_rdata,
    output logic [1:0]   s_pcie_bar2_rresp,
    output logic         s_pcie_bar2_rlast,

    // ---- PCIe EP BAR4 Slave (64-bit AXI4 -> 64-bit AXI4 Local VRAM Window) ----
    input  logic         s_pcie_bar4_awvalid,
    output logic         s_pcie_bar4_awready,
    input  logic [3:0]   s_pcie_bar4_awid,
    input  logic [31:0]  s_pcie_bar4_awaddr,
    input  logic [7:0]   s_pcie_bar4_awlen,
    input  logic [2:0]   s_pcie_bar4_awsize,
    input  logic [1:0]   s_pcie_bar4_awburst,
    input  logic         s_pcie_bar4_wvalid,
    output logic         s_pcie_bar4_wready,
    input  logic [63:0]  s_pcie_bar4_wdata,
    input  logic [7:0]   s_pcie_bar4_wstrb,
    input  logic         s_pcie_bar4_wlast,
    output logic         s_pcie_bar4_bvalid,
    input  logic         s_pcie_bar4_bready,
    output logic [3:0]   s_pcie_bar4_bid,
    output logic [1:0]   s_pcie_bar4_bresp,

    input  logic         s_pcie_bar4_arvalid,
    output logic         s_pcie_bar4_arready,
    input  logic [3:0]   s_pcie_bar4_arid,
    input  logic [31:0]  s_pcie_bar4_araddr,
    input  logic [7:0]   s_pcie_bar4_arlen,
    input  logic [2:0]   s_pcie_bar4_arsize,
    input  logic [1:0]   s_pcie_bar4_arburst,
    output logic         s_pcie_bar4_rvalid,
    input  logic         s_pcie_bar4_rready,
    output logic [3:0]   s_pcie_bar4_rid,
    output logic [63:0]  s_pcie_bar4_rdata,
    output logic [1:0]   s_pcie_bar4_rresp,
    output logic         s_pcie_bar4_rlast,

    // ---- Internal 32-bit AXI4-Lite CSR Master ----
    output logic         m_axil_csr_awvalid,
    input  logic         m_axil_csr_awready,
    output logic [15:0]  m_axil_csr_awaddr,
    output logic         m_axil_csr_wvalid,
    input  logic         m_axil_csr_wready,
    output logic [31:0]  m_axil_csr_wdata,
    output logic [3:0]   m_axil_csr_wstrb,
    input  logic         m_axil_csr_bvalid,
    output logic         m_axil_csr_bready,
    input  logic [1:0]   m_axil_csr_bresp,
    output logic         m_axil_csr_arvalid,
    input  logic         m_axil_csr_arready,
    output logic [15:0]  m_axil_csr_araddr,
    input  logic         m_axil_csr_rvalid,
    output logic         m_axil_csr_rready,
    input  logic [31:0]  m_axil_csr_rdata,
    input  logic [1:0]   m_axil_csr_rresp,

    // ---- Internal 64-bit AXI4 Local VRAM Master (to nicodc_chip_xbar host_vram) ----
    output logic         m_axi_vram_awvalid,
    input  logic         m_axi_vram_awready,
    output logic [1:0]   m_axi_vram_awid,
    output logic [31:0]  m_axi_vram_awaddr,
    output logic [7:0]   m_axi_vram_awlen,
    output logic [2:0]   m_axi_vram_awsize,
    output logic [1:0]   m_axi_vram_awburst,
    output logic         m_axi_vram_wvalid,
    input  logic         m_axi_vram_wready,
    output logic [63:0]  m_axi_vram_wdata,
    output logic [7:0]   m_axi_vram_wstrb,
    output logic         m_axi_vram_wlast,
    input  logic         m_axi_vram_bvalid,
    output logic         m_axi_vram_bready,
    input  logic [1:0]   m_axi_vram_bid,
    input  logic [1:0]   m_axi_vram_bresp,

    output logic         m_axi_vram_arvalid,
    input  logic         m_axi_vram_arready,
    output logic [1:0]   m_axi_vram_arid,
    output logic [31:0]  m_axi_vram_araddr,
    output logic [7:0]   m_axi_vram_arlen,
    output logic [2:0]   m_axi_vram_arsize,
    output logic [1:0]   m_axi_vram_arburst,
    input  logic         m_axi_vram_rvalid,
    output logic         m_axi_vram_rready,
    input  logic [1:0]   m_axi_vram_rid,
    input  logic [63:0]  m_axi_vram_rdata,
    input  logic [1:0]   m_axi_vram_rresp,
    input  logic         m_axi_vram_rlast,

    // ---- Chip Host Slave 0: 128-bit SG DMA Host Port ----
    input  logic         s_axi_dma_arvalid,
    output logic         s_axi_dma_arready,
    input  logic [3:0]   s_axi_dma_arid,
    input  logic [47:0]  s_axi_dma_araddr,
    input  logic [7:0]   s_axi_dma_arlen,
    input  logic [2:0]   s_axi_dma_arsize,
    input  logic [1:0]   s_axi_dma_arburst,
    output logic         s_axi_dma_rvalid,
    input  logic         s_axi_dma_rready,
    output logic [3:0]   s_axi_dma_rid,
    output logic [127:0] s_axi_dma_rdata,
    output logic [1:0]   s_axi_dma_rresp,
    output logic         s_axi_dma_rlast,

    input  logic         s_axi_dma_awvalid,
    output logic         s_axi_dma_awready,
    input  logic [3:0]   s_axi_dma_awid,
    input  logic [47:0]  s_axi_dma_awaddr,
    input  logic [7:0]   s_axi_dma_awlen,
    input  logic [2:0]   s_axi_dma_awsize,
    input  logic [1:0]   s_axi_dma_awburst,
    input  logic         s_axi_dma_wvalid,
    output logic         s_axi_dma_wready,
    input  logic [127:0] s_axi_dma_wdata,
    input  logic [15:0]  s_axi_dma_wstrb,
    input  logic         s_axi_dma_wlast,
    output logic         s_axi_dma_bvalid,
    input  logic         s_axi_dma_bready,
    output logic [3:0]   s_axi_dma_bid,
    output logic [1:0]   s_axi_dma_bresp,

    // ---- Chip Host Slave 1: 64-bit Direct System Memory Port (from nicodc_chip_xbar) ----
    input  logic         s_axi_sys_arvalid,
    output logic         s_axi_sys_arready,
    input  logic [3:0]   s_axi_sys_arid,
    input  logic [47:0]  s_axi_sys_araddr,
    input  logic [7:0]   s_axi_sys_arlen,
    input  logic [2:0]   s_axi_sys_arsize,
    input  logic [1:0]   s_axi_sys_arburst,
    input  logic [3:0]   s_axi_sys_arqos,
    output logic         s_axi_sys_rvalid,
    input  logic         s_axi_sys_rready,
    output logic [3:0]   s_axi_sys_rid,
    output logic [63:0]  s_axi_sys_rdata,
    output logic [1:0]   s_axi_sys_rresp,
    output logic         s_axi_sys_rlast,

    input  logic         s_axi_sys_awvalid,
    output logic         s_axi_sys_awready,
    input  logic [3:0]   s_axi_sys_awid,
    input  logic [47:0]  s_axi_sys_awaddr,
    input  logic [7:0]   s_axi_sys_awlen,
    input  logic [2:0]   s_axi_sys_awsize,
    input  logic [1:0]   s_axi_sys_awburst,
    input  logic         s_axi_sys_wvalid,
    output logic         s_axi_sys_wready,
    input  logic [63:0]  s_axi_sys_wdata,
    input  logic [7:0]   s_axi_sys_wstrb,
    input  logic         s_axi_sys_wlast,
    output logic         s_axi_sys_bvalid,
    input  logic         s_axi_sys_bready,
    output logic [3:0]   s_axi_sys_bid,
    output logic [1:0]   s_axi_sys_bresp,

    // ---- PCIe EP AXI4 Master (128-bit, 48-bit Host Address) ----
    output logic         m_pcie_mst_arvalid,
    input  logic         m_pcie_mst_arready,
    output logic [3:0]   m_pcie_mst_arid,
    output logic [47:0]  m_pcie_mst_araddr,
    output logic [7:0]   m_pcie_mst_arlen,
    output logic [2:0]   m_pcie_mst_arsize,
    output logic [1:0]   m_pcie_mst_arburst,
    output logic [3:0]   m_pcie_mst_arqos,
    input  logic         m_pcie_mst_rvalid,
    output logic         m_pcie_mst_rready,
    input  logic [3:0]   m_pcie_mst_rid,
    input  logic [127:0] m_pcie_mst_rdata,
    input  logic [1:0]   m_pcie_mst_rresp,
    input  logic         m_pcie_mst_rlast,

    output logic         m_pcie_mst_awvalid,
    input  logic         m_pcie_mst_awready,
    output logic [3:0]   m_pcie_mst_awid,
    output logic [47:0]  m_pcie_mst_awaddr,
    output logic [7:0]   m_pcie_mst_awlen,
    output logic [2:0]   m_pcie_mst_awsize,
    output logic [1:0]   m_pcie_mst_awburst,
    output logic         m_pcie_mst_wvalid,
    input  logic         m_pcie_mst_wready,
    output logic [127:0] m_pcie_mst_wdata,
    output logic [15:0]  m_pcie_mst_wstrb,
    output logic         m_pcie_mst_wlast,
    input  logic         m_pcie_mst_bvalid,
    output logic         m_pcie_mst_bready,
    input  logic [3:0]   m_pcie_mst_bid,
    input  logic [1:0]   m_pcie_mst_bresp,

    // ---- Interrupt Aggregation & FLR Handling ----
    input  logic         irq_dc,
    input  logic         irq_dma,
    input  logic         irq_wdog,
    input  logic         irq_misc,
    output logic [3:0]   pcie_irq_vec,
    output logic         pcie_msi_req,
    output logic [2:0]   pcie_msi_vec,
    input  logic         pcie_msi_ack,

    input  logic         pcie_flr_active,
    output logic         pcie_flr_rst_pulse,
    output logic         pcie_flr_done
);
    localparam int FIFO_AW = $clog2(OUTSTANDING_DEPTH);

    // =========================================================================
    // 1. BAR2 Slave (64-bit AXI4) -> 32-bit AXI4-Lite CSR Master
    // =========================================================================
    // ---- 1a. BAR2 Write FSM ----
    typedef enum logic [2:0] {
        B2W_IDLE  = 3'd0,
        B2W_DATA  = 3'd1,
        B2W_AXI_0 = 3'd2,
        B2W_AXI_1 = 3'd3,
        B2W_RESP  = 3'd4
    } b2w_state_t;

    b2w_state_t  b2w_state;
    logic [3:0]  b2w_id_q;
    logic [15:0] b2w_addr_q;
    logic [2:0]  b2w_size_q;
    logic [31:0] b2w_hi_data_q;
    logic [3:0]  b2w_hi_strb_q;
    logic        b2w_wlast_q;
    logic [1:0]  b2w_bresp_q;
    logic        b2w_do_hi_q;
    logic        b2w_aw_v, b2w_w_v;
    logic [15:0] b2w_csr_addr_q;
    logic [31:0] b2w_csr_data_q;
    logic [3:0]  b2w_csr_strb_q;

    assign s_pcie_bar2_awready = (b2w_state == B2W_IDLE);
    assign s_pcie_bar2_wready  = (b2w_state == B2W_DATA);
    assign s_pcie_bar2_bvalid  = (b2w_state == B2W_RESP);
    assign s_pcie_bar2_bid     = b2w_id_q;
    assign s_pcie_bar2_bresp   = b2w_bresp_q;

    assign m_axil_csr_awvalid  = b2w_aw_v;
    assign m_axil_csr_awaddr   = b2w_csr_addr_q;
    assign m_axil_csr_wvalid   = b2w_w_v;
    assign m_axil_csr_wdata    = b2w_csr_data_q;
    assign m_axil_csr_wstrb    = b2w_csr_strb_q;
    assign m_axil_csr_bready   = (b2w_state == B2W_AXI_0) || (b2w_state == B2W_AXI_1);

    // ---- 1b. BAR2 Read FSM ----
    typedef enum logic [2:0] {
        B2R_IDLE   = 3'd0,
        B2R_AXI_0  = 3'd1,
        B2R_AXI_1  = 3'd2,
        B2R_SEND   = 3'd3
    } b2r_state_t;

    b2r_state_t  b2r_state;
    logic [3:0]  b2r_id_q;
    logic [15:0] b2r_addr_q;
    logic [7:0]  b2r_rem_q;
    logic [2:0]  b2r_size_q;
    logic        b2r_ar_v;
    logic [15:0] b2r_csr_addr_q;
    logic [63:0] b2r_rdata_q;
    logic [1:0]  b2r_rresp_q;

    assign s_pcie_bar2_arready = (b2r_state == B2R_IDLE);
    assign s_pcie_bar2_rvalid  = (b2r_state == B2R_SEND);
    assign s_pcie_bar2_rid     = b2r_id_q;
    assign s_pcie_bar2_rdata   = b2r_rdata_q;
    assign s_pcie_bar2_rresp   = b2r_rresp_q;
    assign s_pcie_bar2_rlast   = (b2r_rem_q == 8'd0);

    assign m_axil_csr_arvalid  = b2r_ar_v;
    assign m_axil_csr_araddr   = b2r_csr_addr_q;
    assign m_axil_csr_rready   = (b2r_state == B2R_AXI_0) || (b2r_state == B2R_AXI_1);

    // =========================================================================
    // 2. BAR4 Slave (64-bit AXI4) -> 64-bit AXI4 Local VRAM Master
    //    ID-preservation FIFOs map 4-bit PCIe IDs cleanly onto 2-bit VRAM IDs.
    // =========================================================================
    logic [3:0] b4_rid_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] b4_rid_wr, b4_rid_rd;
    wire  [FIFO_AW:0] b4_rid_cnt  = b4_rid_wr - b4_rid_rd;
    wire              b4_rid_full = (b4_rid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    logic [3:0] b4_wid_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] b4_wid_wr, b4_wid_rd;
    wire  [FIFO_AW:0] b4_wid_cnt  = b4_wid_wr - b4_wid_rd;
    wire              b4_wid_full = (b4_wid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    assign m_axi_vram_arvalid  = s_pcie_bar4_arvalid && !b4_rid_full;
    assign s_pcie_bar4_arready = m_axi_vram_arready  && !b4_rid_full;
    assign m_axi_vram_arid     = 2'b00;
    assign m_axi_vram_araddr   = s_pcie_bar4_araddr & VRAM_ADDR_MASK;
    assign m_axi_vram_arlen    = s_pcie_bar4_arlen;
    assign m_axi_vram_arsize   = s_pcie_bar4_arsize;
    assign m_axi_vram_arburst  = s_pcie_bar4_arburst;

    assign s_pcie_bar4_rvalid  = m_axi_vram_rvalid;
    assign m_axi_vram_rready   = s_pcie_bar4_rready;
    assign s_pcie_bar4_rid     = b4_rid_fifo[b4_rid_rd[FIFO_AW-1:0]];
    assign s_pcie_bar4_rdata   = m_axi_vram_rdata;
    assign s_pcie_bar4_rresp   = m_axi_vram_rresp;
    assign s_pcie_bar4_rlast   = m_axi_vram_rlast;

    assign m_axi_vram_awvalid  = s_pcie_bar4_awvalid && !b4_wid_full;
    assign s_pcie_bar4_awready = m_axi_vram_awready  && !b4_wid_full;
    assign m_axi_vram_awid     = 2'b00;
    assign m_axi_vram_awaddr   = s_pcie_bar4_awaddr & VRAM_ADDR_MASK;
    assign m_axi_vram_awlen    = s_pcie_bar4_awlen;
    assign m_axi_vram_awsize   = s_pcie_bar4_awsize;
    assign m_axi_vram_awburst  = s_pcie_bar4_awburst;

    assign m_axi_vram_wvalid   = s_pcie_bar4_wvalid;
    assign s_pcie_bar4_wready  = m_axi_vram_wready;
    assign m_axi_vram_wdata    = s_pcie_bar4_wdata;
    assign m_axi_vram_wstrb    = s_pcie_bar4_wstrb;
    assign m_axi_vram_wlast    = s_pcie_bar4_wlast;

    assign s_pcie_bar4_bvalid  = m_axi_vram_bvalid;
    assign m_axi_vram_bready   = s_pcie_bar4_bready;
    assign s_pcie_bar4_bid     = b4_wid_fifo[b4_wid_rd[FIFO_AW-1:0]];
    assign s_pcie_bar4_bresp   = m_axi_vram_bresp;

    // =========================================================================
    // 3. Chip Host Masters (dma_host 128b + sys_mem 64b) -> 128b PCIe EP Master
    // =========================================================================
    // ---- 3a. Read Arbitration & 64-bit Narrow Lane Extraction ----
    logic [3:0] dma_rid_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] dma_rid_wr, dma_rid_rd;
    wire  [FIFO_AW:0] dma_rid_cnt  = dma_rid_wr - dma_rid_rd;
    wire              dma_rid_full = (dma_rid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    logic [3:0] sys_rid_fifo  [0:OUTSTANDING_DEPTH-1];
    logic       sys_rlane_fifo[0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] sys_rid_wr, sys_rid_rd;
    wire  [FIFO_AW:0] sys_rid_cnt  = sys_rid_wr - sys_rid_rd;
    wire              sys_rid_full = (sys_rid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    logic       mst_ar_lock;
    logic       mst_ar_locked_sys; // 0 = DMA, 1 = SYS
    logic       mst_ar_rr_sys;

    wire dma_ar_elig = s_axi_dma_arvalid && !dma_rid_full;
    wire sys_ar_elig = s_axi_sys_arvalid && !sys_rid_full;
    wire mst_ar_any  = dma_ar_elig || sys_ar_elig;

    logic mst_ar_sel_comb;
    always_comb begin
        if (sys_ar_elig && s_axi_sys_arqos[3]) begin
            mst_ar_sel_comb = 1'b1; // Urgent direct scanout preempts DMA
        end else if (mst_ar_rr_sys) begin
            mst_ar_sel_comb = sys_ar_elig ? 1'b1 : 1'b0;
        end else begin
            mst_ar_sel_comb = dma_ar_elig ? 1'b0 : 1'b1;
        end
    end

    wire mst_ar_is_sys = mst_ar_lock ? mst_ar_locked_sys : mst_ar_sel_comb;

    assign m_pcie_mst_arvalid = mst_ar_lock ? (mst_ar_locked_sys ? sys_ar_elig : dma_ar_elig) : mst_ar_any;
    assign m_pcie_mst_arid    = mst_ar_is_sys ? 4'b1000 : 4'b0000;
    assign m_pcie_mst_araddr  = mst_ar_is_sys ? s_axi_sys_araddr  : s_axi_dma_araddr;
    assign m_pcie_mst_arlen   = mst_ar_is_sys ? s_axi_sys_arlen   : s_axi_dma_arlen;
    assign m_pcie_mst_arsize  = mst_ar_is_sys ? 3'b011            : s_axi_dma_arsize; // 64b narrow vs 128b
    assign m_pcie_mst_arburst = mst_ar_is_sys ? s_axi_sys_arburst : s_axi_dma_arburst;
    assign m_pcie_mst_arqos   = mst_ar_is_sys ? s_axi_sys_arqos   : 4'h0;

    assign s_axi_dma_arready  = !dma_rid_full && !mst_ar_is_sys && (mst_ar_lock || mst_ar_any) && m_pcie_mst_arready;
    assign s_axi_sys_arready  = !sys_rid_full &&  mst_ar_is_sys && (mst_ar_lock || mst_ar_any) && m_pcie_mst_arready;

    wire mst_ar_fire = m_pcie_mst_arvalid && m_pcie_mst_arready;

    // R-channel demux (ID bit [3]: 0=DMA 128b, 1=SYS 64b narrow)
    logic sys_r_mid_burst;
    logic sys_r_lane_q;
    wire  sys_r_lane_eff = sys_r_mid_burst ? sys_r_lane_q : sys_rlane_fifo[sys_rid_rd[FIFO_AW-1:0]];

    wire mst_r_to_sys = m_pcie_mst_rvalid &&  m_pcie_mst_rid[3];
    wire mst_r_to_dma = m_pcie_mst_rvalid && !m_pcie_mst_rid[3];

    assign s_axi_dma_rvalid  = mst_r_to_dma;
    assign s_axi_dma_rid     = dma_rid_fifo[dma_rid_rd[FIFO_AW-1:0]];
    assign s_axi_dma_rdata   = m_pcie_mst_rdata;
    assign s_axi_dma_rresp   = m_pcie_mst_rresp;
    assign s_axi_dma_rlast   = m_pcie_mst_rlast;

    assign s_axi_sys_rvalid  = mst_r_to_sys;
    assign s_axi_sys_rid     = sys_rid_fifo[sys_rid_rd[FIFO_AW-1:0]];
    assign s_axi_sys_rdata   = sys_r_lane_eff ? m_pcie_mst_rdata[127:64] : m_pcie_mst_rdata[63:0];
    assign s_axi_sys_rresp   = m_pcie_mst_rresp;
    assign s_axi_sys_rlast   = m_pcie_mst_rlast;

    assign m_pcie_mst_rready = m_pcie_mst_rid[3] ? s_axi_sys_rready : s_axi_dma_rready;

    // ---- 3b. Write Arbitration & 64-bit Narrow Lane Insertion ----
    logic       mst_w_fifo_sys  [0:OUTSTANDING_DEPTH-1];
    logic       mst_w_fifo_lane [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] mst_w_wr, mst_w_rd;
    wire  [FIFO_AW:0] mst_w_cnt   = mst_w_wr - mst_w_rd;
    wire              mst_w_full  = (mst_w_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
    wire              mst_w_empty = (mst_w_cnt == '0);

    logic [3:0] dma_wid_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] dma_wid_wr, dma_wid_rd;
    wire  [FIFO_AW:0] dma_wid_cnt  = dma_wid_wr - dma_wid_rd;
    wire              dma_wid_full = (dma_wid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    logic [3:0] sys_wid_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] sys_wid_wr, sys_wid_rd;
    wire  [FIFO_AW:0] sys_wid_cnt  = sys_wid_wr - sys_wid_rd;
    wire              sys_wid_full = (sys_wid_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);

    logic mst_aw_lock;
    logic mst_aw_locked_sys;
    logic mst_aw_rr_sys;

    wire dma_aw_elig = !mst_w_full && !dma_wid_full && s_axi_dma_awvalid;
    wire sys_aw_elig = !mst_w_full && !sys_wid_full && s_axi_sys_awvalid;
    wire mst_aw_any  = dma_aw_elig || sys_aw_elig;

    wire mst_aw_sel_comb = mst_aw_rr_sys ? (sys_aw_elig ? 1'b1 : 1'b0)
                                         : (dma_aw_elig ? 1'b0 : 1'b1);
    wire mst_aw_is_sys   = mst_aw_lock ? mst_aw_locked_sys : mst_aw_sel_comb;

    assign m_pcie_mst_awvalid = mst_aw_lock ? (mst_aw_locked_sys ? sys_aw_elig : dma_aw_elig) : mst_aw_any;
    assign m_pcie_mst_awid    = mst_aw_is_sys ? 4'b1000 : 4'b0000;
    assign m_pcie_mst_awaddr  = mst_aw_is_sys ? s_axi_sys_awaddr  : s_axi_dma_awaddr;
    assign m_pcie_mst_awlen   = mst_aw_is_sys ? s_axi_sys_awlen   : s_axi_dma_awlen;
    assign m_pcie_mst_awsize  = mst_aw_is_sys ? 3'b011            : s_axi_dma_awsize;
    assign m_pcie_mst_awburst = mst_aw_is_sys ? s_axi_sys_awburst : s_axi_dma_awburst;

    assign s_axi_dma_awready  = !mst_w_full && !dma_wid_full && !mst_aw_is_sys && (mst_aw_lock || mst_aw_any) && m_pcie_mst_awready;
    assign s_axi_sys_awready  = !mst_w_full && !sys_wid_full &&  mst_aw_is_sys && (mst_aw_lock || mst_aw_any) && m_pcie_mst_awready;

    wire mst_aw_fire = m_pcie_mst_awvalid && m_pcie_mst_awready;

    // W-channel mux strictly following AW-order FIFO
    logic mst_w_mid_burst;
    logic mst_w_lane_q;
    wire  mst_w_owner_sys = mst_w_fifo_sys[mst_w_rd[FIFO_AW-1:0]];
    wire  mst_w_lane_eff  = mst_w_mid_burst ? mst_w_lane_q : mst_w_fifo_lane[mst_w_rd[FIFO_AW-1:0]];

    assign m_pcie_mst_wvalid = !mst_w_empty && (mst_w_owner_sys ? s_axi_sys_wvalid : s_axi_dma_wvalid);
    assign m_pcie_mst_wdata  = mst_w_owner_sys
                             ? (mst_w_lane_eff ? {s_axi_sys_wdata, 64'd0} : {64'd0, s_axi_sys_wdata})
                             : s_axi_dma_wdata;
    assign m_pcie_mst_wstrb  = mst_w_owner_sys
                             ? (mst_w_lane_eff ? {s_axi_sys_wstrb, 8'h00} : {8'h00, s_axi_sys_wstrb})
                             : s_axi_dma_wstrb;
    assign m_pcie_mst_wlast  = mst_w_owner_sys ? s_axi_sys_wlast : s_axi_dma_wlast;

    assign s_axi_dma_wready  = !mst_w_empty && !mst_w_owner_sys && m_pcie_mst_wready;
    assign s_axi_sys_wready  = !mst_w_empty &&  mst_w_owner_sys && m_pcie_mst_wready;

    wire mst_w_fire = m_pcie_mst_wvalid && m_pcie_mst_wready;

    // B-channel demux
    assign s_axi_dma_bvalid  = m_pcie_mst_bvalid && !m_pcie_mst_bid[3];
    assign s_axi_dma_bid     = dma_wid_fifo[dma_wid_rd[FIFO_AW-1:0]];
    assign s_axi_dma_bresp   = m_pcie_mst_bresp;

    assign s_axi_sys_bvalid  = m_pcie_mst_bvalid &&  m_pcie_mst_bid[3];
    assign s_axi_sys_bid     = sys_wid_fifo[sys_wid_rd[FIFO_AW-1:0]];
    assign s_axi_sys_bresp   = m_pcie_mst_bresp;

    assign m_pcie_mst_bready = m_pcie_mst_bid[3] ? s_axi_sys_bready : s_axi_dma_bready;

    // =========================================================================
    // 4. MSI/MSI-X Interrupt Aggregation & FLR Pulse Extraction
    // =========================================================================
    assign pcie_irq_vec = {irq_misc, irq_wdog, irq_dma, irq_dc};

    logic [3:0] irq_prev;
    logic [3:0] msi_pend;
    logic [2:0] msi_vec_comb;
    logic       msi_any_pend;

    always_comb begin
        msi_any_pend = (msi_pend != 4'b0000);
        if (msi_pend[0])      msi_vec_comb = 3'd0; // DC
        else if (msi_pend[1]) msi_vec_comb = 3'd1; // SG_DMA
        else if (msi_pend[2]) msi_vec_comb = 3'd2; // WDOG
        else                  msi_vec_comb = 3'd3; // MISC
    end

    assign pcie_msi_req = msi_any_pend;
    assign pcie_msi_vec = msi_vec_comb;

    // FLR Synchronizer + Rising Edge Pulse + Drain Counter
    logic flr_sync;
    logic flr_sync_d;
    logic [7:0] flr_drain_cnt;
    logic       flr_done_q;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_flr_sync (
        .clk   (clk),
        .rst_n (rst_n),
        .d     (pcie_flr_active),
        .q     (flr_sync)
    );

    assign pcie_flr_rst_pulse = flr_sync && !flr_sync_d;
    assign pcie_flr_done      = flr_done_q;

    // Suppress unused signal warnings for Verilator -Wall
    wire unused_ok = &{1'b0,
        s_pcie_bar2_awlen, s_pcie_bar2_awburst, s_pcie_bar2_arburst,
        m_axi_vram_rid, m_axi_vram_bid,
        s_axi_sys_arsize, s_axi_sys_awsize,
        m_pcie_mst_rid[2:0], m_pcie_mst_bid[2:0]
    };

    // =========================================================================
    // 5. Sequential Logic
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // BAR2 Write
            b2w_state      <= B2W_IDLE;
            b2w_id_q       <= 4'd0;
            b2w_addr_q     <= 16'd0;
            b2w_size_q     <= 3'd2;
            b2w_hi_data_q  <= 32'd0;
            b2w_hi_strb_q  <= 4'd0;
            b2w_wlast_q    <= 1'b0;
            b2w_bresp_q    <= 2'b00;
            b2w_do_hi_q    <= 1'b0;
            b2w_aw_v       <= 1'b0;
            b2w_w_v        <= 1'b0;
            b2w_csr_addr_q <= 16'd0;
            b2w_csr_data_q <= 32'd0;
            b2w_csr_strb_q <= 4'd0;

            // BAR2 Read
            b2r_state      <= B2R_IDLE;
            b2r_id_q       <= 4'd0;
            b2r_addr_q     <= 16'd0;
            b2r_rem_q      <= 8'd0;
            b2r_size_q     <= 3'd2;
            b2r_ar_v       <= 1'b0;
            b2r_csr_addr_q <= 16'd0;
            b2r_rdata_q    <= 64'd0;
            b2r_rresp_q    <= 2'b00;

            // BAR4 ID FIFOs
            b4_rid_wr      <= '0;
            b4_rid_rd      <= '0;
            b4_wid_wr      <= '0;
            b4_wid_rd      <= '0;

            // Master Arbiters & Tracking FIFOs
            dma_rid_wr      <= '0;
            dma_rid_rd      <= '0;
            sys_rid_wr      <= '0;
            sys_rid_rd      <= '0;
            mst_ar_lock     <= 1'b0;
            mst_ar_locked_sys <= 1'b0;
            mst_ar_rr_sys   <= 1'b0;
            sys_r_mid_burst <= 1'b0;
            sys_r_lane_q    <= 1'b0;

            mst_w_wr        <= '0;
            mst_w_rd        <= '0;
            dma_wid_wr      <= '0;
            dma_wid_rd      <= '0;
            sys_wid_wr      <= '0;
            sys_wid_rd      <= '0;
            mst_aw_lock     <= 1'b0;
            mst_aw_locked_sys <= 1'b0;
            mst_aw_rr_sys   <= 1'b0;
            mst_w_mid_burst <= 1'b0;
            mst_w_lane_q    <= 1'b0;

            // MSI & FLR
            irq_prev        <= 4'b0000;
            msi_pend        <= 4'b0000;
            flr_sync_d      <= 1'b0;
            flr_drain_cnt   <= 8'd0;
            flr_done_q      <= 1'b0;
        end else begin
            // -----------------------------------------------------------------
            // BAR2 Write FSM
            // -----------------------------------------------------------------
            case (b2w_state)
                B2W_IDLE: begin
                    if (s_pcie_bar2_awvalid) begin
                        b2w_id_q    <= s_pcie_bar2_awid;
                        b2w_addr_q  <= s_pcie_bar2_awaddr;
                        b2w_size_q  <= s_pcie_bar2_awsize;
                        b2w_bresp_q <= 2'b00;
                        b2w_state   <= B2W_DATA;
                    end
                end
                B2W_DATA: begin
                    if (s_pcie_bar2_wvalid) begin
                        b2w_hi_data_q <= s_pcie_bar2_wdata[63:32];
                        b2w_hi_strb_q <= s_pcie_bar2_wstrb[7:4];
                        b2w_wlast_q   <= s_pcie_bar2_wlast;

                        if ((s_pcie_bar2_wstrb[3:0] != 4'h0) && (s_pcie_bar2_wstrb[7:4] != 4'h0)) begin
                            // 64-bit QWORD write -> two 32-bit CSR writes
                            b2w_csr_addr_q <= {b2w_addr_q[15:3], 3'b000};
                            b2w_csr_data_q <= s_pcie_bar2_wdata[31:0];
                            b2w_csr_strb_q <= s_pcie_bar2_wstrb[3:0];
                            b2w_do_hi_q    <= 1'b1;
                        end else if (s_pcie_bar2_wstrb[7:4] != 4'h0) begin
                            // Upper 32-bit lane only
                            b2w_csr_addr_q <= {b2w_addr_q[15:3], 3'b100};
                            b2w_csr_data_q <= s_pcie_bar2_wdata[63:32];
                            b2w_csr_strb_q <= s_pcie_bar2_wstrb[7:4];
                            b2w_do_hi_q    <= 1'b0;
                        end else begin
                            // Lower 32-bit lane (or zero-strobe write at b2w_addr_q)
                            b2w_csr_addr_q <= {b2w_addr_q[15:2], 2'b00};
                            b2w_csr_data_q <= b2w_addr_q[2] ? s_pcie_bar2_wdata[63:32] : s_pcie_bar2_wdata[31:0];
                            b2w_csr_strb_q <= b2w_addr_q[2] ? s_pcie_bar2_wstrb[7:4]   : s_pcie_bar2_wstrb[3:0];
                            b2w_do_hi_q    <= 1'b0;
                        end
                        b2w_aw_v  <= 1'b1;
                        b2w_w_v   <= 1'b1;
                        b2w_state <= B2W_AXI_0;
                    end
                end
                B2W_AXI_0: begin
                    if (b2w_aw_v && m_axil_csr_awready) b2w_aw_v <= 1'b0;
                    if (b2w_w_v  && m_axil_csr_wready)  b2w_w_v  <= 1'b0;
                    if (m_axil_csr_bvalid) begin
                        b2w_bresp_q <= b2w_bresp_q | m_axil_csr_bresp;
                        if (b2w_do_hi_q) begin
                            b2w_csr_addr_q <= {b2w_addr_q[15:3], 3'b100};
                            b2w_csr_data_q <= b2w_hi_data_q;
                            b2w_csr_strb_q <= b2w_hi_strb_q;
                            b2w_aw_v       <= 1'b1;
                            b2w_w_v        <= 1'b1;
                            b2w_state      <= B2W_AXI_1;
                        end else if (b2w_wlast_q) begin
                            b2w_state <= B2W_RESP;
                        end else begin
                            b2w_addr_q <= b2w_addr_q + (b2w_size_q == 3'b011 ? 16'd8 : 16'd4);
                            b2w_state  <= B2W_DATA;
                        end
                    end
                end
                B2W_AXI_1: begin
                    if (b2w_aw_v && m_axil_csr_awready) b2w_aw_v <= 1'b0;
                    if (b2w_w_v  && m_axil_csr_wready)  b2w_w_v  <= 1'b0;
                    if (m_axil_csr_bvalid) begin
                        b2w_bresp_q <= b2w_bresp_q | m_axil_csr_bresp;
                        if (b2w_wlast_q) begin
                            b2w_state <= B2W_RESP;
                        end else begin
                            b2w_addr_q <= b2w_addr_q + 16'd8;
                            b2w_state  <= B2W_DATA;
                        end
                    end
                end
                B2W_RESP: begin
                    if (s_pcie_bar2_bready) begin
                        b2w_state <= B2W_IDLE;
                    end
                end
                default: b2w_state <= B2W_IDLE;
            endcase

            // -----------------------------------------------------------------
            // BAR2 Read FSM
            // -----------------------------------------------------------------
            case (b2r_state)
                B2R_IDLE: begin
                    if (s_pcie_bar2_arvalid) begin
                        b2r_id_q       <= s_pcie_bar2_arid;
                        b2r_addr_q     <= s_pcie_bar2_araddr;
                        b2r_rem_q      <= s_pcie_bar2_arlen;
                        b2r_size_q     <= s_pcie_bar2_arsize;
                        b2r_rresp_q    <= 2'b00;
                        b2r_csr_addr_q <= (s_pcie_bar2_arsize == 3'b011)
                                        ? {s_pcie_bar2_araddr[15:3], 3'b000}
                                        : {s_pcie_bar2_araddr[15:2], 2'b00};
                        b2r_ar_v       <= 1'b1;
                        b2r_state      <= B2R_AXI_0;
                    end
                end
                B2R_AXI_0: begin
                    if (b2r_ar_v && m_axil_csr_arready) b2r_ar_v <= 1'b0;
                    if (m_axil_csr_rvalid) begin
                        b2r_rresp_q <= m_axil_csr_rresp;
                        if (b2r_size_q == 3'b011) begin
                            b2r_rdata_q[31:0] <= m_axil_csr_rdata;
                            b2r_csr_addr_q    <= {b2r_addr_q[15:3], 3'b100};
                            b2r_ar_v          <= 1'b1;
                            b2r_state         <= B2R_AXI_1;
                        end else begin
                            // Replicate 32-bit DWORD onto both 32-bit lanes
                            b2r_rdata_q <= {m_axil_csr_rdata, m_axil_csr_rdata};
                            b2r_state   <= B2R_SEND;
                        end
                    end
                end
                B2R_AXI_1: begin
                    if (b2r_ar_v && m_axil_csr_arready) b2r_ar_v <= 1'b0;
                    if (m_axil_csr_rvalid) begin
                        b2r_rdata_q[63:32] <= m_axil_csr_rdata;
                        b2r_rresp_q        <= b2r_rresp_q | m_axil_csr_rresp;
                        b2r_state          <= B2R_SEND;
                    end
                end
                B2R_SEND: begin
                    if (s_pcie_bar2_rready) begin
                        if (b2r_rem_q == 8'd0) begin
                            b2r_state <= B2R_IDLE;
                        end else begin
                            logic [15:0] next_a;
                            next_a         = b2r_addr_q + (b2r_size_q == 3'b011 ? 16'd8 : 16'd4);
                            b2r_addr_q     <= next_a;
                            b2r_rem_q      <= b2r_rem_q - 8'd1;
                            b2r_csr_addr_q <= (b2r_size_q == 3'b011)
                                            ? {next_a[15:3], 3'b000}
                                            : {next_a[15:2], 2'b00};
                            b2r_ar_v       <= 1'b1;
                            b2r_state      <= B2R_AXI_0;
                        end
                    end
                end
                default: b2r_state <= B2R_IDLE;
            endcase

            // -----------------------------------------------------------------
            // BAR4 ID-Preservation FIFOs
            // -----------------------------------------------------------------
            if (s_pcie_bar4_arvalid && s_pcie_bar4_arready) begin
                b4_rid_fifo[b4_rid_wr[FIFO_AW-1:0]] <= s_pcie_bar4_arid;
                b4_rid_wr <= b4_rid_wr + {{FIFO_AW{1'b0}}, 1'b1};
            end
            if (s_pcie_bar4_rvalid && s_pcie_bar4_rready && s_pcie_bar4_rlast) begin
                b4_rid_rd <= b4_rid_rd + {{FIFO_AW{1'b0}}, 1'b1};
            end

            if (s_pcie_bar4_awvalid && s_pcie_bar4_awready) begin
                b4_wid_fifo[b4_wid_wr[FIFO_AW-1:0]] <= s_pcie_bar4_awid;
                b4_wid_wr <= b4_wid_wr + {{FIFO_AW{1'b0}}, 1'b1};
            end
            if (s_pcie_bar4_bvalid && s_pcie_bar4_bready) begin
                b4_wid_rd <= b4_wid_rd + {{FIFO_AW{1'b0}}, 1'b1};
            end

            // -----------------------------------------------------------------
            // PCIe Master Read Arbiter & Lane Tracking
            // -----------------------------------------------------------------
            if (mst_ar_fire) begin
                mst_ar_lock   <= 1'b0;
                mst_ar_rr_sys <= ~mst_ar_is_sys;
                if (mst_ar_is_sys) begin
                    sys_rid_fifo[sys_rid_wr[FIFO_AW-1:0]]   <= s_axi_sys_arid;
                    sys_rlane_fifo[sys_rid_wr[FIFO_AW-1:0]] <= s_axi_sys_araddr[3];
                    sys_rid_wr <= sys_rid_wr + {{FIFO_AW{1'b0}}, 1'b1};
                end else begin
                    dma_rid_fifo[dma_rid_wr[FIFO_AW-1:0]]   <= s_axi_dma_arid;
                    dma_rid_wr <= dma_rid_wr + {{FIFO_AW{1'b0}}, 1'b1};
                end
            end else if (!mst_ar_lock && m_pcie_mst_arvalid && !m_pcie_mst_arready) begin
                mst_ar_lock       <= 1'b1;
                mst_ar_locked_sys <= mst_ar_sel_comb;
            end

            if (mst_r_to_dma && s_axi_dma_rready && m_pcie_mst_rlast) begin
                dma_rid_rd <= dma_rid_rd + {{FIFO_AW{1'b0}}, 1'b1};
            end
            if (mst_r_to_sys && s_axi_sys_rready) begin
                if (m_pcie_mst_rlast) begin
                    sys_r_mid_burst <= 1'b0;
                    sys_rid_rd      <= sys_rid_rd + {{FIFO_AW{1'b0}}, 1'b1};
                end else begin
                    sys_r_mid_burst <= 1'b1;
                    sys_r_lane_q    <= ~sys_r_lane_eff;
                end
            end

            // -----------------------------------------------------------------
            // PCIe Master Write Arbiter & Narrow Lane Tracking
            // -----------------------------------------------------------------
            if (mst_aw_fire) begin
                mst_aw_lock   <= 1'b0;
                mst_aw_rr_sys <= ~mst_aw_is_sys;
                mst_w_fifo_sys[mst_w_wr[FIFO_AW-1:0]]  <= mst_aw_is_sys;
                mst_w_fifo_lane[mst_w_wr[FIFO_AW-1:0]] <= s_axi_sys_awaddr[3];
                mst_w_wr <= mst_w_wr + {{FIFO_AW{1'b0}}, 1'b1};
                if (mst_aw_is_sys) begin
                    sys_wid_fifo[sys_wid_wr[FIFO_AW-1:0]] <= s_axi_sys_awid;
                    sys_wid_wr <= sys_wid_wr + {{FIFO_AW{1'b0}}, 1'b1};
                end else begin
                    dma_wid_fifo[dma_wid_wr[FIFO_AW-1:0]] <= s_axi_dma_awid;
                    dma_wid_wr <= dma_wid_wr + {{FIFO_AW{1'b0}}, 1'b1};
                end
            end else if (!mst_aw_lock && m_pcie_mst_awvalid && !m_pcie_mst_awready) begin
                mst_aw_lock       <= 1'b1;
                mst_aw_locked_sys <= mst_aw_sel_comb;
            end

            if (mst_w_fire) begin
                if (m_pcie_mst_wlast) begin
                    mst_w_mid_burst <= 1'b0;
                    mst_w_rd        <= mst_w_rd + {{FIFO_AW{1'b0}}, 1'b1};
                end else if (mst_w_owner_sys) begin
                    mst_w_mid_burst <= 1'b1;
                    mst_w_lane_q    <= ~mst_w_lane_eff;
                end
            end

            if (s_axi_dma_bvalid && s_axi_dma_bready) begin
                dma_wid_rd <= dma_wid_rd + {{FIFO_AW{1'b0}}, 1'b1};
            end
            if (s_axi_sys_bvalid && s_axi_sys_bready) begin
                sys_wid_rd <= sys_wid_rd + {{FIFO_AW{1'b0}}, 1'b1};
            end

            // -----------------------------------------------------------------
            // MSI Vector Latching & FLR Pulse / Done Handshake
            // -----------------------------------------------------------------
            irq_prev <= pcie_irq_vec;
            begin
                logic [3:0] rise_mask;
                logic [3:0] clr_mask;
                rise_mask = pcie_irq_vec & ~irq_prev;
                clr_mask  = 4'b0000;
                if (pcie_msi_req && pcie_msi_ack) begin
                    clr_mask = (4'b0001 << msi_vec_comb[1:0]);
                end
                msi_pend <= (msi_pend & ~clr_mask) | rise_mask;
            end

            flr_sync_d <= flr_sync;
            if (!flr_sync) begin
                flr_drain_cnt <= 8'd0;
                flr_done_q    <= 1'b0;
            end else if (flr_drain_cnt < FLR_DRAIN_CYCLES[7:0]) begin
                flr_drain_cnt <= flr_drain_cnt + 8'd1;
                flr_done_q    <= 1'b0;
            end else begin
                flr_done_q    <= 1'b1;
            end
        end
    end
endmodule
