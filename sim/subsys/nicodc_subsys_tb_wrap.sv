// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_subsys_tb_wrap.sv
// Comprehensive Verification Harness instantiating ALL 5 standalone ASIC Host & Dual-Memory
// Subsystem modules:
//   Subsystem A (Integrated PCIe + SG DMA + Dual-Mode Xbar + Local VRAM Stub Ctrl + Ext VRAM):
//     - nicodc_host_pcie_adapt (BAR2->CSR, BAR4->VRAM, dma_host+sys_mem->PCIe Master, MSI/FLR)
//     - nicodc_sg_dma_axi      (Bidirectional Pull/Push AXI4 SG DMA + SG_DMA CSR block)
//     - nicodc_chip_xbar       (Dual-mode LOCAL_VRAM / SYS_DIRECT crossbar + urgent DC priority)
//     - nicodc_vram_stub_ctrl  (64-bit AXI4 -> 16-bit ADMUX external VRAM bridge)
//     - nicodc_ext_vram_model  (256 KiB external 16-bit burst memory with wait-state injection)
//   Subsystem B (ICS55 24-pin Source-Synchronous Host Parallel Bus Bridge):
//     - nicodc_host_par_bridge (async hb_clk <-> clk: CSR, VRAM burst, Direct SysMem R/W, IRQ)

module nicodc_subsys_tb_wrap (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         hb_clk,
    input  logic         hb_rst_n,

    // ---- Subsystem A: PCIe BAR2 Slave (64-bit AXI4) ----
    input  logic         bar2_awvalid,
    output logic         bar2_awready,
    input  logic [3:0]   bar2_awid,
    input  logic [15:0]  bar2_awaddr,
    input  logic [7:0]   bar2_awlen,
    input  logic [2:0]   bar2_awsize,
    input  logic [1:0]   bar2_awburst,
    input  logic         bar2_wvalid,
    output logic         bar2_wready,
    input  logic [63:0]  bar2_wdata,
    input  logic [7:0]   bar2_wstrb,
    input  logic         bar2_wlast,
    output logic         bar2_bvalid,
    input  logic         bar2_bready,
    output logic [3:0]   bar2_bid,
    output logic [1:0]   bar2_bresp,

    input  logic         bar2_arvalid,
    output logic         bar2_arready,
    input  logic [3:0]   bar2_arid,
    input  logic [15:0]  bar2_araddr,
    input  logic [7:0]   bar2_arlen,
    input  logic [2:0]   bar2_arsize,
    input  logic [1:0]   bar2_arburst,
    output logic         bar2_rvalid,
    input  logic         bar2_rready,
    output logic [3:0]   bar2_rid,
    output logic [63:0]  bar2_rdata,
    output logic [1:0]   bar2_rresp,
    output logic         bar2_rlast,

    // ---- Subsystem A: PCIe BAR4 Slave (64-bit AXI4 VRAM Window) ----
    input  logic         bar4_awvalid,
    output logic         bar4_awready,
    input  logic [3:0]   bar4_awid,
    input  logic [31:0]  bar4_awaddr,
    input  logic [7:0]   bar4_awlen,
    input  logic [2:0]   bar4_awsize,
    input  logic [1:0]   bar4_awburst,
    input  logic         bar4_wvalid,
    output logic         bar4_wready,
    input  logic [63:0]  bar4_wdata,
    input  logic [7:0]   bar4_wstrb,
    input  logic         bar4_wlast,
    output logic         bar4_bvalid,
    input  logic         bar4_bready,
    output logic [3:0]   bar4_bid,
    output logic [1:0]   bar4_bresp,

    input  logic         bar4_arvalid,
    output logic         bar4_arready,
    input  logic [3:0]   bar4_arid,
    input  logic [31:0]  bar4_araddr,
    input  logic [7:0]   bar4_arlen,
    input  logic [2:0]   bar4_arsize,
    input  logic [1:0]   bar4_arburst,
    output logic         bar4_rvalid,
    input  logic         bar4_rready,
    output logic [3:0]   bar4_rid,
    output logic [63:0]  bar4_rdata,
    output logic [1:0]   bar4_rresp,
    output logic         bar4_rlast,

    // ---- Subsystem A: PCIe Master -> TB Host System Memory (128-bit AXI4) ----
    output logic         pcie_mst_arvalid,
    input  logic         pcie_mst_arready,
    output logic [3:0]   pcie_mst_arid,
    output logic [47:0]  pcie_mst_araddr,
    output logic [7:0]   pcie_mst_arlen,
    output logic [2:0]   pcie_mst_arsize,
    output logic [1:0]   pcie_mst_arburst,
    output logic [3:0]   pcie_mst_arqos,
    input  logic         pcie_mst_rvalid,
    output logic         pcie_mst_rready,
    input  logic [3:0]   pcie_mst_rid,
    input  logic [127:0] pcie_mst_rdata,
    input  logic [1:0]   pcie_mst_rresp,
    input  logic         pcie_mst_rlast,

    output logic         pcie_mst_awvalid,
    input  logic         pcie_mst_awready,
    output logic [3:0]   pcie_mst_awid,
    output logic [47:0]  pcie_mst_awaddr,
    output logic [7:0]   pcie_mst_awlen,
    output logic [2:0]   pcie_mst_awsize,
    output logic [1:0]   pcie_mst_awburst,
    output logic         pcie_mst_wvalid,
    input  logic         pcie_mst_wready,
    output logic [127:0] pcie_mst_wdata,
    output logic [15:0]  pcie_mst_wstrb,
    output logic         pcie_mst_wlast,
    input  logic         pcie_mst_bvalid,
    output logic         pcie_mst_bready,
    input  logic [3:0]   pcie_mst_bid,
    input  logic [1:0]   pcie_mst_bresp,

    // ---- Subsystem A: Simulated DC Read & Writeback Masters ----
    input  logic         dc_rd_arvalid,
    output logic         dc_rd_arready,
    input  logic [1:0]   dc_rd_arid,
    input  logic [47:0]  dc_rd_araddr,
    input  logic [7:0]   dc_rd_arlen,
    input  logic [2:0]   dc_rd_arsize,
    input  logic [1:0]   dc_rd_arburst,
    input  logic [3:0]   dc_rd_arqos,
    output logic         dc_rd_rvalid,
    input  logic         dc_rd_rready,
    output logic [1:0]   dc_rd_rid,
    output logic [63:0]  dc_rd_rdata,
    output logic         dc_rd_rlast,
    output logic [1:0]   dc_rd_rresp,

    input  logic         dc_wb_awvalid,
    output logic         dc_wb_awready,
    input  logic [47:0]  dc_wb_awaddr,
    input  logic [7:0]   dc_wb_awlen,
    input  logic [2:0]   dc_wb_awsize,
    input  logic [1:0]   dc_wb_awburst,
    input  logic         dc_wb_wvalid,
    output logic         dc_wb_wready,
    input  logic [63:0]  dc_wb_wdata,
    input  logic [7:0]   dc_wb_wstrb,
    input  logic         dc_wb_wlast,
    output logic         dc_wb_bvalid,
    input  logic         dc_wb_bready,
    output logic [1:0]   dc_wb_bresp,

    // ---- Subsystem A: IRQ / FLR / Ext VRAM TB Controls ----
    input  logic         irq_dc,
    input  logic         irq_wdog,
    input  logic         irq_misc,
    output logic         dma_irq_out,
    output logic [3:0]   pcie_irq_vec,
    output logic         pcie_msi_req,
    output logic [2:0]   pcie_msi_vec,
    input  logic         pcie_msi_ack,
    input  logic         pcie_flr_active,
    output logic         pcie_flr_rst_pulse,
    output logic         pcie_flr_done,
    output logic         mem_route_rd_out,
    output logic         mem_route_wb_out,
    output logic         urgent_boost_out,
    output logic [3:0]   xbar_vram_arqos_obs,
    output logic         xbar_vram_arvalid_obs,
    output logic         xbar_vram_arready_obs,
    output logic [3:0]   xbar_vram_arid_obs,

    input  logic         ext_vram_wait_en,
    input  logic         ext_vram_tb_wr_en,
    input  logic [31:0]  ext_vram_tb_addr,
    input  logic [63:0]  ext_vram_tb_wdata,
    output logic [63:0]  ext_vram_tb_rdata,

    // ---- Subsystem B: 24-pin Host Parallel Bus Bridge ----
    input  logic         hb_cs_n,
    input  logic         hb_wr,
    input  logic         hb_valid,
    output logic         hb_ready,
    input  logic         hb_last,
    input  logic [15:0]  hb_addr_or_data_in,
    output logic [15:0]  hb_data_out,
    output logic         hb_oe,
    output logic         hb_irq_n,
    input  logic         par_irq_in,

    // Subsystem B: Direct AXI4-Lite CSR Responder Hook
    output logic         par_csr_awvalid,
    input  logic         par_csr_awready,
    output logic [15:0]  par_csr_awaddr,
    output logic         par_csr_wvalid,
    input  logic         par_csr_wready,
    output logic [31:0]  par_csr_wdata,
    output logic [3:0]   par_csr_wstrb,
    input  logic         par_csr_bvalid,
    output logic         par_csr_bready,
    input  logic [1:0]   par_csr_bresp,
    output logic         par_csr_arvalid,
    input  logic         par_csr_arready,
    output logic [15:0]  par_csr_araddr,
    input  logic         par_csr_rvalid,
    output logic         par_csr_rready,
    input  logic [31:0]  par_csr_rdata,
    input  logic [1:0]   par_csr_rresp,

    // Subsystem B: Direct 64-bit VRAM Responder Hook
    output logic         par_vram_arvalid,
    input  logic         par_vram_arready,
    output logic [1:0]   par_vram_arid,
    output logic [31:0]  par_vram_araddr,
    output logic [7:0]   par_vram_arlen,
    output logic [2:0]   par_vram_arsize,
    output logic [1:0]   par_vram_arburst,
    input  logic         par_vram_rvalid,
    output logic         par_vram_rready,
    input  logic [1:0]   par_vram_rid,
    input  logic [63:0]  par_vram_rdata,
    input  logic [1:0]   par_vram_rresp,
    input  logic         par_vram_rlast,
    output logic         par_vram_awvalid,
    input  logic         par_vram_awready,
    output logic [1:0]   par_vram_awid,
    output logic [31:0]  par_vram_awaddr,
    output logic [7:0]   par_vram_awlen,
    output logic [2:0]   par_vram_awsize,
    output logic [1:0]   par_vram_awburst,
    output logic         par_vram_wvalid,
    input  logic         par_vram_wready,
    output logic [63:0]  par_vram_wdata,
    output logic [7:0]   par_vram_wstrb,
    output logic         par_vram_wlast,
    input  logic         par_vram_bvalid,
    output logic         par_vram_bready,
    input  logic [1:0]   par_vram_bid,
    input  logic [1:0]   par_vram_bresp,

    // Subsystem B: Chip -> Host Direct SysMem Slave Driver
    input  logic         par_sys_arvalid,
    output logic         par_sys_arready,
    input  logic [3:0]   par_sys_arid,
    input  logic [47:0]  par_sys_araddr,
    input  logic [7:0]   par_sys_arlen,
    input  logic [2:0]   par_sys_arsize,
    input  logic [1:0]   par_sys_arburst,
    input  logic [3:0]   par_sys_arqos,
    output logic         par_sys_rvalid,
    input  logic         par_sys_rready,
    output logic [3:0]   par_sys_rid,
    output logic [63:0]  par_sys_rdata,
    output logic [1:0]   par_sys_rresp,
    output logic         par_sys_rlast,
    input  logic         par_sys_awvalid,
    output logic         par_sys_awready,
    input  logic [3:0]   par_sys_awid,
    input  logic [47:0]  par_sys_awaddr,
    input  logic [7:0]   par_sys_awlen,
    input  logic [2:0]   par_sys_awsize,
    input  logic [1:0]   par_sys_awburst,
    input  logic         par_sys_wvalid,
    output logic         par_sys_wready,
    input  logic [63:0]  par_sys_wdata,
    input  logic [7:0]   par_sys_wstrb,
    input  logic         par_sys_wlast,
    output logic         par_sys_bvalid,
    input  logic         par_sys_bready,
    output logic [3:0]   par_sys_bid,
    output logic [1:0]   par_sys_bresp
);
    // =========================================================================
    // Subsystem A Interconnect Wires
    // =========================================================================
    logic        csr_awvalid, csr_awready, csr_wvalid, csr_wready, csr_bvalid, csr_bready;
    logic [15:0] csr_awaddr, csr_araddr;
    logic [31:0] csr_wdata, csr_rdata;
    logic [3:0]  csr_wstrb;
    logic [1:0]  csr_bresp, csr_rresp;
    logic        csr_arvalid, csr_arready, csr_rvalid, csr_rready;

    logic        hv_arvalid, hv_arready, hv_rvalid, hv_rready, hv_rlast;
    logic [1:0]  hv_arid, hv_rid, hv_arburst, hv_rresp;
    logic [31:0] hv_araddr;
    logic [7:0]  hv_arlen;
    logic [2:0]  hv_arsize;
    logic [63:0] hv_rdata;
    logic        hv_awvalid, hv_awready, hv_wvalid, hv_wready, hv_wlast, hv_bvalid, hv_bready;
    logic [1:0]  hv_awid, hv_bid, hv_awburst, hv_bresp;
    logic [31:0] hv_awaddr;
    logic [7:0]  hv_awlen, hv_wstrb;
    logic [2:0]  hv_awsize;
    logic [63:0] hv_wdata;

    logic         dma_h_arvalid, dma_h_arready, dma_h_rvalid, dma_h_rready, dma_h_rlast;
    logic [3:0]   dma_h_arid, dma_h_rid;
    logic [47:0]  dma_h_araddr;
    logic [7:0]   dma_h_arlen;
    logic [2:0]   dma_h_arsize;
    logic [1:0]   dma_h_arburst, dma_h_rresp;
    logic [127:0] dma_h_rdata;
    logic         dma_h_awvalid, dma_h_awready, dma_h_wvalid, dma_h_wready, dma_h_wlast, dma_h_bvalid, dma_h_bready;
    logic [3:0]   dma_h_awid, dma_h_bid;
    logic [47:0]  dma_h_awaddr;
    logic [7:0]   dma_h_awlen;
    logic [2:0]   dma_h_awsize;
    logic [1:0]   dma_h_awburst, dma_h_bresp;
    logic [127:0] dma_h_wdata;
    logic [15:0]  dma_h_wstrb;

    logic         dma_v_arvalid, dma_v_arready, dma_v_rvalid, dma_v_rready, dma_v_rlast;
    logic [3:0]   dma_v_arid, dma_v_rid;
    logic [31:0]  dma_v_araddr;
    logic [7:0]   dma_v_arlen;
    logic [2:0]   dma_v_arsize;
    logic [1:0]   dma_v_arburst, dma_v_rresp;
    logic [127:0] dma_v_rdata;
    logic         dma_v_awvalid, dma_v_awready, dma_v_wvalid, dma_v_wready, dma_v_wlast, dma_v_bvalid, dma_v_bready;
    logic [3:0]   dma_v_awid, dma_v_bid;
    logic [31:0]  dma_v_awaddr;
    logic [7:0]   dma_v_awlen;
    logic [2:0]   dma_v_awsize;
    logic [1:0]   dma_v_awburst, dma_v_bresp;
    logic [127:0] dma_v_wdata;
    logic [15:0]  dma_v_wstrb;

    logic        sys_arvalid, sys_arready, sys_rvalid, sys_rready, sys_rlast;
    logic [3:0]  sys_arid, sys_rid, sys_arqos;
    logic [47:0] sys_araddr;
    logic [7:0]  sys_arlen;
    logic [2:0]  sys_arsize;
    logic [1:0]  sys_arburst, sys_rresp;
    logic [63:0] sys_rdata;
    logic        sys_awvalid, sys_awready, sys_wvalid, sys_wready, sys_wlast, sys_bvalid, sys_bready;
    logic [3:0]  sys_awid, sys_bid;
    logic [47:0] sys_awaddr;
    logic [7:0]  sys_awlen, sys_wstrb;
    logic [2:0]  sys_awsize;
    logic [1:0]  sys_awburst, sys_bresp;
    logic [63:0] sys_wdata;

    logic        vram_arvalid, vram_arready, vram_rvalid, vram_rready, vram_rlast;
    logic [3:0]  vram_arid, vram_rid, vram_arqos;
    logic [31:0] vram_araddr;
    logic [7:0]  vram_arlen;
    logic [2:0]  vram_arsize;
    logic [1:0]  vram_arburst, vram_rresp;
    logic [63:0] vram_rdata;
    logic        vram_awvalid, vram_awready, vram_wvalid, vram_wready, vram_wlast, vram_bvalid, vram_bready;
    logic [3:0]  vram_awid, vram_bid;
    logic [31:0] vram_awaddr;
    logic [7:0]  vram_awlen, vram_wstrb;
    logic [2:0]  vram_awsize;
    logic [1:0]  vram_awburst, vram_bresp;
    logic [63:0] vram_wdata;

    logic        mem_route_rd, mem_route_wb, urgent_boost, dma_irq;
    assign mem_route_rd_out      = mem_route_rd;
    assign mem_route_wb_out      = mem_route_wb;
    assign urgent_boost_out      = urgent_boost;
    assign dma_irq_out           = dma_irq;
    assign xbar_vram_arqos_obs   = vram_arqos;
    assign xbar_vram_arvalid_obs = vram_arvalid;
    assign xbar_vram_arready_obs = vram_arready;
    assign xbar_vram_arid_obs    = vram_arid;

    // External 16-bit ADMUX VRAM bus wires
    logic        ext_cs_n, ext_adv_n, ext_we_n, ext_oe_n, ext_dq_oe, ext_wait;
    logic [15:0] ext_dq_in, ext_dq_out;
    logic [1:0]  ext_be;

    // ---- 1. PCIe Controller IP Adapter ----
    nicodc_host_pcie_adapt u_pcie_adapt (
        .clk                  (clk),
        .rst_n                (rst_n),
        .s_pcie_bar2_awvalid  (bar2_awvalid),
        .s_pcie_bar2_awready  (bar2_awready),
        .s_pcie_bar2_awid     (bar2_awid),
        .s_pcie_bar2_awaddr   (bar2_awaddr),
        .s_pcie_bar2_awlen    (bar2_awlen),
        .s_pcie_bar2_awsize   (bar2_awsize),
        .s_pcie_bar2_awburst  (bar2_awburst),
        .s_pcie_bar2_wvalid   (bar2_wvalid),
        .s_pcie_bar2_wready   (bar2_wready),
        .s_pcie_bar2_wdata    (bar2_wdata),
        .s_pcie_bar2_wstrb    (bar2_wstrb),
        .s_pcie_bar2_wlast    (bar2_wlast),
        .s_pcie_bar2_bvalid   (bar2_bvalid),
        .s_pcie_bar2_bready   (bar2_bready),
        .s_pcie_bar2_bid      (bar2_bid),
        .s_pcie_bar2_bresp    (bar2_bresp),
        .s_pcie_bar2_arvalid  (bar2_arvalid),
        .s_pcie_bar2_arready  (bar2_arready),
        .s_pcie_bar2_arid     (bar2_arid),
        .s_pcie_bar2_araddr   (bar2_araddr),
        .s_pcie_bar2_arlen    (bar2_arlen),
        .s_pcie_bar2_arsize   (bar2_arsize),
        .s_pcie_bar2_arburst  (bar2_arburst),
        .s_pcie_bar2_rvalid   (bar2_rvalid),
        .s_pcie_bar2_rready   (bar2_rready),
        .s_pcie_bar2_rid      (bar2_rid),
        .s_pcie_bar2_rdata    (bar2_rdata),
        .s_pcie_bar2_rresp    (bar2_rresp),
        .s_pcie_bar2_rlast    (bar2_rlast),

        .s_pcie_bar4_awvalid  (bar4_awvalid),
        .s_pcie_bar4_awready  (bar4_awready),
        .s_pcie_bar4_awid     (bar4_awid),
        .s_pcie_bar4_awaddr   (bar4_awaddr),
        .s_pcie_bar4_awlen    (bar4_awlen),
        .s_pcie_bar4_awsize   (bar4_awsize),
        .s_pcie_bar4_awburst  (bar4_awburst),
        .s_pcie_bar4_wvalid   (bar4_wvalid),
        .s_pcie_bar4_wready   (bar4_wready),
        .s_pcie_bar4_wdata    (bar4_wdata),
        .s_pcie_bar4_wstrb    (bar4_wstrb),
        .s_pcie_bar4_wlast    (bar4_wlast),
        .s_pcie_bar4_bvalid   (bar4_bvalid),
        .s_pcie_bar4_bready   (bar4_bready),
        .s_pcie_bar4_bid      (bar4_bid),
        .s_pcie_bar4_bresp    (bar4_bresp),
        .s_pcie_bar4_arvalid  (bar4_arvalid),
        .s_pcie_bar4_arready  (bar4_arready),
        .s_pcie_bar4_arid     (bar4_arid),
        .s_pcie_bar4_araddr   (bar4_araddr),
        .s_pcie_bar4_arlen    (bar4_arlen),
        .s_pcie_bar4_arsize   (bar4_arsize),
        .s_pcie_bar4_arburst  (bar4_arburst),
        .s_pcie_bar4_rvalid   (bar4_rvalid),
        .s_pcie_bar4_rready   (bar4_rready),
        .s_pcie_bar4_rid      (bar4_rid),
        .s_pcie_bar4_rdata    (bar4_rdata),
        .s_pcie_bar4_rresp    (bar4_rresp),
        .s_pcie_bar4_rlast    (bar4_rlast),

        .m_axil_csr_awvalid   (csr_awvalid),
        .m_axil_csr_awready   (csr_awready),
        .m_axil_csr_awaddr    (csr_awaddr),
        .m_axil_csr_wvalid    (csr_wvalid),
        .m_axil_csr_wready    (csr_wready),
        .m_axil_csr_wdata     (csr_wdata),
        .m_axil_csr_wstrb     (csr_wstrb),
        .m_axil_csr_bvalid    (csr_bvalid),
        .m_axil_csr_bready    (csr_bready),
        .m_axil_csr_bresp     (csr_bresp),
        .m_axil_csr_arvalid   (csr_arvalid),
        .m_axil_csr_arready   (csr_arready),
        .m_axil_csr_araddr    (csr_araddr),
        .m_axil_csr_rvalid    (csr_rvalid),
        .m_axil_csr_rready    (csr_rready),
        .m_axil_csr_rdata     (csr_rdata),
        .m_axil_csr_rresp     (csr_rresp),

        .m_axi_vram_awvalid   (hv_awvalid),
        .m_axi_vram_awready   (hv_awready),
        .m_axi_vram_awid      (hv_awid),
        .m_axi_vram_awaddr    (hv_awaddr),
        .m_axi_vram_awlen     (hv_awlen),
        .m_axi_vram_awsize    (hv_awsize),
        .m_axi_vram_awburst   (hv_awburst),
        .m_axi_vram_wvalid    (hv_wvalid),
        .m_axi_vram_wready    (hv_wready),
        .m_axi_vram_wdata     (hv_wdata),
        .m_axi_vram_wstrb     (hv_wstrb),
        .m_axi_vram_wlast     (hv_wlast),
        .m_axi_vram_bvalid    (hv_bvalid),
        .m_axi_vram_bready    (hv_bready),
        .m_axi_vram_bid       (hv_bid),
        .m_axi_vram_bresp     (hv_bresp),
        .m_axi_vram_arvalid   (hv_arvalid),
        .m_axi_vram_arready   (hv_arready),
        .m_axi_vram_arid      (hv_arid),
        .m_axi_vram_araddr    (hv_araddr),
        .m_axi_vram_arlen     (hv_arlen),
        .m_axi_vram_arsize    (hv_arsize),
        .m_axi_vram_arburst   (hv_arburst),
        .m_axi_vram_rvalid    (hv_rvalid),
        .m_axi_vram_rready    (hv_rready),
        .m_axi_vram_rid       (hv_rid),
        .m_axi_vram_rdata     (hv_rdata),
        .m_axi_vram_rresp     (hv_rresp),
        .m_axi_vram_rlast     (hv_rlast),

        .s_axi_dma_arvalid    (dma_h_arvalid),
        .s_axi_dma_arready    (dma_h_arready),
        .s_axi_dma_arid       (dma_h_arid),
        .s_axi_dma_araddr     (dma_h_araddr),
        .s_axi_dma_arlen      (dma_h_arlen),
        .s_axi_dma_arsize     (dma_h_arsize),
        .s_axi_dma_arburst    (dma_h_arburst),
        .s_axi_dma_rvalid     (dma_h_rvalid),
        .s_axi_dma_rready     (dma_h_rready),
        .s_axi_dma_rid        (dma_h_rid),
        .s_axi_dma_rdata      (dma_h_rdata),
        .s_axi_dma_rresp      (dma_h_rresp),
        .s_axi_dma_rlast      (dma_h_rlast),
        .s_axi_dma_awvalid    (dma_h_awvalid),
        .s_axi_dma_awready    (dma_h_awready),
        .s_axi_dma_awid       (dma_h_awid),
        .s_axi_dma_awaddr     (dma_h_awaddr),
        .s_axi_dma_awlen      (dma_h_awlen),
        .s_axi_dma_awsize     (dma_h_awsize),
        .s_axi_dma_awburst    (dma_h_awburst),
        .s_axi_dma_wvalid     (dma_h_wvalid),
        .s_axi_dma_wready     (dma_h_wready),
        .s_axi_dma_wdata      (dma_h_wdata),
        .s_axi_dma_wstrb      (dma_h_wstrb),
        .s_axi_dma_wlast      (dma_h_wlast),
        .s_axi_dma_bvalid     (dma_h_bvalid),
        .s_axi_dma_bready     (dma_h_bready),
        .s_axi_dma_bid        (dma_h_bid),
        .s_axi_dma_bresp      (dma_h_bresp),

        .s_axi_sys_arvalid    (sys_arvalid),
        .s_axi_sys_arready    (sys_arready),
        .s_axi_sys_arid       (sys_arid),
        .s_axi_sys_araddr     (sys_araddr),
        .s_axi_sys_arlen      (sys_arlen),
        .s_axi_sys_arsize     (sys_arsize),
        .s_axi_sys_arburst    (sys_arburst),
        .s_axi_sys_arqos      (sys_arqos),
        .s_axi_sys_rvalid     (sys_rvalid),
        .s_axi_sys_rready     (sys_rready),
        .s_axi_sys_rid        (sys_rid),
        .s_axi_sys_rdata      (sys_rdata),
        .s_axi_sys_rresp      (sys_rresp),
        .s_axi_sys_rlast      (sys_rlast),
        .s_axi_sys_awvalid    (sys_awvalid),
        .s_axi_sys_awready    (sys_awready),
        .s_axi_sys_awid       (sys_awid),
        .s_axi_sys_awaddr     (sys_awaddr),
        .s_axi_sys_awlen      (sys_awlen),
        .s_axi_sys_awsize     (sys_awsize),
        .s_axi_sys_awburst    (sys_awburst),
        .s_axi_sys_wvalid     (sys_wvalid),
        .s_axi_sys_wready     (sys_wready),
        .s_axi_sys_wdata      (sys_wdata),
        .s_axi_sys_wstrb      (sys_wstrb),
        .s_axi_sys_wlast      (sys_wlast),
        .s_axi_sys_bvalid     (sys_bvalid),
        .s_axi_sys_bready     (sys_bready),
        .s_axi_sys_bid        (sys_bid),
        .s_axi_sys_bresp      (sys_bresp),

        .m_pcie_mst_arvalid   (pcie_mst_arvalid),
        .m_pcie_mst_arready   (pcie_mst_arready),
        .m_pcie_mst_arid      (pcie_mst_arid),
        .m_pcie_mst_araddr    (pcie_mst_araddr),
        .m_pcie_mst_arlen     (pcie_mst_arlen),
        .m_pcie_mst_arsize    (pcie_mst_arsize),
        .m_pcie_mst_arburst   (pcie_mst_arburst),
        .m_pcie_mst_arqos     (pcie_mst_arqos),
        .m_pcie_mst_rvalid    (pcie_mst_rvalid),
        .m_pcie_mst_rready    (pcie_mst_rready),
        .m_pcie_mst_rid       (pcie_mst_rid),
        .m_pcie_mst_rdata     (pcie_mst_rdata),
        .m_pcie_mst_rresp     (pcie_mst_rresp),
        .m_pcie_mst_rlast     (pcie_mst_rlast),
        .m_pcie_mst_awvalid   (pcie_mst_awvalid),
        .m_pcie_mst_awready   (pcie_mst_awready),
        .m_pcie_mst_awid      (pcie_mst_awid),
        .m_pcie_mst_awaddr    (pcie_mst_awaddr),
        .m_pcie_mst_awlen     (pcie_mst_awlen),
        .m_pcie_mst_awsize    (pcie_mst_awsize),
        .m_pcie_mst_awburst   (pcie_mst_awburst),
        .m_pcie_mst_wvalid    (pcie_mst_wvalid),
        .m_pcie_mst_wready    (pcie_mst_wready),
        .m_pcie_mst_wdata     (pcie_mst_wdata),
        .m_pcie_mst_wstrb     (pcie_mst_wstrb),
        .m_pcie_mst_wlast     (pcie_mst_wlast),
        .m_pcie_mst_bvalid    (pcie_mst_bvalid),
        .m_pcie_mst_bready    (pcie_mst_bready),
        .m_pcie_mst_bid       (pcie_mst_bid),
        .m_pcie_mst_bresp     (pcie_mst_bresp),

        .irq_dc               (irq_dc),
        .irq_dma              (dma_irq),
        .irq_wdog             (irq_wdog),
        .irq_misc             (irq_misc),
        .pcie_irq_vec         (pcie_irq_vec),
        .pcie_msi_req         (pcie_msi_req),
        .pcie_msi_vec         (pcie_msi_vec),
        .pcie_msi_ack         (pcie_msi_ack),
        .pcie_flr_active      (pcie_flr_active),
        .pcie_flr_rst_pulse   (pcie_flr_rst_pulse),
        .pcie_flr_done        (pcie_flr_done)
    );

    // ---- 2. Bidirectional AXI4 Scatter-Gather DMA Engine ----
    nicodc_sg_dma_axi u_sg_dma (
        .clk                (clk),
        .rst_n              (rst_n),
        .dft_mbist_en       (1'b0),
        .dft_ema            (3'd0),

        .s_axil_awvalid     (csr_awvalid),
        .s_axil_awready     (csr_awready),
        .s_axil_awaddr      (csr_awaddr),
        .s_axil_wvalid      (csr_wvalid),
        .s_axil_wready      (csr_wready),
        .s_axil_wdata       (csr_wdata),
        .s_axil_wstrb       (csr_wstrb),
        .s_axil_bvalid      (csr_bvalid),
        .s_axil_bready      (csr_bready),
        .s_axil_bresp       (csr_bresp),
        .s_axil_arvalid     (csr_arvalid),
        .s_axil_arready     (csr_arready),
        .s_axil_araddr      (csr_araddr),
        .s_axil_rvalid      (csr_rvalid),
        .s_axil_rready      (csr_rready),
        .s_axil_rdata       (csr_rdata),
        .s_axil_rresp       (csr_rresp),

        .mem_route_rd       (mem_route_rd),
        .mem_route_wb       (mem_route_wb),
        .urgent_boost       (urgent_boost),
        .dma_irq            (dma_irq),

        .m_axi_host_arvalid (dma_h_arvalid),
        .m_axi_host_arready (dma_h_arready),
        .m_axi_host_arid    (dma_h_arid),
        .m_axi_host_araddr  (dma_h_araddr),
        .m_axi_host_arlen   (dma_h_arlen),
        .m_axi_host_arsize  (dma_h_arsize),
        .m_axi_host_arburst (dma_h_arburst),
        .m_axi_host_rvalid  (dma_h_rvalid),
        .m_axi_host_rready  (dma_h_rready),
        .m_axi_host_rid     (dma_h_rid),
        .m_axi_host_rdata   (dma_h_rdata),
        .m_axi_host_rresp   (dma_h_rresp),
        .m_axi_host_rlast   (dma_h_rlast),
        .m_axi_host_awvalid (dma_h_awvalid),
        .m_axi_host_awready (dma_h_awready),
        .m_axi_host_awid    (dma_h_awid),
        .m_axi_host_awaddr  (dma_h_awaddr),
        .m_axi_host_awlen   (dma_h_awlen),
        .m_axi_host_awsize  (dma_h_awsize),
        .m_axi_host_awburst (dma_h_awburst),
        .m_axi_host_wvalid  (dma_h_wvalid),
        .m_axi_host_wready  (dma_h_wready),
        .m_axi_host_wdata   (dma_h_wdata),
        .m_axi_host_wstrb   (dma_h_wstrb),
        .m_axi_host_wlast   (dma_h_wlast),
        .m_axi_host_bvalid  (dma_h_bvalid),
        .m_axi_host_bready  (dma_h_bready),
        .m_axi_host_bid     (dma_h_bid),
        .m_axi_host_bresp   (dma_h_bresp),

        .m_axi_vram_arvalid (dma_v_arvalid),
        .m_axi_vram_arready (dma_v_arready),
        .m_axi_vram_arid    (dma_v_arid),
        .m_axi_vram_araddr  (dma_v_araddr),
        .m_axi_vram_arlen   (dma_v_arlen),
        .m_axi_vram_arsize  (dma_v_arsize),
        .m_axi_vram_arburst (dma_v_arburst),
        .m_axi_vram_rvalid  (dma_v_rvalid),
        .m_axi_vram_rready  (dma_v_rready),
        .m_axi_vram_rid     (dma_v_rid),
        .m_axi_vram_rdata   (dma_v_rdata),
        .m_axi_vram_rresp   (dma_v_rresp),
        .m_axi_vram_rlast   (dma_v_rlast),
        .m_axi_vram_awvalid (dma_v_awvalid),
        .m_axi_vram_awready (dma_v_awready),
        .m_axi_vram_awid    (dma_v_awid),
        .m_axi_vram_awaddr  (dma_v_awaddr),
        .m_axi_vram_awlen   (dma_v_awlen),
        .m_axi_vram_awsize  (dma_v_awsize),
        .m_axi_vram_awburst (dma_v_awburst),
        .m_axi_vram_wvalid  (dma_v_wvalid),
        .m_axi_vram_wready  (dma_v_wready),
        .m_axi_vram_wdata   (dma_v_wdata),
        .m_axi_vram_wstrb   (dma_v_wstrb),
        .m_axi_vram_wlast   (dma_v_wlast),
        .m_axi_vram_bvalid  (dma_v_bvalid),
        .m_axi_vram_bready  (dma_v_bready),
        .m_axi_vram_bid     (dma_v_bid),
        .m_axi_vram_bresp   (dma_v_bresp)
    );

    // Unused optional external GPU master outputs (HAS_EXT_GPU_MST=0 in default subsys TB)
    logic        un_gpu_arr, un_gpu_rv, un_gpu_rl, un_gpu_awr, un_gpu_wr, un_gpu_bv;
    logic [3:0]  un_gpu_rid, un_gpu_bid;
    logic [63:0] un_gpu_rd;
    logic [1:0]  un_gpu_rr, un_gpu_br;

    // ---- 3. Dual-Mode Memory Crossbar ----
    nicodc_chip_xbar u_xbar (
        .clk               (clk),
        .rst_n             (rst_n),
        .mem_route_rd      (mem_route_rd),
        .mem_route_wb      (mem_route_wb),
        .urgent_boost      (urgent_boost),

        .dc_rd_arvalid     (dc_rd_arvalid),
        .dc_rd_arready     (dc_rd_arready),
        .dc_rd_arid        (dc_rd_arid),
        .dc_rd_araddr      (dc_rd_araddr),
        .dc_rd_arlen       (dc_rd_arlen),
        .dc_rd_arsize      (dc_rd_arsize),
        .dc_rd_arburst     (dc_rd_arburst),
        .dc_rd_arqos       (dc_rd_arqos),
        .dc_rd_rvalid      (dc_rd_rvalid),
        .dc_rd_rready      (dc_rd_rready),
        .dc_rd_rid         (dc_rd_rid),
        .dc_rd_rdata       (dc_rd_rdata),
        .dc_rd_rlast       (dc_rd_rlast),
        .dc_rd_rresp       (dc_rd_rresp),

        .dc_wb_awvalid     (dc_wb_awvalid),
        .dc_wb_awready     (dc_wb_awready),
        .dc_wb_awaddr      (dc_wb_awaddr),
        .dc_wb_awlen       (dc_wb_awlen),
        .dc_wb_awsize      (dc_wb_awsize),
        .dc_wb_awburst     (dc_wb_awburst),
        .dc_wb_wvalid      (dc_wb_wvalid),
        .dc_wb_wready      (dc_wb_wready),
        .dc_wb_wdata       (dc_wb_wdata),
        .dc_wb_wstrb       (dc_wb_wstrb),
        .dc_wb_wlast       (dc_wb_wlast),
        .dc_wb_bvalid      (dc_wb_bvalid),
        .dc_wb_bready      (dc_wb_bready),
        .dc_wb_bresp       (dc_wb_bresp),

        .dma_vram_arvalid  (dma_v_arvalid),
        .dma_vram_arready  (dma_v_arready),
        .dma_vram_arid     (dma_v_arid),
        .dma_vram_araddr   (dma_v_araddr),
        .dma_vram_arlen    (dma_v_arlen),
        .dma_vram_arsize   (dma_v_arsize),
        .dma_vram_arburst  (dma_v_arburst),
        .dma_vram_rvalid   (dma_v_rvalid),
        .dma_vram_rready   (dma_v_rready),
        .dma_vram_rid      (dma_v_rid),
        .dma_vram_rdata    (dma_v_rdata),
        .dma_vram_rresp    (dma_v_rresp),
        .dma_vram_rlast    (dma_v_rlast),
        .dma_vram_awvalid  (dma_v_awvalid),
        .dma_vram_awready  (dma_v_awready),
        .dma_vram_awid     (dma_v_awid),
        .dma_vram_awaddr   (dma_v_awaddr),
        .dma_vram_awlen    (dma_v_awlen),
        .dma_vram_awsize   (dma_v_awsize),
        .dma_vram_awburst  (dma_v_awburst),
        .dma_vram_wvalid   (dma_v_wvalid),
        .dma_vram_wready   (dma_v_wready),
        .dma_vram_wdata    (dma_v_wdata),
        .dma_vram_wstrb    (dma_v_wstrb),
        .dma_vram_wlast    (dma_v_wlast),
        .dma_vram_bvalid   (dma_v_bvalid),
        .dma_vram_bready   (dma_v_bready),
        .dma_vram_bid      (dma_v_bid),
        .dma_vram_bresp    (dma_v_bresp),

        .host_vram_arvalid (hv_arvalid),
        .host_vram_arready (hv_arready),
        .host_vram_arid    (hv_arid),
        .host_vram_araddr  (hv_araddr),
        .host_vram_arlen   (hv_arlen),
        .host_vram_arsize  (hv_arsize),
        .host_vram_arburst (hv_arburst),
        .host_vram_rvalid  (hv_rvalid),
        .host_vram_rready  (hv_rready),
        .host_vram_rid     (hv_rid),
        .host_vram_rdata   (hv_rdata),
        .host_vram_rresp   (hv_rresp),
        .host_vram_rlast   (hv_rlast),
        .host_vram_awvalid (hv_awvalid),
        .host_vram_awready (hv_awready),
        .host_vram_awid    (hv_awid),
        .host_vram_awaddr  (hv_awaddr),
        .host_vram_awlen   (hv_awlen),
        .host_vram_awsize  (hv_awsize),
        .host_vram_awburst (hv_awburst),
        .host_vram_wvalid  (hv_wvalid),
        .host_vram_wready  (hv_wready),
        .host_vram_wdata   (hv_wdata),
        .host_vram_wstrb   (hv_wstrb),
        .host_vram_wlast   (hv_wlast),
        .host_vram_bvalid  (hv_bvalid),
        .host_vram_bready  (hv_bready),
        .host_vram_bid     (hv_bid),
        .host_vram_bresp   (hv_bresp),

        .gpu_arready       (un_gpu_arr),
        .gpu_rvalid        (un_gpu_rv),
        .gpu_rid           (un_gpu_rid),
        .gpu_rdata         (un_gpu_rd),
        .gpu_rresp         (un_gpu_rr),
        .gpu_rlast         (un_gpu_rl),
        .gpu_awready       (un_gpu_awr),
        .gpu_wready        (un_gpu_wr),
        .gpu_bvalid        (un_gpu_bv),
        .gpu_bid           (un_gpu_bid),
        .gpu_bresp         (un_gpu_br),

        .m_vram_arvalid    (vram_arvalid),
        .m_vram_arready    (vram_arready),
        .m_vram_arid       (vram_arid),
        .m_vram_araddr     (vram_araddr),
        .m_vram_arlen      (vram_arlen),
        .m_vram_arsize     (vram_arsize),
        .m_vram_arburst    (vram_arburst),
        .m_vram_arqos      (vram_arqos),
        .m_vram_rvalid     (vram_rvalid),
        .m_vram_rready     (vram_rready),
        .m_vram_rid        (vram_rid),
        .m_vram_rdata      (vram_rdata),
        .m_vram_rresp      (vram_rresp),
        .m_vram_rlast      (vram_rlast),
        .m_vram_awvalid    (vram_awvalid),
        .m_vram_awready    (vram_awready),
        .m_vram_awid       (vram_awid),
        .m_vram_awaddr     (vram_awaddr),
        .m_vram_awlen      (vram_awlen),
        .m_vram_awsize     (vram_awsize),
        .m_vram_awburst    (vram_awburst),
        .m_vram_wvalid     (vram_wvalid),
        .m_vram_wready     (vram_wready),
        .m_vram_wdata      (vram_wdata),
        .m_vram_wstrb      (vram_wstrb),
        .m_vram_wlast      (vram_wlast),
        .m_vram_bvalid     (vram_bvalid),
        .m_vram_bready     (vram_bready),
        .m_vram_bid        (vram_bid),
        .m_vram_bresp      (vram_bresp),

        .m_sys_mem_arvalid (sys_arvalid),
        .m_sys_mem_arready (sys_arready),
        .m_sys_mem_arid    (sys_arid),
        .m_sys_mem_araddr  (sys_araddr),
        .m_sys_mem_arlen   (sys_arlen),
        .m_sys_mem_arsize  (sys_arsize),
        .m_sys_mem_arburst (sys_arburst),
        .m_sys_mem_arqos   (sys_arqos),
        .m_sys_mem_rvalid  (sys_rvalid),
        .m_sys_mem_rready  (sys_rready),
        .m_sys_mem_rid     (sys_rid),
        .m_sys_mem_rdata   (sys_rdata),
        .m_sys_mem_rresp   (sys_rresp),
        .m_sys_mem_rlast   (sys_rlast),
        .m_sys_mem_awvalid (sys_awvalid),
        .m_sys_mem_awready (sys_awready),
        .m_sys_mem_awid    (sys_awid),
        .m_sys_mem_awaddr  (sys_awaddr),
        .m_sys_mem_awlen   (sys_awlen),
        .m_sys_mem_awsize  (sys_awsize),
        .m_sys_mem_awburst (sys_awburst),
        .m_sys_mem_wvalid  (sys_wvalid),
        .m_sys_mem_wready  (sys_wready),
        .m_sys_mem_wdata   (sys_wdata),
        .m_sys_mem_wstrb   (sys_wstrb),
        .m_sys_mem_wlast   (sys_wlast),
        .m_sys_mem_bvalid  (sys_bvalid),
        .m_sys_mem_bready  (sys_bready),
        .m_sys_mem_bid     (sys_bid),
        .m_sys_mem_bresp   (sys_bresp)
    );

    // ---- 4. Local VRAM Stub Controller + Behavioral 16-bit External Memory ----
    nicodc_vram_stub_ctrl #(
        .ID_W         (4),
        .EXT_DATA_W   (16),
        .READ_LATENCY (2)
    ) u_vram_ctrl (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_arvalid (vram_arvalid),
        .s_axi_arready (vram_arready),
        .s_axi_arid    (vram_arid),
        .s_axi_araddr  (vram_araddr),
        .s_axi_arlen   (vram_arlen),
        .s_axi_arsize  (vram_arsize),
        .s_axi_arburst (vram_arburst),
        .s_axi_arqos   (vram_arqos),
        .s_axi_rvalid  (vram_rvalid),
        .s_axi_rready  (vram_rready),
        .s_axi_rid     (vram_rid),
        .s_axi_rdata   (vram_rdata),
        .s_axi_rresp   (vram_rresp),
        .s_axi_rlast   (vram_rlast),
        .s_axi_awvalid (vram_awvalid),
        .s_axi_awready (vram_awready),
        .s_axi_awid    (vram_awid),
        .s_axi_awaddr  (vram_awaddr),
        .s_axi_awlen   (vram_awlen),
        .s_axi_awsize  (vram_awsize),
        .s_axi_awburst (vram_awburst),
        .s_axi_wvalid  (vram_wvalid),
        .s_axi_wready  (vram_wready),
        .s_axi_wdata   (vram_wdata),
        .s_axi_wstrb   (vram_wstrb),
        .s_axi_wlast   (vram_wlast),
        .s_axi_bvalid  (vram_bvalid),
        .s_axi_bready  (vram_bready),
        .s_axi_bid     (vram_bid),
        .s_axi_bresp   (vram_bresp),

        .mem_cs_n      (ext_cs_n),
        .mem_adv_n     (ext_adv_n),
        .mem_we_n      (ext_we_n),
        .mem_oe_n      (ext_oe_n),
        .mem_dq_in     (ext_dq_in),
        .mem_dq_out    (ext_dq_out),
        .mem_dq_oe     (ext_dq_oe),
        .mem_be        (ext_be),
        .mem_wait      (ext_wait)
    );

    nicodc_ext_vram_model #(
        .MEM_BYTES (262144)
    ) u_ext_vram (
        .clk            (clk),
        .rst_n          (rst_n),
        .mem_cs_n       (ext_cs_n),
        .mem_adv_n      (ext_adv_n),
        .mem_we_n       (ext_we_n),
        .mem_oe_n       (ext_oe_n),
        .mem_dq_in      (ext_dq_in),
        .mem_dq_out     (ext_dq_out),
        .mem_dq_oe      (ext_dq_oe),
        .mem_be         (ext_be),
        .mem_wait       (ext_wait),
        .inject_wait_en (ext_vram_wait_en),
        .tb_wr_en       (ext_vram_tb_wr_en),
        .tb_addr        (ext_vram_tb_addr),
        .tb_wdata       (ext_vram_tb_wdata),
        .tb_rdata       (ext_vram_tb_rdata)
    );

    // =========================================================================
    // Subsystem B: 24-Pin Source-Synchronous Host Parallel Bus Bridge
    // =========================================================================
    nicodc_host_par_bridge #(
        .CDC_FIFO_DEPTH (32)
    ) u_par_bridge (
        .clk                (clk),
        .rst_n              (rst_n),
        .dft_mbist_en       (1'b0),
        .dft_ema            (3'd0),

        .hb_clk             (hb_clk),
        .hb_rst_n           (hb_rst_n),
        .hb_cs_n            (hb_cs_n),
        .hb_wr              (hb_wr),
        .hb_valid           (hb_valid),
        .hb_ready           (hb_ready),
        .hb_last            (hb_last),
        .hb_addr_or_data_in (hb_addr_or_data_in),
        .hb_data_out        (hb_data_out),
        .hb_oe              (hb_oe),
        .hb_irq_n           (hb_irq_n),
        .irq_in             (par_irq_in),

        .m_axil_csr_awvalid (par_csr_awvalid),
        .m_axil_csr_awready (par_csr_awready),
        .m_axil_csr_awaddr  (par_csr_awaddr),
        .m_axil_csr_wvalid  (par_csr_wvalid),
        .m_axil_csr_wready  (par_csr_wready),
        .m_axil_csr_wdata   (par_csr_wdata),
        .m_axil_csr_wstrb   (par_csr_wstrb),
        .m_axil_csr_bvalid  (par_csr_bvalid),
        .m_axil_csr_bready  (par_csr_bready),
        .m_axil_csr_bresp   (par_csr_bresp),
        .m_axil_csr_arvalid (par_csr_arvalid),
        .m_axil_csr_arready (par_csr_arready),
        .m_axil_csr_araddr  (par_csr_araddr),
        .m_axil_csr_rvalid  (par_csr_rvalid),
        .m_axil_csr_rready  (par_csr_rready),
        .m_axil_csr_rdata   (par_csr_rdata),
        .m_axil_csr_rresp   (par_csr_rresp),

        .m_axi_vram_arvalid (par_vram_arvalid),
        .m_axi_vram_arready (par_vram_arready),
        .m_axi_vram_arid    (par_vram_arid),
        .m_axi_vram_araddr  (par_vram_araddr),
        .m_axi_vram_arlen   (par_vram_arlen),
        .m_axi_vram_arsize  (par_vram_arsize),
        .m_axi_vram_arburst (par_vram_arburst),
        .m_axi_vram_rvalid  (par_vram_rvalid),
        .m_axi_vram_rready  (par_vram_rready),
        .m_axi_vram_rid     (par_vram_rid),
        .m_axi_vram_rdata   (par_vram_rdata),
        .m_axi_vram_rresp   (par_vram_rresp),
        .m_axi_vram_rlast   (par_vram_rlast),
        .m_axi_vram_awvalid (par_vram_awvalid),
        .m_axi_vram_awready (par_vram_awready),
        .m_axi_vram_awid    (par_vram_awid),
        .m_axi_vram_awaddr  (par_vram_awaddr),
        .m_axi_vram_awlen   (par_vram_awlen),
        .m_axi_vram_awsize  (par_vram_awsize),
        .m_axi_vram_awburst (par_vram_awburst),
        .m_axi_vram_wvalid  (par_vram_wvalid),
        .m_axi_vram_wready  (par_vram_wready),
        .m_axi_vram_wdata   (par_vram_wdata),
        .m_axi_vram_wstrb   (par_vram_wstrb),
        .m_axi_vram_wlast   (par_vram_wlast),
        .m_axi_vram_bvalid  (par_vram_bvalid),
        .m_axi_vram_bready  (par_vram_bready),
        .m_axi_vram_bid     (par_vram_bid),
        .m_axi_vram_bresp   (par_vram_bresp),

        .s_axi_sys_arvalid  (par_sys_arvalid),
        .s_axi_sys_arready  (par_sys_arready),
        .s_axi_sys_arid     (par_sys_arid),
        .s_axi_sys_araddr   (par_sys_araddr),
        .s_axi_sys_arlen    (par_sys_arlen),
        .s_axi_sys_arsize   (par_sys_arsize),
        .s_axi_sys_arburst  (par_sys_arburst),
        .s_axi_sys_arqos    (par_sys_arqos),
        .s_axi_sys_rvalid   (par_sys_rvalid),
        .s_axi_sys_rready   (par_sys_rready),
        .s_axi_sys_rid      (par_sys_rid),
        .s_axi_sys_rdata    (par_sys_rdata),
        .s_axi_sys_rresp    (par_sys_rresp),
        .s_axi_sys_rlast    (par_sys_rlast),
        .s_axi_sys_awvalid  (par_sys_awvalid),
        .s_axi_sys_awready  (par_sys_awready),
        .s_axi_sys_awid     (par_sys_awid),
        .s_axi_sys_awaddr   (par_sys_awaddr),
        .s_axi_sys_awlen    (par_sys_awlen),
        .s_axi_sys_awsize   (par_sys_awsize),
        .s_axi_sys_awburst  (par_sys_awburst),
        .s_axi_sys_wvalid   (par_sys_wvalid),
        .s_axi_sys_wready   (par_sys_wready),
        .s_axi_sys_wdata    (par_sys_wdata),
        .s_axi_sys_wstrb    (par_sys_wstrb),
        .s_axi_sys_wlast    (par_sys_wlast),
        .s_axi_sys_bvalid   (par_sys_bvalid),
        .s_axi_sys_bready   (par_sys_bready),
        .s_axi_sys_bid      (par_sys_bid),
        .s_axi_sys_bresp    (par_sys_bresp)
    );

    wire unused_subsys_gpu = &{
        1'b0,
        un_gpu_arr, un_gpu_rv, un_gpu_rid, un_gpu_rd, un_gpu_rr, un_gpu_rl,
        un_gpu_awr, un_gpu_wr, un_gpu_bv, un_gpu_bid, un_gpu_br
    };
endmodule
