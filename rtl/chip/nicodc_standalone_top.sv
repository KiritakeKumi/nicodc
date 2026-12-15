// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_standalone_top.sv
// Standalone ICS55 (55nm LL-ULP 1P6M) Display Controller ASIC Core Top.
//
// Supports:
//   - PROFILE_ID=0 (FULL, default): 4 planes, per-plane LUTs, 8x4 polyphase scaler, t64k linebuf,
//     1024x25b DPI async FIFO.
//   - PROFILE_ID=1 (MPW_BASIC): 2 planes (Primary + Cursor), CRTC LUTs only, no scaler,
//     512x25b DPI async FIFO.
//   - HOST_IF_MODE=0 (default): ICS55 24-pin 16-bit Source-Synchronous CMOS Parallel Host Bridge
//     (nicodc_host_par_bridge) with integrated 128b->64b SG-DMA Host down-sizer & 2:1 SysMem arbiter.
//   - HOST_IF_MODE=1: Vendor-neutral PCIe Endpoint AXI4 Adapter (nicodc_host_pcie_adapt) with
//     BAR2 CSR, BAR4 VRAM, 128-bit PCIe Master, MSI/MSI-X, and FLR support.
//
// Integrates:
//   - nicodc_cru             (0x2000..0x20FF: Core + Pixel ECOS PLLs, post-div, escape bypass, resets)
//   - nicodc_boot_otp        (0x2200..0x22FF: SPI Flash boot sequencer, 2Kb OTP, strap latch, bus WDOG)
//   - nicodc_dft_ctrl        (Scan/ICG test_en distribution + March-C- MBIST scheduler)
//   - nicodc_jtag_debug      (IEEE 1149.1 JTAG TAP -> async MCP -> 32-bit AXI4-Lite Debug Master)
//   - 2-Master x 4-Slave AXI4-Lite CSR Fabric (Host CSR + JTAG Debug -> Core / CRU / SG_DMA / CHIP_SYS)
//   - nicodc_core            (0x0000..0x1FFF, ext_vblank_en=1 wired to physical DPI VBLANK/VLINE)
//   - nicodc_dpi_bridge_1p   (clk_core -> clk_pix async FIFO, 24b SDR / 12b RGB DDR / 16b YUV422 DDR)
//   - nicodc_i2c_master      (Open-drain E-DDC I2C + 9-clock SDA recovery) + HPD sync/debounce
//   - nicodc_sg_dma_axi      (0x2100..0x21FF: Bidirectional 128b SG DMA + MEM_ROUTE_CFG)
//   - nicodc_chip_xbar       (Dual memory mode LOCAL_VRAM <-> SYS_DIRECT, defaulted from boot strap[0])
//   - nicodc_vram_stub_ctrl  (External 16b/32b ADMUX synchronous burst PSRAM/VRAM controller)

module nicodc_standalone_top #(
    parameter logic [1:0]  PROFILE_ID       = 2'd0,   // 0=FULL (default), 1=MPW_BASIC
    parameter bit          HOST_IF_MODE     = 1'b0,   // 0=Parallel Host Bridge, 1=PCIe EP AXI Adapter
    parameter int          NUM_PLANES       = (PROFILE_ID == 2'd1) ? 2 : 4,
    parameter bit          HAS_PLANE_LUT    = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit          HAS_SCALER       = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter bit          HAS_WRITEBACK    = 1'b1,
    parameter bit          HAS_T64K_LINEBUF = (PROFILE_ID == 2'd1) ? 1'b0 : 1'b1,
    parameter int          PREFETCH_DEPTH   = 512,
    parameter int          DISP_FIFO_DEPTH  = (PROFILE_ID == 2'd1) ? 512 : 1024,
    parameter int          EXT_VRAM_DATA_W  = 16,     // 16 (~23 pins) or 32 (~41 pins)
    parameter int          VRAM_READ_LAT    = 2,
    parameter bit          HAS_SG_DMA       = 1'b1,   // 0 = prune SG DMA (keep 0x2120 MEM_ROUTE_CFG stub)
    parameter bit          HAS_EXT_GPU      = 1'b0,   // 1 = enable nicoGPU CSR (0x8000..0x9FFF), AXI, IRQ, clk/rst
    parameter int          EXT_GPU_ADDR_W   = 32,     // 32 or 48
    parameter int          EXT_GPU_ID_W     = 4,
    parameter bit          CDC_USE_REGFILE  = 1'b0,   // 1 = DFF CDC FIFOs in Host Bridge (1RW-only SRAM mode)
    parameter int unsigned PLL_LOCK_CYCLES  = 16,
    parameter bit          SIM_USE_EXT_VCO  = 1'b0,
    parameter int unsigned SPI_CLK_DIV      = 2,
    parameter int unsigned OTP_RD_LATENCY   = 3,
    parameter int          I2C_CLK_DIV      = 250,
    parameter int          HPD_DEBOUNCE_CYC = 200000
) (
    // ---- External Clocks, Reset & Boot Straps ----
    input  logic                       refclk,                    // 27 MHz reference/escape clock
    input  logic                       ext_pixclk,                // External pixel escape clock
    input  logic                       por_n,                     // Active-low analog Power-On Reset
    input  logic                       ext_rst_n,                 // Active-low external chip reset
    input  logic                       ext_clk_bypass_i  = 1'b0,  // Hardware escape pin: 1=bypass PLLs
    input  logic                       sim_core_vco_clk  = 1'b0,  // Optional sim VCO clock
    input  logic                       sim_pix_vco_clk   = 1'b0,  // Optional sim VCO clock
    input  logic [3:0]                 strap_pins_i      = 4'd0,  // [0]=SYS_DIRECT, [1]=BYPASS_PLL, [2]=DPI_DDR

    // ---- DFT & MBIST Controls / Status ----
    input  logic                       dft_scan_mode_i   = 1'b0,
    input  logic                       dft_scan_en_i     = 1'b0,
    input  logic                       dft_mbist_start_i = 1'b0,
    input  logic [2:0]                 dft_ema_cfg_i     = 3'd0,
    output logic                       mbist_done_o,
    output logic                       mbist_pass_o,
    output logic                       scan_active_o,

    // ---- IEEE 1149.1 JTAG TAP (async jtag_tck domain) ----
    input  logic                       jtag_tck          = 1'b0,
    input  logic                       jtag_trst_n       = 1'b0,
    input  logic                       jtag_tms          = 1'b0,
    input  logic                       jtag_tdi          = 1'b0,
    output logic                       jtag_tdo,
    output logic                       jtag_tdo_oe,

    // ---- External SPI Boot Flash Master (Mode 0) ----
    output logic                       spi_cs_n,
    output logic                       spi_sck,
    output logic                       spi_mosi,
    input  logic                       spi_miso          = 1'b1,

    // ---- External Local VRAM ADMUX PSRAM/SSRAM Bus (23 pins @ 16-bit) ----
    output logic                       vram_mem_cs_n,
    output logic                       vram_mem_adv_n,
    output logic                       vram_mem_we_n,
    output logic                       vram_mem_oe_n,
    input  logic [EXT_VRAM_DATA_W-1:0] vram_mem_dq_in    = '0,
    output logic [EXT_VRAM_DATA_W-1:0] vram_mem_dq_out,
    output logic                       vram_mem_dq_oe,
    output logic [EXT_VRAM_DATA_W/8-1:0] vram_mem_be,
    input  logic                       vram_mem_wait     = 1'b0,

    // ---- Parallel DPI Display Output (clk_pix_o domain) ----
    output logic                       dpi_de,
    output logic                       dpi_hsync,
    output logic                       dpi_vsync,
    output logic [23:0]                dpi_data_hi,
    output logic [23:0]                dpi_data_lo,
    output logic                       dpi_ddr_mode,
    output logic                       dpi_pclk_inv,

    // ---- Open-Drain DDC / EDID I2C & HPD (oe=1 drives pad low) ----
    output logic                       i2c_scl_oe,
    output logic                       i2c_sda_oe,
    input  logic                       i2c_scl_in        = 1'b1,
    input  logic                       i2c_sda_in        = 1'b1,
    input  logic                       hpd_in            = 1'b0,

    // ---- Host Interface Mode 0: 16-bit Source-Synchronous Parallel Bus (~24 pins) ----
    input  logic                       hb_clk            = 1'b0,
    input  logic                       hb_rst_n          = 1'b1,
    input  logic                       hb_cs_n           = 1'b1,
    input  logic                       hb_wr             = 1'b0,
    input  logic                       hb_valid          = 1'b0,
    output logic                       hb_ready,
    input  logic                       hb_last           = 1'b0,
    input  logic [15:0]                hb_addr_or_data_in = 16'd0,
    output logic [15:0]                hb_data_out,
    output logic                       hb_oe,
    output logic                       hb_irq_n,

    // ---- Host Interface Mode 1: PCIe EP AXI4 Interfaces (active when HOST_IF_MODE==1) ----
    input  logic                       s_pcie_bar2_awvalid = 1'b0,
    output logic                       s_pcie_bar2_awready,
    input  logic [3:0]                 s_pcie_bar2_awid    = 4'd0,
    input  logic [15:0]                s_pcie_bar2_awaddr  = 16'd0,
    input  logic [7:0]                 s_pcie_bar2_awlen   = 8'd0,
    input  logic [2:0]                 s_pcie_bar2_awsize  = 3'd2,
    input  logic [1:0]                 s_pcie_bar2_awburst = 2'b01,
    input  logic                       s_pcie_bar2_wvalid  = 1'b0,
    output logic                       s_pcie_bar2_wready,
    input  logic [63:0]                s_pcie_bar2_wdata   = 64'd0,
    input  logic [7:0]                 s_pcie_bar2_wstrb   = 8'd0,
    input  logic                       s_pcie_bar2_wlast   = 1'b0,
    output logic                       s_pcie_bar2_bvalid,
    input  logic                       s_pcie_bar2_bready  = 1'b1,
    output logic [3:0]                 s_pcie_bar2_bid,
    output logic [1:0]                 s_pcie_bar2_bresp,
    input  logic                       s_pcie_bar2_arvalid = 1'b0,
    output logic                       s_pcie_bar2_arready,
    input  logic [3:0]                 s_pcie_bar2_arid    = 4'd0,
    input  logic [15:0]                s_pcie_bar2_araddr  = 16'd0,
    input  logic [7:0]                 s_pcie_bar2_arlen   = 8'd0,
    input  logic [2:0]                 s_pcie_bar2_arsize  = 3'd2,
    input  logic [1:0]                 s_pcie_bar2_arburst = 2'b01,
    output logic                       s_pcie_bar2_rvalid,
    input  logic                       s_pcie_bar2_rready  = 1'b1,
    output logic [3:0]                 s_pcie_bar2_rid,
    output logic [63:0]                s_pcie_bar2_rdata,
    output logic [1:0]                 s_pcie_bar2_rresp,
    output logic                       s_pcie_bar2_rlast,

    input  logic                       s_pcie_bar4_awvalid = 1'b0,
    output logic                       s_pcie_bar4_awready,
    input  logic [3:0]                 s_pcie_bar4_awid    = 4'd0,
    input  logic [31:0]                s_pcie_bar4_awaddr  = 32'd0,
    input  logic [7:0]                 s_pcie_bar4_awlen   = 8'd0,
    input  logic [2:0]                 s_pcie_bar4_awsize  = 3'd3,
    input  logic [1:0]                 s_pcie_bar4_awburst = 2'b01,
    input  logic                       s_pcie_bar4_wvalid  = 1'b0,
    output logic                       s_pcie_bar4_wready,
    input  logic [63:0]                s_pcie_bar4_wdata   = 64'd0,
    input  logic [7:0]                 s_pcie_bar4_wstrb   = 8'd0,
    input  logic                       s_pcie_bar4_wlast   = 1'b0,
    output logic                       s_pcie_bar4_bvalid,
    input  logic                       s_pcie_bar4_bready  = 1'b1,
    output logic [3:0]                 s_pcie_bar4_bid,
    output logic [1:0]                 s_pcie_bar4_bresp,
    input  logic                       s_pcie_bar4_arvalid = 1'b0,
    output logic                       s_pcie_bar4_arready,
    input  logic [3:0]                 s_pcie_bar4_arid    = 4'd0,
    input  logic [31:0]                s_pcie_bar4_araddr  = 32'd0,
    input  logic [7:0]                 s_pcie_bar4_arlen   = 8'd0,
    input  logic [2:0]                 s_pcie_bar4_arsize  = 3'd3,
    input  logic [1:0]                 s_pcie_bar4_arburst = 2'b01,
    output logic                       s_pcie_bar4_rvalid,
    input  logic                       s_pcie_bar4_rready  = 1'b1,
    output logic [3:0]                 s_pcie_bar4_rid,
    output logic [63:0]                s_pcie_bar4_rdata,
    output logic [1:0]                 s_pcie_bar4_rresp,
    output logic                       s_pcie_bar4_rlast,

    output logic                       m_pcie_mst_arvalid,
    input  logic                       m_pcie_mst_arready  = 1'b0,
    output logic [3:0]                 m_pcie_mst_arid,
    output logic [47:0]                m_pcie_mst_araddr,
    output logic [7:0]                 m_pcie_mst_arlen,
    output logic [2:0]                 m_pcie_mst_arsize,
    output logic [1:0]                 m_pcie_mst_arburst,
    output logic [3:0]                 m_pcie_mst_arqos,
    input  logic                       m_pcie_mst_rvalid   = 1'b0,
    output logic                       m_pcie_mst_rready,
    input  logic [3:0]                 m_pcie_mst_rid      = 4'd0,
    input  logic [127:0]               m_pcie_mst_rdata    = 128'd0,
    input  logic [1:0]                 m_pcie_mst_rresp    = 2'b00,
    input  logic                       m_pcie_mst_rlast    = 1'b0,
    output logic                       m_pcie_mst_awvalid,
    input  logic                       m_pcie_mst_awready  = 1'b0,
    output logic [3:0]                 m_pcie_mst_awid,
    output logic [47:0]                m_pcie_mst_awaddr,
    output logic [7:0]                 m_pcie_mst_awlen,
    output logic [2:0]                 m_pcie_mst_awsize,
    output logic [1:0]                 m_pcie_mst_awburst,
    output logic                       m_pcie_mst_wvalid,
    input  logic                       m_pcie_mst_wready   = 1'b0,
    output logic [127:0]               m_pcie_mst_wdata,
    output logic [15:0]                m_pcie_mst_wstrb,
    output logic                       m_pcie_mst_wlast,
    input  logic                       m_pcie_mst_bvalid   = 1'b0,
    output logic                       m_pcie_mst_bready,
    input  logic [3:0]                 m_pcie_mst_bid      = 4'd0,
    input  logic [1:0]                 m_pcie_mst_bresp    = 2'b00,

    output logic [3:0]                 pcie_irq_vec,
    output logic                       pcie_msi_req,
    output logic [2:0]                 pcie_msi_vec,
    input  logic                       pcie_msi_ack        = 1'b0,
    input  logic                       pcie_flr_active     = 1'b0,
    output logic                       pcie_flr_done,

    // ---- Optional External GPU (nicoGPU) Integration Ports (active when HAS_EXT_GPU==1) ----
    // 32-bit AXI4-Lite CSR Master: maps chip CSR 0x8000..0x9FFF -> [12:0] (8 KiB GPU BAR0)
    output logic                       m_axil_ext_gpu_awvalid,
    input  logic                       m_axil_ext_gpu_awready = 1'b0,
    output logic [12:0]                m_axil_ext_gpu_awaddr,
    output logic                       m_axil_ext_gpu_wvalid,
    input  logic                       m_axil_ext_gpu_wready  = 1'b0,
    output logic [31:0]                m_axil_ext_gpu_wdata,
    output logic [3:0]                 m_axil_ext_gpu_wstrb,
    input  logic                       m_axil_ext_gpu_bvalid  = 1'b0,
    output logic                       m_axil_ext_gpu_bready,
    input  logic [1:0]                 m_axil_ext_gpu_bresp   = 2'b00,
    output logic                       m_axil_ext_gpu_arvalid,
    input  logic                       m_axil_ext_gpu_arready = 1'b0,
    output logic [12:0]                m_axil_ext_gpu_araddr,
    input  logic                       m_axil_ext_gpu_rvalid  = 1'b0,
    output logic                       m_axil_ext_gpu_rready,
    input  logic [31:0]                m_axil_ext_gpu_rdata   = 32'd0,
    input  logic [1:0]                 m_axil_ext_gpu_rresp   = 2'b00,

    // 64-bit AXI4 Shared VRAM Slave (routed to nicodc_chip_xbar external GPU slot)
    input  logic                       s_axi_ext_gpu_arvalid  = 1'b0,
    output logic                       s_axi_ext_gpu_arready,
    input  logic [EXT_GPU_ID_W-1:0]    s_axi_ext_gpu_arid     = '0,
    input  logic [EXT_GPU_ADDR_W-1:0]  s_axi_ext_gpu_araddr   = '0,
    input  logic [7:0]                 s_axi_ext_gpu_arlen    = 8'd0,
    input  logic [2:0]                 s_axi_ext_gpu_arsize   = 3'b011,
    input  logic [1:0]                 s_axi_ext_gpu_arburst  = 2'b01,
    output logic                       s_axi_ext_gpu_rvalid,
    input  logic                       s_axi_ext_gpu_rready   = 1'b1,
    output logic [EXT_GPU_ID_W-1:0]    s_axi_ext_gpu_rid,
    output logic [63:0]                s_axi_ext_gpu_rdata,
    output logic [1:0]                 s_axi_ext_gpu_rresp,
    output logic                       s_axi_ext_gpu_rlast,
    input  logic                       s_axi_ext_gpu_awvalid  = 1'b0,
    output logic                       s_axi_ext_gpu_awready,
    input  logic [EXT_GPU_ID_W-1:0]    s_axi_ext_gpu_awid     = '0,
    input  logic [EXT_GPU_ADDR_W-1:0]  s_axi_ext_gpu_awaddr   = '0,
    input  logic [7:0]                 s_axi_ext_gpu_awlen    = 8'd0,
    input  logic [2:0]                 s_axi_ext_gpu_awsize   = 3'b011,
    input  logic [1:0]                 s_axi_ext_gpu_awburst  = 2'b01,
    input  logic                       s_axi_ext_gpu_wvalid   = 1'b0,
    output logic                       s_axi_ext_gpu_wready,
    input  logic [63:0]                s_axi_ext_gpu_wdata    = 64'd0,
    input  logic [7:0]                 s_axi_ext_gpu_wstrb    = 8'd0,
    input  logic                       s_axi_ext_gpu_wlast    = 1'b0,
    output logic                       s_axi_ext_gpu_bvalid,
    input  logic                       s_axi_ext_gpu_bready   = 1'b1,
    output logic [EXT_GPU_ID_W-1:0]    s_axi_ext_gpu_bid,
    output logic [1:0]                 s_axi_ext_gpu_bresp,

    // External GPU IRQ, Clock/Reset & Shared DFT/MBIST passthrough
    input  logic                       ext_gpu_irq_i          = 1'b0,
    input  logic                       ext_gpu_mbist_fail_i   = 1'b0,
    output logic                       clk_gpu_o,
    output logic                       rst_gpu_n_o,
    output logic                       dft_scan_mode_o,
    output logic                       dft_scan_en_o,
    output logic                       dft_icg_test_en_o,
    output logic                       mbist_en_o,
    output logic [2:0]                 dft_ema_o,

    // ---- Observable Chip Clocks, Resets & Telemetry ----
    output logic                       clk_core_o,
    output logic                       clk_pix_o,
    output logic                       rst_sys_n_o,
    output logic                       rst_core_n_o,
    output logic                       rst_disp_n_o,
    output logic                       core_pll_locked_o,
    output logic                       pix_pll_locked_o,
    output logic                       boot_done_o,
    output logic                       irq_o
);

    import nicodc_regs_pkg::*;

    // =========================================================================
    // 1. Clock & Reset Unit (CRU: 0x2000..0x20FF)
    // =========================================================================
    logic clk_core;
    logic clk_pix;
    logic clk_gpu;
    logic rst_sys_n;
    logic rst_core_n;
    logic rst_disp_n;
    logic rst_dma_n;
    logic rst_vram_n;
    logic rst_gpu_n;

    logic core_pll_locked;
    logic pix_pll_locked;
    logic core_on_pll;
    logic pix_on_pll;

    logic pcie_flr_rst_pulse;
    logic wdog_timeout_pulse;

    logic dft_scan_mode_dist;
    logic dft_scan_en_dist;
    logic dft_icg_test_en;
    logic mbist_en;
    logic [7:0] mbist_bank_en;
    logic [2:0] dft_ema;
    logic [2:0] mbist_phase;
    logic [7:0] mbist_addr;
    logic [1:0] mbist_pattern;
    logic mbist_done;
    logic mbist_pass;
    logic scan_active;

    // CRU AXI4-Lite slave wires
    logic        cru_awvalid, cru_awready;
    logic [15:0] cru_awaddr;
    logic        cru_wvalid,  cru_wready;
    logic [31:0] cru_wdata;
    logic [3:0]  cru_wstrb;
    logic        cru_bvalid,  cru_bready;
    logic [1:0]  cru_bresp;
    logic        cru_arvalid, cru_arready;
    logic [15:0] cru_araddr;
    logic        cru_rvalid,  cru_rready;
    logic [31:0] cru_rdata;
    logic [1:0]  cru_rresp;

    // Strap bit 1 OR dedicated bypass pin immediately forces PLL escape clocks
    wire eff_ext_clk_bypass = ext_clk_bypass_i | strap_pins_i[1];

    nicodc_cru #(
        .PLL_LOCK_CYCLES (PLL_LOCK_CYCLES),
        .SIM_USE_EXT_VCO (SIM_USE_EXT_VCO)
    ) u_cru (
        .refclk             (refclk),
        .ext_pixclk         (ext_pixclk),
        .por_n              (por_n),
        .ext_rst_n          (ext_rst_n),
        .flr_rst_pulse      (pcie_flr_rst_pulse),
        .wdog_rst_pulse     (wdog_timeout_pulse),
        .ext_clk_bypass_pin (eff_ext_clk_bypass),
        .dft_scan_mode      (dft_scan_mode_dist),
        .sim_core_vco_clk   (sim_core_vco_clk),
        .sim_pix_vco_clk    (sim_pix_vco_clk),
        .clk_core           (clk_core),
        .clk_pix            (clk_pix),
        .clk_gpu            (clk_gpu),
        .rst_sys_n          (rst_sys_n),
        .rst_core_n         (rst_core_n),
        .rst_disp_n         (rst_disp_n),
        .rst_dma_n          (rst_dma_n),
        .rst_vram_n         (rst_vram_n),
        .rst_gpu_n          (rst_gpu_n),
        .core_pll_locked    (core_pll_locked),
        .pix_pll_locked     (pix_pll_locked),
        .core_on_pll        (core_on_pll),
        .pix_on_pll         (pix_on_pll),
        .s_axil_aclk        (clk_core),
        .s_axil_aresetn     (rst_sys_n),
        .s_axil_awvalid     (cru_awvalid),
        .s_axil_awready     (cru_awready),
        .s_axil_awaddr      (cru_awaddr),
        .s_axil_wvalid      (cru_wvalid),
        .s_axil_wready      (cru_wready),
        .s_axil_wdata       (cru_wdata),
        .s_axil_wstrb       (cru_wstrb),
        .s_axil_bvalid      (cru_bvalid),
        .s_axil_bready      (cru_bready),
        .s_axil_bresp       (cru_bresp),
        .s_axil_arvalid     (cru_arvalid),
        .s_axil_arready     (cru_arready),
        .s_axil_araddr      (cru_araddr),
        .s_axil_rvalid      (cru_rvalid),
        .s_axil_rready      (cru_rready),
        .s_axil_rdata       (cru_rdata),
        .s_axil_rresp       (cru_rresp)
    );

    assign clk_core_o        = clk_core;
    assign clk_pix_o         = clk_pix;
    assign clk_gpu_o         = clk_gpu;
    assign rst_sys_n_o       = rst_sys_n;
    assign rst_core_n_o      = rst_core_n;
    assign rst_disp_n_o      = rst_disp_n;
    assign rst_gpu_n_o       = rst_gpu_n;
    assign core_pll_locked_o = core_pll_locked;
    assign pix_pll_locked_o  = pix_pll_locked;

    // =========================================================================
    // 2. DFT & March-C- MBIST Controller (nicodc_dft_ctrl)
    // =========================================================================
    wire ext_gpu_mbist_fail_eff = HAS_EXT_GPU ? ext_gpu_mbist_fail_i : 1'b0;

    nicodc_dft_ctrl #(
        .NUM_SRAM_BANKS   (8),
        .MBIST_ADDR_DEPTH (32)
    ) u_dft_ctrl (
        .clk               (clk_core),
        .rst_n             (rst_sys_n),
        .dft_scan_mode     (dft_scan_mode_i),
        .dft_scan_en       (dft_scan_en_i),
        .dft_mbist_start   (dft_mbist_start_i),
        .dft_ema_cfg       (dft_ema_cfg_i),
        .sram_mbist_fail_i ({7'd0, ext_gpu_mbist_fail_eff}),
        .ext_mbist_bypass  (1'b0),
        .ext_mbist_done_i  (1'b0),
        .ext_mbist_pass_i  (1'b0),
        .dft_scan_mode_o   (dft_scan_mode_dist),
        .dft_scan_en_o     (dft_scan_en_dist),
        .dft_icg_test_en_o (dft_icg_test_en),
        .mbist_en_o        (mbist_en),
        .mbist_bank_en_o   (mbist_bank_en),
        .dft_ema_o         (dft_ema),
        .mbist_phase_o     (mbist_phase),
        .mbist_addr_o      (mbist_addr),
        .mbist_pattern_o   (mbist_pattern),
        .mbist_done_o      (mbist_done),
        .mbist_pass_o      (mbist_pass),
        .scan_active_o     (scan_active)
    );

    assign mbist_done_o      = mbist_done;
    assign mbist_pass_o      = mbist_pass;
    assign scan_active_o     = scan_active;
    assign dft_scan_mode_o   = dft_scan_mode_dist;
    assign dft_scan_en_o     = dft_scan_en_dist;
    assign dft_icg_test_en_o = dft_icg_test_en;
    assign mbist_en_o        = mbist_en;
    assign dft_ema_o         = dft_ema;

    // =========================================================================
    // 3. Boot Sequencer, SPI Flash Master, OTP & Bus Watchdog (0x2200..0x22FF)
    // =========================================================================
    logic        sys_awvalid, sys_awready;
    logic [15:0] sys_awaddr;
    logic        sys_wvalid,  sys_wready;
    logic [31:0] sys_wdata;
    logic [3:0]  sys_wstrb;
    logic        sys_bvalid,  sys_bready;
    logic [1:0]  sys_bresp;
    logic        sys_arvalid, sys_arready;
    logic [15:0] sys_araddr;
    logic        sys_rvalid,  sys_rready;
    logic [31:0] sys_rdata;
    logic [1:0]  sys_rresp;

    logic        bus_txn_stalled;
    logic        wdog_en;
    logic [4:0]  wdog_timeout_shift;
    logic        boot_done;
    logic        boot_spi_ok;
    logic        boot_otp_ok;
    logic [3:0]  strap_mode;
    logic        boot_mem_mode;
    logic        boot_bypass_pll;
    logic        boot_dpi_ddr;
    logic [31:0] boot_trim;

    nicodc_boot_otp #(
        .SPI_CLK_DIV    (SPI_CLK_DIV),
        .OTP_RD_LATENCY (OTP_RD_LATENCY)
    ) u_boot_otp (
        .clk                  (clk_core),
        .rst_n                (rst_sys_n),
        .strap_pins_i         (strap_pins_i),
        .spi_cs_n             (spi_cs_n),
        .spi_sck              (spi_sck),
        .spi_mosi             (spi_mosi),
        .spi_miso             (spi_miso),
        .dft_mbist_done_i     (mbist_done),
        .dft_mbist_pass_i     (mbist_pass),
        .dft_scan_active_i    (scan_active),
        .bus_txn_active_i     (bus_txn_stalled),
        .wdog_en_o            (wdog_en),
        .wdog_timeout_shift_o (wdog_timeout_shift),
        .wdog_timeout_pulse_o (wdog_timeout_pulse),
        .boot_done_o          (boot_done),
        .boot_spi_ok_o        (boot_spi_ok),
        .boot_otp_ok_o        (boot_otp_ok),
        .strap_mode_o         (strap_mode),
        .boot_mem_mode_o      (boot_mem_mode),
        .boot_bypass_pll_o    (boot_bypass_pll),
        .boot_dpi_ddr_o       (boot_dpi_ddr),
        .boot_trim_o          (boot_trim),
        .s_axil_awvalid       (sys_awvalid),
        .s_axil_awready       (sys_awready),
        .s_axil_awaddr        (sys_awaddr),
        .s_axil_wvalid        (sys_wvalid),
        .s_axil_wready        (sys_wready),
        .s_axil_wdata         (sys_wdata),
        .s_axil_wstrb         (sys_wstrb),
        .s_axil_bvalid        (sys_bvalid),
        .s_axil_bready        (sys_bready),
        .s_axil_bresp         (sys_bresp),
        .s_axil_arvalid       (sys_arvalid),
        .s_axil_arready       (sys_arready),
        .s_axil_araddr        (sys_araddr),
        .s_axil_rvalid        (sys_rvalid),
        .s_axil_rready        (sys_rready),
        .s_axil_rdata         (sys_rdata),
        .s_axil_rresp         (sys_rresp)
    );

    assign boot_done_o = boot_done;

    // =========================================================================
    // 4. IEEE 1149.1 JTAG TAP -> 32-bit AXI4-Lite Debug Master
    // =========================================================================
    logic        dbg_awvalid, dbg_awready;
    logic [15:0] dbg_awaddr;
    logic        dbg_wvalid,  dbg_wready;
    logic [31:0] dbg_wdata;
    logic [3:0]  dbg_wstrb;
    logic        dbg_bvalid,  dbg_bready;
    logic [1:0]  dbg_bresp;
    logic        dbg_arvalid, dbg_arready;
    logic [15:0] dbg_araddr;
    logic        dbg_rvalid,  dbg_rready;
    logic [31:0] dbg_rdata;
    logic [1:0]  dbg_rresp;

    nicodc_jtag_debug #(
        .IDCODE_VAL (32'h0550_DC01)
    ) u_jtag_debug (
        .tck                (jtag_tck),
        .trst_n             (jtag_trst_n),
        .tms                (jtag_tms),
        .tdi                (jtag_tdi),
        .tdo                (jtag_tdo),
        .tdo_oe             (jtag_tdo_oe),
        .sys_clk            (clk_core),
        .sys_rst_n          (rst_sys_n),
        .m_dbg_axil_awvalid (dbg_awvalid),
        .m_dbg_axil_awready (dbg_awready),
        .m_dbg_axil_awaddr  (dbg_awaddr),
        .m_dbg_axil_wvalid  (dbg_wvalid),
        .m_dbg_axil_wready  (dbg_wready),
        .m_dbg_axil_wdata   (dbg_wdata),
        .m_dbg_axil_wstrb   (dbg_wstrb),
        .m_dbg_axil_bvalid  (dbg_bvalid),
        .m_dbg_axil_bready  (dbg_bready),
        .m_dbg_axil_bresp   (dbg_bresp),
        .m_dbg_axil_arvalid (dbg_arvalid),
        .m_dbg_axil_arready (dbg_arready),
        .m_dbg_axil_araddr  (dbg_araddr),
        .m_dbg_axil_rvalid  (dbg_rvalid),
        .m_dbg_axil_rready  (dbg_rready),
        .m_dbg_axil_rdata   (dbg_rdata),
        .m_dbg_axil_rresp   (dbg_rresp)
    );

    // =========================================================================
    // 5. 2-Master (Host CSR + JTAG Debug) -> 4-Slave AXI4-Lite CSR Fabric
    //    0x0000..0x1FFF -> Slave 0: nicodc_core
    //    0x2000..0x20FF -> Slave 1: nicodc_cru
    //    0x2100..0x21FF -> Slave 2: nicodc_sg_dma_axi
    //    0x2200..0x22FF -> Slave 3: nicodc_boot_otp (CHIP_SYS)
    //    else           -> Unmapped (OKAY / 0)
    // =========================================================================
    // Master 0: Host CSR (from Parallel Bridge or PCIe Adapter)
    logic        host_csr_awvalid, host_csr_awready;
    logic [15:0] host_csr_awaddr;
    logic        host_csr_wvalid,  host_csr_wready;
    logic [31:0] host_csr_wdata;
    logic [3:0]  host_csr_wstrb;
    logic        host_csr_bvalid,  host_csr_bready;
    logic [1:0]  host_csr_bresp;
    logic        host_csr_arvalid, host_csr_arready;
    logic [15:0] host_csr_araddr;
    logic        host_csr_rvalid,  host_csr_rready;
    logic [31:0] host_csr_rdata;
    logic [1:0]  host_csr_rresp;

    // Slave 0: nicodc_core
    logic        core_awvalid, core_awready;
    logic [15:0] core_awaddr;
    logic        core_wvalid,  core_wready;
    logic [31:0] core_wdata;
    logic [3:0]  core_wstrb;
    logic        core_bvalid,  core_bready;
    logic [1:0]  core_bresp;
    logic        core_arvalid, core_arready;
    logic [15:0] core_araddr;
    logic        core_rvalid,  core_rready;
    logic [31:0] core_rdata;
    logic [1:0]  core_rresp;

    // Slave 2: nicodc_sg_dma_axi
    logic        dma_csr_awvalid, dma_csr_awready;
    logic [15:0] dma_csr_awaddr;
    logic        dma_csr_wvalid,  dma_csr_wready;
    logic [31:0] dma_csr_wdata;
    logic [3:0]  dma_csr_wstrb;
    logic        dma_csr_bvalid,  dma_csr_bready;
    logic [1:0]  dma_csr_bresp;
    logic        dma_csr_arvalid, dma_csr_arready;
    logic [15:0] dma_csr_araddr;
    logic        dma_csr_rvalid,  dma_csr_rready;
    logic [31:0] dma_csr_rdata;
    logic [1:0]  dma_csr_rresp;

    // Registered alive flags (avoid using async reset nets directly in synchronous logic)
    logic        core_alive_q;
    logic        dma_alive_q;
    logic        gpu_alive_q;

    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) core_alive_q <= 1'b0;
        else             core_alive_q <= 1'b1;
    end

    always_ff @(posedge clk_core or negedge rst_dma_n) begin
        if (!rst_dma_n)  dma_alive_q <= 1'b0;
        else             dma_alive_q <= 1'b1;
    end

    always_ff @(posedge clk_core or negedge rst_gpu_n) begin
        if (!rst_gpu_n)  gpu_alive_q <= 1'b0;
        else             gpu_alive_q <= 1'b1;
    end

    // Boot-strap override tracking for MEM_ROUTE_CFG (0x2120) and DPI_CTRL (0x1028)
    logic        mem_route_sw_override_q;
    logic        dpi_ctrl_sw_override_q;

    localparam logic [2:0] SLV_CORE    = 3'd0;
    localparam logic [2:0] SLV_CRU     = 3'd1;
    localparam logic [2:0] SLV_DMA     = 3'd2;
    localparam logic [2:0] SLV_SYS     = 3'd3;
    localparam logic [2:0] SLV_UNMAP   = 3'd4;
    localparam logic [2:0] SLV_INRST   = 3'd5;
    localparam logic [2:0] SLV_EXT_GPU = 3'd6;

    function automatic logic [2:0] decode_csr_slave(
        input logic [7:0] addr_hi,
        input logic       core_alive,
        input logic       dma_alive,
        input logic       gpu_alive
    );
        if (addr_hi[7:5] == 3'b000) begin
            return core_alive ? SLV_CORE : SLV_INRST;             // 0x0000..0x1FFF
        end else if (addr_hi == 8'h20) begin
            return SLV_CRU;                                       // 0x2000..0x20FF
        end else if (addr_hi == 8'h21) begin
            return dma_alive ? SLV_DMA : SLV_INRST;               // 0x2100..0x21FF
        end else if (addr_hi == 8'h22) begin
            return SLV_SYS;                                       // 0x2200..0x22FF
        end else if (HAS_EXT_GPU && (addr_hi[7:5] == 3'b100)) begin
            return gpu_alive ? SLV_EXT_GPU : SLV_INRST;           // 0x8000..0x9FFF (8 KiB GPU BAR0)
        end else begin
            return SLV_UNMAP;
        end
    endfunction

    // ---- 5a. Write Channel Arbiter + 4-Slave Decoder ----
    typedef enum logic [1:0] {
        WR_IDLE = 2'd0,
        WR_ISSUE = 2'd1,
        WR_RESP = 2'd2
    } csr_wr_state_t;

    csr_wr_state_t wr_st;
    logic          wr_rr_q;      // 0 = prefer M0 (Host), 1 = prefer M1 (JTAG)
    logic          wr_owner_q;   // 0 = Host, 1 = JTAG
    logic [2:0]    wr_slv_q;
    logic [15:0]   wr_addr_q;
    logic [31:0]   wr_data_q;
    logic [3:0]    wr_strb_q;
    logic          wr_aw_pend_q;
    logic          wr_w_pend_q;
    logic [1:0]    wr_bresp_q;

    // Per-master AW/W assembly buffers (handles staggered or simultaneous AW+W)
    logic          m0_aw_v, m0_w_v;
    logic [15:0]   m0_aw_addr_q;
    logic [31:0]   m0_w_data_q;
    logic [3:0]    m0_w_strb_q;

    logic          m1_aw_v, m1_w_v;
    logic [15:0]   m1_aw_addr_q;
    logic [31:0]   m1_w_data_q;
    logic [3:0]    m1_w_strb_q;

    assign host_csr_awready = !m0_aw_v;
    assign host_csr_wready  = !m0_w_v;
    assign dbg_awready      = !m1_aw_v;
    assign dbg_wready       = !m1_w_v;

    wire m0_wr_req = m0_aw_v && m0_w_v;
    wire m1_wr_req = m1_aw_v && m1_w_v;
    wire wr_pick_m1 = m1_wr_req && (!m0_wr_req || wr_rr_q);
    wire wr_pick_m0 = m0_wr_req && !wr_pick_m1;

    assign host_csr_bvalid = (wr_st == WR_RESP) && (wr_owner_q == 1'b0);
    assign host_csr_bresp  = wr_bresp_q;
    assign dbg_bvalid      = (wr_st == WR_RESP) && (wr_owner_q == 1'b1);
    assign dbg_bresp       = wr_bresp_q;

    // Slave write fanout
    assign core_awvalid    = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CORE) && wr_aw_pend_q;
    assign core_awaddr     = wr_addr_q;
    assign core_wvalid     = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CORE) && wr_w_pend_q;
    assign core_wdata      = wr_data_q;
    assign core_wstrb      = wr_strb_q;
    assign core_bready     = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CORE);

    assign cru_awvalid     = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CRU) && wr_aw_pend_q;
    assign cru_awaddr      = wr_addr_q;
    assign cru_wvalid      = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CRU) && wr_w_pend_q;
    assign cru_wdata       = wr_data_q;
    assign cru_wstrb       = wr_strb_q;
    assign cru_bready      = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_CRU);

    assign dma_csr_awvalid = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_DMA) && wr_aw_pend_q;
    assign dma_csr_awaddr  = wr_addr_q;
    assign dma_csr_wvalid  = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_DMA) && wr_w_pend_q;
    assign dma_csr_wdata   = wr_data_q;
    assign dma_csr_wstrb   = wr_strb_q;
    assign dma_csr_bready  = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_DMA);

    assign sys_awvalid     = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_SYS) && wr_aw_pend_q;
    assign sys_awaddr      = wr_addr_q;
    assign sys_wvalid      = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_SYS) && wr_w_pend_q;
    assign sys_wdata       = wr_data_q;
    assign sys_wstrb       = wr_strb_q;
    assign sys_bready      = (wr_st == WR_ISSUE) && (wr_slv_q == SLV_SYS);

    assign m_axil_ext_gpu_awvalid = HAS_EXT_GPU && (wr_st == WR_ISSUE) && (wr_slv_q == SLV_EXT_GPU) && wr_aw_pend_q;
    assign m_axil_ext_gpu_awaddr  = wr_addr_q[12:0];
    assign m_axil_ext_gpu_wvalid  = HAS_EXT_GPU && (wr_st == WR_ISSUE) && (wr_slv_q == SLV_EXT_GPU) && wr_w_pend_q;
    assign m_axil_ext_gpu_wdata   = wr_data_q;
    assign m_axil_ext_gpu_wstrb   = wr_strb_q;
    assign m_axil_ext_gpu_bready  = HAS_EXT_GPU && (wr_st == WR_ISSUE) && (wr_slv_q == SLV_EXT_GPU);

    logic wr_slv_awready, wr_slv_wready, wr_slv_bvalid;
    logic [1:0] wr_slv_bresp;
    always_comb begin
        case (wr_slv_q)
            SLV_CORE: begin
                wr_slv_awready = core_awready;
                wr_slv_wready  = core_wready;
                wr_slv_bvalid  = core_bvalid;
                wr_slv_bresp   = core_bresp;
            end
            SLV_CRU: begin
                wr_slv_awready = cru_awready;
                wr_slv_wready  = cru_wready;
                wr_slv_bvalid  = cru_bvalid;
                wr_slv_bresp   = cru_bresp;
            end
            SLV_DMA: begin
                wr_slv_awready = dma_csr_awready;
                wr_slv_wready  = dma_csr_wready;
                wr_slv_bvalid  = dma_csr_bvalid;
                wr_slv_bresp   = dma_csr_bresp;
            end
            SLV_SYS: begin
                wr_slv_awready = sys_awready;
                wr_slv_wready  = sys_wready;
                wr_slv_bvalid  = sys_bvalid;
                wr_slv_bresp   = sys_bresp;
            end
            SLV_EXT_GPU: begin
                wr_slv_awready = m_axil_ext_gpu_awready;
                wr_slv_wready  = m_axil_ext_gpu_wready;
                wr_slv_bvalid  = m_axil_ext_gpu_bvalid;
                wr_slv_bresp   = m_axil_ext_gpu_bresp;
            end
            default: begin
                wr_slv_awready = 1'b1;
                wr_slv_wready  = 1'b1;
                wr_slv_bvalid  = 1'b1;
                wr_slv_bresp   = (wr_slv_q == SLV_INRST) ? 2'b10 : 2'b00;
            end
        endcase
    end

    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            wr_st        <= WR_IDLE;
            wr_rr_q      <= 1'b0;
            wr_owner_q   <= 1'b0;
            wr_slv_q     <= SLV_UNMAP;
            wr_addr_q    <= 16'd0;
            wr_data_q    <= 32'd0;
            wr_strb_q    <= 4'd0;
            wr_aw_pend_q <= 1'b0;
            wr_w_pend_q  <= 1'b0;
            wr_bresp_q   <= 2'b00;

            m0_aw_v      <= 1'b0;
            m0_w_v       <= 1'b0;
            m0_aw_addr_q <= 16'd0;
            m0_w_data_q  <= 32'd0;
            m0_w_strb_q  <= 4'd0;

            m1_aw_v      <= 1'b0;
            m1_w_v       <= 1'b0;
            m1_aw_addr_q <= 16'd0;
            m1_w_data_q  <= 32'd0;
            m1_w_strb_q  <= 4'd0;
        end else begin
            // Capture incoming AW/W per master
            if (host_csr_awvalid && host_csr_awready) begin
                m0_aw_v      <= 1'b1;
                m0_aw_addr_q <= host_csr_awaddr;
            end
            if (host_csr_wvalid && host_csr_wready) begin
                m0_w_v      <= 1'b1;
                m0_w_data_q <= host_csr_wdata;
                m0_w_strb_q <= host_csr_wstrb;
            end
            if (dbg_awvalid && dbg_awready) begin
                m1_aw_v      <= 1'b1;
                m1_aw_addr_q <= dbg_awaddr;
            end
            if (dbg_wvalid && dbg_wready) begin
                m1_w_v      <= 1'b1;
                m1_w_data_q <= dbg_wdata;
                m1_w_strb_q <= dbg_wstrb;
            end

            case (wr_st)
                WR_IDLE: begin
                    if (wr_pick_m0 || wr_pick_m1) begin
                        automatic logic        pick_m1 = wr_pick_m1;
                        automatic logic [15:0] sel_addr = pick_m1 ? m1_aw_addr_q : m0_aw_addr_q;
                        automatic logic [31:0] sel_data = pick_m1 ? m1_w_data_q  : m0_w_data_q;
                        automatic logic [3:0]  sel_strb = pick_m1 ? m1_w_strb_q  : m0_w_strb_q;
                        automatic logic [2:0]  sel_slv  = decode_csr_slave(sel_addr[15:8], core_alive_q, dma_alive_q, gpu_alive_q);

                        wr_owner_q <= pick_m1;
                        wr_rr_q    <= ~pick_m1;
                        wr_addr_q  <= sel_addr;
                        wr_data_q  <= sel_data;
                        wr_strb_q  <= sel_strb;
                        wr_slv_q   <= sel_slv;

                        if (pick_m1) begin
                            m1_aw_v <= 1'b0;
                            m1_w_v  <= 1'b0;
                        end else begin
                            m0_aw_v <= 1'b0;
                            m0_w_v  <= 1'b0;
                        end

                        if ((sel_slv == SLV_UNMAP) || (sel_slv == SLV_INRST)) begin
                            wr_bresp_q <= (sel_slv == SLV_INRST) ? 2'b10 : 2'b00;
                            wr_st      <= WR_RESP;
                        end else begin
                            wr_aw_pend_q <= 1'b1;
                            wr_w_pend_q  <= 1'b1;
                            wr_st        <= WR_ISSUE;
                        end
                    end
                end

                WR_ISSUE: begin
                    // Guard against slave entering soft-reset mid-transaction
                    if (((wr_slv_q == SLV_CORE)    && !core_alive_q) ||
                        ((wr_slv_q == SLV_DMA)     && !dma_alive_q)  ||
                        ((wr_slv_q == SLV_EXT_GPU) && !gpu_alive_q)) begin
                        wr_aw_pend_q <= 1'b0;
                        wr_w_pend_q  <= 1'b0;
                        wr_bresp_q   <= 2'b10;
                        wr_st        <= WR_RESP;
                    end else begin
                        if (wr_aw_pend_q && wr_slv_awready) wr_aw_pend_q <= 1'b0;
                        if (wr_w_pend_q  && wr_slv_wready)  wr_w_pend_q  <= 1'b0;
                        if (wr_slv_bvalid) begin
                            wr_aw_pend_q <= 1'b0;
                            wr_w_pend_q  <= 1'b0;
                            wr_bresp_q   <= wr_slv_bresp;
                            wr_st        <= WR_RESP;
                        end
                    end
                end

                WR_RESP: begin
                    if ((wr_owner_q == 1'b0 && host_csr_bready) ||
                        (wr_owner_q == 1'b1 && dbg_bready)) begin
                        wr_st <= WR_IDLE;
                    end
                end

                default: wr_st <= WR_IDLE;
            endcase
        end
    end

    // Track first software write to SG_DMA.MEM_ROUTE_CFG (0x2120) so boot strap[0]
    // cleanly defines the initial LOCAL_VRAM / SYS_DIRECT routing until SW overrides it.
    always_ff @(posedge clk_core or negedge rst_dma_n) begin
        if (!rst_dma_n) begin
            mem_route_sw_override_q <= 1'b0;
        end else if ((wr_st == WR_ISSUE) && (wr_slv_q == SLV_DMA) && wr_slv_bvalid &&
                     (wr_addr_q[7:2] == NICODC_SG_DMA_MEM_ROUTE_CFG[7:2]) && wr_strb_q[0]) begin
            mem_route_sw_override_q <= 1'b1;
        end
    end

    // Track first software write to PHY.DPI_CTRL (0x1028) so boot strap[2] can set default DDR
    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            dpi_ctrl_sw_override_q <= 1'b0;
        end else if ((wr_st == WR_ISSUE) && (wr_slv_q == SLV_CORE) && wr_slv_bvalid &&
                     (wr_addr_q[12:2] == NICODC_QSFP_HDMI_PHY_DPI_CTRL[12:2]) && wr_strb_q[0]) begin
            dpi_ctrl_sw_override_q <= 1'b1;
        end
    end

    // ---- 5b. Read Channel Arbiter + 4-Slave Decoder ----
    typedef enum logic [1:0] {
        RD_IDLE  = 2'd0,
        RD_ISSUE = 2'd1,
        RD_RESP  = 2'd2
    } csr_rd_state_t;

    csr_rd_state_t rd_st;
    logic          rd_rr_q;
    logic          rd_owner_q;
    logic [2:0]    rd_slv_q;
    logic [15:0]   rd_addr_q;
    logic          rd_ar_pend_q;
    logic [31:0]   rd_data_q;
    logic [1:0]    rd_rresp_q;

    wire rd_pick_m1 = dbg_arvalid && (!host_csr_arvalid || rd_rr_q);
    wire rd_pick_m0 = host_csr_arvalid && !rd_pick_m1;

    assign host_csr_arready = (rd_st == RD_IDLE) && rd_pick_m0;
    assign dbg_arready      = (rd_st == RD_IDLE) && rd_pick_m1;

    assign host_csr_rvalid = (rd_st == RD_RESP) && (rd_owner_q == 1'b0);
    assign host_csr_rdata  = rd_data_q;
    assign host_csr_rresp  = rd_rresp_q;
    assign dbg_rvalid      = (rd_st == RD_RESP) && (rd_owner_q == 1'b1);
    assign dbg_rdata       = rd_data_q;
    assign dbg_rresp       = rd_rresp_q;

    assign core_arvalid    = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_CORE) && rd_ar_pend_q;
    assign core_araddr     = rd_addr_q;
    assign core_rready     = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_CORE);

    assign cru_arvalid     = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_CRU) && rd_ar_pend_q;
    assign cru_araddr      = rd_addr_q;
    assign cru_rready      = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_CRU);

    assign dma_csr_arvalid = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_DMA) && rd_ar_pend_q;
    assign dma_csr_araddr  = rd_addr_q;
    assign dma_csr_rready  = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_DMA);

    assign sys_arvalid     = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_SYS) && rd_ar_pend_q;
    assign sys_araddr      = rd_addr_q;
    assign sys_rready      = (rd_st == RD_ISSUE) && (rd_slv_q == SLV_SYS);

    assign m_axil_ext_gpu_arvalid = HAS_EXT_GPU && (rd_st == RD_ISSUE) && (rd_slv_q == SLV_EXT_GPU) && rd_ar_pend_q;
    assign m_axil_ext_gpu_araddr  = rd_addr_q[12:0];
    assign m_axil_ext_gpu_rready  = HAS_EXT_GPU && (rd_st == RD_ISSUE) && (rd_slv_q == SLV_EXT_GPU);

    logic        rd_slv_arready, rd_slv_rvalid;
    logic [31:0] rd_slv_rdata;
    logic [1:0]  rd_slv_rresp;
    always_comb begin
        case (rd_slv_q)
            SLV_CORE: begin
                rd_slv_arready = core_arready;
                rd_slv_rvalid  = core_rvalid;
                rd_slv_rdata   = core_rdata;
                rd_slv_rresp   = core_rresp;
            end
            SLV_CRU: begin
                rd_slv_arready = cru_arready;
                rd_slv_rvalid  = cru_rvalid;
                rd_slv_rdata   = cru_rdata;
                rd_slv_rresp   = cru_rresp;
            end
            SLV_DMA: begin
                rd_slv_arready = dma_csr_arready;
                rd_slv_rvalid  = dma_csr_rvalid;
                rd_slv_rdata   = dma_csr_rdata;
                rd_slv_rresp   = dma_csr_rresp;
            end
            SLV_SYS: begin
                rd_slv_arready = sys_arready;
                rd_slv_rvalid  = sys_rvalid;
                rd_slv_rdata   = sys_rdata;
                rd_slv_rresp   = sys_rresp;
            end
            SLV_EXT_GPU: begin
                rd_slv_arready = m_axil_ext_gpu_arready;
                rd_slv_rvalid  = m_axil_ext_gpu_rvalid;
                rd_slv_rdata   = m_axil_ext_gpu_rdata;
                rd_slv_rresp   = m_axil_ext_gpu_rresp;
            end
            default: begin
                rd_slv_arready = 1'b1;
                rd_slv_rvalid  = 1'b1;
                rd_slv_rdata   = 32'd0;
                rd_slv_rresp   = (rd_slv_q == SLV_INRST) ? 2'b10 : 2'b00;
            end
        endcase
    end

    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            rd_st        <= RD_IDLE;
            rd_rr_q      <= 1'b0;
            rd_owner_q   <= 1'b0;
            rd_slv_q     <= SLV_UNMAP;
            rd_addr_q    <= 16'd0;
            rd_ar_pend_q <= 1'b0;
            rd_data_q    <= 32'd0;
            rd_rresp_q   <= 2'b00;
        end else begin
            case (rd_st)
                RD_IDLE: begin
                    if (rd_pick_m0 || rd_pick_m1) begin
                        automatic logic        pick_m1  = rd_pick_m1;
                        automatic logic [15:0] sel_addr = pick_m1 ? dbg_araddr : host_csr_araddr;
                        automatic logic [2:0]  sel_slv  = decode_csr_slave(sel_addr[15:8], core_alive_q, dma_alive_q, gpu_alive_q);

                        rd_owner_q <= pick_m1;
                        rd_rr_q    <= ~pick_m1;
                        rd_addr_q  <= sel_addr;
                        rd_slv_q   <= sel_slv;

                        if ((sel_slv == SLV_UNMAP) || (sel_slv == SLV_INRST)) begin
                            rd_data_q  <= 32'd0;
                            rd_rresp_q <= (sel_slv == SLV_INRST) ? 2'b10 : 2'b00;
                            rd_st      <= RD_RESP;
                        end else begin
                            rd_ar_pend_q <= 1'b1;
                            rd_st        <= RD_ISSUE;
                        end
                    end
                end

                RD_ISSUE: begin
                    if (((rd_slv_q == SLV_CORE)    && !core_alive_q) ||
                        ((rd_slv_q == SLV_DMA)     && !dma_alive_q)  ||
                        ((rd_slv_q == SLV_EXT_GPU) && !gpu_alive_q)) begin
                        rd_ar_pend_q <= 1'b0;
                        rd_data_q    <= 32'd0;
                        rd_rresp_q   <= 2'b10;
                        rd_st        <= RD_RESP;
                    end else begin
                        if (rd_ar_pend_q && rd_slv_arready) rd_ar_pend_q <= 1'b0;
                        if (rd_slv_rvalid) begin
                            rd_ar_pend_q <= 1'b0;
                            // Reflect effective boot-strapped memory route on MEM_ROUTE_CFG readback
                            if ((rd_slv_q == SLV_DMA) && !mem_route_sw_override_q &&
                                (rd_addr_q[7:2] == NICODC_SG_DMA_MEM_ROUTE_CFG[7:2])) begin
                                rd_data_q <= {rd_slv_rdata[31:2], boot_mem_mode, boot_mem_mode};
                            end else begin
                                rd_data_q <= rd_slv_rdata;
                            end
                            rd_rresp_q <= rd_slv_rresp;
                            rd_st      <= RD_RESP;
                        end
                    end
                end

                RD_RESP: begin
                    if ((rd_owner_q == 1'b0 && host_csr_rready) ||
                        (rd_owner_q == 1'b1 && dbg_rready)) begin
                        rd_st <= RD_IDLE;
                    end
                end

                default: rd_st <= RD_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 6. Display Controller Core (nicodc_core: 0x0000..0x1FFF)
    // =========================================================================
    logic        dc_rd_arvalid, dc_rd_arready;
    logic [1:0]  dc_rd_arid;
    logic [47:0] dc_rd_araddr;
    logic [7:0]  dc_rd_arlen;
    logic [2:0]  dc_rd_arsize;
    logic [1:0]  dc_rd_arburst;
    logic [3:0]  dc_rd_arqos;
    logic        dc_rd_rvalid, dc_rd_rready;
    logic [1:0]  dc_rd_rid;
    logic [63:0] dc_rd_rdata;
    logic        dc_rd_rlast;
    logic [1:0]  dc_rd_rresp;

    logic        dc_wb_awvalid, dc_wb_awready;
    logic [47:0] dc_wb_awaddr;
    logic [7:0]  dc_wb_awlen;
    logic [2:0]  dc_wb_awsize;
    logic [1:0]  dc_wb_awburst;
    logic        dc_wb_wvalid, dc_wb_wready;
    logic [63:0] dc_wb_wdata;
    logic [7:0]  dc_wb_wstrb;
    logic        dc_wb_wlast;
    logic        dc_wb_bvalid, dc_wb_bready;
    logic [1:0]  dc_wb_bresp;

    logic        core_irq;
    logic        sg_dma_irq;

    logic        pix_out_valid, pix_out_ready;
    logic [9:0]  pix_out_r, pix_out_g, pix_out_b;
    logic        pix_out_sof, pix_out_eol, pix_out_eof;
    logic        pix_fifo_urgent;
    logic        pix_fifo_underflow;

    logic        vblank_pulse_dc;
    logic        in_vblank_dc;
    logic [15:0] cur_line_dc;

    logic        disp_crtc_en;
    logic [1:0]  disp_out_bpc;
    logic [15:0] disp_h_active, disp_h_fp, disp_h_sync, disp_h_bp;
    logic [15:0] disp_v_active, disp_v_fp, disp_v_sync, disp_v_bp;
    logic [2:0]  disp_polarity;
    logic        disp_vrr_en;
    logic [15:0] disp_vfp_max;
    logic        disp_timing_commit_pulse;
    logic [31:0] disp_dpi_ctrl_reg;
    logic        disp_i2c_recover_pulse;
    logic [31:0] disp_i2c_eddc_seg_reg;

    logic [31:0] phy_ctrl_reg;
    logic [31:0] phy_status_in;
    logic [2:0]  phy_oversample_factor;
    logic [31:0] phy_i2c_ctrl_reg;
    logic        phy_i2c_start_pulse;
    logic [31:0] phy_i2c_stat_in;
    logic [31:0] phy_i2c_addr_reg;
    logic [31:0] phy_i2c_reg_reg;
    logic [31:0] phy_i2c_wdata_reg;
    logic [31:0] phy_i2c_rdata_in;
    logic [31:0] phy_recfg_ctrl_reg;
    logic        phy_recfg_start_pulse;
    logic [15:0] phy_recfg_addr_reg;
    logic [31:0] phy_recfg_wdata_reg;
    logic        hpd_change_pulse;
    logic        i2c_done_pulse;

    nicodc_core #(
        .MAX_SCALER_DST_W (2048),
        .HAS_QSFP_PHY     (1'b0),
        .NUM_PLANES       (NUM_PLANES),
        .HAS_PLANE_LUT    (HAS_PLANE_LUT),
        .HAS_SCALER       (HAS_SCALER),
        .HAS_WRITEBACK    (HAS_WRITEBACK),
        .HAS_DPI_OUT      (1'b1),
        .HAS_LOCAL_VRAM   (1'b1),
        .HAS_SYS_DIRECT   (1'b1),
        .HAS_T64K_LINEBUF (HAS_T64K_LINEBUF),
        .PREFETCH_DEPTH   (PREFETCH_DEPTH),
        .PROFILE_ID       (PROFILE_ID)
    ) u_core (
        .clk                      (clk_core),
        .rst_n                    (rst_core_n),
        .s_axil_awvalid           (core_awvalid),
        .s_axil_awready           (core_awready),
        .s_axil_awaddr            (core_awaddr),
        .s_axil_wvalid            (core_wvalid),
        .s_axil_wready            (core_wready),
        .s_axil_wdata             (core_wdata),
        .s_axil_wstrb             (core_wstrb),
        .s_axil_bvalid            (core_bvalid),
        .s_axil_bready            (core_bready),
        .s_axil_bresp             (core_bresp),
        .s_axil_arvalid           (core_arvalid),
        .s_axil_arready           (core_arready),
        .s_axil_araddr            (core_araddr),
        .s_axil_rvalid            (core_rvalid),
        .s_axil_rready            (core_rready),
        .s_axil_rdata             (core_rdata),
        .s_axil_rresp             (core_rresp),
        .m_axi_rd_arvalid         (dc_rd_arvalid),
        .m_axi_rd_arready         (dc_rd_arready),
        .m_axi_rd_arid            (dc_rd_arid),
        .m_axi_rd_araddr          (dc_rd_araddr),
        .m_axi_rd_arlen           (dc_rd_arlen),
        .m_axi_rd_arsize          (dc_rd_arsize),
        .m_axi_rd_arburst         (dc_rd_arburst),
        .m_axi_rd_arqos           (dc_rd_arqos),
        .m_axi_rd_rvalid          (dc_rd_rvalid),
        .m_axi_rd_rready          (dc_rd_rready),
        .m_axi_rd_rid             (dc_rd_rid),
        .m_axi_rd_rdata           (dc_rd_rdata),
        .m_axi_rd_rlast           (dc_rd_rlast),
        .m_axi_rd_rresp           (dc_rd_rresp),
        .m_axi_wr_awvalid         (dc_wb_awvalid),
        .m_axi_wr_awready         (dc_wb_awready),
        .m_axi_wr_awaddr          (dc_wb_awaddr),
        .m_axi_wr_awlen           (dc_wb_awlen),
        .m_axi_wr_awsize          (dc_wb_awsize),
        .m_axi_wr_awburst         (dc_wb_awburst),
        .m_axi_wr_wvalid          (dc_wb_wvalid),
        .m_axi_wr_wready          (dc_wb_wready),
        .m_axi_wr_wdata           (dc_wb_wdata),
        .m_axi_wr_wstrb           (dc_wb_wstrb),
        .m_axi_wr_wlast           (dc_wb_wlast),
        .m_axi_wr_bvalid          (dc_wb_bvalid),
        .m_axi_wr_bready          (dc_wb_bready),
        .m_axi_wr_bresp           (dc_wb_bresp),
        .irq                      (core_irq),
        .pix_out_valid            (pix_out_valid),
        .pix_out_ready            (pix_out_ready),
        .pix_out_r                (pix_out_r),
        .pix_out_g                (pix_out_g),
        .pix_out_b                (pix_out_b),
        .pix_out_sof              (pix_out_sof),
        .pix_out_eol              (pix_out_eol),
        .pix_out_eof              (pix_out_eof),
        .pix_fifo_urgent          (pix_fifo_urgent),
        .pix_fifo_underflow       (pix_fifo_underflow),
        .phy_ctrl_reg             (phy_ctrl_reg),
        .phy_status_in            (phy_status_in),
        .phy_oversample_factor    (phy_oversample_factor),
        .phy_tx_clk_freq_hz       (32'd0),
        .phy_i2c_ctrl_reg         (phy_i2c_ctrl_reg),
        .phy_i2c_start_pulse      (phy_i2c_start_pulse),
        .phy_i2c_stat_in          (phy_i2c_stat_in),
        .phy_i2c_addr_reg         (phy_i2c_addr_reg),
        .phy_i2c_reg_reg          (phy_i2c_reg_reg),
        .phy_i2c_wdata_reg        (phy_i2c_wdata_reg),
        .phy_i2c_rdata_in         (phy_i2c_rdata_in),
        .phy_recfg_ctrl_reg       (phy_recfg_ctrl_reg),
        .phy_recfg_start_pulse    (phy_recfg_start_pulse),
        .phy_recfg_stat_in        (3'd0),
        .phy_recfg_addr_reg       (phy_recfg_addr_reg),
        .phy_recfg_wdata_reg      (phy_recfg_wdata_reg),
        .phy_recfg_rdata_in       (32'd0),
        .hpd_change_pulse         (hpd_change_pulse),
        .i2c_done_pulse           (i2c_done_pulse),
        .recfg_done_pulse         (1'b0),
        .dft_scan_mode            (dft_icg_test_en),
        .dft_mbist_en             (mbist_en),
        .ext_vblank_en            (1'b1),
        .ext_vblank_pulse         (vblank_pulse_dc),
        .ext_in_vblank            (in_vblank_dc),
        .ext_cur_line             (cur_line_dc),
        .ext_sg_dma_irq           (sg_dma_irq),
        .ext_wdog_err_pulse       (wdog_timeout_pulse),
        .disp_crtc_en             (disp_crtc_en),
        .disp_out_bpc             (disp_out_bpc),
        .disp_h_active            (disp_h_active),
        .disp_h_fp                (disp_h_fp),
        .disp_h_sync              (disp_h_sync),
        .disp_h_bp                (disp_h_bp),
        .disp_v_active            (disp_v_active),
        .disp_v_fp                (disp_v_fp),
        .disp_v_sync              (disp_v_sync),
        .disp_v_bp                (disp_v_bp),
        .disp_polarity            (disp_polarity),
        .disp_vrr_en              (disp_vrr_en),
        .disp_vfp_max             (disp_vfp_max),
        .disp_timing_commit_pulse (disp_timing_commit_pulse),
        .disp_dpi_ctrl_reg        (disp_dpi_ctrl_reg),
        .disp_i2c_recover_pulse   (disp_i2c_recover_pulse),
        .disp_i2c_eddc_seg_reg    (disp_i2c_eddc_seg_reg)
    );

    wire ext_gpu_irq_eff = HAS_EXT_GPU ? ext_gpu_irq_i : 1'b0;
    assign irq_o = core_irq | sg_dma_irq | ext_gpu_irq_eff;

    // =========================================================================
    // 7. Async 1-Pixel/Cycle Parallel DPI Display Bridge (clk_core -> clk_pix)
    // =========================================================================
    wire [2:0] eff_dpi_polarity = {
        disp_polarity[2] ^ disp_dpi_ctrl_reg[4], // DE polarity
        disp_polarity[1] ^ disp_dpi_ctrl_reg[6], // VSYNC polarity
        disp_polarity[0] ^ disp_dpi_ctrl_reg[5]  // HSYNC polarity
    };

    // Strap bit 2 (or SPI header override) selects default DDR mode until SW writes DPI_CTRL
    wire [1:0] eff_dpi_mode = dpi_ctrl_sw_override_q
                              ? disp_dpi_ctrl_reg[2:1]
                              : (boot_dpi_ddr ? 2'd1 : disp_dpi_ctrl_reg[2:1]);

    logic [31:0]                      dpi_underrun_cnt;
    logic [$clog2(DISP_FIFO_DEPTH):0] dpi_fifo_fill_dc;
    logic [31:0]                      dpi_tx_frame_cnt_dc;
    logic [31:0]                      dpi_tx_frame_cnt;

    nicodc_dpi_bridge_1p #(
        .FIFO_DEPTH    (DISP_FIFO_DEPTH),
        .URGENT_THRESH (DISP_FIFO_DEPTH / 4)
    ) u_dpi_bridge (
        .dc_clk              (clk_core),
        .dc_rst_n            (rst_core_n),
        .pix_valid           (pix_out_valid),
        .pix_ready           (pix_out_ready),
        .pix_r               (pix_out_r),
        .pix_g               (pix_out_g),
        .pix_b               (pix_out_b),
        .pix_sof             (pix_out_sof),
        .pix_eol             (pix_out_eol),
        .pix_eof             (pix_out_eof),
        .pix_bpc10           (disp_out_bpc == 2'd2),
        .crtc_en             (disp_crtc_en),
        .h_active            (disp_h_active),
        .h_fp                (disp_h_fp),
        .h_sync              (disp_h_sync),
        .h_bp                (disp_h_bp),
        .v_active            (disp_v_active),
        .v_fp                (disp_v_fp),
        .v_sync              (disp_v_sync),
        .v_bp                (disp_v_bp),
        .polarity            (eff_dpi_polarity),
        .vrr_en              (disp_vrr_en),
        .vfp_max             (disp_vfp_max),
        .commit_pending      (1'b0),
        .timing_commit_pulse (disp_timing_commit_pulse),
        .dpi_en              (disp_dpi_ctrl_reg[0]),
        .dpi_mode            (eff_dpi_mode),
        .dpi_pclk_inv_cfg    (disp_dpi_ctrl_reg[3]),
        .force_fallback      (1'b0),
        .fallback_pat        (3'd0),
        .pix_fifo_urgent     (pix_fifo_urgent),
        .underrun_pulse      (pix_fifo_underflow),
        .underrun_cnt        (dpi_underrun_cnt),
        .fifo_fill_dc        (dpi_fifo_fill_dc),
        .vblank_pulse_dc     (vblank_pulse_dc),
        .in_vblank_dc        (in_vblank_dc),
        .cur_line_dc         (cur_line_dc),
        .tx_frame_cnt_dc     (dpi_tx_frame_cnt_dc),
        .dft_mbist_en        (mbist_en),
        .dft_ema             (dft_ema),
        .pix_clk             (clk_pix),
        .pix_rst_n           (rst_disp_n),
        .dpi_de              (dpi_de),
        .dpi_hsync           (dpi_hsync),
        .dpi_vsync           (dpi_vsync),
        .dpi_data_hi         (dpi_data_hi),
        .dpi_data_lo         (dpi_data_lo),
        .dpi_ddr_mode        (dpi_ddr_mode),
        .dpi_pclk_inv        (dpi_pclk_inv),
        .tx_frame_cnt        (dpi_tx_frame_cnt)
    );

    // =========================================================================
    // 8. Open-Drain DDC / EDID I2C Master + HPD Synchronizer & Debouncer
    // =========================================================================
    logic [1:0]  i2c_op;
    logic [2:0]  i2c_nrd;
    logic        i2c_busy;
    logic        i2c_timeout;
    logic [3:0]  i2c_acks;
    logic [31:0] i2c_rdata;
    logic [15:0] i2c_done_cnt;
    logic        i2c_done_sticky;

    always_comb begin
        if (phy_i2c_ctrl_reg[1]) begin
            i2c_op = (phy_i2c_addr_reg[9:8] == 2'd0) ? 2'd0 : 2'd2;
        end else begin
            i2c_op = (phy_i2c_addr_reg[9:8] == 2'd0) ? 2'd3 : 2'd1;
        end
        i2c_nrd = (disp_i2c_eddc_seg_reg[14:12] == 3'd0) ? 3'd1 : disp_i2c_eddc_seg_reg[14:12];
    end

    nicodc_i2c_master #(
        .CLK_DIV (I2C_CLK_DIV)
    ) u_ddc_i2c (
        .clk           (clk_core),
        .rst_n         (rst_core_n),
        .start         (phy_i2c_start_pulse),
        .op            (i2c_op),
        .addr          (phy_i2c_addr_reg[6:0]),
        .reg_addr      (phy_i2c_reg_reg[7:0]),
        .nrd           (i2c_nrd),
        .nwr           (2'd1),
        .wdata         ({8'd0, phy_i2c_wdata_reg[7:0]}),
        .busy          (i2c_busy),
        .done          (i2c_done_pulse),
        .timeout       (i2c_timeout),
        .acks          (i2c_acks),
        .rdata         (i2c_rdata),
        .done_cnt      (i2c_done_cnt),
        .scl_oe        (i2c_scl_oe),
        .sda_oe        (i2c_sda_oe),
        .scl_in        (i2c_scl_in),
        .sda_in        (i2c_sda_in),
        .seg_en        (disp_i2c_eddc_seg_reg[8]),
        .seg_ptr       (disp_i2c_eddc_seg_reg[7:0]),
        .recover_pulse (disp_i2c_recover_pulse)
    );

    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            i2c_done_sticky <= 1'b0;
        end else if (phy_i2c_start_pulse) begin
            i2c_done_sticky <= 1'b0;
        end else if (i2c_done_pulse) begin
            i2c_done_sticky <= 1'b1;
        end
    end

    wire i2c_nack_flag = i2c_done_sticky && !i2c_acks[0];
    wire i2c_rx_valid  = i2c_done_sticky && phy_i2c_ctrl_reg[1] && !i2c_timeout && i2c_acks[0];
    assign phy_i2c_stat_in  = {27'd0, i2c_rx_valid, i2c_timeout, i2c_nack_flag, i2c_done_sticky, i2c_busy};
    assign phy_i2c_rdata_in = i2c_rdata;

    logic hpd_sync;
    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_hpd (
        .clk   (clk_core),
        .rst_n (rst_core_n),
        .d     (hpd_in),
        .q     (hpd_sync)
    );

    localparam int HPD_CNT_W = (HPD_DEBOUNCE_CYC > 1) ? $clog2(HPD_DEBOUNCE_CYC + 1) : 1;
    logic [HPD_CNT_W-1:0] hpd_cnt;
    logic                 hpd_debounced;

    always_ff @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            hpd_cnt          <= {HPD_CNT_W{1'b0}};
            hpd_debounced    <= 1'b0;
            hpd_change_pulse <= 1'b0;
        end else begin
            hpd_change_pulse <= 1'b0;
            if (hpd_sync == hpd_debounced) begin
                hpd_cnt <= {HPD_CNT_W{1'b0}};
            end else if (hpd_cnt >= HPD_DEBOUNCE_CYC[HPD_CNT_W-1:0]) begin
                hpd_debounced    <= hpd_sync;
                hpd_cnt          <= {HPD_CNT_W{1'b0}};
                hpd_change_pulse <= 1'b1;
            end else begin
                hpd_cnt <= hpd_cnt + {{(HPD_CNT_W-1){1'b0}}, 1'b1};
            end
        end
    end

    // PHY_STATUS: [5]=LINK_UP, [4]=TX_CAL_BUSY(0), [3]=HPD_DEB, [2]=HPD_RAW, [1]=PIX_PLL_LOCK, [0]=CORE_PLL_LOCK
    assign phy_status_in = {26'd0, hpd_debounced, 1'b0, hpd_debounced, hpd_sync,
                            pix_pll_locked, core_pll_locked};

    // =========================================================================
    // 9. Bidirectional AXI4 SG DMA (0x2100..0x21FF) + Dual-Mode Crossbar + VRAM Ctrl
    // =========================================================================
    logic        dma_mem_route_rd;
    logic        dma_mem_route_wb;
    logic        dma_urgent_boost;

    // 128-bit SG DMA Host Master
    logic         dma_host_arvalid, dma_host_arready;
    logic [3:0]   dma_host_arid;
    logic [47:0]  dma_host_araddr;
    logic [7:0]   dma_host_arlen;
    logic [2:0]   dma_host_arsize;
    logic [1:0]   dma_host_arburst;
    logic         dma_host_rvalid, dma_host_rready;
    logic [3:0]   dma_host_rid;
    logic [127:0] dma_host_rdata;
    logic [1:0]   dma_host_rresp;
    logic         dma_host_rlast;

    logic         dma_host_awvalid, dma_host_awready;
    logic [3:0]   dma_host_awid;
    logic [47:0]  dma_host_awaddr;
    logic [7:0]   dma_host_awlen;
    logic [2:0]   dma_host_awsize;
    logic [1:0]   dma_host_awburst;
    logic         dma_host_wvalid, dma_host_wready;
    logic [127:0] dma_host_wdata;
    logic [15:0]  dma_host_wstrb;
    logic         dma_host_wlast;
    logic         dma_host_bvalid, dma_host_bready;
    logic [3:0]   dma_host_bid;
    logic [1:0]   dma_host_bresp;

    // 128-bit SG DMA VRAM Master
    logic         dma_vram_arvalid, dma_vram_arready;
    logic [3:0]   dma_vram_arid;
    logic [31:0]  dma_vram_araddr;
    logic [7:0]   dma_vram_arlen;
    logic [2:0]   dma_vram_arsize;
    logic [1:0]   dma_vram_arburst;
    logic         dma_vram_rvalid, dma_vram_rready;
    logic [3:0]   dma_vram_rid;
    logic [127:0] dma_vram_rdata;
    logic [1:0]   dma_vram_rresp;
    logic         dma_vram_rlast;

    logic         dma_vram_awvalid, dma_vram_awready;
    logic [3:0]   dma_vram_awid;
    logic [31:0]  dma_vram_awaddr;
    logic [7:0]   dma_vram_awlen;
    logic [2:0]   dma_vram_awsize;
    logic [1:0]   dma_vram_awburst;
    logic         dma_vram_wvalid, dma_vram_wready;
    logic [127:0] dma_vram_wdata;
    logic [15:0]  dma_vram_wstrb;
    logic         dma_vram_wlast;
    logic         dma_vram_bvalid, dma_vram_bready;
    logic [3:0]   dma_vram_bid;
    logic [1:0]   dma_vram_bresp;

    generate
        if (HAS_SG_DMA) begin : g_sg_dma
            nicodc_sg_dma_axi #(
                .DATA_FIFO_DEPTH    (512),
                .DESC_FIFO_DEPTH    (64),
                .MAX_BURST_BEATS    (32),
                .MAX_INFLIGHT_BEATS (256),
                .MAX_WR_OUTSTANDING (16)
            ) u_sg_dma (
                .clk                (clk_core),
                .rst_n              (rst_dma_n),
                .dft_mbist_en       (mbist_en),
                .dft_ema            (dft_ema),
                .s_axil_awvalid     (dma_csr_awvalid),
                .s_axil_awready     (dma_csr_awready),
                .s_axil_awaddr      (dma_csr_awaddr),
                .s_axil_wvalid      (dma_csr_wvalid),
                .s_axil_wready      (dma_csr_wready),
                .s_axil_wdata       (dma_csr_wdata),
                .s_axil_wstrb       (dma_csr_wstrb),
                .s_axil_bvalid      (dma_csr_bvalid),
                .s_axil_bready      (dma_csr_bready),
                .s_axil_bresp       (dma_csr_bresp),
                .s_axil_arvalid     (dma_csr_arvalid),
                .s_axil_arready     (dma_csr_arready),
                .s_axil_araddr      (dma_csr_araddr),
                .s_axil_rvalid      (dma_csr_rvalid),
                .s_axil_rready      (dma_csr_rready),
                .s_axil_rdata       (dma_csr_rdata),
                .s_axil_rresp       (dma_csr_rresp),
                .mem_route_rd       (dma_mem_route_rd),
                .mem_route_wb       (dma_mem_route_wb),
                .urgent_boost       (dma_urgent_boost),
                .dma_irq            (sg_dma_irq),
                .m_axi_host_arvalid (dma_host_arvalid),
                .m_axi_host_arready (dma_host_arready),
                .m_axi_host_arid    (dma_host_arid),
                .m_axi_host_araddr  (dma_host_araddr),
                .m_axi_host_arlen   (dma_host_arlen),
                .m_axi_host_arsize  (dma_host_arsize),
                .m_axi_host_arburst (dma_host_arburst),
                .m_axi_host_rvalid  (dma_host_rvalid),
                .m_axi_host_rready  (dma_host_rready),
                .m_axi_host_rid     (dma_host_rid),
                .m_axi_host_rdata   (dma_host_rdata),
                .m_axi_host_rresp   (dma_host_rresp),
                .m_axi_host_rlast   (dma_host_rlast),
                .m_axi_host_awvalid (dma_host_awvalid),
                .m_axi_host_awready (dma_host_awready),
                .m_axi_host_awid    (dma_host_awid),
                .m_axi_host_awaddr  (dma_host_awaddr),
                .m_axi_host_awlen   (dma_host_awlen),
                .m_axi_host_awsize  (dma_host_awsize),
                .m_axi_host_awburst (dma_host_awburst),
                .m_axi_host_wvalid  (dma_host_wvalid),
                .m_axi_host_wready  (dma_host_wready),
                .m_axi_host_wdata   (dma_host_wdata),
                .m_axi_host_wstrb   (dma_host_wstrb),
                .m_axi_host_wlast   (dma_host_wlast),
                .m_axi_host_bvalid  (dma_host_bvalid),
                .m_axi_host_bready  (dma_host_bready),
                .m_axi_host_bid     (dma_host_bid),
                .m_axi_host_bresp   (dma_host_bresp),
                .m_axi_vram_arvalid (dma_vram_arvalid),
                .m_axi_vram_arready (dma_vram_arready),
                .m_axi_vram_arid    (dma_vram_arid),
                .m_axi_vram_araddr  (dma_vram_araddr),
                .m_axi_vram_arlen   (dma_vram_arlen),
                .m_axi_vram_arsize  (dma_vram_arsize),
                .m_axi_vram_arburst (dma_vram_arburst),
                .m_axi_vram_rvalid  (dma_vram_rvalid),
                .m_axi_vram_rready  (dma_vram_rready),
                .m_axi_vram_rid     (dma_vram_rid),
                .m_axi_vram_rdata   (dma_vram_rdata),
                .m_axi_vram_rresp   (dma_vram_rresp),
                .m_axi_vram_rlast   (dma_vram_rlast),
                .m_axi_vram_awvalid (dma_vram_awvalid),
                .m_axi_vram_awready (dma_vram_awready),
                .m_axi_vram_awid    (dma_vram_awid),
                .m_axi_vram_awaddr  (dma_vram_awaddr),
                .m_axi_vram_awlen   (dma_vram_awlen),
                .m_axi_vram_awsize  (dma_vram_awsize),
                .m_axi_vram_awburst (dma_vram_awburst),
                .m_axi_vram_wvalid  (dma_vram_wvalid),
                .m_axi_vram_wready  (dma_vram_wready),
                .m_axi_vram_wdata   (dma_vram_wdata),
                .m_axi_vram_wstrb   (dma_vram_wstrb),
                .m_axi_vram_wlast   (dma_vram_wlast),
                .m_axi_vram_bvalid  (dma_vram_bvalid),
                .m_axi_vram_bready  (dma_vram_bready),
                .m_axi_vram_bid     (dma_vram_bid),
                .m_axi_vram_bresp   (dma_vram_bresp)
            );
        end else begin : g_no_sg_dma
            // Minimal 3-bit MEM_ROUTE_CFG (0x2120) stub when SG DMA is pruned (e.g. fused with nicoGPU).
            // DMA_ID (0x2100) reads 0 so software auto-detects SG DMA absence while QoS/routing stays live.
            logic        stub_aw_v, stub_w_v;
            logic [5:0]  stub_aw_word_q;
            logic [2:0]  stub_w_bits_q;
            logic        stub_w_strb0_q;
            logic        stub_bvalid_q;
            logic        stub_rvalid_q;
            logic [31:0] stub_rdata_q;
            logic        stub_route_rd_q;
            logic        stub_route_wb_q;
            logic        stub_urgent_q;

            assign dma_csr_awready = !stub_aw_v && !stub_bvalid_q;
            assign dma_csr_wready  = !stub_w_v  && !stub_bvalid_q;
            assign dma_csr_bvalid  = stub_bvalid_q;
            assign dma_csr_bresp   = 2'b00;
            assign dma_csr_arready = !stub_rvalid_q;
            assign dma_csr_rvalid  = stub_rvalid_q;
            assign dma_csr_rdata   = stub_rdata_q;
            assign dma_csr_rresp   = 2'b00;

            assign dma_mem_route_rd = stub_route_rd_q;
            assign dma_mem_route_wb = stub_route_wb_q;
            assign dma_urgent_boost = stub_urgent_q;
            assign sg_dma_irq       = 1'b0;

            always_ff @(posedge clk_core or negedge rst_dma_n) begin
                if (!rst_dma_n) begin
                    stub_aw_v       <= 1'b0;
                    stub_w_v        <= 1'b0;
                    stub_aw_word_q  <= 6'd0;
                    stub_w_bits_q   <= 3'd0;
                    stub_w_strb0_q  <= 1'b0;
                    stub_bvalid_q   <= 1'b0;
                    stub_rvalid_q   <= 1'b0;
                    stub_rdata_q    <= 32'd0;
                    stub_route_rd_q <= 1'b0;
                    stub_route_wb_q <= 1'b0;
                    stub_urgent_q   <= 1'b0;
                end else begin
                    if (stub_bvalid_q && dma_csr_bready) stub_bvalid_q <= 1'b0;
                    if (dma_csr_awvalid && dma_csr_awready) begin
                        stub_aw_v      <= 1'b1;
                        stub_aw_word_q <= dma_csr_awaddr[7:2];
                    end
                    if (dma_csr_wvalid && dma_csr_wready) begin
                        stub_w_v       <= 1'b1;
                        stub_w_bits_q  <= {dma_csr_wdata[4], dma_csr_wdata[1:0]};
                        stub_w_strb0_q <= dma_csr_wstrb[0];
                    end
                    if ((stub_aw_v || (dma_csr_awvalid && dma_csr_awready)) &&
                        (stub_w_v  || (dma_csr_wvalid  && dma_csr_wready))  &&
                        !stub_bvalid_q) begin
                        automatic logic [5:0] wa = stub_aw_v ? stub_aw_word_q : dma_csr_awaddr[7:2];
                        automatic logic [2:0] wb = stub_w_v  ? stub_w_bits_q  : {dma_csr_wdata[4], dma_csr_wdata[1:0]};
                        automatic logic       ws = stub_w_v  ? stub_w_strb0_q : dma_csr_wstrb[0];
                        stub_aw_v     <= 1'b0;
                        stub_w_v      <= 1'b0;
                        stub_bvalid_q <= 1'b1;
                        if ((wa == NICODC_SG_DMA_MEM_ROUTE_CFG[7:2]) && ws) begin
                            stub_route_rd_q <= wb[0];
                            stub_route_wb_q <= wb[1];
                            stub_urgent_q   <= wb[2];
                        end
                    end

                    if (stub_rvalid_q && dma_csr_rready) stub_rvalid_q <= 1'b0;
                    if (dma_csr_arvalid && dma_csr_arready) begin
                        stub_rvalid_q <= 1'b1;
                        if (dma_csr_araddr[7:2] == NICODC_SG_DMA_MEM_ROUTE_CFG[7:2]) begin
                            stub_rdata_q <= {27'd0, stub_urgent_q, 2'd0, stub_route_wb_q, stub_route_rd_q};
                        end else begin
                            stub_rdata_q <= 32'd0;
                        end
                    end
                end
            end

            assign dma_host_arvalid = 1'b0;
            assign dma_host_arid    = 4'd0;
            assign dma_host_araddr  = 48'd0;
            assign dma_host_arlen   = 8'd0;
            assign dma_host_arsize  = 3'd4;
            assign dma_host_arburst = 2'b01;
            assign dma_host_rready  = 1'b1;
            assign dma_host_awvalid = 1'b0;
            assign dma_host_awid    = 4'd0;
            assign dma_host_awaddr  = 48'd0;
            assign dma_host_awlen   = 8'd0;
            assign dma_host_awsize  = 3'd4;
            assign dma_host_awburst = 2'b01;
            assign dma_host_wvalid  = 1'b0;
            assign dma_host_wdata   = 128'd0;
            assign dma_host_wstrb   = 16'd0;
            assign dma_host_wlast   = 1'b0;
            assign dma_host_bready  = 1'b1;

            assign dma_vram_arvalid = 1'b0;
            assign dma_vram_arid    = 4'd0;
            assign dma_vram_araddr  = 32'd0;
            assign dma_vram_arlen   = 8'd0;
            assign dma_vram_arsize  = 3'd4;
            assign dma_vram_arburst = 2'b01;
            assign dma_vram_rready  = 1'b1;
            assign dma_vram_awvalid = 1'b0;
            assign dma_vram_awid    = 4'd0;
            assign dma_vram_awaddr  = 32'd0;
            assign dma_vram_awlen   = 8'd0;
            assign dma_vram_awsize  = 3'd4;
            assign dma_vram_awburst = 2'b01;
            assign dma_vram_wvalid  = 1'b0;
            assign dma_vram_wdata   = 128'd0;
            assign dma_vram_wstrb   = 16'd0;
            assign dma_vram_wlast   = 1'b0;
            assign dma_vram_bready  = 1'b1;

            wire unused_no_sg_dma = &{1'b0,
                dma_csr_awaddr[15:8], dma_csr_awaddr[1:0],
                dma_csr_araddr[15:8], dma_csr_araddr[1:0],
                dma_csr_wdata[31:5], dma_csr_wdata[3:2], dma_csr_wstrb[3:1],
                dma_host_arready, dma_host_rvalid, dma_host_rid, dma_host_rdata, dma_host_rresp, dma_host_rlast,
                dma_host_awready, dma_host_wready, dma_host_bvalid, dma_host_bid, dma_host_bresp,
                dma_vram_arready, dma_vram_rvalid, dma_vram_rid, dma_vram_rdata, dma_vram_rresp, dma_vram_rlast,
                dma_vram_awready, dma_vram_wready, dma_vram_bvalid, dma_vram_bid, dma_vram_bresp
            };
        end
    endgenerate

    // Effective runtime dual memory mode (defaulting from boot strap bit 0 until SW writes 0x2120)
    wire eff_mem_route_rd = mem_route_sw_override_q ? dma_mem_route_rd : boot_mem_mode;
    wire eff_mem_route_wb = mem_route_sw_override_q ? dma_mem_route_wb : boot_mem_mode;

    // Host VRAM 64-bit Master (from Parallel Bridge or PCIe BAR4)
    logic        host_vram_arvalid, host_vram_arready;
    logic [1:0]  host_vram_arid;
    logic [31:0] host_vram_araddr;
    logic [7:0]  host_vram_arlen;
    logic [2:0]  host_vram_arsize;
    logic [1:0]  host_vram_arburst;
    logic        host_vram_rvalid, host_vram_rready;
    logic [1:0]  host_vram_rid;
    logic [63:0] host_vram_rdata;
    logic [1:0]  host_vram_rresp;
    logic        host_vram_rlast;

    logic        host_vram_awvalid, host_vram_awready;
    logic [1:0]  host_vram_awid;
    logic [31:0] host_vram_awaddr;
    logic [7:0]  host_vram_awlen;
    logic [2:0]  host_vram_awsize;
    logic [1:0]  host_vram_awburst;
    logic        host_vram_wvalid, host_vram_wready;
    logic [63:0] host_vram_wdata;
    logic [7:0]  host_vram_wstrb;
    logic        host_vram_wlast;
    logic        host_vram_bvalid, host_vram_bready;
    logic [1:0]  host_vram_bid;
    logic [1:0]  host_vram_bresp;

    // Crossbar Slave 0: Local VRAM Controller (64-bit)
    logic        xbar_vram_arvalid, xbar_vram_arready;
    logic [3:0]  xbar_vram_arid;
    logic [31:0] xbar_vram_araddr;
    logic [7:0]  xbar_vram_arlen;
    logic [2:0]  xbar_vram_arsize;
    logic [1:0]  xbar_vram_arburst;
    logic [3:0]  xbar_vram_arqos;
    logic        xbar_vram_rvalid, xbar_vram_rready;
    logic [3:0]  xbar_vram_rid;
    logic [63:0] xbar_vram_rdata;
    logic [1:0]  xbar_vram_rresp;
    logic        xbar_vram_rlast;

    logic        xbar_vram_awvalid, xbar_vram_awready;
    logic [3:0]  xbar_vram_awid;
    logic [31:0] xbar_vram_awaddr;
    logic [7:0]  xbar_vram_awlen;
    logic [2:0]  xbar_vram_awsize;
    logic [1:0]  xbar_vram_awburst;
    logic        xbar_vram_wvalid, xbar_vram_wready;
    logic [63:0] xbar_vram_wdata;
    logic [7:0]  xbar_vram_wstrb;
    logic        xbar_vram_wlast;
    logic        xbar_vram_bvalid, xbar_vram_bready;
    logic [3:0]  xbar_vram_bid;
    logic [1:0]  xbar_vram_bresp;

    // Crossbar Slave 1: Direct System Memory (64-bit)
    logic        xbar_sys_arvalid, xbar_sys_arready;
    logic [3:0]  xbar_sys_arid;
    logic [47:0] xbar_sys_araddr;
    logic [7:0]  xbar_sys_arlen;
    logic [2:0]  xbar_sys_arsize;
    logic [1:0]  xbar_sys_arburst;
    logic [3:0]  xbar_sys_arqos;
    logic        xbar_sys_rvalid, xbar_sys_rready;
    logic [3:0]  xbar_sys_rid;
    logic [63:0] xbar_sys_rdata;
    logic [1:0]  xbar_sys_rresp;
    logic        xbar_sys_rlast;

    logic        xbar_sys_awvalid, xbar_sys_awready;
    logic [3:0]  xbar_sys_awid;
    logic [47:0] xbar_sys_awaddr;
    logic [7:0]  xbar_sys_awlen;
    logic [2:0]  xbar_sys_awsize;
    logic [1:0]  xbar_sys_awburst;
    logic        xbar_sys_wvalid, xbar_sys_wready;
    logic [63:0] xbar_sys_wdata;
    logic [7:0]  xbar_sys_wstrb;
    logic        xbar_sys_wlast;
    logic        xbar_sys_bvalid, xbar_sys_bready;
    logic [3:0]  xbar_sys_bid;
    logic [1:0]  xbar_sys_bresp;

    nicodc_chip_xbar #(
        .OUTSTANDING_DEPTH (16),
        .HAS_SG_DMA        (HAS_SG_DMA),
        .HAS_EXT_GPU_MST   (HAS_EXT_GPU),
        .GPU_ADDR_W        (EXT_GPU_ADDR_W),
        .GPU_ID_W          (EXT_GPU_ID_W)
    ) u_chip_xbar (
        .clk               (clk_core),
        .rst_n             (rst_sys_n),
        .mem_route_rd      (eff_mem_route_rd),
        .mem_route_wb      (eff_mem_route_wb),
        .urgent_boost      (dma_urgent_boost),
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
        .dma_vram_arvalid  (dma_vram_arvalid),
        .dma_vram_arready  (dma_vram_arready),
        .dma_vram_arid     (dma_vram_arid),
        .dma_vram_araddr   (dma_vram_araddr),
        .dma_vram_arlen    (dma_vram_arlen),
        .dma_vram_arsize   (dma_vram_arsize),
        .dma_vram_arburst  (dma_vram_arburst),
        .dma_vram_rvalid   (dma_vram_rvalid),
        .dma_vram_rready   (dma_vram_rready),
        .dma_vram_rid      (dma_vram_rid),
        .dma_vram_rdata    (dma_vram_rdata),
        .dma_vram_rresp    (dma_vram_rresp),
        .dma_vram_rlast    (dma_vram_rlast),
        .dma_vram_awvalid  (dma_vram_awvalid),
        .dma_vram_awready  (dma_vram_awready),
        .dma_vram_awid     (dma_vram_awid),
        .dma_vram_awaddr   (dma_vram_awaddr),
        .dma_vram_awlen    (dma_vram_awlen),
        .dma_vram_awsize   (dma_vram_awsize),
        .dma_vram_awburst  (dma_vram_awburst),
        .dma_vram_wvalid   (dma_vram_wvalid),
        .dma_vram_wready   (dma_vram_wready),
        .dma_vram_wdata    (dma_vram_wdata),
        .dma_vram_wstrb    (dma_vram_wstrb),
        .dma_vram_wlast    (dma_vram_wlast),
        .dma_vram_bvalid   (dma_vram_bvalid),
        .dma_vram_bready   (dma_vram_bready),
        .dma_vram_bid      (dma_vram_bid),
        .dma_vram_bresp    (dma_vram_bresp),
        .host_vram_arvalid (host_vram_arvalid),
        .host_vram_arready (host_vram_arready),
        .host_vram_arid    (host_vram_arid),
        .host_vram_araddr  (host_vram_araddr),
        .host_vram_arlen   (host_vram_arlen),
        .host_vram_arsize  (host_vram_arsize),
        .host_vram_arburst (host_vram_arburst),
        .host_vram_rvalid  (host_vram_rvalid),
        .host_vram_rready  (host_vram_rready),
        .host_vram_rid     (host_vram_rid),
        .host_vram_rdata   (host_vram_rdata),
        .host_vram_rresp   (host_vram_rresp),
        .host_vram_rlast   (host_vram_rlast),
        .host_vram_awvalid (host_vram_awvalid),
        .host_vram_awready (host_vram_awready),
        .host_vram_awid    (host_vram_awid),
        .host_vram_awaddr  (host_vram_awaddr),
        .host_vram_awlen   (host_vram_awlen),
        .host_vram_awsize  (host_vram_awsize),
        .host_vram_awburst (host_vram_awburst),
        .host_vram_wvalid  (host_vram_wvalid),
        .host_vram_wready  (host_vram_wready),
        .host_vram_wdata   (host_vram_wdata),
        .host_vram_wstrb   (host_vram_wstrb),
        .host_vram_wlast   (host_vram_wlast),
        .host_vram_bvalid  (host_vram_bvalid),
        .host_vram_bready  (host_vram_bready),
        .host_vram_bid     (host_vram_bid),
        .host_vram_bresp   (host_vram_bresp),
        .gpu_arvalid       (s_axi_ext_gpu_arvalid),
        .gpu_arready       (s_axi_ext_gpu_arready),
        .gpu_arid          (s_axi_ext_gpu_arid),
        .gpu_araddr        (s_axi_ext_gpu_araddr),
        .gpu_arlen         (s_axi_ext_gpu_arlen),
        .gpu_arsize        (s_axi_ext_gpu_arsize),
        .gpu_arburst       (s_axi_ext_gpu_arburst),
        .gpu_rvalid        (s_axi_ext_gpu_rvalid),
        .gpu_rready        (s_axi_ext_gpu_rready),
        .gpu_rid           (s_axi_ext_gpu_rid),
        .gpu_rdata         (s_axi_ext_gpu_rdata),
        .gpu_rresp         (s_axi_ext_gpu_rresp),
        .gpu_rlast         (s_axi_ext_gpu_rlast),
        .gpu_awvalid       (s_axi_ext_gpu_awvalid),
        .gpu_awready       (s_axi_ext_gpu_awready),
        .gpu_awid          (s_axi_ext_gpu_awid),
        .gpu_awaddr        (s_axi_ext_gpu_awaddr),
        .gpu_awlen         (s_axi_ext_gpu_awlen),
        .gpu_awsize        (s_axi_ext_gpu_awsize),
        .gpu_awburst       (s_axi_ext_gpu_awburst),
        .gpu_wvalid        (s_axi_ext_gpu_wvalid),
        .gpu_wready        (s_axi_ext_gpu_wready),
        .gpu_wdata         (s_axi_ext_gpu_wdata),
        .gpu_wstrb         (s_axi_ext_gpu_wstrb),
        .gpu_wlast         (s_axi_ext_gpu_wlast),
        .gpu_bvalid        (s_axi_ext_gpu_bvalid),
        .gpu_bready        (s_axi_ext_gpu_bready),
        .gpu_bid           (s_axi_ext_gpu_bid),
        .gpu_bresp         (s_axi_ext_gpu_bresp),
        .m_vram_arvalid    (xbar_vram_arvalid),
        .m_vram_arready    (xbar_vram_arready),
        .m_vram_arid       (xbar_vram_arid),
        .m_vram_araddr     (xbar_vram_araddr),
        .m_vram_arlen      (xbar_vram_arlen),
        .m_vram_arsize     (xbar_vram_arsize),
        .m_vram_arburst    (xbar_vram_arburst),
        .m_vram_arqos      (xbar_vram_arqos),
        .m_vram_rvalid     (xbar_vram_rvalid),
        .m_vram_rready     (xbar_vram_rready),
        .m_vram_rid        (xbar_vram_rid),
        .m_vram_rdata      (xbar_vram_rdata),
        .m_vram_rresp      (xbar_vram_rresp),
        .m_vram_rlast      (xbar_vram_rlast),
        .m_vram_awvalid    (xbar_vram_awvalid),
        .m_vram_awready    (xbar_vram_awready),
        .m_vram_awid       (xbar_vram_awid),
        .m_vram_awaddr     (xbar_vram_awaddr),
        .m_vram_awlen      (xbar_vram_awlen),
        .m_vram_awsize     (xbar_vram_awsize),
        .m_vram_awburst    (xbar_vram_awburst),
        .m_vram_wvalid     (xbar_vram_wvalid),
        .m_vram_wready     (xbar_vram_wready),
        .m_vram_wdata      (xbar_vram_wdata),
        .m_vram_wstrb      (xbar_vram_wstrb),
        .m_vram_wlast      (xbar_vram_wlast),
        .m_vram_bvalid     (xbar_vram_bvalid),
        .m_vram_bready     (xbar_vram_bready),
        .m_vram_bid        (xbar_vram_bid),
        .m_vram_bresp      (xbar_vram_bresp),
        .m_sys_mem_arvalid (xbar_sys_arvalid),
        .m_sys_mem_arready (xbar_sys_arready),
        .m_sys_mem_arid    (xbar_sys_arid),
        .m_sys_mem_araddr  (xbar_sys_araddr),
        .m_sys_mem_arlen   (xbar_sys_arlen),
        .m_sys_mem_arsize  (xbar_sys_arsize),
        .m_sys_mem_arburst (xbar_sys_arburst),
        .m_sys_mem_arqos   (xbar_sys_arqos),
        .m_sys_mem_rvalid  (xbar_sys_rvalid),
        .m_sys_mem_rready  (xbar_sys_rready),
        .m_sys_mem_rid     (xbar_sys_rid),
        .m_sys_mem_rdata   (xbar_sys_rdata),
        .m_sys_mem_rresp   (xbar_sys_rresp),
        .m_sys_mem_rlast   (xbar_sys_rlast),
        .m_sys_mem_awvalid (xbar_sys_awvalid),
        .m_sys_mem_awready (xbar_sys_awready),
        .m_sys_mem_awid    (xbar_sys_awid),
        .m_sys_mem_awaddr  (xbar_sys_awaddr),
        .m_sys_mem_awlen   (xbar_sys_awlen),
        .m_sys_mem_awsize  (xbar_sys_awsize),
        .m_sys_mem_awburst (xbar_sys_awburst),
        .m_sys_mem_wvalid  (xbar_sys_wvalid),
        .m_sys_mem_wready  (xbar_sys_wready),
        .m_sys_mem_wdata   (xbar_sys_wdata),
        .m_sys_mem_wstrb   (xbar_sys_wstrb),
        .m_sys_mem_wlast   (xbar_sys_wlast),
        .m_sys_mem_bvalid  (xbar_sys_bvalid),
        .m_sys_mem_bready  (xbar_sys_bready),
        .m_sys_mem_bid     (xbar_sys_bid),
        .m_sys_mem_bresp   (xbar_sys_bresp)
    );

    nicodc_vram_stub_ctrl #(
        .ID_W         (4),
        .EXT_DATA_W   (EXT_VRAM_DATA_W),
        .READ_LATENCY (VRAM_READ_LAT)
    ) u_vram_ctrl (
        .clk           (clk_core),
        .rst_n         (rst_vram_n),
        .s_axi_arvalid (xbar_vram_arvalid),
        .s_axi_arready (xbar_vram_arready),
        .s_axi_arid    (xbar_vram_arid),
        .s_axi_araddr  (xbar_vram_araddr),
        .s_axi_arlen   (xbar_vram_arlen),
        .s_axi_arsize  (xbar_vram_arsize),
        .s_axi_arburst (xbar_vram_arburst),
        .s_axi_arqos   (xbar_vram_arqos),
        .s_axi_rvalid  (xbar_vram_rvalid),
        .s_axi_rready  (xbar_vram_rready),
        .s_axi_rid     (xbar_vram_rid),
        .s_axi_rdata   (xbar_vram_rdata),
        .s_axi_rresp   (xbar_vram_rresp),
        .s_axi_rlast   (xbar_vram_rlast),
        .s_axi_awvalid (xbar_vram_awvalid),
        .s_axi_awready (xbar_vram_awready),
        .s_axi_awid    (xbar_vram_awid),
        .s_axi_awaddr  (xbar_vram_awaddr),
        .s_axi_awlen   (xbar_vram_awlen),
        .s_axi_awsize  (xbar_vram_awsize),
        .s_axi_awburst (xbar_vram_awburst),
        .s_axi_wvalid  (xbar_vram_wvalid),
        .s_axi_wready  (xbar_vram_wready),
        .s_axi_wdata   (xbar_vram_wdata),
        .s_axi_wstrb   (xbar_vram_wstrb),
        .s_axi_wlast   (xbar_vram_wlast),
        .s_axi_bvalid  (xbar_vram_bvalid),
        .s_axi_bready  (xbar_vram_bready),
        .s_axi_bid     (xbar_vram_bid),
        .s_axi_bresp   (xbar_vram_bresp),
        .mem_cs_n      (vram_mem_cs_n),
        .mem_adv_n     (vram_mem_adv_n),
        .mem_we_n      (vram_mem_we_n),
        .mem_oe_n      (vram_mem_oe_n),
        .mem_dq_in     (vram_mem_dq_in),
        .mem_dq_out    (vram_mem_dq_out),
        .mem_dq_oe     (vram_mem_dq_oe),
        .mem_be        (vram_mem_be),
        .mem_wait      (vram_mem_wait)
    );

    // =========================================================================
    // 10. AXI Bus-Hang Activity Monitor -> nicodc_boot_otp Watchdog
    //     Counts only while a downstream memory transaction is waiting/in-flight
    //     with zero handshake progress, preventing false triggers during healthy scanout.
    // =========================================================================
    logic [5:0] vram_rd_outst_q, vram_wr_outst_q;
    logic [5:0] sys_rd_outst_q,  sys_wr_outst_q;

    wire vram_ar_hs = xbar_vram_arvalid && xbar_vram_arready;
    wire vram_r_hs  = xbar_vram_rvalid  && xbar_vram_rready;
    wire vram_aw_hs = xbar_vram_awvalid && xbar_vram_awready;
    wire vram_w_hs  = xbar_vram_wvalid  && xbar_vram_wready;
    wire vram_b_hs  = xbar_vram_bvalid  && xbar_vram_bready;

    wire sys_ar_hs  = xbar_sys_arvalid  && xbar_sys_arready;
    wire sys_r_hs   = xbar_sys_rvalid   && xbar_sys_rready;
    wire sys_aw_hs  = xbar_sys_awvalid  && xbar_sys_awready;
    wire sys_w_hs   = xbar_sys_wvalid   && xbar_sys_wready;
    wire sys_b_hs   = xbar_sys_bvalid   && xbar_sys_bready;

    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            vram_rd_outst_q <= 6'd0;
            vram_wr_outst_q <= 6'd0;
            sys_rd_outst_q  <= 6'd0;
            sys_wr_outst_q  <= 6'd0;
        end else begin
            vram_rd_outst_q <= vram_rd_outst_q + {5'd0, vram_ar_hs} - {5'd0, (vram_r_hs && xbar_vram_rlast)};
            vram_wr_outst_q <= vram_wr_outst_q + {5'd0, vram_aw_hs} - {5'd0, vram_b_hs};
            sys_rd_outst_q  <= sys_rd_outst_q  + {5'd0, sys_ar_hs}  - {5'd0, (sys_r_hs && xbar_sys_rlast)};
            sys_wr_outst_q  <= sys_wr_outst_q  + {5'd0, sys_aw_hs}  - {5'd0, sys_b_hs};
        end
    end

    wire any_bus_waiting = xbar_vram_arvalid || xbar_vram_awvalid || xbar_vram_wvalid ||
                           xbar_sys_arvalid  || xbar_sys_awvalid  || xbar_sys_wvalid  ||
                           (vram_rd_outst_q != 6'd0) || (vram_wr_outst_q != 6'd0) ||
                           (sys_rd_outst_q  != 6'd0) || (sys_wr_outst_q  != 6'd0);
    wire any_bus_progress = vram_ar_hs || vram_r_hs || vram_aw_hs || vram_w_hs || vram_b_hs ||
                            sys_ar_hs  || sys_r_hs  || sys_aw_hs  || sys_w_hs  || sys_b_hs;
    assign bus_txn_stalled = any_bus_waiting && !any_bus_progress;

    // =========================================================================
    // 11. Host Interface Selection (HOST_IF_MODE=0: Parallel Bus, HOST_IF_MODE=1: PCIe EP)
    // =========================================================================
    generate
        if (HOST_IF_MODE == 1'b0) begin : gen_host_par_bridge
            // 128b->64b SG-DMA Host Down-Sizer + 2:1 SysMem Arbiter -> nicodc_host_par_bridge
            // Guarantees BOTH Direct System Memory scanout AND SG-DMA operate over the 24-pin CMOS bus.
            logic        pb_sys_arvalid, pb_sys_arready;
            logic [3:0]  pb_sys_arid;
            logic [47:0] pb_sys_araddr;
            logic [7:0]  pb_sys_arlen;
            logic [2:0]  pb_sys_arsize;
            logic [1:0]  pb_sys_arburst;
            logic [3:0]  pb_sys_arqos;
            logic        pb_sys_rvalid, pb_sys_rready;
            logic [3:0]  pb_sys_rid;
            logic [63:0] pb_sys_rdata;
            logic [1:0]  pb_sys_rresp;
            logic        pb_sys_rlast;

            logic        pb_sys_awvalid, pb_sys_awready;
            logic [3:0]  pb_sys_awid;
            logic [47:0] pb_sys_awaddr;
            logic [7:0]  pb_sys_awlen;
            logic [2:0]  pb_sys_awsize;
            logic [1:0]  pb_sys_awburst;
            logic        pb_sys_wvalid, pb_sys_wready;
            logic [63:0] pb_sys_wdata;
            logic [7:0]  pb_sys_wstrb;
            logic        pb_sys_wlast;
            logic        pb_sys_bvalid, pb_sys_bready;
            logic [3:0]  pb_sys_bid;
            logic [1:0]  pb_sys_bresp;

            // ---- Read Arbiter (xbar_sys vs dma_host 128b->64b) ----
            typedef enum logic [1:0] {
                PR_IDLE   = 2'd0,
                PR_XBAR   = 2'd1,
                PR_DMA_LO = 2'd2,
                PR_DMA_HI = 2'd3
            } par_rd_st_t;

            par_rd_st_t  pr_st;
            logic        pr_rr_q;
            logic [3:0]  pr_dma_id_q;
            logic [63:0] pr_dma_lo_q;
            logic [1:0]  pr_dma_resp_q;

            wire pr_pick_xbar = xbar_sys_arvalid &&
                                (!dma_host_arvalid || xbar_sys_arqos[3] || !pr_rr_q);
            wire pr_pick_dma  = dma_host_arvalid && !pr_pick_xbar;

            assign pb_sys_arvalid   = (pr_st == PR_IDLE) && (pr_pick_xbar || pr_pick_dma);
            assign pb_sys_arid      = pr_pick_xbar ? xbar_sys_arid    : dma_host_arid;
            assign pb_sys_araddr    = pr_pick_xbar ? xbar_sys_araddr  : dma_host_araddr;
            assign pb_sys_arlen     = pr_pick_xbar ? xbar_sys_arlen   : {dma_host_arlen[6:0], 1'b1};
            assign pb_sys_arsize    = pr_pick_xbar ? xbar_sys_arsize  : 3'd3;
            assign pb_sys_arburst   = pr_pick_xbar ? xbar_sys_arburst : 2'b01;
            assign pb_sys_arqos     = pr_pick_xbar ? xbar_sys_arqos   : 4'd0;

            assign xbar_sys_arready = (pr_st == PR_IDLE) && pr_pick_xbar && pb_sys_arready;
            assign dma_host_arready = (pr_st == PR_IDLE) && pr_pick_dma  && pb_sys_arready;

            assign xbar_sys_rvalid  = (pr_st == PR_XBAR) && pb_sys_rvalid;
            assign xbar_sys_rid     = pb_sys_rid;
            assign xbar_sys_rdata   = pb_sys_rdata;
            assign xbar_sys_rresp   = pb_sys_rresp;
            assign xbar_sys_rlast   = pb_sys_rlast;

            assign dma_host_rvalid  = (pr_st == PR_DMA_HI) && pb_sys_rvalid;
            assign dma_host_rid     = pr_dma_id_q;
            assign dma_host_rdata   = {pb_sys_rdata, pr_dma_lo_q};
            assign dma_host_rresp   = pr_dma_resp_q | pb_sys_rresp;
            assign dma_host_rlast   = pb_sys_rlast;

            assign pb_sys_rready    = (pr_st == PR_XBAR)   ? xbar_sys_rready :
                                      (pr_st == PR_DMA_LO) ? 1'b1 :
                                      (pr_st == PR_DMA_HI) ? dma_host_rready : 1'b0;

            always_ff @(posedge clk_core or negedge rst_sys_n) begin
                if (!rst_sys_n) begin
                    pr_st         <= PR_IDLE;
                    pr_rr_q       <= 1'b0;
                    pr_dma_id_q   <= 4'd0;
                    pr_dma_lo_q   <= 64'd0;
                    pr_dma_resp_q <= 2'b00;
                end else begin
                    case (pr_st)
                        PR_IDLE: begin
                            if (xbar_sys_arvalid && xbar_sys_arready) begin
                                pr_rr_q <= 1'b1;
                                pr_st   <= PR_XBAR;
                            end else if (dma_host_arvalid && dma_host_arready) begin
                                pr_rr_q     <= 1'b0;
                                pr_dma_id_q <= dma_host_arid;
                                pr_st       <= PR_DMA_LO;
                            end
                        end
                        PR_XBAR: begin
                            if (pb_sys_rvalid && pb_sys_rready && pb_sys_rlast) begin
                                pr_st <= PR_IDLE;
                            end
                        end
                        PR_DMA_LO: begin
                            if (pb_sys_rvalid && pb_sys_rready) begin
                                pr_dma_lo_q   <= pb_sys_rdata;
                                pr_dma_resp_q <= pb_sys_rresp;
                                pr_st         <= PR_DMA_HI;
                            end
                        end
                        PR_DMA_HI: begin
                            if (pb_sys_rvalid && pb_sys_rready) begin
                                pr_st <= pb_sys_rlast ? PR_IDLE : PR_DMA_LO;
                            end
                        end
                        default: pr_st <= PR_IDLE;
                    endcase
                end
            end

            // ---- Write Arbiter (xbar_sys vs dma_host 128b->64b) ----
            typedef enum logic [2:0] {
                PW_IDLE   = 3'd0,
                PW_XBAR_W = 3'd1,
                PW_XBAR_B = 3'd2,
                PW_DMA_LO = 3'd3,
                PW_DMA_HI = 3'd4,
                PW_DMA_B  = 3'd5
            } par_wr_st_t;

            par_wr_st_t  pw_st;
            logic        pw_rr_q;
            logic [3:0]  pw_dma_id_q;
            logic [63:0] pw_dma_hi_data_q;
            logic [7:0]  pw_dma_hi_strb_q;
            logic        pw_dma_hi_last_q;

            wire pw_pick_xbar = xbar_sys_awvalid && (!dma_host_awvalid || !pw_rr_q);
            wire pw_pick_dma  = dma_host_awvalid && !pw_pick_xbar;

            assign pb_sys_awvalid   = (pw_st == PW_IDLE) && (pw_pick_xbar || pw_pick_dma);
            assign pb_sys_awid      = pw_pick_xbar ? xbar_sys_awid    : dma_host_awid;
            assign pb_sys_awaddr    = pw_pick_xbar ? xbar_sys_awaddr  : dma_host_awaddr;
            assign pb_sys_awlen     = pw_pick_xbar ? xbar_sys_awlen   : {dma_host_awlen[6:0], 1'b1};
            assign pb_sys_awsize    = pw_pick_xbar ? xbar_sys_awsize  : 3'd3;
            assign pb_sys_awburst   = pw_pick_xbar ? xbar_sys_awburst : 2'b01;

            assign xbar_sys_awready = (pw_st == PW_IDLE) && pw_pick_xbar && pb_sys_awready;
            assign dma_host_awready = (pw_st == PW_IDLE) && pw_pick_dma  && pb_sys_awready;

            assign pb_sys_wvalid    = (pw_st == PW_XBAR_W) ? xbar_sys_wvalid :
                                      (pw_st == PW_DMA_LO) ? dma_host_wvalid :
                                      (pw_st == PW_DMA_HI) ? 1'b1 : 1'b0;
            assign pb_sys_wdata     = (pw_st == PW_XBAR_W) ? xbar_sys_wdata :
                                      (pw_st == PW_DMA_LO) ? dma_host_wdata[63:0] :
                                                             pw_dma_hi_data_q;
            assign pb_sys_wstrb     = (pw_st == PW_XBAR_W) ? xbar_sys_wstrb :
                                      (pw_st == PW_DMA_LO) ? dma_host_wstrb[7:0] :
                                                             pw_dma_hi_strb_q;
            assign pb_sys_wlast     = (pw_st == PW_XBAR_W) ? xbar_sys_wlast :
                                      (pw_st == PW_DMA_HI) ? pw_dma_hi_last_q : 1'b0;

            assign xbar_sys_wready  = (pw_st == PW_XBAR_W) && pb_sys_wready;
            assign dma_host_wready  = (pw_st == PW_DMA_LO) && pb_sys_wready;

            assign xbar_sys_bvalid  = (pw_st == PW_XBAR_B) && pb_sys_bvalid;
            assign xbar_sys_bid     = pb_sys_bid;
            assign xbar_sys_bresp   = pb_sys_bresp;

            assign dma_host_bvalid  = (pw_st == PW_DMA_B) && pb_sys_bvalid;
            assign dma_host_bid     = pw_dma_id_q;
            assign dma_host_bresp   = pb_sys_bresp;

            assign pb_sys_bready    = (pw_st == PW_XBAR_B) ? xbar_sys_bready :
                                      (pw_st == PW_DMA_B)  ? dma_host_bready : 1'b0;

            always_ff @(posedge clk_core or negedge rst_sys_n) begin
                if (!rst_sys_n) begin
                    pw_st            <= PW_IDLE;
                    pw_rr_q          <= 1'b0;
                    pw_dma_id_q      <= 4'd0;
                    pw_dma_hi_data_q <= 64'd0;
                    pw_dma_hi_strb_q <= 8'd0;
                    pw_dma_hi_last_q <= 1'b0;
                end else begin
                    case (pw_st)
                        PW_IDLE: begin
                            if (xbar_sys_awvalid && xbar_sys_awready) begin
                                pw_rr_q <= 1'b1;
                                pw_st   <= PW_XBAR_W;
                            end else if (dma_host_awvalid && dma_host_awready) begin
                                pw_rr_q     <= 1'b0;
                                pw_dma_id_q <= dma_host_awid;
                                pw_st       <= PW_DMA_LO;
                            end
                        end
                        PW_XBAR_W: begin
                            if (xbar_sys_wvalid && xbar_sys_wready && xbar_sys_wlast) begin
                                pw_st <= PW_XBAR_B;
                            end
                        end
                        PW_XBAR_B: begin
                            if (pb_sys_bvalid && pb_sys_bready) begin
                                pw_st <= PW_IDLE;
                            end
                        end
                        PW_DMA_LO: begin
                            if (dma_host_wvalid && dma_host_wready) begin
                                pw_dma_hi_data_q <= dma_host_wdata[127:64];
                                pw_dma_hi_strb_q <= dma_host_wstrb[15:8];
                                pw_dma_hi_last_q <= dma_host_wlast;
                                pw_st            <= PW_DMA_HI;
                            end
                        end
                        PW_DMA_HI: begin
                            if (pb_sys_wready) begin
                                pw_st <= pw_dma_hi_last_q ? PW_DMA_B : PW_DMA_LO;
                            end
                        end
                        PW_DMA_B: begin
                            if (pb_sys_bvalid && pb_sys_bready) begin
                                pw_st <= PW_IDLE;
                            end
                        end
                        default: pw_st <= PW_IDLE;
                    endcase
                end
            end

            nicodc_host_par_bridge #(
                .CDC_FIFO_DEPTH  (32),
                .CDC_USE_REGFILE (CDC_USE_REGFILE)
            ) u_host_par_bridge (
                .clk                (clk_core),
                .rst_n              (rst_sys_n),
                .dft_mbist_en       (mbist_en),
                .dft_ema            (dft_ema),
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
                .irq_in             (core_irq | sg_dma_irq),
                .ext_irq_i          (ext_gpu_irq_eff),
                .m_axil_csr_awvalid (host_csr_awvalid),
                .m_axil_csr_awready (host_csr_awready),
                .m_axil_csr_awaddr  (host_csr_awaddr),
                .m_axil_csr_wvalid  (host_csr_wvalid),
                .m_axil_csr_wready  (host_csr_wready),
                .m_axil_csr_wdata   (host_csr_wdata),
                .m_axil_csr_wstrb   (host_csr_wstrb),
                .m_axil_csr_bvalid  (host_csr_bvalid),
                .m_axil_csr_bready  (host_csr_bready),
                .m_axil_csr_bresp   (host_csr_bresp),
                .m_axil_csr_arvalid (host_csr_arvalid),
                .m_axil_csr_arready (host_csr_arready),
                .m_axil_csr_araddr  (host_csr_araddr),
                .m_axil_csr_rvalid  (host_csr_rvalid),
                .m_axil_csr_rready  (host_csr_rready),
                .m_axil_csr_rdata   (host_csr_rdata),
                .m_axil_csr_rresp   (host_csr_rresp),
                .m_axi_vram_arvalid (host_vram_arvalid),
                .m_axi_vram_arready (host_vram_arready),
                .m_axi_vram_arid    (host_vram_arid),
                .m_axi_vram_araddr  (host_vram_araddr),
                .m_axi_vram_arlen   (host_vram_arlen),
                .m_axi_vram_arsize  (host_vram_arsize),
                .m_axi_vram_arburst (host_vram_arburst),
                .m_axi_vram_rvalid  (host_vram_rvalid),
                .m_axi_vram_rready  (host_vram_rready),
                .m_axi_vram_rid     (host_vram_rid),
                .m_axi_vram_rdata   (host_vram_rdata),
                .m_axi_vram_rresp   (host_vram_rresp),
                .m_axi_vram_rlast   (host_vram_rlast),
                .m_axi_vram_awvalid (host_vram_awvalid),
                .m_axi_vram_awready (host_vram_awready),
                .m_axi_vram_awid    (host_vram_awid),
                .m_axi_vram_awaddr  (host_vram_awaddr),
                .m_axi_vram_awlen   (host_vram_awlen),
                .m_axi_vram_awsize  (host_vram_awsize),
                .m_axi_vram_awburst (host_vram_awburst),
                .m_axi_vram_wvalid  (host_vram_wvalid),
                .m_axi_vram_wready  (host_vram_wready),
                .m_axi_vram_wdata   (host_vram_wdata),
                .m_axi_vram_wstrb   (host_vram_wstrb),
                .m_axi_vram_wlast   (host_vram_wlast),
                .m_axi_vram_bvalid  (host_vram_bvalid),
                .m_axi_vram_bready  (host_vram_bready),
                .m_axi_vram_bid     (host_vram_bid),
                .m_axi_vram_bresp   (host_vram_bresp),
                .s_axi_sys_arvalid  (pb_sys_arvalid),
                .s_axi_sys_arready  (pb_sys_arready),
                .s_axi_sys_arid     (pb_sys_arid),
                .s_axi_sys_araddr   (pb_sys_araddr),
                .s_axi_sys_arlen    (pb_sys_arlen),
                .s_axi_sys_arsize   (pb_sys_arsize),
                .s_axi_sys_arburst  (pb_sys_arburst),
                .s_axi_sys_arqos    (pb_sys_arqos),
                .s_axi_sys_rvalid   (pb_sys_rvalid),
                .s_axi_sys_rready   (pb_sys_rready),
                .s_axi_sys_rid      (pb_sys_rid),
                .s_axi_sys_rdata    (pb_sys_rdata),
                .s_axi_sys_rresp    (pb_sys_rresp),
                .s_axi_sys_rlast    (pb_sys_rlast),
                .s_axi_sys_awvalid  (pb_sys_awvalid),
                .s_axi_sys_awready  (pb_sys_awready),
                .s_axi_sys_awid     (pb_sys_awid),
                .s_axi_sys_awaddr   (pb_sys_awaddr),
                .s_axi_sys_awlen    (pb_sys_awlen),
                .s_axi_sys_awsize   (pb_sys_awsize),
                .s_axi_sys_awburst  (pb_sys_awburst),
                .s_axi_sys_wvalid   (pb_sys_wvalid),
                .s_axi_sys_wready   (pb_sys_wready),
                .s_axi_sys_wdata    (pb_sys_wdata),
                .s_axi_sys_wstrb    (pb_sys_wstrb),
                .s_axi_sys_wlast    (pb_sys_wlast),
                .s_axi_sys_bvalid   (pb_sys_bvalid),
                .s_axi_sys_bready   (pb_sys_bready),
                .s_axi_sys_bid      (pb_sys_bid),
                .s_axi_sys_bresp    (pb_sys_bresp)
            );

            // Tie off inactive PCIe outputs cleanly
            assign pcie_flr_rst_pulse  = 1'b0;
            assign s_pcie_bar2_awready = 1'b0;
            assign s_pcie_bar2_wready  = 1'b0;
            assign s_pcie_bar2_bvalid  = 1'b0;
            assign s_pcie_bar2_bid     = 4'd0;
            assign s_pcie_bar2_bresp   = 2'b00;
            assign s_pcie_bar2_arready = 1'b0;
            assign s_pcie_bar2_rvalid  = 1'b0;
            assign s_pcie_bar2_rid     = 4'd0;
            assign s_pcie_bar2_rdata   = 64'd0;
            assign s_pcie_bar2_rresp   = 2'b00;
            assign s_pcie_bar2_rlast   = 1'b0;

            assign s_pcie_bar4_awready = 1'b0;
            assign s_pcie_bar4_wready  = 1'b0;
            assign s_pcie_bar4_bvalid  = 1'b0;
            assign s_pcie_bar4_bid     = 4'd0;
            assign s_pcie_bar4_bresp   = 2'b00;
            assign s_pcie_bar4_arready = 1'b0;
            assign s_pcie_bar4_rvalid  = 1'b0;
            assign s_pcie_bar4_rid     = 4'd0;
            assign s_pcie_bar4_rdata   = 64'd0;
            assign s_pcie_bar4_rresp   = 2'b00;
            assign s_pcie_bar4_rlast   = 1'b0;

            assign m_pcie_mst_arvalid  = 1'b0;
            assign m_pcie_mst_arid     = 4'd0;
            assign m_pcie_mst_araddr   = 48'd0;
            assign m_pcie_mst_arlen    = 8'd0;
            assign m_pcie_mst_arsize   = 3'd4;
            assign m_pcie_mst_arburst  = 2'b01;
            assign m_pcie_mst_arqos    = 4'd0;
            assign m_pcie_mst_rready   = 1'b0;
            assign m_pcie_mst_awvalid  = 1'b0;
            assign m_pcie_mst_awid     = 4'd0;
            assign m_pcie_mst_awaddr   = 48'd0;
            assign m_pcie_mst_awlen    = 8'd0;
            assign m_pcie_mst_awsize   = 3'd4;
            assign m_pcie_mst_awburst  = 2'b01;
            assign m_pcie_mst_wvalid   = 1'b0;
            assign m_pcie_mst_wdata    = 128'd0;
            assign m_pcie_mst_wstrb    = 16'd0;
            assign m_pcie_mst_wlast    = 1'b0;
            assign m_pcie_mst_bready   = 1'b0;

            assign pcie_irq_vec        = 4'd0;
            assign pcie_msi_req        = 1'b0;
            assign pcie_msi_vec        = 3'd0;
            assign pcie_flr_done       = 1'b0;

            logic unused_pcie_inputs;
            assign unused_pcie_inputs = &{
                1'b0,
                dma_host_arlen[7], dma_host_arsize, dma_host_arburst,
                dma_host_awlen[7], dma_host_awsize, dma_host_awburst,
                s_pcie_bar2_awvalid, s_pcie_bar2_awid, s_pcie_bar2_awaddr, s_pcie_bar2_awlen,
                s_pcie_bar2_awsize, s_pcie_bar2_awburst, s_pcie_bar2_wvalid, s_pcie_bar2_wdata,
                s_pcie_bar2_wstrb, s_pcie_bar2_wlast, s_pcie_bar2_bready, s_pcie_bar2_arvalid,
                s_pcie_bar2_arid, s_pcie_bar2_araddr, s_pcie_bar2_arlen, s_pcie_bar2_arsize,
                s_pcie_bar2_arburst, s_pcie_bar2_rready,
                s_pcie_bar4_awvalid, s_pcie_bar4_awid, s_pcie_bar4_awaddr, s_pcie_bar4_awlen,
                s_pcie_bar4_awsize, s_pcie_bar4_awburst, s_pcie_bar4_wvalid, s_pcie_bar4_wdata,
                s_pcie_bar4_wstrb, s_pcie_bar4_wlast, s_pcie_bar4_bready, s_pcie_bar4_arvalid,
                s_pcie_bar4_arid, s_pcie_bar4_araddr, s_pcie_bar4_arlen, s_pcie_bar4_arsize,
                s_pcie_bar4_arburst, s_pcie_bar4_rready,
                m_pcie_mst_arready, m_pcie_mst_rvalid, m_pcie_mst_rid, m_pcie_mst_rdata,
                m_pcie_mst_rresp, m_pcie_mst_rlast, m_pcie_mst_awready, m_pcie_mst_wready,
                m_pcie_mst_bvalid, m_pcie_mst_bid, m_pcie_mst_bresp,
                pcie_msi_ack, pcie_flr_active
            };
        end else begin : gen_host_pcie_adapt
            nicodc_host_pcie_adapt #(
                .OUTSTANDING_DEPTH (16),
                .VRAM_ADDR_MASK    (32'hFFFF_FFFF),
                .FLR_DRAIN_CYCLES  (16)
            ) u_host_pcie_adapt (
                .clk                 (clk_core),
                .rst_n               (rst_sys_n),
                .s_pcie_bar2_awvalid (s_pcie_bar2_awvalid),
                .s_pcie_bar2_awready (s_pcie_bar2_awready),
                .s_pcie_bar2_awid    (s_pcie_bar2_awid),
                .s_pcie_bar2_awaddr  (s_pcie_bar2_awaddr),
                .s_pcie_bar2_awlen   (s_pcie_bar2_awlen),
                .s_pcie_bar2_awsize  (s_pcie_bar2_awsize),
                .s_pcie_bar2_awburst (s_pcie_bar2_awburst),
                .s_pcie_bar2_wvalid  (s_pcie_bar2_wvalid),
                .s_pcie_bar2_wready  (s_pcie_bar2_wready),
                .s_pcie_bar2_wdata   (s_pcie_bar2_wdata),
                .s_pcie_bar2_wstrb   (s_pcie_bar2_wstrb),
                .s_pcie_bar2_wlast   (s_pcie_bar2_wlast),
                .s_pcie_bar2_bvalid  (s_pcie_bar2_bvalid),
                .s_pcie_bar2_bready  (s_pcie_bar2_bready),
                .s_pcie_bar2_bid     (s_pcie_bar2_bid),
                .s_pcie_bar2_bresp   (s_pcie_bar2_bresp),
                .s_pcie_bar2_arvalid (s_pcie_bar2_arvalid),
                .s_pcie_bar2_arready (s_pcie_bar2_arready),
                .s_pcie_bar2_arid    (s_pcie_bar2_arid),
                .s_pcie_bar2_araddr  (s_pcie_bar2_araddr),
                .s_pcie_bar2_arlen   (s_pcie_bar2_arlen),
                .s_pcie_bar2_arsize  (s_pcie_bar2_arsize),
                .s_pcie_bar2_arburst (s_pcie_bar2_arburst),
                .s_pcie_bar2_rvalid  (s_pcie_bar2_rvalid),
                .s_pcie_bar2_rready  (s_pcie_bar2_rready),
                .s_pcie_bar2_rid     (s_pcie_bar2_rid),
                .s_pcie_bar2_rdata   (s_pcie_bar2_rdata),
                .s_pcie_bar2_rresp   (s_pcie_bar2_rresp),
                .s_pcie_bar2_rlast   (s_pcie_bar2_rlast),
                .s_pcie_bar4_awvalid (s_pcie_bar4_awvalid),
                .s_pcie_bar4_awready (s_pcie_bar4_awready),
                .s_pcie_bar4_awid    (s_pcie_bar4_awid),
                .s_pcie_bar4_awaddr  (s_pcie_bar4_awaddr),
                .s_pcie_bar4_awlen   (s_pcie_bar4_awlen),
                .s_pcie_bar4_awsize  (s_pcie_bar4_awsize),
                .s_pcie_bar4_awburst (s_pcie_bar4_awburst),
                .s_pcie_bar4_wvalid  (s_pcie_bar4_wvalid),
                .s_pcie_bar4_wready  (s_pcie_bar4_wready),
                .s_pcie_bar4_wdata   (s_pcie_bar4_wdata),
                .s_pcie_bar4_wstrb   (s_pcie_bar4_wstrb),
                .s_pcie_bar4_wlast   (s_pcie_bar4_wlast),
                .s_pcie_bar4_bvalid  (s_pcie_bar4_bvalid),
                .s_pcie_bar4_bready  (s_pcie_bar4_bready),
                .s_pcie_bar4_bid     (s_pcie_bar4_bid),
                .s_pcie_bar4_bresp   (s_pcie_bar4_bresp),
                .s_pcie_bar4_arvalid (s_pcie_bar4_arvalid),
                .s_pcie_bar4_arready (s_pcie_bar4_arready),
                .s_pcie_bar4_arid    (s_pcie_bar4_arid),
                .s_pcie_bar4_araddr  (s_pcie_bar4_araddr),
                .s_pcie_bar4_arlen   (s_pcie_bar4_arlen),
                .s_pcie_bar4_arsize  (s_pcie_bar4_arsize),
                .s_pcie_bar4_arburst (s_pcie_bar4_arburst),
                .s_pcie_bar4_rvalid  (s_pcie_bar4_rvalid),
                .s_pcie_bar4_rready  (s_pcie_bar4_rready),
                .s_pcie_bar4_rid     (s_pcie_bar4_rid),
                .s_pcie_bar4_rdata   (s_pcie_bar4_rdata),
                .s_pcie_bar4_rresp   (s_pcie_bar4_rresp),
                .s_pcie_bar4_rlast   (s_pcie_bar4_rlast),
                .m_axil_csr_awvalid  (host_csr_awvalid),
                .m_axil_csr_awready  (host_csr_awready),
                .m_axil_csr_awaddr   (host_csr_awaddr),
                .m_axil_csr_wvalid   (host_csr_wvalid),
                .m_axil_csr_wready   (host_csr_wready),
                .m_axil_csr_wdata    (host_csr_wdata),
                .m_axil_csr_wstrb    (host_csr_wstrb),
                .m_axil_csr_bvalid   (host_csr_bvalid),
                .m_axil_csr_bready   (host_csr_bready),
                .m_axil_csr_bresp    (host_csr_bresp),
                .m_axil_csr_arvalid  (host_csr_arvalid),
                .m_axil_csr_arready  (host_csr_arready),
                .m_axil_csr_araddr   (host_csr_araddr),
                .m_axil_csr_rvalid   (host_csr_rvalid),
                .m_axil_csr_rready   (host_csr_rready),
                .m_axil_csr_rdata    (host_csr_rdata),
                .m_axil_csr_rresp    (host_csr_rresp),
                .m_axi_vram_awvalid  (host_vram_awvalid),
                .m_axi_vram_awready  (host_vram_awready),
                .m_axi_vram_awid     (host_vram_awid),
                .m_axi_vram_awaddr   (host_vram_awaddr),
                .m_axi_vram_awlen    (host_vram_awlen),
                .m_axi_vram_awsize   (host_vram_awsize),
                .m_axi_vram_awburst  (host_vram_awburst),
                .m_axi_vram_wvalid   (host_vram_wvalid),
                .m_axi_vram_wready   (host_vram_wready),
                .m_axi_vram_wdata    (host_vram_wdata),
                .m_axi_vram_wstrb    (host_vram_wstrb),
                .m_axi_vram_wlast    (host_vram_wlast),
                .m_axi_vram_bvalid   (host_vram_bvalid),
                .m_axi_vram_bready   (host_vram_bready),
                .m_axi_vram_bid      (host_vram_bid),
                .m_axi_vram_bresp    (host_vram_bresp),
                .m_axi_vram_arvalid  (host_vram_arvalid),
                .m_axi_vram_arready  (host_vram_arready),
                .m_axi_vram_arid     (host_vram_arid),
                .m_axi_vram_araddr   (host_vram_araddr),
                .m_axi_vram_arlen    (host_vram_arlen),
                .m_axi_vram_arsize   (host_vram_arsize),
                .m_axi_vram_arburst  (host_vram_arburst),
                .m_axi_vram_rvalid   (host_vram_rvalid),
                .m_axi_vram_rready   (host_vram_rready),
                .m_axi_vram_rid      (host_vram_rid),
                .m_axi_vram_rdata    (host_vram_rdata),
                .m_axi_vram_rresp    (host_vram_rresp),
                .m_axi_vram_rlast    (host_vram_rlast),
                .s_axi_dma_arvalid   (dma_host_arvalid),
                .s_axi_dma_arready   (dma_host_arready),
                .s_axi_dma_arid      (dma_host_arid),
                .s_axi_dma_araddr    (dma_host_araddr),
                .s_axi_dma_arlen     (dma_host_arlen),
                .s_axi_dma_arsize    (dma_host_arsize),
                .s_axi_dma_arburst   (dma_host_arburst),
                .s_axi_dma_rvalid    (dma_host_rvalid),
                .s_axi_dma_rready    (dma_host_rready),
                .s_axi_dma_rid       (dma_host_rid),
                .s_axi_dma_rdata     (dma_host_rdata),
                .s_axi_dma_rresp     (dma_host_rresp),
                .s_axi_dma_rlast     (dma_host_rlast),
                .s_axi_dma_awvalid   (dma_host_awvalid),
                .s_axi_dma_awready   (dma_host_awready),
                .s_axi_dma_awid      (dma_host_awid),
                .s_axi_dma_awaddr    (dma_host_awaddr),
                .s_axi_dma_awlen     (dma_host_awlen),
                .s_axi_dma_awsize    (dma_host_awsize),
                .s_axi_dma_awburst   (dma_host_awburst),
                .s_axi_dma_wvalid    (dma_host_wvalid),
                .s_axi_dma_wready    (dma_host_wready),
                .s_axi_dma_wdata     (dma_host_wdata),
                .s_axi_dma_wstrb     (dma_host_wstrb),
                .s_axi_dma_wlast     (dma_host_wlast),
                .s_axi_dma_bvalid    (dma_host_bvalid),
                .s_axi_dma_bready    (dma_host_bready),
                .s_axi_dma_bid       (dma_host_bid),
                .s_axi_dma_bresp     (dma_host_bresp),
                .s_axi_sys_arvalid   (xbar_sys_arvalid),
                .s_axi_sys_arready   (xbar_sys_arready),
                .s_axi_sys_arid      (xbar_sys_arid),
                .s_axi_sys_araddr    (xbar_sys_araddr),
                .s_axi_sys_arlen     (xbar_sys_arlen),
                .s_axi_sys_arsize    (xbar_sys_arsize),
                .s_axi_sys_arburst   (xbar_sys_arburst),
                .s_axi_sys_arqos     (xbar_sys_arqos),
                .s_axi_sys_rvalid    (xbar_sys_rvalid),
                .s_axi_sys_rready    (xbar_sys_rready),
                .s_axi_sys_rid       (xbar_sys_rid),
                .s_axi_sys_rdata     (xbar_sys_rdata),
                .s_axi_sys_rresp     (xbar_sys_rresp),
                .s_axi_sys_rlast     (xbar_sys_rlast),
                .s_axi_sys_awvalid   (xbar_sys_awvalid),
                .s_axi_sys_awready   (xbar_sys_awready),
                .s_axi_sys_awid      (xbar_sys_awid),
                .s_axi_sys_awaddr    (xbar_sys_awaddr),
                .s_axi_sys_awlen     (xbar_sys_awlen),
                .s_axi_sys_awsize    (xbar_sys_awsize),
                .s_axi_sys_awburst   (xbar_sys_awburst),
                .s_axi_sys_wvalid    (xbar_sys_wvalid),
                .s_axi_sys_wready    (xbar_sys_wready),
                .s_axi_sys_wdata     (xbar_sys_wdata),
                .s_axi_sys_wstrb     (xbar_sys_wstrb),
                .s_axi_sys_wlast     (xbar_sys_wlast),
                .s_axi_sys_bvalid    (xbar_sys_bvalid),
                .s_axi_sys_bready    (xbar_sys_bready),
                .s_axi_sys_bid       (xbar_sys_bid),
                .s_axi_sys_bresp     (xbar_sys_bresp),
                .m_pcie_mst_arvalid  (m_pcie_mst_arvalid),
                .m_pcie_mst_arready  (m_pcie_mst_arready),
                .m_pcie_mst_arid     (m_pcie_mst_arid),
                .m_pcie_mst_araddr   (m_pcie_mst_araddr),
                .m_pcie_mst_arlen    (m_pcie_mst_arlen),
                .m_pcie_mst_arsize   (m_pcie_mst_arsize),
                .m_pcie_mst_arburst  (m_pcie_mst_arburst),
                .m_pcie_mst_arqos    (m_pcie_mst_arqos),
                .m_pcie_mst_rvalid   (m_pcie_mst_rvalid),
                .m_pcie_mst_rready   (m_pcie_mst_rready),
                .m_pcie_mst_rid      (m_pcie_mst_rid),
                .m_pcie_mst_rdata    (m_pcie_mst_rdata),
                .m_pcie_mst_rresp    (m_pcie_mst_rresp),
                .m_pcie_mst_rlast    (m_pcie_mst_rlast),
                .m_pcie_mst_awvalid  (m_pcie_mst_awvalid),
                .m_pcie_mst_awready  (m_pcie_mst_awready),
                .m_pcie_mst_awid     (m_pcie_mst_awid),
                .m_pcie_mst_awaddr   (m_pcie_mst_awaddr),
                .m_pcie_mst_awlen    (m_pcie_mst_awlen),
                .m_pcie_mst_awsize   (m_pcie_mst_awsize),
                .m_pcie_mst_awburst  (m_pcie_mst_awburst),
                .m_pcie_mst_wvalid   (m_pcie_mst_wvalid),
                .m_pcie_mst_wready   (m_pcie_mst_wready),
                .m_pcie_mst_wdata    (m_pcie_mst_wdata),
                .m_pcie_mst_wstrb    (m_pcie_mst_wstrb),
                .m_pcie_mst_wlast    (m_pcie_mst_wlast),
                .m_pcie_mst_bvalid   (m_pcie_mst_bvalid),
                .m_pcie_mst_bready   (m_pcie_mst_bready),
                .m_pcie_mst_bid      (m_pcie_mst_bid),
                .m_pcie_mst_bresp    (m_pcie_mst_bresp),
                .irq_dc              (core_irq),
                .irq_dma             (sg_dma_irq),
                .irq_wdog            (wdog_timeout_pulse),
                .irq_misc            (hpd_change_pulse | ext_gpu_irq_eff),
                .pcie_irq_vec        (pcie_irq_vec),
                .pcie_msi_req        (pcie_msi_req),
                .pcie_msi_vec        (pcie_msi_vec),
                .pcie_msi_ack        (pcie_msi_ack),
                .pcie_flr_active     (pcie_flr_active),
                .pcie_flr_rst_pulse  (pcie_flr_rst_pulse),
                .pcie_flr_done       (pcie_flr_done)
            );

            // Tie off inactive Parallel Host Bus outputs cleanly
            assign hb_ready    = 1'b0;
            assign hb_data_out = 16'd0;
            assign hb_oe       = 1'b0;
            assign hb_irq_n    = 1'b1;

            logic unused_par_inputs;
            assign unused_par_inputs = &{
                1'b0,
                hb_clk, hb_rst_n, hb_cs_n, hb_wr, hb_valid, hb_last, hb_addr_or_data_in
            };
        end
    endgenerate

    // =========================================================================
    // 12. Absorb Unused Telemetry / Conduit Bits for Zero-Warning -Wall Lint
    // =========================================================================
    logic unused_standalone_sigs;
    assign unused_standalone_sigs = &{
        1'b0,
        core_on_pll, pix_on_pll,
        dft_scan_en_dist, mbist_bank_en, mbist_phase, mbist_addr, mbist_pattern,
        wdog_en, wdog_timeout_shift,
        boot_spi_ok, boot_otp_ok, strap_mode, boot_bypass_pll, boot_trim,
        dpi_underrun_cnt, dpi_fifo_fill_dc, dpi_tx_frame_cnt_dc, dpi_tx_frame_cnt,
        i2c_acks[3:1], i2c_done_cnt,
        phy_ctrl_reg, phy_oversample_factor,
        phy_i2c_ctrl_reg[31:2], phy_i2c_ctrl_reg[0],
        phy_i2c_addr_reg[31:10], phy_i2c_addr_reg[7],
        phy_i2c_reg_reg[31:8], phy_i2c_wdata_reg[31:8],
        phy_recfg_ctrl_reg, phy_recfg_start_pulse, phy_recfg_addr_reg, phy_recfg_wdata_reg,
        disp_dpi_ctrl_reg[31:7],
        disp_i2c_eddc_seg_reg[31:15], disp_i2c_eddc_seg_reg[11:9],
        ext_gpu_irq_i, ext_gpu_mbist_fail_i,
        m_axil_ext_gpu_awready, m_axil_ext_gpu_wready, m_axil_ext_gpu_bvalid, m_axil_ext_gpu_bresp,
        m_axil_ext_gpu_arready, m_axil_ext_gpu_rvalid, m_axil_ext_gpu_rdata, m_axil_ext_gpu_rresp
    };

endmodule
