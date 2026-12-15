// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_fused_gpu_tb_wrap.sv
// End-to-end verification wrapper for fused nicoGPU (xgpu) + nicodc (MPW_BASIC) ICS55 ASIC:
//   - PROFILE_ID      = 1 (MPW_BASIC)
//   - HOST_IF_MODE    = 0 (24-pin 16-bit Parallel Host Bridge)
//   - EXT_VRAM_DATA_W = 32 (32-bit ADMUX External Shared VRAM)
//   - HAS_SG_DMA      = 0 (SG DMA pruned; 0x2120 MEM_ROUTE_CFG stub live)
//   - HAS_EXT_GPU     = 1 (0x8000..0x9FFF GPU BAR0, 64-bit AXI4 VRAM port, GPU clk/rst, ext IRQ)
//   - CDC_USE_REGFILE = 1 (1RW-only DFF CDC FIFOs in Parallel Host Bridge)

module nicodc_fused_gpu_tb_wrap (
    // ---- Clocks & Resets ----
    input  logic        refclk,
    input  logic        ext_pixclk,
    input  logic        por_n,
    input  logic        ext_rst_n,
    input  logic        ext_clk_bypass_i,
    input  logic [3:0]  strap_pins_i,

    // ---- Parallel Host Bus (HOST_IF_MODE = 0) ----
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

    // ---- JTAG TAP ----
    input  logic        jtag_tck,
    input  logic        jtag_trst_n,
    input  logic        jtag_tms,
    input  logic        jtag_tdi,
    output logic        jtag_tdo,
    output logic        jtag_tdo_oe,

    // ---- Mock nicoGPU 64-bit AXI4 Master -> Shared 32-bit VRAM ----
    input  logic        gpu_arvalid,
    output logic        gpu_arready,
    input  logic [3:0]  gpu_arid,
    input  logic [47:0] gpu_araddr,
    input  logic [7:0]  gpu_arlen,
    input  logic [2:0]  gpu_arsize,
    input  logic [1:0]  gpu_arburst,
    output logic        gpu_rvalid,
    input  logic        gpu_rready,
    output logic [3:0]  gpu_rid,
    output logic [63:0] gpu_rdata,
    output logic [1:0]  gpu_rresp,
    output logic        gpu_rlast,
    input  logic        gpu_awvalid,
    output logic        gpu_awready,
    input  logic [3:0]  gpu_awid,
    input  logic [47:0] gpu_awaddr,
    input  logic [7:0]  gpu_awlen,
    input  logic [2:0]  gpu_awsize,
    input  logic [1:0]  gpu_awburst,
    input  logic        gpu_wvalid,
    output logic        gpu_wready,
    input  logic [63:0] gpu_wdata,
    input  logic [7:0]  gpu_wstrb,
    input  logic        gpu_wlast,
    output logic        gpu_bvalid,
    input  logic        gpu_bready,
    output logic [3:0]  gpu_bid,
    output logic [1:0]  gpu_bresp,

    // ---- Mock nicoGPU Sideband & DFT ----
    input  logic        ext_gpu_irq_i,
    input  logic        ext_gpu_mbist_fail_i,
    input  logic        dft_scan_mode_i,
    input  logic        dft_mbist_start_i,
    output logic        mbist_done_o,
    output logic        mbist_pass_o,

    // ---- DPI Output ----
    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,

    // ---- Observable Clocks & Resets ----
    output logic        clk_core_o,
    output logic        clk_pix_o,
    output logic        clk_gpu_o,
    output logic        rst_sys_n_o,
    output logic        rst_core_n_o,
    output logic        rst_disp_n_o,
    output logic        rst_gpu_n_o,
    output logic        boot_done_o,
    output logic        irq_o,

    // ---- Direct 32-bit VRAM TB Peek/Poke ----
    input  logic        vram_tb_wr_en,
    input  logic [31:0] vram_tb_addr,
    input  logic [63:0] vram_tb_wdata,
    output logic [63:0] vram_tb_rdata,

    // ---- Standalone prim_ram_1p (HAS_WBE=1) unit test port ----
    input  logic        wbe_ram_ce,
    input  logic        wbe_ram_we,
    input  logic [3:0]  wbe_ram_addr,
    input  logic [31:0] wbe_ram_wdata,
    input  logic [3:0]  wbe_ram_wbe,
    output logic [31:0] wbe_ram_rdata
);

    // External 32-bit ADMUX Local VRAM wires
    logic        vram_cs_n, vram_adv_n, vram_we_n, vram_oe_n;
    logic [31:0] vram_dq_in, vram_dq_out;
    logic        vram_dq_oe;
    logic [3:0]  vram_be;
    logic        vram_wait;

    // Mock nicoGPU BAR0 AXI4-Lite slave wires (0x0000..0x1FFF)
    logic        gpu_csr_awvalid, gpu_csr_awready;
    logic [12:0] gpu_csr_awaddr;
    logic        gpu_csr_wvalid,  gpu_csr_wready;
    logic [31:0] gpu_csr_wdata;
    logic [3:0]  gpu_csr_wstrb;
    logic        gpu_csr_bvalid,  gpu_csr_bready;
    logic [1:0]  gpu_csr_bresp;
    logic        gpu_csr_arvalid, gpu_csr_arready;
    logic [12:0] gpu_csr_araddr;
    logic        gpu_csr_rvalid,  gpu_csr_rready;
    logic [31:0] gpu_csr_rdata;
    logic [1:0]  gpu_csr_rresp;

    // Unused outputs
    logic        un_scan_act, un_spi_cs, un_spi_sck, un_spi_mosi;
    logic [23:0] un_dpi_lo;
    logic        un_dpi_ddr, un_dpi_inv, un_scl_oe, un_sda_oe;
    logic        un_core_lock, un_pix_lock;
    logic        un_dft_sm, un_dft_se, un_dft_icg, un_mbist_en;
    logic [2:0]  un_dft_ema;
    logic        un_b2_awr, un_b2_wr, un_b2_bv, un_b2_arr, un_b2_rv, un_b2_rl;
    logic [3:0]  un_b2_bid, un_b2_rid;
    logic [1:0]  un_b2_br, un_b2_rr;
    logic [63:0] un_b2_rd;
    logic        un_b4_awr, un_b4_wr, un_b4_bv, un_b4_arr, un_b4_rv, un_b4_rl;
    logic [3:0]  un_b4_bid, un_b4_rid;
    logic [1:0]  un_b4_br, un_b4_rr;
    logic [63:0] un_b4_rd;
    logic        un_pm_arv, un_pm_rr, un_pm_awv, un_pm_wv, un_pm_wl, un_pm_br;
    logic [3:0]  un_pm_arid, un_pm_arqos, un_pm_awid;
    logic [47:0] un_pm_ara, un_pm_awa;
    logic [7:0]  un_pm_arl, un_pm_awl;
    logic [2:0]  un_pm_ars, un_pm_aws;
    logic [1:0]  un_pm_arb, un_pm_awb;
    logic [127:0] un_pm_wd;
    logic [15:0] un_pm_ws;
    logic [3:0]  un_pcie_irq;
    logic        un_pcie_msi_req, un_pcie_flr_done;
    logic [2:0]  un_pcie_msi_vec;

    nicodc_standalone_top #(
        .PROFILE_ID       (2'd1),   // MPW_BASIC
        .HOST_IF_MODE     (1'b0),   // 24-pin CMOS Parallel Host Bridge
        .HAS_WRITEBACK    (1'b0),
        .EXT_VRAM_DATA_W  (32),     // 32-bit ADMUX Shared VRAM
        .VRAM_READ_LAT    (2),
        .HAS_SG_DMA       (1'b0),   // Pruned SG DMA (MEM_ROUTE_CFG stub active)
        .HAS_EXT_GPU      (1'b1),   // Fused nicoGPU hooks enabled
        .EXT_GPU_ADDR_W   (48),
        .EXT_GPU_ID_W     (4),
        .CDC_USE_REGFILE  (1'b1),   // 1RW-only DFF CDC FIFOs
        .PLL_LOCK_CYCLES  (8),
        .SIM_USE_EXT_VCO  (1'b0),
        .SPI_CLK_DIV      (2),
        .OTP_RD_LATENCY   (2),
        .I2C_CLK_DIV      (4),
        .HPD_DEBOUNCE_CYC (4)
    ) u_dut (
        .refclk              (refclk),
        .ext_pixclk          (ext_pixclk),
        .por_n               (por_n),
        .ext_rst_n           (ext_rst_n),
        .ext_clk_bypass_i    (ext_clk_bypass_i),
        .sim_core_vco_clk    (1'b0),
        .sim_pix_vco_clk     (1'b0),
        .strap_pins_i        (strap_pins_i),

        .dft_scan_mode_i     (dft_scan_mode_i),
        .dft_scan_en_i       (1'b0),
        .dft_mbist_start_i   (dft_mbist_start_i),
        .dft_ema_cfg_i       (3'd0),
        .mbist_done_o        (mbist_done_o),
        .mbist_pass_o        (mbist_pass_o),
        .scan_active_o       (un_scan_act),

        .jtag_tck            (jtag_tck),
        .jtag_trst_n         (jtag_trst_n),
        .jtag_tms            (jtag_tms),
        .jtag_tdi            (jtag_tdi),
        .jtag_tdo            (jtag_tdo),
        .jtag_tdo_oe         (jtag_tdo_oe),

        .spi_cs_n            (un_spi_cs),
        .spi_sck             (un_spi_sck),
        .spi_mosi            (un_spi_mosi),
        .spi_miso            (1'b1),

        .vram_mem_cs_n       (vram_cs_n),
        .vram_mem_adv_n      (vram_adv_n),
        .vram_mem_we_n       (vram_we_n),
        .vram_mem_oe_n       (vram_oe_n),
        .vram_mem_dq_in      (vram_dq_in),
        .vram_mem_dq_out     (vram_dq_out),
        .vram_mem_dq_oe      (vram_dq_oe),
        .vram_mem_be         (vram_be),
        .vram_mem_wait       (vram_wait),

        .dpi_de              (dpi_de),
        .dpi_hsync           (dpi_hsync),
        .dpi_vsync           (dpi_vsync),
        .dpi_data_hi         (dpi_data_hi),
        .dpi_data_lo         (un_dpi_lo),
        .dpi_ddr_mode        (un_dpi_ddr),
        .dpi_pclk_inv        (un_dpi_inv),

        .i2c_scl_oe          (un_scl_oe),
        .i2c_sda_oe          (un_sda_oe),
        .i2c_scl_in          (1'b1),
        .i2c_sda_in          (1'b1),
        .hpd_in              (1'b1),

        .hb_clk              (hb_clk),
        .hb_rst_n            (hb_rst_n),
        .hb_cs_n             (hb_cs_n),
        .hb_wr               (hb_wr),
        .hb_valid            (hb_valid),
        .hb_ready            (hb_ready),
        .hb_last             (hb_last),
        .hb_addr_or_data_in  (hb_addr_or_data_in),
        .hb_data_out         (hb_data_out),
        .hb_oe               (hb_oe),
        .hb_irq_n            (hb_irq_n),

        .s_pcie_bar2_awready (un_b2_awr),
        .s_pcie_bar2_wready  (un_b2_wr),
        .s_pcie_bar2_bvalid  (un_b2_bv),
        .s_pcie_bar2_bid     (un_b2_bid),
        .s_pcie_bar2_bresp   (un_b2_br),
        .s_pcie_bar2_arready (un_b2_arr),
        .s_pcie_bar2_rvalid  (un_b2_rv),
        .s_pcie_bar2_rid     (un_b2_rid),
        .s_pcie_bar2_rdata   (un_b2_rd),
        .s_pcie_bar2_rresp   (un_b2_rr),
        .s_pcie_bar2_rlast   (un_b2_rl),

        .s_pcie_bar4_awready (un_b4_awr),
        .s_pcie_bar4_wready  (un_b4_wr),
        .s_pcie_bar4_bvalid  (un_b4_bv),
        .s_pcie_bar4_bid     (un_b4_bid),
        .s_pcie_bar4_bresp   (un_b4_br),
        .s_pcie_bar4_arready (un_b4_arr),
        .s_pcie_bar4_rvalid  (un_b4_rv),
        .s_pcie_bar4_rid     (un_b4_rid),
        .s_pcie_bar4_rdata   (un_b4_rd),
        .s_pcie_bar4_rresp   (un_b4_rr),
        .s_pcie_bar4_rlast   (un_b4_rl),

        .m_pcie_mst_arvalid  (un_pm_arv),
        .m_pcie_mst_arid     (un_pm_arid),
        .m_pcie_mst_araddr   (un_pm_ara),
        .m_pcie_mst_arlen    (un_pm_arl),
        .m_pcie_mst_arsize   (un_pm_ars),
        .m_pcie_mst_arburst  (un_pm_arb),
        .m_pcie_mst_arqos    (un_pm_arqos),
        .m_pcie_mst_rready   (un_pm_rr),
        .m_pcie_mst_awvalid  (un_pm_awv),
        .m_pcie_mst_awid     (un_pm_awid),
        .m_pcie_mst_awaddr   (un_pm_awa),
        .m_pcie_mst_awlen    (un_pm_awl),
        .m_pcie_mst_awsize   (un_pm_aws),
        .m_pcie_mst_awburst  (un_pm_awb),
        .m_pcie_mst_wvalid   (un_pm_wv),
        .m_pcie_mst_wdata    (un_pm_wd),
        .m_pcie_mst_wstrb    (un_pm_ws),
        .m_pcie_mst_wlast    (un_pm_wl),
        .m_pcie_mst_bready   (un_pm_br),

        .pcie_irq_vec        (un_pcie_irq),
        .pcie_msi_req        (un_pcie_msi_req),
        .pcie_msi_vec        (un_pcie_msi_vec),
        .pcie_flr_done       (un_pcie_flr_done),

        .m_axil_ext_gpu_awvalid (gpu_csr_awvalid),
        .m_axil_ext_gpu_awready (gpu_csr_awready),
        .m_axil_ext_gpu_awaddr  (gpu_csr_awaddr),
        .m_axil_ext_gpu_wvalid  (gpu_csr_wvalid),
        .m_axil_ext_gpu_wready  (gpu_csr_wready),
        .m_axil_ext_gpu_wdata   (gpu_csr_wdata),
        .m_axil_ext_gpu_wstrb   (gpu_csr_wstrb),
        .m_axil_ext_gpu_bvalid  (gpu_csr_bvalid),
        .m_axil_ext_gpu_bready  (gpu_csr_bready),
        .m_axil_ext_gpu_bresp   (gpu_csr_bresp),
        .m_axil_ext_gpu_arvalid (gpu_csr_arvalid),
        .m_axil_ext_gpu_arready (gpu_csr_arready),
        .m_axil_ext_gpu_araddr  (gpu_csr_araddr),
        .m_axil_ext_gpu_rvalid  (gpu_csr_rvalid),
        .m_axil_ext_gpu_rready  (gpu_csr_rready),
        .m_axil_ext_gpu_rdata   (gpu_csr_rdata),
        .m_axil_ext_gpu_rresp   (gpu_csr_rresp),

        .s_axi_ext_gpu_arvalid  (gpu_arvalid),
        .s_axi_ext_gpu_arready  (gpu_arready),
        .s_axi_ext_gpu_arid     (gpu_arid),
        .s_axi_ext_gpu_araddr   (gpu_araddr),
        .s_axi_ext_gpu_arlen    (gpu_arlen),
        .s_axi_ext_gpu_arsize   (gpu_arsize),
        .s_axi_ext_gpu_arburst  (gpu_arburst),
        .s_axi_ext_gpu_rvalid   (gpu_rvalid),
        .s_axi_ext_gpu_rready   (gpu_rready),
        .s_axi_ext_gpu_rid      (gpu_rid),
        .s_axi_ext_gpu_rdata    (gpu_rdata),
        .s_axi_ext_gpu_rresp    (gpu_rresp),
        .s_axi_ext_gpu_rlast    (gpu_rlast),
        .s_axi_ext_gpu_awvalid  (gpu_awvalid),
        .s_axi_ext_gpu_awready  (gpu_awready),
        .s_axi_ext_gpu_awid     (gpu_awid),
        .s_axi_ext_gpu_awaddr   (gpu_awaddr),
        .s_axi_ext_gpu_awlen    (gpu_awlen),
        .s_axi_ext_gpu_awsize   (gpu_awsize),
        .s_axi_ext_gpu_awburst  (gpu_awburst),
        .s_axi_ext_gpu_wvalid   (gpu_wvalid),
        .s_axi_ext_gpu_wready   (gpu_wready),
        .s_axi_ext_gpu_wdata    (gpu_wdata),
        .s_axi_ext_gpu_wstrb    (gpu_wstrb),
        .s_axi_ext_gpu_wlast    (gpu_wlast),
        .s_axi_ext_gpu_bvalid   (gpu_bvalid),
        .s_axi_ext_gpu_bready   (gpu_bready),
        .s_axi_ext_gpu_bid      (gpu_bid),
        .s_axi_ext_gpu_bresp    (gpu_bresp),

        .ext_gpu_irq_i          (ext_gpu_irq_i),
        .ext_gpu_mbist_fail_i   (ext_gpu_mbist_fail_i),
        .clk_gpu_o              (clk_gpu_o),
        .rst_gpu_n_o            (rst_gpu_n_o),
        .dft_scan_mode_o        (un_dft_sm),
        .dft_scan_en_o          (un_dft_se),
        .dft_icg_test_en_o      (un_dft_icg),
        .mbist_en_o             (un_mbist_en),
        .dft_ema_o              (un_dft_ema),

        .clk_core_o             (clk_core_o),
        .clk_pix_o              (clk_pix_o),
        .rst_sys_n_o            (rst_sys_n_o),
        .rst_core_n_o           (rst_core_n_o),
        .rst_disp_n_o           (rst_disp_n_o),
        .core_pll_locked_o      (un_core_lock),
        .pix_pll_locked_o       (un_pix_lock),
        .boot_done_o            (boot_done_o),
        .irq_o                  (irq_o)
    );

    // =========================================================================
    // Behavioral 32-bit External Shared VRAM (256 KiB)
    // =========================================================================
    nicodc_ext_vram_model #(
        .MEM_BYTES  (262144),
        .EXT_DATA_W (32)
    ) u_ext_vram_32 (
        .clk            (clk_core_o),
        .rst_n          (rst_sys_n_o),
        .mem_cs_n       (vram_cs_n),
        .mem_adv_n      (vram_adv_n),
        .mem_we_n       (vram_we_n),
        .mem_oe_n       (vram_oe_n),
        .mem_dq_in      (vram_dq_in),
        .mem_dq_out     (vram_dq_out),
        .mem_dq_oe      (vram_dq_oe),
        .mem_be         (vram_be),
        .mem_wait       (vram_wait),
        .inject_wait_en (1'b0),
        .tb_wr_en       (vram_tb_wr_en),
        .tb_addr        (vram_tb_addr),
        .tb_wdata       (vram_tb_wdata),
        .tb_rdata       (vram_tb_rdata)
    );

    // =========================================================================
    // Mock nicoGPU BAR0 AXI4-Lite Slave (0x0000..0x1FFF, clocked by clk_gpu_o)
    //   0x0000      : RO "NGPU" (0x4E47_5055)
    //   0x0800..8FC : 64x 32-bit RW debug/scratch regs (cleared by rst_gpu_n_o)
    // =========================================================================
    logic [31:0] gpu_dbg_regs [0:63];
    logic        g_aw_v, g_w_v;
    logic [10:0] g_aw_word_q;
    logic [31:0] g_w_data_q;
    logic [3:0]  g_w_strb_q;

    assign gpu_csr_awready = !g_aw_v && !gpu_csr_bvalid;
    assign gpu_csr_wready  = !g_w_v  && !gpu_csr_bvalid;
    assign gpu_csr_bresp   = 2'b00;
    assign gpu_csr_arready = !gpu_csr_rvalid;
    assign gpu_csr_rresp   = 2'b00;

    always_ff @(posedge clk_gpu_o or negedge rst_gpu_n_o) begin
        if (!rst_gpu_n_o) begin
            g_aw_v         <= 1'b0;
            g_w_v          <= 1'b0;
            g_aw_word_q    <= 11'd0;
            g_w_data_q     <= 32'd0;
            g_w_strb_q     <= 4'd0;
            gpu_csr_bvalid <= 1'b0;
            gpu_csr_rvalid <= 1'b0;
            gpu_csr_rdata  <= 32'd0;
            for (int i = 0; i < 64; i = i + 1) begin
                gpu_dbg_regs[i] <= 32'd0;
            end
        end else begin
            if (gpu_csr_bvalid && gpu_csr_bready) gpu_csr_bvalid <= 1'b0;
            if (gpu_csr_awvalid && gpu_csr_awready) begin
                g_aw_v      <= 1'b1;
                g_aw_word_q <= gpu_csr_awaddr[12:2];
            end
            if (gpu_csr_wvalid && gpu_csr_wready) begin
                g_w_v      <= 1'b1;
                g_w_data_q <= gpu_csr_wdata;
                g_w_strb_q <= gpu_csr_wstrb;
            end
            if ((g_aw_v || (gpu_csr_awvalid && gpu_csr_awready)) &&
                (g_w_v  || (gpu_csr_wvalid  && gpu_csr_wready))  &&
                !gpu_csr_bvalid) begin
                automatic logic [10:0] wa = g_aw_v ? g_aw_word_q : gpu_csr_awaddr[12:2];
                automatic logic [31:0] wd = g_w_v  ? g_w_data_q  : gpu_csr_wdata;
                automatic logic [3:0]  ws = g_w_v  ? g_w_strb_q  : gpu_csr_wstrb;
                g_aw_v         <= 1'b0;
                g_w_v          <= 1'b0;
                gpu_csr_bvalid <= 1'b1;
                if (wa[10:6] == 5'h08) begin
                    automatic logic [5:0] idx = wa[5:0];
                    if (ws[0]) gpu_dbg_regs[idx][7:0]   <= wd[7:0];
                    if (ws[1]) gpu_dbg_regs[idx][15:8]  <= wd[15:8];
                    if (ws[2]) gpu_dbg_regs[idx][23:16] <= wd[23:16];
                    if (ws[3]) gpu_dbg_regs[idx][31:24] <= wd[31:24];
                end
            end

            if (gpu_csr_rvalid && gpu_csr_rready) gpu_csr_rvalid <= 1'b0;
            if (gpu_csr_arvalid && gpu_csr_arready) begin
                gpu_csr_rvalid <= 1'b1;
                if (gpu_csr_araddr == 13'h0000) begin
                    gpu_csr_rdata <= 32'h4E47_5055; // "NGPU"
                end else if (gpu_csr_araddr[12:8] == 5'h08) begin
                    gpu_csr_rdata <= gpu_dbg_regs[gpu_csr_araddr[7:2]];
                end else begin
                    gpu_csr_rdata <= 32'h0000_0000;
                end
            end
        end
    end

    // =========================================================================
    // Standalone nicodc_prim_ram_1p (HAS_WBE=1) unit verification instance
    // =========================================================================
    nicodc_prim_ram_1p #(
        .DEPTH     (16),
        .DATA_W    (32),
        .INIT_ZERO (1'b1),
        .HAS_WBE   (1'b1)
    ) u_wbe_ram (
        .clk          (clk_core_o),
        .ce           (wbe_ram_ce),
        .we           (wbe_ram_we),
        .addr         (wbe_ram_addr),
        .wdata        (wbe_ram_wdata),
        .rdata        (wbe_ram_rdata),
        .wbe          (wbe_ram_wbe),
        .dft_mbist_en (1'b0),
        .dft_ema      (3'd0)
    );

    logic unused_fused_wrap;
    assign unused_fused_wrap = &{
        1'b0,
        un_scan_act, un_spi_cs, un_spi_sck, un_spi_mosi,
        un_dpi_lo, un_dpi_ddr, un_dpi_inv, un_scl_oe, un_sda_oe,
        un_core_lock, un_pix_lock,
        un_dft_sm, un_dft_se, un_dft_icg, un_mbist_en, un_dft_ema,
        un_b2_awr, un_b2_wr, un_b2_bv, un_b2_bid, un_b2_br,
        un_b2_arr, un_b2_rv, un_b2_rid, un_b2_rd, un_b2_rr, un_b2_rl,
        un_b4_awr, un_b4_wr, un_b4_bv, un_b4_bid, un_b4_br,
        un_b4_arr, un_b4_rv, un_b4_rid, un_b4_rd, un_b4_rr, un_b4_rl,
        un_pm_arv, un_pm_arid, un_pm_ara, un_pm_arl, un_pm_ars, un_pm_arb, un_pm_arqos,
        un_pm_rr, un_pm_awv, un_pm_awid, un_pm_awa, un_pm_awl, un_pm_aws, un_pm_awb,
        un_pm_wv, un_pm_wd, un_pm_ws, un_pm_wl, un_pm_br,
        un_pcie_irq, un_pcie_msi_req, un_pcie_msi_vec, un_pcie_flr_done,
        gpu_csr_awaddr[1:0]
    };

endmodule
