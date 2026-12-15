// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_standalone_tb_wrap.sv
// Full-chip standalone ASIC verification wrapper around nicodc_standalone_top (HOST_IF_MODE=1, FULL)
// connecting:
//   - Behavioral external 16-bit ADMUX Local VRAM (nicodc_ext_vram_model, 256 KiB)
//   - Behavioral external Mode-0 SPI NOR Boot Flash (valid "NI55" header)

module nicodc_standalone_tb_wrap (
    // ---- External Clocks, Resets & Straps ----
    input  logic        refclk,
    input  logic        ext_pixclk,
    input  logic        sim_core_vco_clk,
    input  logic        sim_pix_vco_clk,
    input  logic        por_n,
    input  logic        ext_rst_n,
    input  logic        ext_clk_bypass_i,
    input  logic [3:0]  strap_pins_i,

    // ---- DFT / MBIST ----
    input  logic        dft_scan_mode_i,
    input  logic        dft_scan_en_i,
    input  logic        dft_mbist_start_i,
    input  logic [2:0]  dft_ema_cfg_i,
    output logic        mbist_done_o,
    output logic        mbist_pass_o,
    output logic        scan_active_o,

    // ---- JTAG TAP (async jtag_tck domain) ----
    input  logic        jtag_tck,
    input  logic        jtag_trst_n,
    input  logic        jtag_tms,
    input  logic        jtag_tdi,
    output logic        jtag_tdo,
    output logic        jtag_tdo_oe,

    // ---- PCIe BAR2 (64-bit AXI4 CSR Slave) ----
    input  logic        s_pcie_bar2_awvalid,
    output logic        s_pcie_bar2_awready,
    input  logic [3:0]  s_pcie_bar2_awid,
    input  logic [15:0] s_pcie_bar2_awaddr,
    input  logic [7:0]  s_pcie_bar2_awlen,
    input  logic [2:0]  s_pcie_bar2_awsize,
    input  logic [1:0]  s_pcie_bar2_awburst,
    input  logic        s_pcie_bar2_wvalid,
    output logic        s_pcie_bar2_wready,
    input  logic [63:0] s_pcie_bar2_wdata,
    input  logic [7:0]  s_pcie_bar2_wstrb,
    input  logic        s_pcie_bar2_wlast,
    output logic        s_pcie_bar2_bvalid,
    input  logic        s_pcie_bar2_bready,
    output logic [3:0]  s_pcie_bar2_bid,
    output logic [1:0]  s_pcie_bar2_bresp,
    input  logic        s_pcie_bar2_arvalid,
    output logic        s_pcie_bar2_arready,
    input  logic [3:0]  s_pcie_bar2_arid,
    input  logic [15:0] s_pcie_bar2_araddr,
    input  logic [7:0]  s_pcie_bar2_arlen,
    input  logic [2:0]  s_pcie_bar2_arsize,
    input  logic [1:0]  s_pcie_bar2_arburst,
    output logic        s_pcie_bar2_rvalid,
    input  logic        s_pcie_bar2_rready,
    output logic [3:0]  s_pcie_bar2_rid,
    output logic [63:0] s_pcie_bar2_rdata,
    output logic [1:0]  s_pcie_bar2_rresp,
    output logic        s_pcie_bar2_rlast,

    // ---- PCIe EP AXI4 Master (128-bit Host System Memory) ----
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

    // ---- DPI Display Output (clk_pix_o domain) ----
    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,
    output logic [23:0] dpi_data_lo,
    output logic        dpi_ddr_mode,
    output logic        dpi_pclk_inv,

    // ---- Observable Clocks & Status ----
    output logic        clk_core_o,
    output logic        clk_pix_o,
    output logic        rst_sys_n_o,
    output logic        rst_core_n_o,
    output logic        rst_disp_n_o,
    output logic        core_pll_locked_o,
    output logic        pix_pll_locked_o,
    output logic        boot_done_o,
    output logic        irq_o
);

    // External SPI Boot Flash signals
    logic spi_cs_n, spi_sck, spi_mosi, spi_miso;

    // External 16-bit ADMUX Local VRAM signals
    logic        vram_cs_n, vram_adv_n, vram_we_n, vram_oe_n;
    logic [15:0] vram_dq_in, vram_dq_out;
    logic        vram_dq_oe;
    logic [1:0]  vram_be;
    logic        vram_wait;

    // Unused sidebands
    logic        unused_i2c_scl_oe, unused_i2c_sda_oe;
    logic        unused_hb_ready, unused_hb_oe, unused_hb_irq_n;
    logic [15:0] unused_hb_data_out;
    logic        unused_b4_awr, unused_b4_wr, unused_b4_bv, unused_b4_arr, unused_b4_rv, unused_b4_rl;
    logic [3:0]  unused_b4_bid, unused_b4_rid;
    logic [1:0]  unused_b4_bresp, unused_b4_rresp;
    logic [63:0] unused_b4_rdata;
    logic [3:0]  unused_pcie_irq_vec;
    logic        unused_pcie_msi_req, unused_pcie_flr_done;
    logic [2:0]  unused_pcie_msi_vec;
    logic [63:0] unused_vram_tb_rdata;
    logic        un_gpu_csr_awv, un_gpu_csr_wv, un_gpu_csr_br, un_gpu_csr_arv, un_gpu_csr_rr;
    logic [12:0] un_gpu_csr_awa, un_gpu_csr_ara;
    logic [31:0] un_gpu_csr_wd;
    logic [3:0]  un_gpu_csr_ws;
    logic        un_gpu_axi_arr, un_gpu_axi_rv, un_gpu_axi_rl, un_gpu_axi_awr, un_gpu_axi_wr, un_gpu_axi_bv;
    logic [3:0]  un_gpu_axi_rid, un_gpu_axi_bid;
    logic [63:0] un_gpu_axi_rd;
    logic [1:0]  un_gpu_axi_rr, un_gpu_axi_br;
    logic        un_clk_gpu, un_rst_gpu_n, un_dft_sm, un_dft_se, un_dft_icg, un_mbist_en;
    logic [2:0]  un_dft_ema;

    nicodc_standalone_top #(
        .PROFILE_ID       (2'd0),   // FULL standalone display chip
        .HOST_IF_MODE     (1'b1),   // PCIe EP AXI4 BAR2/BAR4/Master mode
        .HAS_WRITEBACK    (1'b1),
        .EXT_VRAM_DATA_W  (16),
        .VRAM_READ_LAT    (2),
        .PLL_LOCK_CYCLES  (16),
        .SIM_USE_EXT_VCO  (1'b1),
        .SPI_CLK_DIV      (2),
        .OTP_RD_LATENCY   (3),
        .I2C_CLK_DIV      (4),
        .HPD_DEBOUNCE_CYC (8)
    ) u_dut (
        .refclk              (refclk),
        .ext_pixclk          (ext_pixclk),
        .por_n               (por_n),
        .ext_rst_n           (ext_rst_n),
        .ext_clk_bypass_i    (ext_clk_bypass_i),
        .sim_core_vco_clk    (sim_core_vco_clk),
        .sim_pix_vco_clk     (sim_pix_vco_clk),
        .strap_pins_i        (strap_pins_i),

        .dft_scan_mode_i     (dft_scan_mode_i),
        .dft_scan_en_i       (dft_scan_en_i),
        .dft_mbist_start_i   (dft_mbist_start_i),
        .dft_ema_cfg_i       (dft_ema_cfg_i),
        .mbist_done_o        (mbist_done_o),
        .mbist_pass_o        (mbist_pass_o),
        .scan_active_o       (scan_active_o),

        .jtag_tck            (jtag_tck),
        .jtag_trst_n         (jtag_trst_n),
        .jtag_tms            (jtag_tms),
        .jtag_tdi            (jtag_tdi),
        .jtag_tdo            (jtag_tdo),
        .jtag_tdo_oe         (jtag_tdo_oe),

        .spi_cs_n            (spi_cs_n),
        .spi_sck             (spi_sck),
        .spi_mosi            (spi_mosi),
        .spi_miso            (spi_miso),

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
        .dpi_data_lo         (dpi_data_lo),
        .dpi_ddr_mode        (dpi_ddr_mode),
        .dpi_pclk_inv        (dpi_pclk_inv),

        .i2c_scl_oe          (unused_i2c_scl_oe),
        .i2c_sda_oe          (unused_i2c_sda_oe),
        .i2c_scl_in          (1'b1),
        .i2c_sda_in          (1'b1),
        .hpd_in              (1'b1),

        .hb_clk              (1'b0),
        .hb_rst_n            (1'b1),
        .hb_cs_n             (1'b1),
        .hb_wr               (1'b0),
        .hb_valid            (1'b0),
        .hb_ready            (unused_hb_ready),
        .hb_last             (1'b0),
        .hb_addr_or_data_in  (16'd0),
        .hb_data_out         (unused_hb_data_out),
        .hb_oe               (unused_hb_oe),
        .hb_irq_n            (unused_hb_irq_n),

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

        .s_pcie_bar4_awready (unused_b4_awr),
        .s_pcie_bar4_wready  (unused_b4_wr),
        .s_pcie_bar4_bvalid  (unused_b4_bv),
        .s_pcie_bar4_bid     (unused_b4_bid),
        .s_pcie_bar4_bresp   (unused_b4_bresp),
        .s_pcie_bar4_arready (unused_b4_arr),
        .s_pcie_bar4_rvalid  (unused_b4_rv),
        .s_pcie_bar4_rid     (unused_b4_rid),
        .s_pcie_bar4_rdata   (unused_b4_rdata),
        .s_pcie_bar4_rresp   (unused_b4_rresp),
        .s_pcie_bar4_rlast   (unused_b4_rl),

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

        .pcie_irq_vec        (unused_pcie_irq_vec),
        .pcie_msi_req        (unused_pcie_msi_req),
        .pcie_msi_vec        (unused_pcie_msi_vec),
        .pcie_msi_ack        (1'b0),
        .pcie_flr_active     (1'b0),
        .pcie_flr_done       (unused_pcie_flr_done),

        .m_axil_ext_gpu_awvalid (un_gpu_csr_awv),
        .m_axil_ext_gpu_awaddr  (un_gpu_csr_awa),
        .m_axil_ext_gpu_wvalid  (un_gpu_csr_wv),
        .m_axil_ext_gpu_wdata   (un_gpu_csr_wd),
        .m_axil_ext_gpu_wstrb   (un_gpu_csr_ws),
        .m_axil_ext_gpu_bready  (un_gpu_csr_br),
        .m_axil_ext_gpu_arvalid (un_gpu_csr_arv),
        .m_axil_ext_gpu_araddr  (un_gpu_csr_ara),
        .m_axil_ext_gpu_rready  (un_gpu_csr_rr),
        .s_axi_ext_gpu_arready  (un_gpu_axi_arr),
        .s_axi_ext_gpu_rvalid   (un_gpu_axi_rv),
        .s_axi_ext_gpu_rid      (un_gpu_axi_rid),
        .s_axi_ext_gpu_rdata    (un_gpu_axi_rd),
        .s_axi_ext_gpu_rresp    (un_gpu_axi_rr),
        .s_axi_ext_gpu_rlast    (un_gpu_axi_rl),
        .s_axi_ext_gpu_awready  (un_gpu_axi_awr),
        .s_axi_ext_gpu_wready   (un_gpu_axi_wr),
        .s_axi_ext_gpu_bvalid   (un_gpu_axi_bv),
        .s_axi_ext_gpu_bid      (un_gpu_axi_bid),
        .s_axi_ext_gpu_bresp    (un_gpu_axi_br),
        .clk_gpu_o              (un_clk_gpu),
        .rst_gpu_n_o            (un_rst_gpu_n),
        .dft_scan_mode_o        (un_dft_sm),
        .dft_scan_en_o          (un_dft_se),
        .dft_icg_test_en_o      (un_dft_icg),
        .mbist_en_o             (un_mbist_en),
        .dft_ema_o              (un_dft_ema),

        .clk_core_o          (clk_core_o),
        .clk_pix_o           (clk_pix_o),
        .rst_sys_n_o         (rst_sys_n_o),
        .rst_core_n_o        (rst_core_n_o),
        .rst_disp_n_o        (rst_disp_n_o),
        .core_pll_locked_o   (core_pll_locked_o),
        .pix_pll_locked_o    (pix_pll_locked_o),
        .boot_done_o         (boot_done_o),
        .irq_o               (irq_o)
    );

    // =========================================================================
    // Behavioral External 16-bit ADMUX Synchronous Burst Local VRAM (256 KiB)
    // =========================================================================
    nicodc_ext_vram_model #(
        .MEM_BYTES (262144)
    ) u_ext_vram (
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
        .tb_wr_en       (1'b0),
        .tb_addr        (32'd0),
        .tb_wdata       (64'd0),
        .tb_rdata       (unused_vram_tb_rdata)
    );

    // =========================================================================
    // Behavioral External Mode-0 SPI NOR Boot Flash (valid "NI55" header)
    // =========================================================================
    localparam logic [31:0] FLASH_W0 = 32'h4E49_3535; // "NI55"
    localparam logic [31:0] FLASH_W1 = 32'hCAFE_5501; // Trim
    localparam logic [31:0] FLASH_W2 = 32'h0000_0000; // Keep default straps (LOCAL_VRAM, RGB24_SDR)
    localparam logic [31:0] FLASH_W3 = FLASH_W0 ^ FLASH_W1 ^ FLASH_W2 ^ 32'hA5A5_5A5A;

    function automatic logic [7:0] flash_hdr_byte(input logic [3:0] idx);
        case (idx)
            4'd0:  return FLASH_W0[31:24];
            4'd1:  return FLASH_W0[23:16];
            4'd2:  return FLASH_W0[15:8];
            4'd3:  return FLASH_W0[7:0];
            4'd4:  return FLASH_W1[31:24];
            4'd5:  return FLASH_W1[23:16];
            4'd6:  return FLASH_W1[15:8];
            4'd7:  return FLASH_W1[7:0];
            4'd8:  return FLASH_W2[31:24];
            4'd9:  return FLASH_W2[23:16];
            4'd10: return FLASH_W2[15:8];
            4'd11: return FLASH_W2[7:0];
            4'd12: return FLASH_W3[31:24];
            4'd13: return FLASH_W3[23:16];
            4'd14: return FLASH_W3[15:8];
            4'd15: return FLASH_W3[7:0];
        endcase
    endfunction

    logic [4:0] flash_byte_cnt;
    logic [2:0] flash_bit_cnt;
    logic [6:0] flash_rx_shift;
    logic       flash_cmd_valid;
    logic       flash_miso_q;

    always_ff @(posedge spi_sck or posedge spi_cs_n) begin
        if (spi_cs_n) begin
            flash_byte_cnt  <= 5'd0;
            flash_bit_cnt   <= 3'd0;
            flash_rx_shift  <= 7'd0;
            flash_cmd_valid <= 1'b0;
        end else begin
            automatic logic [7:0] next_rx = {flash_rx_shift, spi_mosi};
            flash_rx_shift <= next_rx[6:0];
            if (flash_bit_cnt == 3'd7) begin
                flash_bit_cnt <= 3'd0;
                if (flash_byte_cnt == 5'd0) begin
                    flash_cmd_valid <= (next_rx == 8'h03);
                end
                if (flash_byte_cnt < 5'd20) begin
                    flash_byte_cnt <= flash_byte_cnt + 5'd1;
                end
            end else begin
                flash_bit_cnt <= flash_bit_cnt + 3'd1;
            end
        end
    end

    always_ff @(negedge spi_sck or posedge spi_cs_n) begin
        if (spi_cs_n) begin
            flash_miso_q <= 1'b1;
        end else if (flash_cmd_valid && (flash_byte_cnt >= 5'd4) && (flash_byte_cnt < 5'd20)) begin
            automatic logic [3:0] b_idx = flash_byte_cnt[3:0] - 4'd4;
            automatic logic [7:0] cur_b = flash_hdr_byte(b_idx);
            flash_miso_q <= cur_b[3'd7 - flash_bit_cnt];
        end else begin
            flash_miso_q <= 1'b1;
        end
    end

    assign spi_miso = flash_miso_q;

    logic unused_wrap;
    assign unused_wrap = &{
        1'b0,
        unused_i2c_scl_oe, unused_i2c_sda_oe,
        unused_hb_ready, unused_hb_oe, unused_hb_irq_n, unused_hb_data_out,
        unused_b4_awr, unused_b4_wr, unused_b4_bv, unused_b4_arr, unused_b4_rv, unused_b4_rl,
        unused_b4_bid, unused_b4_rid, unused_b4_bresp, unused_b4_rresp, unused_b4_rdata,
        unused_pcie_irq_vec, unused_pcie_msi_req, unused_pcie_msi_vec, unused_pcie_flr_done,
        unused_vram_tb_rdata,
        un_gpu_csr_awv, un_gpu_csr_awa, un_gpu_csr_wv, un_gpu_csr_wd, un_gpu_csr_ws, un_gpu_csr_br,
        un_gpu_csr_arv, un_gpu_csr_ara, un_gpu_csr_rr,
        un_gpu_axi_arr, un_gpu_axi_rv, un_gpu_axi_rid, un_gpu_axi_rd, un_gpu_axi_rr, un_gpu_axi_rl,
        un_gpu_axi_awr, un_gpu_axi_wr, un_gpu_axi_bv, un_gpu_axi_bid, un_gpu_axi_br,
        un_clk_gpu, un_rst_gpu_n, un_dft_sm, un_dft_se, un_dft_icg, un_mbist_en, un_dft_ema
    };

endmodule
