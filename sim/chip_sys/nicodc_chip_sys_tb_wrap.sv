// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_chip_sys_tb_wrap.sv
// Integrated Verilator verification harness for ICS55 Chip System Infrastructure:
//   - nicodc_ics55_pll_wrap + nicodc_cru (0x2000..0x20FF)
//   - nicodc_boot_otp (0x2200..0x22FF) + behavioral Mode-0 SPI NOR Flash model
//   - nicodc_dft_ctrl (March-C- MBIST scheduler + scan distribution)
//   - nicodc_jtag_debug (IEEE 1149.1 TAP + async MCP CDC + AXI4-Lite Debug Master)
//   - 2-Master (TB Host + JTAG Debug) -> 2-Slave (CRU + CHIP_SYS) AXI4-Lite interconnect

module nicodc_chip_sys_tb_wrap (
    // ---- Clocks & Resets ----
    input  logic        refclk,
    input  logic        ext_pixclk,
    input  logic        sim_core_vco_clk,
    input  logic        sim_pix_vco_clk,
    input  logic        por_n,
    input  logic        ext_rst_n,
    input  logic        flr_rst_pulse,
    input  logic        tb_wdog_rst_pulse,
    input  logic        ext_clk_bypass_pin,

    // ---- Straps, SPI Flash Model Control, Watchdog Activity ----
    input  logic [3:0]  strap_pins_i,
    input  logic [1:0]  spi_flash_mode_i,   // 0=absent(0xFF), 1=valid NI55 header, 2=corrupt(0x00)
    input  logic        bus_txn_active_i,

    // ---- DFT Pins ----
    input  logic        dft_scan_mode_i,
    input  logic        dft_scan_en_i,
    input  logic        dft_mbist_start_i,
    input  logic [2:0]  dft_ema_cfg_i,
    input  logic [7:0]  sram_mbist_fail_i,

    // ---- JTAG TAP Pins (async tck domain) ----
    input  logic        tck,
    input  logic        trst_n,
    input  logic        tms,
    input  logic        tdi,
    output logic        tdo,
    output logic        tdo_oe,

    // ---- TB Host AXI4-Lite Master (clk_core domain) ----
    input  logic        host_axil_awvalid,
    output logic        host_axil_awready,
    input  logic [15:0] host_axil_awaddr,
    input  logic        host_axil_wvalid,
    output logic        host_axil_wready,
    input  logic [31:0] host_axil_wdata,
    input  logic [3:0]  host_axil_wstrb,
    output logic        host_axil_bvalid,
    input  logic        host_axil_bready,
    output logic [1:0]  host_axil_bresp,
    input  logic        host_axil_arvalid,
    output logic        host_axil_arready,
    input  logic [15:0] host_axil_araddr,
    output logic        host_axil_rvalid,
    input  logic        host_axil_rready,
    output logic [31:0] host_axil_rdata,
    output logic [1:0]  host_axil_rresp,

    // ---- Observable Clocks, Resets & Status Outputs ----
    output logic        clk_core_o,
    output logic        clk_pix_o,
    output logic        rst_sys_n_o,
    output logic        rst_core_n_o,
    output logic        rst_disp_n_o,
    output logic        rst_dma_n_o,
    output logic        rst_vram_n_o,
    output logic        core_pll_locked_o,
    output logic        pix_pll_locked_o,
    output logic        core_on_pll_o,
    output logic        pix_on_pll_o,

    output logic        boot_done_o,
    output logic        boot_spi_ok_o,
    output logic        boot_otp_ok_o,
    output logic [3:0]  strap_mode_o,
    output logic        boot_mem_mode_o,
    output logic        boot_bypass_pll_o,
    output logic        boot_dpi_ddr_o,
    output logic [31:0] boot_trim_o,
    output logic        wdog_timeout_pulse_o,

    output logic        dft_icg_test_en_o,
    output logic        mbist_en_o,
    output logic [7:0]  mbist_bank_en_o,
    output logic        mbist_done_o,
    output logic        mbist_pass_o,
    output logic        scan_active_o,
    output logic        default_pll_lock_o
);

    // =========================================================================
    // 1. Default-mode PLL wrapper sanity instance (USE_SIM_VCO_CLK = 0)
    // =========================================================================
    logic default_pll_clk_unused;
    nicodc_ics55_pll_wrap #(
        .LOCK_CYCLES     (8),
        .USE_SIM_VCO_CLK (1'b0)
    ) u_pll_default_check (
        .refclk      (refclk),
        .por_n       (por_n),
        .pll_en      (1'b1),
        .pll_rst     (1'b0),
        .test_mode   (dft_scan_mode_i),
        .clk_out     (default_pll_clk_unused),
        .pll_lock    (default_pll_lock_o)
    );

    // =========================================================================
    // 2. Clock & Reset Unit (CRU: 0x2000..0x20FF)
    // =========================================================================
    logic        clk_core;
    logic        clk_pix;
    logic        rst_sys_n;
    logic        rst_core_n;
    logic        rst_disp_n;
    logic        rst_dma_n;
    logic        rst_vram_n;

    logic        dft_scan_mode_dist;
    logic        dft_scan_en_dist;
    logic        wdog_timeout_pulse;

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

    logic        clk_gpu_unused;
    logic        rst_gpu_n_unused;

    nicodc_cru #(
        .PLL_LOCK_CYCLES (16),
        .SIM_USE_EXT_VCO (1'b1)
    ) u_cru (
        .refclk             (refclk),
        .ext_pixclk         (ext_pixclk),
        .por_n              (por_n),
        .ext_rst_n          (ext_rst_n),
        .flr_rst_pulse      (flr_rst_pulse),
        .wdog_rst_pulse     (tb_wdog_rst_pulse | wdog_timeout_pulse),
        .ext_clk_bypass_pin (ext_clk_bypass_pin),
        .dft_scan_mode      (dft_scan_mode_dist),
        .sim_core_vco_clk   (sim_core_vco_clk),
        .sim_pix_vco_clk    (sim_pix_vco_clk),

        .clk_core           (clk_core),
        .clk_pix            (clk_pix),
        .clk_gpu            (clk_gpu_unused),
        .rst_sys_n          (rst_sys_n),
        .rst_core_n         (rst_core_n),
        .rst_disp_n         (rst_disp_n),
        .rst_dma_n          (rst_dma_n),
        .rst_vram_n         (rst_vram_n),
        .rst_gpu_n          (rst_gpu_n_unused),

        .core_pll_locked    (core_pll_locked_o),
        .pix_pll_locked     (pix_pll_locked_o),
        .core_on_pll        (core_on_pll_o),
        .pix_on_pll         (pix_on_pll_o),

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

    assign clk_core_o   = clk_core;
    assign clk_pix_o    = clk_pix;
    assign rst_sys_n_o  = rst_sys_n;
    assign rst_core_n_o = rst_core_n;
    assign rst_disp_n_o = rst_disp_n;
    assign rst_dma_n_o  = rst_dma_n;
    assign rst_vram_n_o = rst_vram_n;

    // =========================================================================
    // 3. DFT & MBIST Scheduler (nicodc_dft_ctrl)
    // =========================================================================
    logic       mbist_done;
    logic       mbist_pass;
    logic       scan_active;
    logic [2:0] dft_ema_unused;
    logic [2:0] mbist_phase_unused;
    logic [7:0] mbist_addr_unused;
    logic [1:0] mbist_pattern_unused;

    nicodc_dft_ctrl #(
        .NUM_SRAM_BANKS   (8),
        .MBIST_ADDR_DEPTH (16)
    ) u_dft_ctrl (
        .clk               (clk_core),
        .rst_n             (rst_sys_n),
        .dft_scan_mode     (dft_scan_mode_i),
        .dft_scan_en       (dft_scan_en_i),
        .dft_mbist_start   (dft_mbist_start_i),
        .dft_ema_cfg       (dft_ema_cfg_i),
        .sram_mbist_fail_i (sram_mbist_fail_i),

        .dft_scan_mode_o   (dft_scan_mode_dist),
        .dft_scan_en_o     (dft_scan_en_dist),
        .dft_icg_test_en_o (dft_icg_test_en_o),
        .mbist_en_o        (mbist_en_o),
        .mbist_bank_en_o   (mbist_bank_en_o),
        .dft_ema_o         (dft_ema_unused),
        .mbist_phase_o     (mbist_phase_unused),
        .mbist_addr_o      (mbist_addr_unused),
        .mbist_pattern_o   (mbist_pattern_unused),

        .mbist_done_o      (mbist_done),
        .mbist_pass_o      (mbist_pass),
        .scan_active_o     (scan_active)
    );

    assign mbist_done_o  = mbist_done;
    assign mbist_pass_o  = mbist_pass;
    assign scan_active_o = scan_active;

    // =========================================================================
    // 4. Boot Sequencer, SPI Flash Master & OTP (CHIP_SYS: 0x2200..0x22FF)
    // =========================================================================
    logic        spi_cs_n;
    logic        spi_sck;
    logic        spi_mosi;
    logic        spi_miso;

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

    logic        wdog_en_unused;
    logic [4:0]  wdog_shift_unused;

    nicodc_boot_otp #(
        .SPI_CLK_DIV    (2),
        .OTP_RD_LATENCY (3)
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

        .bus_txn_active_i     (bus_txn_active_i),
        .wdog_en_o            (wdog_en_unused),
        .wdog_timeout_shift_o (wdog_shift_unused),
        .wdog_timeout_pulse_o (wdog_timeout_pulse),

        .boot_done_o          (boot_done_o),
        .boot_spi_ok_o        (boot_spi_ok_o),
        .boot_otp_ok_o        (boot_otp_ok_o),
        .strap_mode_o         (strap_mode_o),
        .boot_mem_mode_o      (boot_mem_mode_o),
        .boot_bypass_pll_o    (boot_bypass_pll_o),
        .boot_dpi_ddr_o       (boot_dpi_ddr_o),
        .boot_trim_o          (boot_trim_o),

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

    assign wdog_timeout_pulse_o = wdog_timeout_pulse;

    // =========================================================================
    // 5. Behavioral Mode-0 External SPI NOR Flash Model
    //    Valid 16-byte header (big-endian words):
    //      Word 0: 0x4E493535 ("NI55")
    //      Word 1: 0xCAFE5501 (custom SPI trim)
    //      Word 2: 0x0000000F (override mem_mode=1, dpi_ddr=1)
    //      Word 3: Word0 ^ Word1 ^ Word2 ^ 0xA5A55A5A = 0x21EB3A6B
    // =========================================================================
    localparam logic [31:0] FLASH_W0 = 32'h4E49_3535;
    localparam logic [31:0] FLASH_W1 = 32'hCAFE_5501;
    localparam logic [31:0] FLASH_W2 = 32'h0000_000F;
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

    always_comb begin
        case (spi_flash_mode_i)
            2'd1:    spi_miso = flash_miso_q; // Valid programmed SPI flash
            2'd2:    spi_miso = 1'b0;         // Blank/zeroed or stuck-low bus
            default: spi_miso = 1'b1;         // Absent flash (pull-up -> 0xFF)
        endcase
    end

    // =========================================================================
    // 6. JTAG TAP + Async CDC AXI4-Lite Debug Master (nicodc_jtag_debug)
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
        .tck                (tck),
        .trst_n             (trst_n),
        .tms                (tms),
        .tdi                (tdi),
        .tdo                (tdo),
        .tdo_oe             (tdo_oe),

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
    // 7. Simple 2-Master -> 2-Slave AXI4-Lite Interconnect (clk_core / rst_sys_n)
    //    Address map: 0x2000..0x20FF -> CRU, 0x2200..0x22FF -> CHIP_SYS
    // =========================================================================
    // Write arbiter + slave router (one outstanding write at a time)
    typedef enum logic [1:0] {
        WR_IDLE = 2'd0,
        WR_CRU  = 2'd1,
        WR_SYS  = 2'd2,
        WR_ERR  = 2'd3
    } wr_route_t;

    wr_route_t   wr_route_q;
    logic        wr_master_q; // 0 = Host, 1 = JTAG Debug
    logic        wr_aw_sent_q;
    logic        wr_w_sent_q;
    logic [15:0] wr_addr_q;
    logic [31:0] wr_data_q;
    logic [3:0]  wr_strb_q;
    logic        wr_err_bvalid_q;

    wire host_wr_req = host_axil_awvalid && host_axil_wvalid;
    wire dbg_wr_req  = dbg_awvalid && dbg_wvalid;

    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            wr_route_q      <= WR_IDLE;
            wr_master_q     <= 1'b0;
            wr_aw_sent_q    <= 1'b0;
            wr_w_sent_q     <= 1'b0;
            wr_addr_q       <= 16'd0;
            wr_data_q       <= 32'd0;
            wr_strb_q       <= 4'd0;
            wr_err_bvalid_q <= 1'b0;
        end else begin
            case (wr_route_q)
                WR_IDLE: begin
                    wr_aw_sent_q    <= 1'b0;
                    wr_w_sent_q     <= 1'b0;
                    wr_err_bvalid_q <= 1'b0;
                    if (dbg_wr_req) begin
                        wr_master_q <= 1'b1;
                        wr_addr_q   <= dbg_awaddr;
                        wr_data_q   <= dbg_wdata;
                        wr_strb_q   <= dbg_wstrb;
                        if (dbg_awaddr[15:8] == 8'h20)      wr_route_q <= WR_CRU;
                        else if (dbg_awaddr[15:8] == 8'h22) wr_route_q <= WR_SYS;
                        else begin
                            wr_route_q      <= WR_ERR;
                            wr_err_bvalid_q <= 1'b1;
                        end
                    end else if (host_wr_req) begin
                        wr_master_q <= 1'b0;
                        wr_addr_q   <= host_axil_awaddr;
                        wr_data_q   <= host_axil_wdata;
                        wr_strb_q   <= host_axil_wstrb;
                        if (host_axil_awaddr[15:8] == 8'h20)      wr_route_q <= WR_CRU;
                        else if (host_axil_awaddr[15:8] == 8'h22) wr_route_q <= WR_SYS;
                        else begin
                            wr_route_q      <= WR_ERR;
                            wr_err_bvalid_q <= 1'b1;
                        end
                    end
                end

                WR_CRU: begin
                    if (cru_awvalid && cru_awready) wr_aw_sent_q <= 1'b1;
                    if (cru_wvalid  && cru_wready)  wr_w_sent_q  <= 1'b1;
                    if (cru_bvalid  && cru_bready)  wr_route_q   <= WR_IDLE;
                end

                WR_SYS: begin
                    if (sys_awvalid && sys_awready) wr_aw_sent_q <= 1'b1;
                    if (sys_wvalid  && sys_wready)  wr_w_sent_q  <= 1'b1;
                    if (sys_bvalid  && sys_bready)  wr_route_q   <= WR_IDLE;
                end

                WR_ERR: begin
                    if (wr_err_bvalid_q && (wr_master_q ? dbg_bready : host_axil_bready)) begin
                        wr_err_bvalid_q <= 1'b0;
                        wr_route_q      <= WR_IDLE;
                    end
                end
            endcase
        end
    end

    assign dbg_awready       = (wr_route_q == WR_IDLE) && dbg_wvalid;
    assign dbg_wready        = (wr_route_q == WR_IDLE) && dbg_awvalid;
    assign host_axil_awready = (wr_route_q == WR_IDLE) && (!dbg_wr_req) && host_axil_wvalid;
    assign host_axil_wready  = (wr_route_q == WR_IDLE) && (!dbg_wr_req) && host_axil_awvalid;

    assign cru_awvalid = (wr_route_q == WR_CRU) && (!wr_aw_sent_q);
    assign cru_awaddr  = wr_addr_q;
    assign cru_wvalid  = (wr_route_q == WR_CRU) && (!wr_w_sent_q);
    assign cru_wdata   = wr_data_q;
    assign cru_wstrb   = wr_strb_q;
    assign cru_bready  = (wr_route_q == WR_CRU) ? (wr_master_q ? dbg_bready : host_axil_bready) : 1'b0;

    assign sys_awvalid = (wr_route_q == WR_SYS) && (!wr_aw_sent_q);
    assign sys_awaddr  = wr_addr_q;
    assign sys_wvalid  = (wr_route_q == WR_SYS) && (!wr_w_sent_q);
    assign sys_wdata   = wr_data_q;
    assign sys_wstrb   = wr_strb_q;
    assign sys_bready  = (wr_route_q == WR_SYS) ? (wr_master_q ? dbg_bready : host_axil_bready) : 1'b0;

    wire       mux_bvalid = (wr_route_q == WR_CRU) ? cru_bvalid :
                            (wr_route_q == WR_SYS) ? sys_bvalid :
                            (wr_route_q == WR_ERR) ? wr_err_bvalid_q : 1'b0;
    wire [1:0] mux_bresp  = (wr_route_q == WR_CRU) ? cru_bresp :
                            (wr_route_q == WR_SYS) ? sys_bresp : 2'b10;

    assign dbg_bvalid      = (wr_route_q != WR_IDLE) &&  wr_master_q && mux_bvalid;
    assign dbg_bresp       = mux_bresp;
    assign host_axil_bvalid = (wr_route_q != WR_IDLE) && (!wr_master_q) && mux_bvalid;
    assign host_axil_bresp  = mux_bresp;

    // Read arbiter + slave router (one outstanding read at a time)
    typedef enum logic [1:0] {
        RD_IDLE = 2'd0,
        RD_CRU  = 2'd1,
        RD_SYS  = 2'd2,
        RD_ERR  = 2'd3
    } rd_route_t;

    rd_route_t   rd_route_q;
    logic        rd_master_q; // 0 = Host, 1 = JTAG Debug
    logic        rd_ar_sent_q;
    logic [15:0] rd_addr_q;
    logic        rd_err_rvalid_q;

    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) begin
            rd_route_q      <= RD_IDLE;
            rd_master_q     <= 1'b0;
            rd_ar_sent_q    <= 1'b0;
            rd_addr_q       <= 16'd0;
            rd_err_rvalid_q <= 1'b0;
        end else begin
            case (rd_route_q)
                RD_IDLE: begin
                    rd_ar_sent_q    <= 1'b0;
                    rd_err_rvalid_q <= 1'b0;
                    if (dbg_arvalid) begin
                        rd_master_q <= 1'b1;
                        rd_addr_q   <= dbg_araddr;
                        if (dbg_araddr[15:8] == 8'h20)      rd_route_q <= RD_CRU;
                        else if (dbg_araddr[15:8] == 8'h22) rd_route_q <= RD_SYS;
                        else begin
                            rd_route_q      <= RD_ERR;
                            rd_err_rvalid_q <= 1'b1;
                        end
                    end else if (host_axil_arvalid) begin
                        rd_master_q <= 1'b0;
                        rd_addr_q   <= host_axil_araddr;
                        if (host_axil_araddr[15:8] == 8'h20)      rd_route_q <= RD_CRU;
                        else if (host_axil_araddr[15:8] == 8'h22) rd_route_q <= RD_SYS;
                        else begin
                            rd_route_q      <= RD_ERR;
                            rd_err_rvalid_q <= 1'b1;
                        end
                    end
                end

                RD_CRU: begin
                    if (cru_arvalid && cru_arready) rd_ar_sent_q <= 1'b1;
                    if (cru_rvalid  && cru_rready)  rd_route_q   <= RD_IDLE;
                end

                RD_SYS: begin
                    if (sys_arvalid && sys_arready) rd_ar_sent_q <= 1'b1;
                    if (sys_rvalid  && sys_rready)  rd_route_q   <= RD_IDLE;
                end

                RD_ERR: begin
                    if (rd_err_rvalid_q && (rd_master_q ? dbg_rready : host_axil_rready)) begin
                        rd_err_rvalid_q <= 1'b0;
                        rd_route_q      <= RD_IDLE;
                    end
                end
            endcase
        end
    end

    assign dbg_arready       = (rd_route_q == RD_IDLE);
    assign host_axil_arready = (rd_route_q == RD_IDLE) && (!dbg_arvalid);

    assign cru_arvalid = (rd_route_q == RD_CRU) && (!rd_ar_sent_q);
    assign cru_araddr  = rd_addr_q;
    assign cru_rready  = (rd_route_q == RD_CRU) ? (rd_master_q ? dbg_rready : host_axil_rready) : 1'b0;

    assign sys_arvalid = (rd_route_q == RD_SYS) && (!rd_ar_sent_q);
    assign sys_araddr  = rd_addr_q;
    assign sys_rready  = (rd_route_q == RD_SYS) ? (rd_master_q ? dbg_rready : host_axil_rready) : 1'b0;

    wire        mux_rvalid = (rd_route_q == RD_CRU) ? cru_rvalid :
                             (rd_route_q == RD_SYS) ? sys_rvalid :
                             (rd_route_q == RD_ERR) ? rd_err_rvalid_q : 1'b0;
    wire [31:0] mux_rdata  = (rd_route_q == RD_CRU) ? cru_rdata :
                             (rd_route_q == RD_SYS) ? sys_rdata : 32'hDEAD_BEEF;
    wire [1:0]  mux_rresp  = (rd_route_q == RD_CRU) ? cru_rresp :
                             (rd_route_q == RD_SYS) ? sys_rresp : 2'b10;

    assign dbg_rvalid       = (rd_route_q != RD_IDLE) &&  rd_master_q && mux_rvalid;
    assign dbg_rdata        = mux_rdata;
    assign dbg_rresp        = mux_rresp;
    assign host_axil_rvalid = (rd_route_q != RD_IDLE) && (!rd_master_q) && mux_rvalid;
    assign host_axil_rdata  = mux_rdata;
    assign host_axil_rresp  = mux_rresp;

    wire unused_wrap = &{1'b0, default_pll_clk_unused, dft_scan_en_dist, dft_ema_unused,
                         mbist_phase_unused, mbist_addr_unused, mbist_pattern_unused,
                         wdog_en_unused, wdog_shift_unused, clk_gpu_unused, rst_gpu_n_unused};

endmodule
