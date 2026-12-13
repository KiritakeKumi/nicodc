// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_soc_intf_tb_wrap.sv
// Testbench wrapper instantiating:
//   1. Standalone nicodc_apb_to_axil (for direct APB3 protocol / zero-wait / SLVERR tests)
//   2. Integrated SoC control + bus guard chain:
//        APB3 -> nicodc_apb_to_axil -> nicodc_soc_csr_mux -> nicodc_axi_bus_guard
//      (plus exposed AXI4-Lite m_core_* port and AXI4 RD/WR upstream/downstream ports)
//   3. Standalone nicodc_soc_csr_mux (for direct staggered AW/W and concurrent RD/WR AXI4-Lite tests)

module nicodc_soc_intf_tb_wrap (
    input  logic        clk,
    input  logic        rst_n,

    // =========================================================================
    // DUT 1: Standalone nicodc_apb_to_axil
    // =========================================================================
    input  logic [15:0] u1_paddr,
    input  logic        u1_psel,
    input  logic        u1_penable,
    input  logic        u1_pwrite,
    input  logic [31:0] u1_pwdata,
    input  logic [3:0]  u1_pstrb,
    output logic [31:0] u1_prdata,
    output logic        u1_pready,
    output logic        u1_pslverr,

    output logic        u1_awvalid,
    input  logic        u1_awready,
    output logic [15:0] u1_awaddr,
    output logic        u1_wvalid,
    input  logic        u1_wready,
    output logic [31:0] u1_wdata,
    output logic [3:0]  u1_wstrb,
    input  logic        u1_bvalid,
    output logic        u1_bready,
    input  logic [1:0]  u1_bresp,
    output logic        u1_arvalid,
    input  logic        u1_arready,
    output logic [15:0] u1_araddr,
    input  logic        u1_rvalid,
    output logic        u1_rready,
    input  logic [31:0] u1_rdata,
    input  logic [1:0]  u1_rresp,

    // =========================================================================
    // DUT 2: Integrated APB3 -> CSR Mux -> AXI4 Bus Guard Subsystem
    // =========================================================================
    input  logic [15:0] sys_paddr,
    input  logic        sys_psel,
    input  logic        sys_penable,
    input  logic        sys_pwrite,
    input  logic [31:0] sys_pwdata,
    input  logic [3:0]  sys_pstrb,
    output logic [31:0] sys_prdata,
    output logic        sys_pready,
    output logic        sys_pslverr,

    // Core AXI4-Lite downstream from CSR mux (0x0000..0x1FFF)
    output logic        core_awvalid,
    input  logic        core_awready,
    output logic [15:0] core_awaddr,
    output logic        core_wvalid,
    input  logic        core_wready,
    output logic [31:0] core_wdata,
    output logic [3:0]  core_wstrb,
    input  logic        core_bvalid,
    output logic        core_bready,
    input  logic [1:0]  core_bresp,
    output logic        core_arvalid,
    input  logic        core_arready,
    output logic [15:0] core_araddr,
    input  logic        core_rvalid,
    output logic        core_rready,
    input  logic [31:0] core_rdata,
    input  logic [1:0]  core_rresp,

    // Telemetry & DFT inputs into CSR Mux / Bus Guard
    input  logic        sys_disp_urgent,
    input  logic        sys_dft_scan_mode,
    input  logic        sys_mbist_done,
    input  logic        sys_mbist_pass,
    output logic        sys_wdog_err_pulse,
    output logic        sys_wdog_rd_timeout,
    output logic        sys_wdog_wr_timeout,
    output logic        sys_dc_core_rst,
    output logic        sys_disp_out_rst,

    // AXI4 Bus Guard Upstream (from mock nicodc_core)
    input  logic        g_s_rd_arvalid,
    output logic        g_s_rd_arready,
    input  logic [1:0]  g_s_rd_arid,
    input  logic [47:0] g_s_rd_araddr,
    input  logic [7:0]  g_s_rd_arlen,
    input  logic [2:0]  g_s_rd_arsize,
    input  logic [1:0]  g_s_rd_arburst,
    input  logic [3:0]  g_s_rd_arqos,
    output logic        g_s_rd_rvalid,
    input  logic        g_s_rd_rready,
    output logic [1:0]  g_s_rd_rid,
    output logic [63:0] g_s_rd_rdata,
    output logic        g_s_rd_rlast,
    output logic [1:0]  g_s_rd_rresp,

    input  logic        g_s_wr_awvalid,
    output logic        g_s_wr_awready,
    input  logic [47:0] g_s_wr_awaddr,
    input  logic [7:0]  g_s_wr_awlen,
    input  logic [2:0]  g_s_wr_awsize,
    input  logic [1:0]  g_s_wr_awburst,
    input  logic        g_s_wr_wvalid,
    output logic        g_s_wr_wready,
    input  logic [63:0] g_s_wr_wdata,
    input  logic [7:0]  g_s_wr_wstrb,
    input  logic        g_s_wr_wlast,
    output logic        g_s_wr_bvalid,
    input  logic        g_s_wr_bready,
    output logic [1:0]  g_s_wr_bresp,

    // AXI4 Bus Guard Downstream (to mock Partner SoC Interconnect)
    output logic        g_m_rd_arvalid,
    input  logic        g_m_rd_arready,
    output logic [1:0]  g_m_rd_arid,
    output logic [47:0] g_m_rd_araddr,
    output logic [7:0]  g_m_rd_arlen,
    output logic [2:0]  g_m_rd_arsize,
    output logic [1:0]  g_m_rd_arburst,
    output logic [3:0]  g_m_rd_arqos,
    input  logic        g_m_rd_rvalid,
    output logic        g_m_rd_rready,
    input  logic [1:0]  g_m_rd_rid,
    input  logic [63:0] g_m_rd_rdata,
    input  logic        g_m_rd_rlast,
    input  logic [1:0]  g_m_rd_rresp,

    output logic        g_m_wr_awvalid,
    input  logic        g_m_wr_awready,
    output logic [47:0] g_m_wr_awaddr,
    output logic [7:0]  g_m_wr_awlen,
    output logic [2:0]  g_m_wr_awsize,
    output logic [1:0]  g_m_wr_awburst,
    output logic        g_m_wr_wvalid,
    input  logic        g_m_wr_wready,
    output logic [63:0] g_m_wr_wdata,
    output logic [7:0]  g_m_wr_wstrb,
    output logic        g_m_wr_wlast,
    input  logic        g_m_wr_bvalid,
    output logic        g_m_wr_bready,
    input  logic [1:0]  g_m_wr_bresp,

    // =========================================================================
    // DUT 3: Standalone nicodc_soc_csr_mux (Direct AXI4-Lite staggered test)
    // =========================================================================
    input  logic        u3_awvalid,
    output logic        u3_awready,
    input  logic [15:0] u3_awaddr,
    input  logic        u3_wvalid,
    output logic        u3_wready,
    input  logic [31:0] u3_wdata,
    input  logic [3:0]  u3_wstrb,
    output logic        u3_bvalid,
    input  logic        u3_bready,
    output logic [1:0]  u3_bresp,
    input  logic        u3_arvalid,
    output logic        u3_arready,
    input  logic [15:0] u3_araddr,
    output logic        u3_rvalid,
    input  logic        u3_rready,
    output logic [31:0] u3_rdata,
    output logic [1:0]  u3_rresp
);

    // -------------------------------------------------------------------------
    // DUT 1: Standalone APB3 -> AXI4-Lite Bridge
    // -------------------------------------------------------------------------
    nicodc_apb_to_axil u_apb_standalone (
        .clk            (clk),
        .rst_n          (rst_n),
        .paddr          (u1_paddr),
        .psel           (u1_psel),
        .penable        (u1_penable),
        .pwrite         (u1_pwrite),
        .pwdata         (u1_pwdata),
        .pstrb          (u1_pstrb),
        .prdata         (u1_prdata),
        .pready         (u1_pready),
        .pslverr        (u1_pslverr),
        .m_axil_awvalid (u1_awvalid),
        .m_axil_awready (u1_awready),
        .m_axil_awaddr  (u1_awaddr),
        .m_axil_wvalid  (u1_wvalid),
        .m_axil_wready  (u1_wready),
        .m_axil_wdata   (u1_wdata),
        .m_axil_wstrb   (u1_wstrb),
        .m_axil_bvalid  (u1_bvalid),
        .m_axil_bready  (u1_bready),
        .m_axil_bresp   (u1_bresp),
        .m_axil_arvalid (u1_arvalid),
        .m_axil_arready (u1_arready),
        .m_axil_araddr  (u1_araddr),
        .m_axil_rvalid  (u1_rvalid),
        .m_axil_rready  (u1_rready),
        .m_axil_rdata   (u1_rdata),
        .m_axil_rresp   (u1_rresp)
    );

    // -------------------------------------------------------------------------
    // DUT 2: Integrated APB3 -> CSR Mux -> AXI4 Bus Guard
    // -------------------------------------------------------------------------
    logic        mux_awvalid, mux_awready;
    logic [15:0] mux_awaddr;
    logic        mux_wvalid, mux_wready;
    logic [31:0] mux_wdata;
    logic [3:0]  mux_wstrb;
    logic        mux_bvalid, mux_bready;
    logic [1:0]  mux_bresp;
    logic        mux_arvalid, mux_arready;
    logic [15:0] mux_araddr;
    logic        mux_rvalid, mux_rready;
    logic [31:0] mux_rdata;
    logic [1:0]  mux_rresp;

    nicodc_apb_to_axil u_sys_apb (
        .clk            (clk),
        .rst_n          (rst_n),
        .paddr          (sys_paddr),
        .psel           (sys_psel),
        .penable        (sys_penable),
        .pwrite         (sys_pwrite),
        .pwdata         (sys_pwdata),
        .pstrb          (sys_pstrb),
        .prdata         (sys_prdata),
        .pready         (sys_pready),
        .pslverr        (sys_pslverr),
        .m_axil_awvalid (mux_awvalid),
        .m_axil_awready (mux_awready),
        .m_axil_awaddr  (mux_awaddr),
        .m_axil_wvalid  (mux_wvalid),
        .m_axil_wready  (mux_wready),
        .m_axil_wdata   (mux_wdata),
        .m_axil_wstrb   (mux_wstrb),
        .m_axil_bvalid  (mux_bvalid),
        .m_axil_bready  (mux_bready),
        .m_axil_bresp   (mux_bresp),
        .m_axil_arvalid (mux_arvalid),
        .m_axil_arready (mux_arready),
        .m_axil_araddr  (mux_araddr),
        .m_axil_rvalid  (mux_rvalid),
        .m_axil_rready  (mux_rready),
        .m_axil_rdata   (mux_rdata),
        .m_axil_rresp   (mux_rresp)
    );

    logic        cfg_wdog_en;
    logic [4:0]  cfg_wdog_timeout_shift;
    logic        cfg_urgent_boost;
    logic [7:0]  cfg_max_burst_len;

    // Unused external sys master wires (EXT_SYS_SLAVE=0)
    logic        unused_m_sys_awv, unused_m_sys_wv, unused_m_sys_br;
    logic        unused_m_sys_arv, unused_m_sys_rr;
    logic [15:0] unused_m_sys_awa, unused_m_sys_ara;
    logic [31:0] unused_m_sys_wd;
    logic [3:0]  unused_m_sys_ws;

    nicodc_soc_csr_mux #(
        .EXT_SYS_SLAVE         (1'b0),
        .UNMAPPED_SLVERR       (1'b0),
        .DEFAULT_MAX_BURST_LEN (8'd15)
    ) u_sys_csr_mux (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .s_axil_awvalid         (mux_awvalid),
        .s_axil_awready         (mux_awready),
        .s_axil_awaddr          (mux_awaddr),
        .s_axil_wvalid          (mux_wvalid),
        .s_axil_wready          (mux_wready),
        .s_axil_wdata           (mux_wdata),
        .s_axil_wstrb           (mux_wstrb),
        .s_axil_bvalid          (mux_bvalid),
        .s_axil_bready          (mux_bready),
        .s_axil_bresp           (mux_bresp),
        .s_axil_arvalid         (mux_arvalid),
        .s_axil_arready         (mux_arready),
        .s_axil_araddr          (mux_araddr),
        .s_axil_rvalid          (mux_rvalid),
        .s_axil_rready          (mux_rready),
        .s_axil_rdata           (mux_rdata),
        .s_axil_rresp           (mux_rresp),
        .m_core_awvalid         (core_awvalid),
        .m_core_awready         (core_awready),
        .m_core_awaddr          (core_awaddr),
        .m_core_wvalid          (core_wvalid),
        .m_core_wready          (core_wready),
        .m_core_wdata           (core_wdata),
        .m_core_wstrb           (core_wstrb),
        .m_core_bvalid          (core_bvalid),
        .m_core_bready          (core_bready),
        .m_core_bresp           (core_bresp),
        .m_core_arvalid         (core_arvalid),
        .m_core_arready         (core_arready),
        .m_core_araddr          (core_araddr),
        .m_core_rvalid          (core_rvalid),
        .m_core_rready          (core_rready),
        .m_core_rdata           (core_rdata),
        .m_core_rresp           (core_rresp),
        .m_sys_awvalid          (unused_m_sys_awv),
        .m_sys_awaddr           (unused_m_sys_awa),
        .m_sys_wvalid           (unused_m_sys_wv),
        .m_sys_wdata            (unused_m_sys_wd),
        .m_sys_wstrb            (unused_m_sys_ws),
        .m_sys_bready           (unused_m_sys_br),
        .m_sys_arvalid          (unused_m_sys_arv),
        .m_sys_araddr           (unused_m_sys_ara),
        .m_sys_rready           (unused_m_sys_rr),
        .wdog_err_pulse         (sys_wdog_err_pulse),
        .dft_scan_mode          (sys_dft_scan_mode),
        .mbist_done_in          (sys_mbist_done),
        .mbist_pass_in          (sys_mbist_pass),
        .cfg_wdog_en            (cfg_wdog_en),
        .cfg_wdog_timeout_shift (cfg_wdog_timeout_shift),
        .cfg_urgent_boost       (cfg_urgent_boost),
        .cfg_max_burst_len      (cfg_max_burst_len),
        .soc_dc_core_rst        (sys_dc_core_rst),
        .soc_disp_out_rst       (sys_disp_out_rst)
    );

    nicodc_axi_bus_guard #(
        .ADDR_W        (48),
        .DATA_W        (64),
        .ID_W          (2),
        .MAX_BURST_LEN (15),
        .HAS_WRITE_CH  (1'b1)
    ) u_sys_bus_guard (
        .clk                (clk),
        .rst_n              (rst_n),
        .cfg_max_burst_len  (cfg_max_burst_len),
        .urgent_boost       (cfg_urgent_boost),
        .disp_urgent        (sys_disp_urgent),
        .wdog_en            (cfg_wdog_en),
        .wdog_timeout_shift (cfg_wdog_timeout_shift),
        .wdog_err_pulse     (sys_wdog_err_pulse),
        .wdog_rd_timeout    (sys_wdog_rd_timeout),
        .wdog_wr_timeout    (sys_wdog_wr_timeout),
        .s_rd_arvalid       (g_s_rd_arvalid),
        .s_rd_arready       (g_s_rd_arready),
        .s_rd_arid          (g_s_rd_arid),
        .s_rd_araddr        (g_s_rd_araddr),
        .s_rd_arlen         (g_s_rd_arlen),
        .s_rd_arsize        (g_s_rd_arsize),
        .s_rd_arburst       (g_s_rd_arburst),
        .s_rd_arqos         (g_s_rd_arqos),
        .s_rd_rvalid        (g_s_rd_rvalid),
        .s_rd_rready        (g_s_rd_rready),
        .s_rd_rid           (g_s_rd_rid),
        .s_rd_rdata         (g_s_rd_rdata),
        .s_rd_rlast         (g_s_rd_rlast),
        .s_rd_rresp         (g_s_rd_rresp),
        .m_rd_arvalid       (g_m_rd_arvalid),
        .m_rd_arready       (g_m_rd_arready),
        .m_rd_arid          (g_m_rd_arid),
        .m_rd_araddr        (g_m_rd_araddr),
        .m_rd_arlen         (g_m_rd_arlen),
        .m_rd_arsize        (g_m_rd_arsize),
        .m_rd_arburst       (g_m_rd_arburst),
        .m_rd_arqos         (g_m_rd_arqos),
        .m_rd_rvalid        (g_m_rd_rvalid),
        .m_rd_rready        (g_m_rd_rready),
        .m_rd_rid           (g_m_rd_rid),
        .m_rd_rdata         (g_m_rd_rdata),
        .m_rd_rlast         (g_m_rd_rlast),
        .m_rd_rresp         (g_m_rd_rresp),
        .s_wr_awvalid       (g_s_wr_awvalid),
        .s_wr_awready       (g_s_wr_awready),
        .s_wr_awaddr        (g_s_wr_awaddr),
        .s_wr_awlen         (g_s_wr_awlen),
        .s_wr_awsize        (g_s_wr_awsize),
        .s_wr_awburst       (g_s_wr_awburst),
        .s_wr_wvalid        (g_s_wr_wvalid),
        .s_wr_wready        (g_s_wr_wready),
        .s_wr_wdata         (g_s_wr_wdata),
        .s_wr_wstrb         (g_s_wr_wstrb),
        .s_wr_wlast         (g_s_wr_wlast),
        .s_wr_bvalid        (g_s_wr_bvalid),
        .s_wr_bready        (g_s_wr_bready),
        .s_wr_bresp         (g_s_wr_bresp),
        .m_wr_awvalid       (g_m_wr_awvalid),
        .m_wr_awready       (g_m_wr_awready),
        .m_wr_awaddr        (g_m_wr_awaddr),
        .m_wr_awlen         (g_m_wr_awlen),
        .m_wr_awsize        (g_m_wr_awsize),
        .m_wr_awburst       (g_m_wr_awburst),
        .m_wr_wvalid        (g_m_wr_wvalid),
        .m_wr_wready        (g_m_wr_wready),
        .m_wr_wdata         (g_m_wr_wdata),
        .m_wr_wstrb         (g_m_wr_wstrb),
        .m_wr_wlast         (g_m_wr_wlast),
        .m_wr_bvalid        (g_m_wr_bvalid),
        .m_wr_bready        (g_m_wr_bready),
        .m_wr_bresp         (g_m_wr_bresp)
    );

    // -------------------------------------------------------------------------
    // DUT 3: Standalone CSR Mux with UNMAPPED_SLVERR=1 (Staggered AXI4-Lite Test)
    // -------------------------------------------------------------------------
    logic        u3_c_awv, u3_c_wv, u3_c_br, u3_c_arv, u3_c_rr;
    logic [15:0] u3_c_awa, u3_c_ara;
    logic [31:0] u3_c_wd;
    logic [3:0]  u3_c_ws;
    logic        u3_s_awv, u3_s_wv, u3_s_br, u3_s_arv, u3_s_rr;
    logic [15:0] u3_s_awa, u3_s_ara;
    logic [31:0] u3_s_wd;
    logic [3:0]  u3_s_ws;
    logic        u3_cfg_we, u3_cfg_ub, u3_rst_c, u3_rst_d;
    logic [4:0]  u3_cfg_ws;
    logic [7:0]  u3_cfg_mb;

    // Simple internal 1-cycle loopback mock core slave for DUT 3
    logic        u3_c_bv, u3_c_rv;
    logic [31:0] u3_c_rd, u3_c_reg;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            u3_c_bv  <= 1'b0;
            u3_c_rv  <= 1'b0;
            u3_c_rd  <= 32'd0;
            u3_c_reg <= 32'h4E444330; // "NDC0"
        end else begin
            if (u3_c_awv && u3_c_wv && !u3_c_bv) begin
                u3_c_reg <= u3_c_wd;
                u3_c_bv  <= 1'b1;
            end else if (u3_c_bv && u3_c_br) begin
                u3_c_bv <= 1'b0;
            end
            if (u3_c_arv && !u3_c_rv) begin
                u3_c_rd <= (u3_c_ara == 16'h0000) ? 32'h4E444330 : u3_c_reg;
                u3_c_rv <= 1'b1;
            end else if (u3_c_rv && u3_c_rr) begin
                u3_c_rv <= 1'b0;
            end
        end
    end

    nicodc_soc_csr_mux #(
        .EXT_SYS_SLAVE   (1'b0),
        .UNMAPPED_SLVERR (1'b1)
    ) u_csr_mux_standalone (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .s_axil_awvalid         (u3_awvalid),
        .s_axil_awready         (u3_awready),
        .s_axil_awaddr          (u3_awaddr),
        .s_axil_wvalid          (u3_wvalid),
        .s_axil_wready          (u3_wready),
        .s_axil_wdata           (u3_wdata),
        .s_axil_wstrb           (u3_wstrb),
        .s_axil_bvalid          (u3_bvalid),
        .s_axil_bready          (u3_bready),
        .s_axil_bresp           (u3_bresp),
        .s_axil_arvalid         (u3_arvalid),
        .s_axil_arready         (u3_arready),
        .s_axil_araddr          (u3_araddr),
        .s_axil_rvalid          (u3_rvalid),
        .s_axil_rready          (u3_rready),
        .s_axil_rdata           (u3_rdata),
        .s_axil_rresp           (u3_rresp),
        .m_core_awvalid         (u3_c_awv),
        .m_core_awready         (!u3_c_bv),
        .m_core_awaddr          (u3_c_awa),
        .m_core_wvalid          (u3_c_wv),
        .m_core_wready          (!u3_c_bv),
        .m_core_wdata           (u3_c_wd),
        .m_core_wstrb           (u3_c_ws),
        .m_core_bvalid          (u3_c_bv),
        .m_core_bready          (u3_c_br),
        .m_core_bresp           (2'b00),
        .m_core_arvalid         (u3_c_arv),
        .m_core_arready         (!u3_c_rv),
        .m_core_araddr          (u3_c_ara),
        .m_core_rvalid          (u3_c_rv),
        .m_core_rready          (u3_c_rr),
        .m_core_rdata           (u3_c_rd),
        .m_core_rresp           (2'b00),
        .m_sys_awvalid          (u3_s_awv),
        .m_sys_awaddr           (u3_s_awa),
        .m_sys_wvalid           (u3_s_wv),
        .m_sys_wdata            (u3_s_wd),
        .m_sys_wstrb            (u3_s_ws),
        .m_sys_bready           (u3_s_br),
        .m_sys_arvalid          (u3_s_arv),
        .m_sys_araddr           (u3_s_ara),
        .m_sys_rready           (u3_s_rr),
        .cfg_wdog_en            (u3_cfg_we),
        .cfg_wdog_timeout_shift (u3_cfg_ws),
        .cfg_urgent_boost       (u3_cfg_ub),
        .cfg_max_burst_len      (u3_cfg_mb),
        .soc_dc_core_rst        (u3_rst_c),
        .soc_disp_out_rst       (u3_rst_d)
    );

    logic unused_tb;
    assign unused_tb = &{
        1'b0,
        unused_m_sys_awv, unused_m_sys_awa, unused_m_sys_wv, unused_m_sys_wd,
        unused_m_sys_ws, unused_m_sys_br, unused_m_sys_arv, unused_m_sys_ara, unused_m_sys_rr,
        u3_c_awa, u3_c_ws,
        u3_s_awv, u3_s_awa, u3_s_wv, u3_s_wd, u3_s_ws, u3_s_br, u3_s_arv, u3_s_ara, u3_s_rr,
        u3_cfg_we, u3_cfg_ws, u3_cfg_ub, u3_cfg_mb, u3_rst_c, u3_rst_d
    };

endmodule
