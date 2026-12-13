// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_soc_csr_mux.sv
// Lightweight 16-bit AXI4-Lite CSR address splitter for ICS55 MPW SoC integration.
//
// Address Map (aligned with spec/regmap/nicodc_regmap.yaml & nicodc_regs_pkg):
//   - 0x0000..0x1FFF : Routed to nicodc_core (m_core_*)
//   - 0x2000..0x22FF :
//       * EXT_SYS_SLAVE == 1 : Routed to external CRU/SG_DMA/CHIP_SYS slave (m_sys_*)
//       * EXT_SYS_SLAVE == 0 : Handled locally with minimal SoC-side registers:
//           0x2000 CRU.PLL_CTRL          (RW, reset 0x0000_0003)
//           0x2004 CRU.PLL_STATUS        (RO, 0x0000_0033 = external SoC clocks locked)
//           0x2014 CRU.RST_CTRL          (RW, [0]=DC_CORE_RST, [1]=DISP_OUT_RST)
//           0x2018 CRU.RST_STATUS        (RO, [0]=POR_CAUSE, [3]=WDOG_CAUSE sticky)
//           0x2100 SG_DMA.DMA_ID         (RO, 0x0000_0000 indicating SG_DMA absent in minimal SoC)
//           0x2120 SG_DMA.MEM_ROUTE_CFG  (RW, [4]=URGENT_BOOST -> axi_bus_guard)
//           0x2200 CHIP_SYS.CHIP_ID      (RO, "NI55" = 0x4E49_3535)
//           0x2204 CHIP_SYS.BOOT_STATUS  (RO, 0x0000_0001 = BOOT_DONE)
//           0x2214 CHIP_SYS.WDOG_CTRL    (RW, reset 0x000F_0001, [0]=EN, [20:16]=TIMEOUT_SHIFT)
//           0x2218 CHIP_SYS.DFT_STATUS   (RO, [0]=MBIST_DONE, [1]=MBIST_PASS, [4]=SCAN_ACTIVE)
//           0x221C SOC_BUS_GUARD_CTRL    (RW/RO, [7:0]=MAX_BURST_LEN, [8]=W1C CLR_CNT, [31:16]=WDOG_CNT)
//   - 0x2300..0xFFFF : Unmapped (returns 0 with OKAY by default, or SLVERR if UNMAPPED_SLVERR=1)
//
// Features:
//   - Independent Write and Read FSMs (zero deadlock on concurrent AW+W and AR).
//   - Accepts staggered AW and W channels in any order.
//   - Full byte-strobe (wstrb) support on local RW registers.
//   - 100% registered upstream B/R outputs (zero combinational paths between slave ports).

module nicodc_soc_csr_mux #(
    parameter bit          EXT_SYS_SLAVE         = 1'b0,
    parameter bit          UNMAPPED_SLVERR       = 1'b0,
    parameter logic [7:0]  DEFAULT_MAX_BURST_LEN = 8'd15,
    parameter logic [31:0] MEM_ROUTE_RESET       = 32'h0000_0003
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- Upstream 32-bit AXI4-Lite Slave ----
    input  logic        s_axil_awvalid,
    output logic        s_axil_awready,
    input  logic [15:0] s_axil_awaddr,
    input  logic        s_axil_wvalid,
    output logic        s_axil_wready,
    input  logic [31:0] s_axil_wdata,
    input  logic [3:0]  s_axil_wstrb,
    output logic        s_axil_bvalid,
    input  logic        s_axil_bready,
    output logic [1:0]  s_axil_bresp,
    input  logic        s_axil_arvalid,
    output logic        s_axil_arready,
    input  logic [15:0] s_axil_araddr,
    output logic        s_axil_rvalid,
    input  logic        s_axil_rready,
    output logic [31:0] s_axil_rdata,
    output logic [1:0]  s_axil_rresp,

    // ---- Downstream 0: nicodc_core (0x0000..0x1FFF) ----
    output logic        m_core_awvalid,
    input  logic        m_core_awready,
    output logic [15:0] m_core_awaddr,
    output logic        m_core_wvalid,
    input  logic        m_core_wready,
    output logic [31:0] m_core_wdata,
    output logic [3:0]  m_core_wstrb,
    input  logic        m_core_bvalid,
    output logic        m_core_bready,
    input  logic [1:0]  m_core_bresp,
    output logic        m_core_arvalid,
    input  logic        m_core_arready,
    output logic [15:0] m_core_araddr,
    input  logic        m_core_rvalid,
    output logic        m_core_rready,
    input  logic [31:0] m_core_rdata,
    input  logic [1:0]  m_core_rresp,

    // ---- Downstream 1 (Optional): External CRU/SG_DMA/CHIP_SYS (0x2000..0x22FF) ----
    output logic        m_sys_awvalid,
    input  logic        m_sys_awready  = 1'b1,
    output logic [15:0] m_sys_awaddr,
    output logic        m_sys_wvalid,
    input  logic        m_sys_wready   = 1'b1,
    output logic [31:0] m_sys_wdata,
    output logic [3:0]  m_sys_wstrb,
    input  logic        m_sys_bvalid   = 1'b0,
    output logic        m_sys_bready,
    input  logic [1:0]  m_sys_bresp    = 2'b00,
    output logic        m_sys_arvalid,
    input  logic        m_sys_arready  = 1'b1,
    output logic [15:0] m_sys_araddr,
    input  logic        m_sys_rvalid   = 1'b0,
    output logic        m_sys_rready,
    input  logic [31:0] m_sys_rdata    = 32'd0,
    input  logic [1:0]  m_sys_rresp    = 2'b00,

    // ---- Local SoC Control & Telemetry (when EXT_SYS_SLAVE == 0) ----
    input  logic        wdog_err_pulse = 1'b0,
    input  logic        dft_scan_mode  = 1'b0,
    input  logic        mbist_done_in  = 1'b0,
    input  logic        mbist_pass_in  = 1'b0,

    output logic        cfg_wdog_en,
    output logic [4:0]  cfg_wdog_timeout_shift,
    output logic        cfg_urgent_boost,
    output logic [7:0]  cfg_max_burst_len,
    output logic        soc_dc_core_rst,
    output logic        soc_disp_out_rst
);
    localparam logic [1:0]  AXI_OKAY         = 2'b00;
    localparam logic [1:0]  AXI_SLVERR       = 2'b10;
    localparam logic [15:0] SOC_BUS_GUARD_OFF = 16'h221C;

    function automatic logic is_core_addr(input logic [15:0] a);
        return (a < 16'h2000); // 0x0000..0x1FFF
    endfunction

    function automatic logic is_sys_addr(input logic [15:0] a);
        return (a >= 16'h2000) && (a <= 16'h22FF);
    endfunction

    function automatic logic [31:0] apply_wstrb(
        input logic [31:0] cur_val,
        input logic [31:0] new_val,
        input logic [3:0]  strb
    );
        logic [31:0] res;
        res[ 7: 0] = strb[0] ? new_val[ 7: 0] : cur_val[ 7: 0];
        res[15: 8] = strb[1] ? new_val[15: 8] : cur_val[15: 8];
        res[23:16] = strb[2] ? new_val[23:16] : cur_val[23:16];
        res[31:24] = strb[3] ? new_val[31:24] : cur_val[31:24];
        return res;
    endfunction

    // =========================================================================
    // 1. Local SoC-Side CRU / MEM_ROUTE / CHIP_SYS Registers
    // =========================================================================
    logic [31:0] reg_cru_pll_ctrl;
    logic [31:0] reg_cru_rst_ctrl;
    logic [31:0] reg_mem_route_cfg;
    logic [31:0] reg_wdog_ctrl;
    logic [7:0]  reg_max_burst_len;
    logic [15:0] reg_wdog_err_cnt;
    logic        reg_wdog_sticky;

    assign cfg_wdog_en            = reg_wdog_ctrl[0];
    assign cfg_wdog_timeout_shift = reg_wdog_ctrl[20:16];
    assign cfg_urgent_boost       = reg_mem_route_cfg[4];
    assign cfg_max_burst_len      = reg_max_burst_len;
    assign soc_dc_core_rst        = reg_cru_rst_ctrl[0];
    assign soc_disp_out_rst       = reg_cru_rst_ctrl[1];

    // Local write strobe from Write FSM (word-aligned address [15:2])
    logic        loc_wr_en;
    logic [13:0] loc_wr_waddr;
    logic [31:0] loc_wr_data;
    logic [3:0]  loc_wr_strb;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_cru_pll_ctrl  <= nicodc_regs_pkg::NICODC_CRU_PLL_CTRL_RESET;
            reg_cru_rst_ctrl  <= nicodc_regs_pkg::NICODC_CRU_RST_CTRL_RESET;
            reg_mem_route_cfg <= MEM_ROUTE_RESET;
            reg_wdog_ctrl     <= nicodc_regs_pkg::NICODC_CHIP_SYS_WDOG_CTRL_RESET;
            reg_max_burst_len <= DEFAULT_MAX_BURST_LEN;
            reg_wdog_err_cnt  <= 16'd0;
            reg_wdog_sticky   <= 1'b0;
        end else begin
            // Track watchdog timeout pulses
            if (wdog_err_pulse) begin
                reg_wdog_sticky <= 1'b1;
                if (reg_wdog_err_cnt != 16'hFFFF) begin
                    reg_wdog_err_cnt <= reg_wdog_err_cnt + 16'd1;
                end
            end

            if (!EXT_SYS_SLAVE && loc_wr_en) begin
                case ({loc_wr_waddr, 2'b00})
                    nicodc_regs_pkg::NICODC_CRU_PLL_CTRL[15:0]: begin
                        reg_cru_pll_ctrl <= apply_wstrb(reg_cru_pll_ctrl, loc_wr_data, loc_wr_strb)
                                            & 32'h0000_0133;
                    end
                    nicodc_regs_pkg::NICODC_CRU_RST_CTRL[15:0]: begin
                        reg_cru_rst_ctrl <= apply_wstrb(reg_cru_rst_ctrl, loc_wr_data, loc_wr_strb)
                                            & 32'h0000_000F;
                    end
                    nicodc_regs_pkg::NICODC_SG_DMA_MEM_ROUTE_CFG[15:0]: begin
                        reg_mem_route_cfg <= apply_wstrb(reg_mem_route_cfg, loc_wr_data, loc_wr_strb)
                                             & 32'h0000_0013;
                    end
                    nicodc_regs_pkg::NICODC_CHIP_SYS_WDOG_CTRL[15:0]: begin
                        reg_wdog_ctrl <= apply_wstrb(reg_wdog_ctrl, loc_wr_data, loc_wr_strb)
                                         & 32'h001F_0001;
                    end
                    SOC_BUS_GUARD_OFF: begin
                        if (loc_wr_strb[0]) begin
                            reg_max_burst_len <= loc_wr_data[7:0];
                        end
                        if (loc_wr_strb[1] && loc_wr_data[8]) begin
                            reg_wdog_err_cnt <= 16'd0;
                            reg_wdog_sticky  <= 1'b0;
                        end
                    end
                    default: begin
                        // RO or reserved register: ignore write cleanly
                    end
                endcase
            end
        end
    end

    function automatic logic [31:0] read_local_reg(input logic [13:0] waddr);
        case ({waddr, 2'b00})
            nicodc_regs_pkg::NICODC_CRU_PLL_CTRL[15:0]:         return reg_cru_pll_ctrl;
            nicodc_regs_pkg::NICODC_CRU_PLL_STATUS[15:0]:       return 32'h0000_0033; // External SoC clocks locked
            nicodc_regs_pkg::NICODC_CRU_PIX_PLL_CFG0[15:0]:     return nicodc_regs_pkg::NICODC_CRU_PIX_PLL_CFG0_RESET;
            nicodc_regs_pkg::NICODC_CRU_PIX_PLL_CFG1[15:0]:     return nicodc_regs_pkg::NICODC_CRU_PIX_PLL_CFG1_RESET;
            nicodc_regs_pkg::NICODC_CRU_PIX_DIV_CFG[15:0]:      return nicodc_regs_pkg::NICODC_CRU_PIX_DIV_CFG_RESET;
            nicodc_regs_pkg::NICODC_CRU_RST_CTRL[15:0]:         return reg_cru_rst_ctrl;
            nicodc_regs_pkg::NICODC_CRU_RST_STATUS[15:0]:       return {28'd0, reg_wdog_sticky, 2'b00, 1'b1};
            nicodc_regs_pkg::NICODC_SG_DMA_DMA_ID[15:0]:        return 32'h0000_0000; // SG_DMA absent in minimal SoC
            nicodc_regs_pkg::NICODC_SG_DMA_MEM_ROUTE_CFG[15:0]: return reg_mem_route_cfg;
            nicodc_regs_pkg::NICODC_CHIP_SYS_CHIP_ID[15:0]:     return nicodc_regs_pkg::NICODC_CHIP_SYS_CHIP_ID_RESET; // "NI55"
            nicodc_regs_pkg::NICODC_CHIP_SYS_BOOT_STATUS[15:0]: return 32'h0000_0001; // BOOT_DONE=1
            nicodc_regs_pkg::NICODC_CHIP_SYS_WDOG_CTRL[15:0]:   return reg_wdog_ctrl;
            nicodc_regs_pkg::NICODC_CHIP_SYS_DFT_STATUS[15:0]:  return {27'd0, dft_scan_mode, 2'b00, mbist_pass_in, mbist_done_in};
            SOC_BUS_GUARD_OFF:                                  return {reg_wdog_err_cnt, 8'd0, reg_max_burst_len};
            default:                                            return 32'h0000_0000;
        endcase
    endfunction

    // =========================================================================
    // 2. Write Channel Splitter FSM (Supports Staggered AW / W)
    // =========================================================================
    typedef enum logic [1:0] {
        WR_IDLE = 2'd0,
        WR_CORE = 2'd1,
        WR_SYS  = 2'd2,
        WR_RESP = 2'd3
    } wr_state_t;

    wr_state_t   wr_st;
    logic        aw_have;
    logic        w_have;
    logic [15:0] aw_addr_q;
    logic [31:0] w_data_q;
    logic [3:0]  w_strb_q;
    logic        ds_aw_valid;
    logic        ds_w_valid;
    logic [1:0]  wr_bresp_q;

    assign s_axil_awready = (wr_st == WR_IDLE) && !aw_have;
    assign s_axil_wready  = (wr_st == WR_IDLE) && !w_have;
    assign s_axil_bvalid  = (wr_st == WR_RESP);
    assign s_axil_bresp   = wr_bresp_q;

    assign m_core_awvalid = (wr_st == WR_CORE) && ds_aw_valid;
    assign m_core_awaddr  = aw_addr_q;
    assign m_core_wvalid  = (wr_st == WR_CORE) && ds_w_valid;
    assign m_core_wdata   = w_data_q;
    assign m_core_wstrb   = w_strb_q;
    assign m_core_bready  = (wr_st == WR_CORE);

    assign m_sys_awvalid  = EXT_SYS_SLAVE && (wr_st == WR_SYS) && ds_aw_valid;
    assign m_sys_awaddr   = aw_addr_q;
    assign m_sys_wvalid   = EXT_SYS_SLAVE && (wr_st == WR_SYS) && ds_w_valid;
    assign m_sys_wdata    = w_data_q;
    assign m_sys_wstrb    = w_strb_q;
    assign m_sys_bready   = EXT_SYS_SLAVE && (wr_st == WR_SYS);

    wire        aw_now   = aw_have || (s_axil_awvalid && s_axil_awready);
    wire        w_now    = w_have  || (s_axil_wvalid  && s_axil_wready);
    wire [15:0] eff_aw   = aw_have ? aw_addr_q : s_axil_awaddr;
    wire [31:0] eff_wd   = w_have  ? w_data_q  : s_axil_wdata;
    wire [3:0]  eff_ws   = w_have  ? w_strb_q  : s_axil_wstrb;
    wire        wr_launch = (wr_st == WR_IDLE) && aw_now && w_now;

    assign loc_wr_en    = wr_launch && !is_core_addr(eff_aw) && is_sys_addr(eff_aw);
    assign loc_wr_waddr = eff_aw[15:2];
    assign loc_wr_data  = eff_wd;
    assign loc_wr_strb  = eff_ws;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_st       <= WR_IDLE;
            aw_have     <= 1'b0;
            w_have      <= 1'b0;
            aw_addr_q   <= 16'd0;
            w_data_q    <= 32'd0;
            w_strb_q    <= 4'd0;
            ds_aw_valid <= 1'b0;
            ds_w_valid  <= 1'b0;
            wr_bresp_q  <= AXI_OKAY;
        end else begin
            case (wr_st)
                WR_IDLE: begin
                    if (s_axil_awvalid && s_axil_awready) begin
                        aw_addr_q <= s_axil_awaddr;
                        aw_have   <= 1'b1;
                    end
                    if (s_axil_wvalid && s_axil_wready) begin
                        w_data_q <= s_axil_wdata;
                        w_strb_q <= s_axil_wstrb;
                        w_have   <= 1'b1;
                    end

                    if (wr_launch) begin
                        aw_have <= 1'b0;
                        w_have  <= 1'b0;
                        if (is_core_addr(eff_aw)) begin
                            ds_aw_valid <= 1'b1;
                            ds_w_valid  <= 1'b1;
                            wr_st       <= WR_CORE;
                        end else if (EXT_SYS_SLAVE && is_sys_addr(eff_aw)) begin
                            ds_aw_valid <= 1'b1;
                            ds_w_valid  <= 1'b1;
                            wr_st       <= WR_SYS;
                        end else if (is_sys_addr(eff_aw)) begin
                            wr_bresp_q  <= AXI_OKAY;
                            wr_st       <= WR_RESP;
                        end else begin
                            wr_bresp_q  <= UNMAPPED_SLVERR ? AXI_SLVERR : AXI_OKAY;
                            wr_st       <= WR_RESP;
                        end
                    end
                end

                WR_CORE: begin
                    if (ds_aw_valid && m_core_awready) begin
                        ds_aw_valid <= 1'b0;
                    end
                    if (ds_w_valid && m_core_wready) begin
                        ds_w_valid <= 1'b0;
                    end
                    if (m_core_bvalid) begin
                        ds_aw_valid <= 1'b0;
                        ds_w_valid  <= 1'b0;
                        wr_bresp_q  <= m_core_bresp;
                        wr_st       <= WR_RESP;
                    end
                end

                WR_SYS: begin
                    if (ds_aw_valid && m_sys_awready) begin
                        ds_aw_valid <= 1'b0;
                    end
                    if (ds_w_valid && m_sys_wready) begin
                        ds_w_valid <= 1'b0;
                    end
                    if (m_sys_bvalid) begin
                        ds_aw_valid <= 1'b0;
                        ds_w_valid  <= 1'b0;
                        wr_bresp_q  <= m_sys_bresp;
                        wr_st       <= WR_RESP;
                    end
                end

                WR_RESP: begin
                    if (s_axil_bready) begin
                        wr_st <= WR_IDLE;
                    end
                end

                default: begin
                    wr_st <= WR_IDLE;
                end
            endcase
        end
    end

    // =========================================================================
    // 3. Read Channel Splitter FSM
    // =========================================================================
    typedef enum logic [1:0] {
        RD_IDLE = 2'd0,
        RD_CORE = 2'd1,
        RD_SYS  = 2'd2,
        RD_RESP = 2'd3
    } rd_state_t;

    rd_state_t   rd_st;
    logic [15:0] ar_addr_q;
    logic        ds_ar_valid;
    logic [31:0] rd_data_q;
    logic [1:0]  rd_rresp_q;

    assign s_axil_arready = (rd_st == RD_IDLE);
    assign s_axil_rvalid  = (rd_st == RD_RESP);
    assign s_axil_rdata   = rd_data_q;
    assign s_axil_rresp   = rd_rresp_q;

    assign m_core_arvalid = (rd_st == RD_CORE) && ds_ar_valid;
    assign m_core_araddr  = ar_addr_q;
    assign m_core_rready  = (rd_st == RD_CORE);

    assign m_sys_arvalid  = EXT_SYS_SLAVE && (rd_st == RD_SYS) && ds_ar_valid;
    assign m_sys_araddr   = ar_addr_q;
    assign m_sys_rready   = EXT_SYS_SLAVE && (rd_st == RD_SYS);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_st       <= RD_IDLE;
            ar_addr_q   <= 16'd0;
            ds_ar_valid <= 1'b0;
            rd_data_q   <= 32'd0;
            rd_rresp_q  <= AXI_OKAY;
        end else begin
            case (rd_st)
                RD_IDLE: begin
                    if (s_axil_arvalid) begin
                        ar_addr_q <= s_axil_araddr;
                        if (is_core_addr(s_axil_araddr)) begin
                            ds_ar_valid <= 1'b1;
                            rd_st       <= RD_CORE;
                        end else if (EXT_SYS_SLAVE && is_sys_addr(s_axil_araddr)) begin
                            ds_ar_valid <= 1'b1;
                            rd_st       <= RD_SYS;
                        end else if (is_sys_addr(s_axil_araddr)) begin
                            rd_data_q   <= read_local_reg(s_axil_araddr[15:2]);
                            rd_rresp_q  <= AXI_OKAY;
                            rd_st       <= RD_RESP;
                        end else begin
                            rd_data_q   <= 32'd0;
                            rd_rresp_q  <= UNMAPPED_SLVERR ? AXI_SLVERR : AXI_OKAY;
                            rd_st       <= RD_RESP;
                        end
                    end
                end

                RD_CORE: begin
                    if (ds_ar_valid && m_core_arready) begin
                        ds_ar_valid <= 1'b0;
                    end
                    if (m_core_rvalid) begin
                        ds_ar_valid <= 1'b0;
                        rd_data_q   <= m_core_rdata;
                        rd_rresp_q  <= m_core_rresp;
                        rd_st       <= RD_RESP;
                    end
                end

                RD_SYS: begin
                    if (ds_ar_valid && m_sys_arready) begin
                        ds_ar_valid <= 1'b0;
                    end
                    if (m_sys_rvalid) begin
                        ds_ar_valid <= 1'b0;
                        rd_data_q   <= m_sys_rdata;
                        rd_rresp_q  <= m_sys_rresp;
                        rd_st       <= RD_RESP;
                    end
                end

                RD_RESP: begin
                    if (s_axil_rready) begin
                        rd_st <= RD_IDLE;
                    end
                end

                default: begin
                    rd_st <= RD_IDLE;
                end
            endcase
        end
    end

    // Absorb unused signals cleanly when EXT_SYS_SLAVE == 0
    logic unused_ext_sys;
    assign unused_ext_sys = &{
        1'b0,
        m_sys_awready, m_sys_wready, m_sys_bvalid, m_sys_bresp,
        m_sys_arready, m_sys_rvalid, m_sys_rdata, m_sys_rresp
    };

endmodule
