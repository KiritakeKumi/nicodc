// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_cru.sv
// ICS55 55nm ASIC Clock & Reset Unit (CRU).
// Implements the CRU register block (0x2000..0x20FF from nicodc_regs_pkg) over 32-bit AXI4-Lite:
//   - Core ECOS PLL + Pixel ECOS PLL control & lock/mux status
//   - Programmable glitch-free integer post-divider (POST_DIV 1..255 + DDR_HALF_EN extra /2)
//   - Glitch-free nicodc_prim_clk_mux for both Core and Pixel clocks with external escape/bypass
//     clocks (CORE_BYPASS, PIX_BYPASS, and ext_clk_bypass_pin hardware strap)
//   - Hierarchical reset synchronizers (nicodc_prim_rst_sync) producing rst_sys_n, rst_core_n,
//     rst_disp_n, rst_dma_n, rst_vram_n from por_n, ext_rst_n, flr_rst_pulse, wdog_rst_pulse,
//     and RST_CTRL software resets — all bypassed cleanly when dft_scan_mode == 1'b1.

module nicodc_cru #(
    parameter int unsigned PLL_LOCK_CYCLES = 16,
    parameter bit          SIM_USE_EXT_VCO = 1'b0
) (
    // ---- External Clocks & Reset / Strap / DFT Inputs ----
    input  logic        refclk,              // External reference/escape clock (5-40 MHz)
    input  logic        ext_pixclk,          // External pixel escape clock (may be tied to refclk)
    input  logic        por_n,               // Active-low analog Power-On Reset
    input  logic        ext_rst_n,           // Active-low external chip reset (PERST#/RST_N)
    input  logic        flr_rst_pulse   = 1'b0, // Single-cycle Host FLR reset trigger (s_axil_aclk)
    input  logic        wdog_rst_pulse  = 1'b0, // Single-cycle Bus Watchdog reset trigger (s_axil_aclk)
    input  logic        ext_clk_bypass_pin = 1'b0, // Hardware escape strap: 1 = force bypass PLLs
    input  logic        dft_scan_mode   = 1'b0, // DFT scan mode: bypasses PLLs & internal resets

    // Optional simulation VCO clocks (active only when SIM_USE_EXT_VCO == 1)
    input  logic        sim_core_vco_clk = 1'b0,
    input  logic        sim_pix_vco_clk  = 1'b0,

    // ---- Generated Clocks & Hierarchical Resets ----
    output logic        clk_core,            // Core/System clock (glitch-free mux: refclk / Core PLL)
    output logic        clk_pix,             // Pixel clock (glitch-free mux: ext_pixclk / Pixel PLL div)
    output logic        clk_gpu,             // Optional external GPU clock (clk_core or /2, ICG gated)
    output logic        rst_sys_n,           // System/CSR reset (POR + ext_rst_n)
    output logic        rst_core_n,          // nicodc_core reset
    output logic        rst_disp_n,          // disp_bridge & DPI output reset (clk_pix domain)
    output logic        rst_dma_n,           // SG_DMA reset
    output logic        rst_vram_n,          // Local VRAM controller reset
    output logic        rst_gpu_n,           // Independent external GPU (nicogpu) reset

    // ---- Status / Telemetry Outputs ----
    output logic        core_pll_locked,
    output logic        pix_pll_locked,
    output logic        core_on_pll,
    output logic        pix_on_pll,

    // ---- 32-bit AXI4-Lite CSR Slave (0x2000..0x20FF) ----
    input  logic        s_axil_aclk,
    input  logic        s_axil_aresetn,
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
    output logic [1:0]  s_axil_rresp
);

    import nicodc_regs_pkg::*;

    // =========================================================================
    // 1. CRU Configuration Registers (s_axil_aclk domain)
    // =========================================================================
    logic        reg_core_pll_en;
    logic        reg_pix_pll_en;
    logic        reg_core_bypass;
    logic        reg_pix_bypass;
    logic        reg_pix_pll_rst;

    logic [5:0]  reg_pix_refdiv;
    logic [11:0] reg_pix_fbdiv;
    logic [23:0] reg_pix_frac;
    logic        reg_pix_frac_en;

    logic [7:0]  reg_pix_post_div;
    logic        reg_pix_ddr_half_en;
    logic        div_cfg_dirty;

    logic        reg_dc_core_rst;
    logic        reg_disp_out_rst;
    logic        reg_sg_dma_rst;
    logic        reg_vram_ctrl_rst;
    logic        reg_gpu_rst;
    logic        reg_gpu_clk_en;
    logic        reg_gpu_clk_div2;

    // Reset cause status registers (cleared ONLY by por_n so ext/FLR/WDOG causes survive)
    logic        cause_por_q;
    logic        cause_ext_q;
    logic        cause_flr_q;
    logic        cause_wdog_q;

    // Synchronized status readback into s_axil_aclk domain
    logic        core_lock_raw;
    logic        pix_lock_raw;
    logic        core_on_pll_raw;
    logic        pix_on_pll_raw;

    logic        core_lock_csr;
    logic        pix_lock_csr;
    logic        core_on_pll_csr;
    logic        pix_on_pll_csr;

    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_core_lock_csr (
        .clk(s_axil_aclk), .rst_n(s_axil_aresetn), .d(core_lock_raw), .q(core_lock_csr)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_pix_lock_csr (
        .clk(s_axil_aclk), .rst_n(s_axil_aresetn), .d(pix_lock_raw), .q(pix_lock_csr)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_core_mux_csr (
        .clk(s_axil_aclk), .rst_n(s_axil_aresetn), .d(core_on_pll_raw), .q(core_on_pll_csr)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_pix_mux_csr (
        .clk(s_axil_aclk), .rst_n(s_axil_aresetn), .d(pix_on_pll_raw), .q(pix_on_pll_csr)
    );

    assign core_pll_locked = core_lock_csr;
    assign pix_pll_locked  = pix_lock_csr;
    assign core_on_pll     = core_on_pll_csr;
    assign pix_on_pll      = pix_on_pll_csr;

    // =========================================================================
    // 2. Reset Cause Latching & Hardware Pulse Stretcher (refclk / por_n domain)
    // =========================================================================
    // Track ext_rst_n assertion on refclk (survives ext_rst_n, clears only on por_n)
    logic ext_rst_n_ref_sync;
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b1)) u_sync_ext_rst_cause (
        .clk   (refclk),
        .rst_n (por_n),
        .d     (ext_rst_n),
        .q     (ext_rst_n_ref_sync)
    );

    // Sync FLR and WDOG reset pulses into refclk domain via toggle-sync / MCP or level stretch
    logic flr_req_tog_axil;
    logic wdog_req_tog_axil;
    always_ff @(posedge s_axil_aclk or negedge s_axil_aresetn) begin
        if (!s_axil_aresetn) begin
            flr_req_tog_axil  <= 1'b0;
            wdog_req_tog_axil <= 1'b0;
        end else begin
            if (flr_rst_pulse)  flr_req_tog_axil  <= ~flr_req_tog_axil;
            if (wdog_rst_pulse) wdog_req_tog_axil <= ~wdog_req_tog_axil;
        end
    end

    logic flr_tog_ref, flr_tog_ref_d;
    logic wdog_tog_ref, wdog_tog_ref_d;

    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_flr_ref (
        .clk(refclk), .rst_n(por_n), .d(flr_req_tog_axil), .q(flr_tog_ref)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_wdog_ref (
        .clk(refclk), .rst_n(por_n), .d(wdog_req_tog_axil), .q(wdog_tog_ref)
    );

    logic [3:0] subsys_rst_stretch;
    logic       subsys_hw_rst_n;

    wire flr_edge_ref  = (flr_tog_ref  != flr_tog_ref_d);
    wire wdog_edge_ref = (wdog_tog_ref != wdog_tog_ref_d);

    always_ff @(posedge refclk or negedge por_n) begin
        if (!por_n) begin
            cause_por_q        <= 1'b1;
            cause_ext_q        <= 1'b0;
            cause_flr_q        <= 1'b0;
            cause_wdog_q       <= 1'b0;
            flr_tog_ref_d      <= 1'b0;
            wdog_tog_ref_d     <= 1'b0;
            subsys_rst_stretch <= 4'd0;
            subsys_hw_rst_n    <= 1'b1;
        end else begin
            flr_tog_ref_d  <= flr_tog_ref;
            wdog_tog_ref_d <= wdog_tog_ref;

            if (!ext_rst_n_ref_sync) begin
                cause_ext_q <= 1'b1;
            end
            if (flr_edge_ref) begin
                cause_flr_q <= 1'b1;
            end
            if (wdog_edge_ref) begin
                cause_wdog_q <= 1'b1;
            end

            if (flr_edge_ref || wdog_edge_ref) begin
                subsys_rst_stretch <= 4'd8;
                subsys_hw_rst_n    <= 1'b0;
            end else if (subsys_rst_stretch != 4'd0) begin
                subsys_rst_stretch <= subsys_rst_stretch - 4'd1;
                subsys_hw_rst_n    <= (subsys_rst_stretch == 4'd1);
            end else begin
                subsys_hw_rst_n    <= 1'b1;
            end
        end
    end

    logic [3:0] rst_status_csr;
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b1)) u_sync_cause_por (
        .clk(s_axil_aclk), .rst_n(por_n), .d(cause_por_q), .q(rst_status_csr[0])
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_cause_ext (
        .clk(s_axil_aclk), .rst_n(por_n), .d(cause_ext_q), .q(rst_status_csr[1])
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_cause_flr (
        .clk(s_axil_aclk), .rst_n(por_n), .d(cause_flr_q), .q(rst_status_csr[2])
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_cause_wdog (
        .clk(s_axil_aclk), .rst_n(por_n), .d(cause_wdog_q), .q(rst_status_csr[3])
    );

    // =========================================================================
    // 3. AXI4-Lite CSR Slave Logic (0x2000..0x20FF)
    // =========================================================================
    logic        aw_latched;
    logic [7:0]  aw_addr_q;
    logic        w_latched;
    logic [31:0] w_data_q;
    logic [3:0]  w_strb_q;

    wire unused_addr_hi = &{1'b0, s_axil_awaddr[15:8], s_axil_araddr[15:8]};

    assign s_axil_awready = (!aw_latched) && (!s_axil_bvalid);
    assign s_axil_wready  = (!w_latched)  && (!s_axil_bvalid);
    assign s_axil_bresp   = 2'b00; // OKAY

    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00; // OKAY

    function automatic logic [31:0] apply_wstrb(
        input logic [31:0] old_val,
        input logic [31:0] new_val,
        input logic [3:0]  strb
    );
        logic [31:0] res;
        res = old_val;
        if (strb[0]) res[7:0]   = new_val[7:0];
        if (strb[1]) res[15:8]  = new_val[15:8];
        if (strb[2]) res[23:16] = new_val[23:16];
        if (strb[3]) res[31:24] = new_val[31:24];
        return res;
    endfunction

    logic div_mcp_src_ready;

    always_ff @(posedge s_axil_aclk or negedge s_axil_aresetn) begin
        if (!s_axil_aresetn) begin
            aw_latched          <= 1'b0;
            aw_addr_q           <= 8'd0;
            w_latched           <= 1'b0;
            w_data_q            <= 32'd0;
            w_strb_q            <= 4'd0;
            s_axil_bvalid       <= 1'b0;

            s_axil_rvalid       <= 1'b0;
            s_axil_rdata        <= 32'd0;

            reg_core_pll_en     <= NICODC_CRU_PLL_CTRL_RESET[NICODC_CRU_PLL_CTRL_CORE_PLL_EN_SHIFT];
            reg_pix_pll_en      <= NICODC_CRU_PLL_CTRL_RESET[NICODC_CRU_PLL_CTRL_PIX_PLL_EN_SHIFT];
            reg_core_bypass     <= NICODC_CRU_PLL_CTRL_RESET[NICODC_CRU_PLL_CTRL_CORE_BYPASS_SHIFT];
            reg_pix_bypass      <= NICODC_CRU_PLL_CTRL_RESET[NICODC_CRU_PLL_CTRL_PIX_BYPASS_SHIFT];
            reg_pix_pll_rst     <= NICODC_CRU_PLL_CTRL_RESET[NICODC_CRU_PLL_CTRL_PIX_PLL_RST_SHIFT];

            reg_pix_refdiv      <= NICODC_CRU_PIX_PLL_CFG0_RESET[5:0];
            reg_pix_fbdiv       <= NICODC_CRU_PIX_PLL_CFG0_RESET[27:16];
            reg_pix_frac        <= NICODC_CRU_PIX_PLL_CFG1_RESET[23:0];
            reg_pix_frac_en     <= NICODC_CRU_PIX_PLL_CFG1_RESET[31];

            reg_pix_post_div    <= NICODC_CRU_PIX_DIV_CFG_RESET[7:0];
            reg_pix_ddr_half_en <= NICODC_CRU_PIX_DIV_CFG_RESET[8];
            div_cfg_dirty       <= 1'b0;

            reg_dc_core_rst     <= 1'b0;
            reg_disp_out_rst    <= 1'b0;
            reg_sg_dma_rst      <= 1'b0;
            reg_vram_ctrl_rst   <= 1'b0;
            reg_gpu_rst         <= 1'b0;
            reg_gpu_clk_en      <= NICODC_CRU_GPU_CLK_CTRL_RESET[NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_EN_SHIFT];
            reg_gpu_clk_div2    <= NICODC_CRU_GPU_CLK_CTRL_RESET[NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_DIV2_SHIFT];
        end else begin
            // Clear div_cfg_dirty once MCP accepts the transfer
            if (div_cfg_dirty && div_mcp_src_ready) begin
                div_cfg_dirty <= 1'b0;
            end

            // Write response handshake
            if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
            end

            // Latch AW and W channels (supports simultaneous or staggered arrival)
            if (s_axil_awvalid && s_axil_awready) begin
                aw_latched <= 1'b1;
                aw_addr_q  <= s_axil_awaddr[7:0];
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_latched <= 1'b1;
                w_data_q  <= s_axil_wdata;
                w_strb_q  <= s_axil_wstrb;
            end

            // Execute write when both AW and W are available
            if ((aw_latched || (s_axil_awvalid && s_axil_awready)) &&
                (w_latched  || (s_axil_wvalid  && s_axil_wready))  &&
                (!s_axil_bvalid)) begin
                automatic logic [7:0]  wr_addr = aw_latched ? aw_addr_q : s_axil_awaddr[7:0];
                automatic logic [31:0] wr_data = w_latched  ? w_data_q  : s_axil_wdata;
                automatic logic [3:0]  wr_strb = w_latched  ? w_strb_q  : s_axil_wstrb;
                automatic logic [31:0] cur_reg;
                automatic logic [31:0] nxt_reg;

                aw_latched    <= 1'b0;
                w_latched     <= 1'b0;
                s_axil_bvalid <= 1'b1;

                case (wr_addr)
                    NICODC_CRU_PLL_CTRL[7:0]: begin
                        cur_reg = {23'd0, reg_pix_pll_rst, 2'd0, reg_pix_bypass, reg_core_bypass,
                                   2'd0, reg_pix_pll_en, reg_core_pll_en};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_core_pll_en <= nxt_reg[NICODC_CRU_PLL_CTRL_CORE_PLL_EN_SHIFT];
                        reg_pix_pll_en  <= nxt_reg[NICODC_CRU_PLL_CTRL_PIX_PLL_EN_SHIFT];
                        reg_core_bypass <= nxt_reg[NICODC_CRU_PLL_CTRL_CORE_BYPASS_SHIFT];
                        reg_pix_bypass  <= nxt_reg[NICODC_CRU_PLL_CTRL_PIX_BYPASS_SHIFT];
                        reg_pix_pll_rst <= nxt_reg[NICODC_CRU_PLL_CTRL_PIX_PLL_RST_SHIFT];
                    end

                    NICODC_CRU_PIX_PLL_CFG0[7:0]: begin
                        cur_reg = {4'd0, reg_pix_fbdiv, 10'd0, reg_pix_refdiv};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_pix_refdiv <= (nxt_reg[5:0] == 6'd0) ? 6'd1 : nxt_reg[5:0];
                        reg_pix_fbdiv  <= nxt_reg[27:16];
                    end

                    NICODC_CRU_PIX_PLL_CFG1[7:0]: begin
                        cur_reg = {reg_pix_frac_en, 7'd0, reg_pix_frac};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_pix_frac    <= nxt_reg[23:0];
                        reg_pix_frac_en <= nxt_reg[31];
                    end

                    NICODC_CRU_PIX_DIV_CFG[7:0]: begin
                        cur_reg = {23'd0, reg_pix_ddr_half_en, reg_pix_post_div};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_pix_post_div    <= (nxt_reg[7:0] == 8'd0) ? 8'd1 : nxt_reg[7:0];
                        reg_pix_ddr_half_en <= nxt_reg[8];
                        div_cfg_dirty       <= 1'b1;
                    end

                    NICODC_CRU_RST_CTRL[7:0]: begin
                        cur_reg = {27'd0, reg_gpu_rst, reg_vram_ctrl_rst, reg_sg_dma_rst,
                                   reg_disp_out_rst, reg_dc_core_rst};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_dc_core_rst   <= nxt_reg[NICODC_CRU_RST_CTRL_DC_CORE_RST_SHIFT];
                        reg_disp_out_rst  <= nxt_reg[NICODC_CRU_RST_CTRL_DISP_OUT_RST_SHIFT];
                        reg_sg_dma_rst    <= nxt_reg[NICODC_CRU_RST_CTRL_SG_DMA_RST_SHIFT];
                        reg_vram_ctrl_rst <= nxt_reg[NICODC_CRU_RST_CTRL_VRAM_CTRL_RST_SHIFT];
                        reg_gpu_rst       <= nxt_reg[NICODC_CRU_RST_CTRL_GPU_RST_SHIFT];
                    end

                    NICODC_CRU_GPU_CLK_CTRL[7:0]: begin
                        cur_reg = {30'd0, reg_gpu_clk_div2, reg_gpu_clk_en};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_gpu_clk_en   <= nxt_reg[NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_EN_SHIFT];
                        reg_gpu_clk_div2 <= nxt_reg[NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_DIV2_SHIFT];
                    end

                    default: begin
                        // Read-only or unmapped registers ignore writes cleanly
                    end
                endcase
            end

            // Read channel
            if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                case (s_axil_araddr[7:0])
                    NICODC_CRU_PLL_CTRL[7:0]: begin
                        s_axil_rdata <= {23'd0, reg_pix_pll_rst, 2'd0, reg_pix_bypass,
                                         reg_core_bypass, 2'd0, reg_pix_pll_en, reg_core_pll_en};
                    end
                    NICODC_CRU_PLL_STATUS[7:0]: begin
                        s_axil_rdata <= {26'd0, pix_on_pll_csr, core_on_pll_csr,
                                         2'd0, pix_lock_csr, core_lock_csr};
                    end
                    NICODC_CRU_PIX_PLL_CFG0[7:0]: begin
                        s_axil_rdata <= {4'd0, reg_pix_fbdiv, 10'd0, reg_pix_refdiv};
                    end
                    NICODC_CRU_PIX_PLL_CFG1[7:0]: begin
                        s_axil_rdata <= {reg_pix_frac_en, 7'd0, reg_pix_frac};
                    end
                    NICODC_CRU_PIX_DIV_CFG[7:0]: begin
                        s_axil_rdata <= {23'd0, reg_pix_ddr_half_en, reg_pix_post_div};
                    end
                    NICODC_CRU_RST_CTRL[7:0]: begin
                        s_axil_rdata <= {27'd0, reg_gpu_rst, reg_vram_ctrl_rst, reg_sg_dma_rst,
                                         reg_disp_out_rst, reg_dc_core_rst};
                    end
                    NICODC_CRU_RST_STATUS[7:0]: begin
                        s_axil_rdata <= {28'd0, rst_status_csr};
                    end
                    NICODC_CRU_GPU_CLK_CTRL[7:0]: begin
                        s_axil_rdata <= {30'd0, reg_gpu_clk_div2, reg_gpu_clk_en};
                    end
                    default: begin
                        s_axil_rdata <= 32'd0;
                    end
                endcase
            end
        end
    end

    // =========================================================================
    // 4. Core & Pixel ICS55 ECOS PLL Instances
    // =========================================================================
    logic core_pll_en_ref;
    logic pix_pll_en_ref;
    logic pix_pll_rst_ref;

    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b1)) u_sync_core_en_ref (
        .clk(refclk), .rst_n(por_n), .d(reg_core_pll_en), .q(core_pll_en_ref)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b1)) u_sync_pix_en_ref (
        .clk(refclk), .rst_n(por_n), .d(reg_pix_pll_en), .q(pix_pll_en_ref)
    );
    nicodc_prim_sync #(.STAGES(2), .WIDTH(1), .RST_VAL(1'b0)) u_sync_pix_rst_ref (
        .clk(refclk), .rst_n(por_n), .d(reg_pix_pll_rst), .q(pix_pll_rst_ref)
    );

    logic core_pll_clk;
    logic pix_pll_clk;

    nicodc_ics55_pll_wrap #(
        .LOCK_CYCLES     (PLL_LOCK_CYCLES),
        .USE_SIM_VCO_CLK (SIM_USE_EXT_VCO)
    ) u_core_pll (
        .refclk      (refclk),
        .por_n       (por_n),
        .pll_en      (core_pll_en_ref),
        .pll_rst     (1'b0),
        .bypass      (1'b0),
        .refdiv      (6'd1),
        .fbdiv       (12'd24),
        .frac        (24'd0),
        .frac_en     (1'b0),
        .postdiv1    (3'd4),
        .postdiv2    (3'd1),
        .test_mode   (dft_scan_mode),
        .sim_vco_clk (sim_core_vco_clk),
        .clk_out     (core_pll_clk),
        .pll_lock    (core_lock_raw)
    );

    nicodc_ics55_pll_wrap #(
        .LOCK_CYCLES     (PLL_LOCK_CYCLES),
        .USE_SIM_VCO_CLK (SIM_USE_EXT_VCO)
    ) u_pix_pll (
        .refclk      (refclk),
        .por_n       (por_n),
        .pll_en      (pix_pll_en_ref),
        .pll_rst     (pix_pll_rst_ref),
        .bypass      (1'b0),
        .refdiv      (reg_pix_refdiv),
        .fbdiv       (reg_pix_fbdiv),
        .frac        (reg_pix_frac),
        .frac_en     (reg_pix_frac_en),
        .postdiv1    (3'd1),
        .postdiv2    (3'd1),
        .test_mode   (dft_scan_mode),
        .sim_vco_clk (sim_pix_vco_clk),
        .clk_out     (pix_pll_clk),
        .pll_lock    (pix_lock_raw)
    );

    // =========================================================================
    // 5. Programmable Glitch-Free Integer Pixel Post-Divider (POST_DIV + DDR_HALF_EN)
    // =========================================================================
    wire  pix_pll_rst_n_arst = dft_scan_mode ? por_n : (por_n & pix_lock_raw);
    logic pix_pll_rst_n;

    nicodc_prim_rst_sync #(.STAGES(2)) u_rst_sync_pix_pll (
        .clk       (pix_pll_clk),
        .arst_n    (pix_pll_rst_n_arst),
        .test_mode (dft_scan_mode),
        .rst_n_out (pix_pll_rst_n)
    );

    // Safe multi-bit CDC of {ddr_half_en, post_div[7:0]} from s_axil_aclk -> pix_pll_clk
    logic       div_mcp_dst_valid;
    logic [8:0] div_mcp_dst_data;

    nicodc_prim_mcp #(
        .WIDTH   (9),
        .RST_VAL ({NICODC_CRU_PIX_DIV_CFG_RESET[8], NICODC_CRU_PIX_DIV_CFG_RESET[7:0]})
    ) u_mcp_pix_div (
        .src_clk   (s_axil_aclk),
        .src_rst_n (s_axil_aresetn),
        .src_send  (div_cfg_dirty),
        .src_data  ({reg_pix_ddr_half_en, reg_pix_post_div}),
        .src_ready (div_mcp_src_ready),
        .dst_clk   (pix_pll_clk),
        .dst_rst_n (pix_pll_rst_n),
        .dst_valid (div_mcp_dst_valid),
        .dst_data  (div_mcp_dst_data)
    );

    // Compute total integer divide ratio N = (post_div == 0 ? 1 : post_div) * (ddr_half_en ? 2 : 1)
    logic [8:0] shadow_div_n;   // 1..510
    logic [8:0] active_div_n;   // >= 2 for the divided clock generator
    logic [8:0] div_cnt;
    logic       div_clk_q;
    logic       use_div_clk_q;  // 1 when total divide ratio >= 2, 0 for divide-by-1 bypass

    function automatic logic [8:0] calc_total_div(input logic [8:0] cfg);
        logic [7:0] pd;
        logic [8:0] base_div;
        pd       = (cfg[7:0] == 8'd0) ? 8'd1 : cfg[7:0];
        base_div = {1'b0, pd};
        return cfg[8] ? (base_div << 1) : base_div;
    endfunction

    localparam logic [8:0] RESET_TOTAL_DIV =
        NICODC_CRU_PIX_DIV_CFG_RESET[8]
            ? ({1'b0, NICODC_CRU_PIX_DIV_CFG_RESET[7:0]} << 1)
            : ({1'b0, NICODC_CRU_PIX_DIV_CFG_RESET[7:0]});

    always_ff @(posedge pix_pll_clk or negedge pix_pll_rst_n) begin
        if (!pix_pll_rst_n) begin
            shadow_div_n  <= RESET_TOTAL_DIV;
            active_div_n  <= (RESET_TOTAL_DIV >= 9'd2) ? RESET_TOTAL_DIV : 9'd2;
            use_div_clk_q <= (RESET_TOTAL_DIV >= 9'd2);
            div_cnt       <= 9'd0;
            div_clk_q     <= 1'b0;
        end else begin
            // Update shadow divider synchronously whenever new config arrives via MCP
            if (div_mcp_dst_valid) begin
                automatic logic [8:0] nxt_n = calc_total_div(div_mcp_dst_data);
                shadow_div_n  <= nxt_n;
                use_div_clk_q <= (nxt_n >= 9'd2);
            end

            // Reload active_div_n strictly at period boundary so div_clk_q never glitches
            if (div_cnt >= (active_div_n - 9'd1)) begin
                automatic logic [8:0] reload_n = (shadow_div_n >= 9'd2) ? shadow_div_n : 9'd2;
                div_cnt      <= 9'd0;
                active_div_n <= reload_n;
                div_clk_q    <= 1'b1;
            end else begin
                div_cnt      <= div_cnt + 9'd1;
                div_clk_q    <= ((div_cnt + 9'd1) < (active_div_n >> 1));
            end
        end
    end

    // Glitch-free selection between divide-by-1 (pix_pll_clk) and divided clock (div_clk_q)
    logic pix_pll_post_clk;
    logic pix_div_mux_active_unused;

    nicodc_prim_clk_mux u_pix_div_mux (
        .clk0       (pix_pll_clk),
        .clk1       (div_clk_q),
        .rst0_n     (pix_pll_rst_n),
        .rst1_n     (pix_pll_rst_n),
        .sel        (use_div_clk_q),
        .test_mode  (dft_scan_mode),
        .clk_out    (pix_pll_post_clk),
        .active_sel (pix_div_mux_active_unused)
    );

    // =========================================================================
    // 6. Glitch-Free Escape / Bypass Clock Muxes (Core & Pixel)
    // =========================================================================
    // Hardware escape pin ext_clk_bypass_pin=1 ALWAYS forces escape clocks even if
    // software misconfigured PLL registers — chip can never be bricked!
    wire core_pll_sel = core_lock_raw & (~reg_core_bypass) & (~ext_clk_bypass_pin) & (~dft_scan_mode);
    wire pix_pll_sel  = pix_lock_raw  & (~reg_pix_bypass)  & (~ext_clk_bypass_pin) & (~dft_scan_mode);

    // Holding clk1 mux side in reset when PLL is unlocked guarantees zero deadlock
    // if a PLL loses lock or is stopped while selected, while planned bypass switches
    // execute a full synchronous break-before-make handshake.
    wire core_mux_rst1_n = dft_scan_mode ? por_n : (por_n & core_lock_raw);
    wire pix_mux_rst1_n  = dft_scan_mode ? por_n : (por_n & pix_lock_raw);

    nicodc_prim_clk_mux u_core_clk_mux (
        .clk0       (refclk),
        .clk1       (core_pll_clk),
        .rst0_n     (por_n),
        .rst1_n     (core_mux_rst1_n),
        .sel        (core_pll_sel),
        .test_mode  (dft_scan_mode),
        .clk_out    (clk_core),
        .active_sel (core_on_pll_raw)
    );

    nicodc_prim_clk_mux u_pix_clk_mux (
        .clk0       (ext_pixclk),
        .clk1       (pix_pll_post_clk),
        .rst0_n     (por_n),
        .rst1_n     (pix_mux_rst1_n),
        .sel        (pix_pll_sel),
        .test_mode  (dft_scan_mode),
        .clk_out    (clk_pix),
        .active_sel (pix_on_pll_raw)
    );

    // =========================================================================
    // 7. Hierarchical Reset Tree & Optional External GPU Clock/Reset
    // =========================================================================
    wire chip_arst_n = por_n & ext_rst_n;

    wire core_arst_n = dft_scan_mode ? chip_arst_n : (chip_arst_n & subsys_hw_rst_n & (~reg_dc_core_rst));
    wire disp_arst_n = dft_scan_mode ? chip_arst_n : (chip_arst_n & subsys_hw_rst_n & (~reg_disp_out_rst));
    wire dma_arst_n  = dft_scan_mode ? chip_arst_n : (chip_arst_n & subsys_hw_rst_n & (~reg_sg_dma_rst));
    wire vram_arst_n = dft_scan_mode ? chip_arst_n : (chip_arst_n & subsys_hw_rst_n & (~reg_vram_ctrl_rst));
    wire gpu_arst_n  = dft_scan_mode ? chip_arst_n : (chip_arst_n & subsys_hw_rst_n & (~reg_gpu_rst));

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_sys (
        .clk       (clk_core),
        .arst_n    (chip_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_sys_n)
    );

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_core (
        .clk       (clk_core),
        .arst_n    (core_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_core_n)
    );

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_disp (
        .clk       (clk_pix),
        .arst_n    (disp_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_disp_n)
    );

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_dma (
        .clk       (clk_core),
        .arst_n    (dma_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_dma_n)
    );

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_vram (
        .clk       (clk_core),
        .arst_n    (vram_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_vram_n)
    );

    // Optional external GPU (nicogpu) /2 divider + glitch-free mux + ICG + independent reset
    logic clk_core_div2_q;
    always_ff @(posedge clk_core or negedge rst_sys_n) begin
        if (!rst_sys_n) clk_core_div2_q <= 1'b0;
        else            clk_core_div2_q <= ~clk_core_div2_q;
    end

    logic clk_gpu_ungated;
    logic gpu_mux_active_unused;

    nicodc_prim_clk_mux u_gpu_clk_mux (
        .clk0       (clk_core),
        .clk1       (clk_core_div2_q),
        .rst0_n     (rst_sys_n),
        .rst1_n     (rst_sys_n),
        .sel        (reg_gpu_clk_div2),
        .test_mode  (dft_scan_mode),
        .clk_out    (clk_gpu_ungated),
        .active_sel (gpu_mux_active_unused)
    );

    nicodc_prim_icg u_gpu_clk_icg (
        .clk_in  (clk_gpu_ungated),
        .en      (reg_gpu_clk_en),
        .test_en (dft_scan_mode),
        .clk_out (clk_gpu)
    );

    nicodc_prim_rst_sync #(.STAGES(3)) u_rst_gpu (
        .clk       (clk_gpu_ungated),
        .arst_n    (gpu_arst_n),
        .test_mode (dft_scan_mode),
        .rst_n_out (rst_gpu_n)
    );

    wire unused_cru = &{1'b0, unused_addr_hi, pix_div_mux_active_unused, gpu_mux_active_unused};
    // Suppress unused warning cleanly via self-contained dummy check
    wire _unused_ok = unused_cru;

endmodule
