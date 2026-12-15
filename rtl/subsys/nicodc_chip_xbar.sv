// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_chip_xbar.sv
// Standalone ASIC Dual-Mode Memory Crossbar for nicodc ICS55.
// Supports runtime switching between Local VRAM mode and Direct System Memory Scanout mode
// via mem_route_rd and mem_route_wb without interleaving responses across targets.
//
// Masters:
//   - dc_rd     : 64-bit AXI4 Read Master from nicodc_core (strict highest priority when
//                 arqos[3] == 1 or urgent_boost == 1 — preempts GPU, DMA, and Host!).
//   - dc_wb     : 64-bit AXI4 Write Master from nicodc_core.
//   - dma_vram  : Optional 128-bit AXI4 R/W Master from nicodc_sg_dma_axi (HAS_SG_DMA=1,
//                 adapted cleanly 128b -> 64b; pruned with zero area when HAS_SG_DMA=0).
//   - host_vram : 64-bit AXI4 R/W Master from Host BAR4 / Parallel Bridge direct VRAM window.
//   - gpu       : Optional 64-bit AXI4 R/W Master from external GPU / nicoGPU (HAS_EXT_GPU_MST=1,
//                 supports 32-bit or 48-bit address and parameterized AXI ID width; pruned with
//                 zero area regression when HAS_EXT_GPU_MST=0).
//
// Slaves:
//   - m_vram    : 64-bit AXI4 Master to Local VRAM Controller (32-bit addr, 4-bit ID).
//   - m_sys_mem : 64-bit AXI4 Master to Host System Memory path (48-bit addr, 4-bit ID).

module nicodc_chip_xbar #(
    parameter int OUTSTANDING_DEPTH = 16,
    parameter bit HAS_SG_DMA        = 1'b1,
    parameter bit HAS_EXT_GPU_MST   = 1'b0,
    parameter int GPU_ADDR_W        = 32,   // 32 or 48 (lower [31:0] routed to m_vram)
    parameter int GPU_ID_W          = 4
) (
    input  logic                   clk,
    input  logic                   rst_n,

    // ---- Runtime Memory Routing & QoS Controls (from SG_DMA.MEM_ROUTE_CFG) ----
    input  logic                   mem_route_rd,     // 0 = Local VRAM, 1 = Direct System Memory
    input  logic                   mem_route_wb,     // 0 = Local VRAM, 1 = Direct System Memory
    input  logic                   urgent_boost,     // 1 = force ARQOS=4'hF & strict priority for dc_rd

    // ---- Master 0: dc_rd (64-bit AXI4 Read-Only from nicodc_core) ----
    input  logic                   dc_rd_arvalid,
    output logic                   dc_rd_arready,
    input  logic [1:0]             dc_rd_arid,
    input  logic [47:0]            dc_rd_araddr,
    input  logic [7:0]             dc_rd_arlen,
    input  logic [2:0]             dc_rd_arsize,
    input  logic [1:0]             dc_rd_arburst,
    input  logic [3:0]             dc_rd_arqos,
    output logic                   dc_rd_rvalid,
    input  logic                   dc_rd_rready,
    output logic [1:0]             dc_rd_rid,
    output logic [63:0]            dc_rd_rdata,
    output logic                   dc_rd_rlast,
    output logic [1:0]             dc_rd_rresp,

    // ---- Master 1: dc_wb (64-bit AXI4 Write-Only from nicodc_core) ----
    input  logic                   dc_wb_awvalid,
    output logic                   dc_wb_awready,
    input  logic [47:0]            dc_wb_awaddr,
    input  logic [7:0]             dc_wb_awlen,
    input  logic [2:0]             dc_wb_awsize,
    input  logic [1:0]             dc_wb_awburst,
    input  logic                   dc_wb_wvalid,
    output logic                   dc_wb_wready,
    input  logic [63:0]            dc_wb_wdata,
    input  logic [7:0]             dc_wb_wstrb,
    input  logic                   dc_wb_wlast,
    output logic                   dc_wb_bvalid,
    input  logic                   dc_wb_bready,
    output logic [1:0]             dc_wb_bresp,

    // ---- Master 2: dma_vram (128-bit AXI4 R/W from nicodc_sg_dma_axi, active when HAS_SG_DMA=1) ----
    input  logic                   dma_vram_arvalid = 1'b0,
    output logic                   dma_vram_arready,
    input  logic [3:0]             dma_vram_arid    = 4'd0,
    input  logic [31:0]            dma_vram_araddr  = 32'd0,
    input  logic [7:0]             dma_vram_arlen   = 8'd0,
    input  logic [2:0]             dma_vram_arsize  = 3'd4,
    input  logic [1:0]             dma_vram_arburst = 2'b01,
    output logic                   dma_vram_rvalid,
    input  logic                   dma_vram_rready  = 1'b1,
    output logic [3:0]             dma_vram_rid,
    output logic [127:0]           dma_vram_rdata,
    output logic [1:0]             dma_vram_rresp,
    output logic                   dma_vram_rlast,

    input  logic                   dma_vram_awvalid = 1'b0,
    output logic                   dma_vram_awready,
    input  logic [3:0]             dma_vram_awid    = 4'd0,
    input  logic [31:0]            dma_vram_awaddr  = 32'd0,
    input  logic [7:0]             dma_vram_awlen   = 8'd0,
    input  logic [2:0]             dma_vram_awsize  = 3'd4,
    input  logic [1:0]             dma_vram_awburst = 2'b01,
    input  logic                   dma_vram_wvalid  = 1'b0,
    output logic                   dma_vram_wready,
    input  logic [127:0]           dma_vram_wdata   = 128'd0,
    input  logic [15:0]            dma_vram_wstrb   = 16'd0,
    input  logic                   dma_vram_wlast   = 1'b0,
    output logic                   dma_vram_bvalid,
    input  logic                   dma_vram_bready  = 1'b1,
    output logic [3:0]             dma_vram_bid,
    output logic [1:0]             dma_vram_bresp,

    // ---- Master 3: host_vram (64-bit AXI4 R/W from Host BAR4 / Parallel Bridge) ----
    input  logic                   host_vram_arvalid,
    output logic                   host_vram_arready,
    input  logic [1:0]             host_vram_arid,
    input  logic [31:0]            host_vram_araddr,
    input  logic [7:0]             host_vram_arlen,
    input  logic [2:0]             host_vram_arsize,
    input  logic [1:0]             host_vram_arburst,
    output logic                   host_vram_rvalid,
    input  logic                   host_vram_rready,
    output logic [1:0]             host_vram_rid,
    output logic [63:0]            host_vram_rdata,
    output logic [1:0]             host_vram_rresp,
    output logic                   host_vram_rlast,

    input  logic                   host_vram_awvalid,
    output logic                   host_vram_awready,
    input  logic [1:0]             host_vram_awid,
    input  logic [31:0]            host_vram_awaddr,
    input  logic [7:0]             host_vram_awlen,
    input  logic [2:0]             host_vram_awsize,
    input  logic [1:0]             host_vram_awburst,
    input  logic                   host_vram_wvalid,
    output logic                   host_vram_wready,
    input  logic [63:0]            host_vram_wdata,
    input  logic [7:0]             host_vram_wstrb,
    input  logic                   host_vram_wlast,
    output logic                   host_vram_bvalid,
    input  logic                   host_vram_bready,
    output logic [1:0]             host_vram_bid,
    output logic [1:0]             host_vram_bresp,

    // ---- Master 4 (Optional): gpu (64-bit AXI4 R/W from external nicoGPU, HAS_EXT_GPU_MST=1) ----
    input  logic                   gpu_arvalid = 1'b0,
    output logic                   gpu_arready,
    input  logic [GPU_ID_W-1:0]    gpu_arid    = '0,
    input  logic [GPU_ADDR_W-1:0]  gpu_araddr  = '0,
    input  logic [7:0]             gpu_arlen   = 8'd0,
    input  logic [2:0]             gpu_arsize  = 3'b011,
    input  logic [1:0]             gpu_arburst = 2'b01,
    output logic                   gpu_rvalid,
    input  logic                   gpu_rready  = 1'b1,
    output logic [GPU_ID_W-1:0]    gpu_rid,
    output logic [63:0]            gpu_rdata,
    output logic [1:0]             gpu_rresp,
    output logic                   gpu_rlast,

    input  logic                   gpu_awvalid = 1'b0,
    output logic                   gpu_awready,
    input  logic [GPU_ID_W-1:0]    gpu_awid    = '0,
    input  logic [GPU_ADDR_W-1:0]  gpu_awaddr  = '0,
    input  logic [7:0]             gpu_awlen   = 8'd0,
    input  logic [2:0]             gpu_awsize  = 3'b011,
    input  logic [1:0]             gpu_awburst = 2'b01,
    input  logic                   gpu_wvalid  = 1'b0,
    output logic                   gpu_wready,
    input  logic [63:0]            gpu_wdata   = 64'd0,
    input  logic [7:0]             gpu_wstrb   = 8'd0,
    input  logic                   gpu_wlast   = 1'b0,
    output logic                   gpu_bvalid,
    input  logic                   gpu_bready  = 1'b1,
    output logic [GPU_ID_W-1:0]    gpu_bid,
    output logic [1:0]             gpu_bresp,

    // ---- Slave 0: m_vram (64-bit AXI4 Master -> Local VRAM Controller) ----
    output logic                   m_vram_arvalid,
    input  logic                   m_vram_arready,
    output logic [3:0]             m_vram_arid,
    output logic [31:0]            m_vram_araddr,
    output logic [7:0]             m_vram_arlen,
    output logic [2:0]             m_vram_arsize,
    output logic [1:0]             m_vram_arburst,
    output logic [3:0]             m_vram_arqos,
    input  logic                   m_vram_rvalid,
    output logic                   m_vram_rready,
    input  logic [3:0]             m_vram_rid,
    input  logic [63:0]            m_vram_rdata,
    input  logic [1:0]             m_vram_rresp,
    input  logic                   m_vram_rlast,

    output logic                   m_vram_awvalid,
    input  logic                   m_vram_awready,
    output logic [3:0]             m_vram_awid,
    output logic [31:0]            m_vram_awaddr,
    output logic [7:0]             m_vram_awlen,
    output logic [2:0]             m_vram_awsize,
    output logic [1:0]             m_vram_awburst,
    output logic                   m_vram_wvalid,
    input  logic                   m_vram_wready,
    output logic [63:0]            m_vram_wdata,
    output logic [7:0]             m_vram_wstrb,
    output logic                   m_vram_wlast,
    input  logic                   m_vram_bvalid,
    output logic                   m_vram_bready,
    input  logic [3:0]             m_vram_bid,
    input  logic [1:0]             m_vram_bresp,

    // ---- Slave 1: m_sys_mem (64-bit AXI4 Master -> Direct System Memory Path) ----
    output logic                   m_sys_mem_arvalid,
    input  logic                   m_sys_mem_arready,
    output logic [3:0]             m_sys_mem_arid,
    output logic [47:0]            m_sys_mem_araddr,
    output logic [7:0]             m_sys_mem_arlen,
    output logic [2:0]             m_sys_mem_arsize,
    output logic [1:0]             m_sys_mem_arburst,
    output logic [3:0]             m_sys_mem_arqos,
    input  logic                   m_sys_mem_rvalid,
    output logic                   m_sys_mem_rready,
    input  logic [3:0]             m_sys_mem_rid,
    input  logic [63:0]            m_sys_mem_rdata,
    input  logic [1:0]             m_sys_mem_rresp,
    input  logic                   m_sys_mem_rlast,

    output logic                   m_sys_mem_awvalid,
    input  logic                   m_sys_mem_awready,
    output logic [3:0]             m_sys_mem_awid,
    output logic [47:0]            m_sys_mem_awaddr,
    output logic [7:0]             m_sys_mem_awlen,
    output logic [2:0]             m_sys_mem_awsize,
    output logic [1:0]             m_sys_mem_awburst,
    output logic                   m_sys_mem_wvalid,
    input  logic                   m_sys_mem_wready,
    output logic [63:0]            m_sys_mem_wdata,
    output logic [7:0]             m_sys_mem_wstrb,
    output logic                   m_sys_mem_wlast,
    input  logic                   m_sys_mem_bvalid,
    output logic                   m_sys_mem_bready,
    input  logic [3:0]             m_sys_mem_bid,
    input  logic [1:0]             m_sys_mem_bresp
);
    localparam int FIFO_AW = $clog2(OUTSTANDING_DEPTH);

    localparam logic [1:0] SEL_DC   = 2'd0;
    localparam logic [1:0] SEL_DMA  = 2'd1;
    localparam logic [1:0] SEL_HOST = 2'd2;
    localparam logic [1:0] SEL_GPU  = 2'd3;

    // =========================================================================
    // 1. Optional 128-bit -> 64-bit AXI4 Down-Sizer for dma_vram (HAS_SG_DMA)
    // =========================================================================
    logic        dma64_arvalid;
    logic        dma64_arready;
    logic [31:0] dma64_araddr;
    logic [7:0]  dma64_arlen;
    logic        dma64_rvalid;
    logic        dma64_rready;
    logic [63:0] dma64_rdata;
    logic [1:0]  dma64_rresp;
    logic        dma64_rlast;

    logic        dma64_awvalid;
    logic        dma64_awready;
    logic [31:0] dma64_awaddr;
    logic [7:0]  dma64_awlen;
    logic        dma64_wvalid;
    logic        dma64_wready;
    logic [63:0] dma64_wdata;
    logic [7:0]  dma64_wstrb;
    logic        dma64_wlast;
    logic        dma64_bvalid;
    logic        dma64_bready;
    logic [1:0]  dma64_bresp;

    generate
        if (HAS_SG_DMA) begin : g_dma_downsizer
            // ---- 1a. Read Down-Sizer ----
            logic        dma_ar_split_pend;
            logic [31:0] dma_ar_split_addr;
            logic [7:0]  dma_ar_split_len64;
            logic [3:0]  dma_ar_split_id;

            logic        dma_r_fifo_final [0:OUTSTANDING_DEPTH-1];
            logic [3:0]  dma_r_fifo_id    [0:OUTSTANDING_DEPTH-1];
            logic [FIFO_AW:0] dma_r_wr_ptr, dma_r_rd_ptr;
            wire  [FIFO_AW:0] dma_r_cnt   = dma_r_wr_ptr - dma_r_rd_ptr;
            wire              dma_r_full  = (dma_r_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
            wire              dma_r_empty = (dma_r_cnt == '0);

            wire dma_ar_needs_split = dma_vram_arlen[7]; // >= 128 -> 129..256 128-bit beats

            assign dma_vram_arready = !dma_ar_split_pend && !dma_r_full && dma64_arready;
            assign dma64_arvalid    = !dma_r_full && (dma_ar_split_pend || dma_vram_arvalid);
            assign dma64_araddr     = dma_ar_split_pend ? dma_ar_split_addr : dma_vram_araddr;
            assign dma64_arlen      = dma_ar_split_pend ? dma_ar_split_len64
                                    : (dma_ar_needs_split ? 8'd255 : {dma_vram_arlen[6:0], 1'b1});

            wire dma64_ar_fire      = dma64_arvalid && dma64_arready;
            wire dma64_ar_is_final  = dma_ar_split_pend ? 1'b1 : !dma_ar_needs_split;
            wire [3:0] dma64_ar_oid = dma_ar_split_pend ? dma_ar_split_id : dma_vram_arid;

            logic        dma_r_phase; // 0 = capturing low 64b, 1 = emitting 128b
            logic [63:0] dma_r_lo_data;
            logic [1:0]  dma_r_lo_resp;

            assign dma_vram_rvalid = dma64_rvalid && dma_r_phase && !dma_r_empty;
            assign dma_vram_rdata  = {dma64_rdata, dma_r_lo_data};
            assign dma_vram_rresp  = dma_r_lo_resp | dma64_rresp;
            assign dma_vram_rlast  = dma64_rlast && dma_r_fifo_final[dma_r_rd_ptr[FIFO_AW-1:0]];
            assign dma_vram_rid    = dma_r_fifo_id[dma_r_rd_ptr[FIFO_AW-1:0]];
            assign dma64_rready    = !dma_r_empty && (!dma_r_phase || dma_vram_rready);

            wire dma64_r_fire = dma64_rvalid && dma64_rready;

            // ---- 1b. Write Down-Sizer ----
            logic        dma_aw_split_pend;
            logic [31:0] dma_aw_split_addr;
            logic [7:0]  dma_aw_split_len64;
            logic [7:0]  dma_aw_split_beats128; // 1..128
            logic [3:0]  dma_aw_split_id;

            logic [7:0]  dma_w_fifo_beats [0:OUTSTANDING_DEPTH-1]; // 1..128 (number of 128b beats)
            logic [FIFO_AW:0] dma_w_wr_ptr, dma_w_rd_ptr;
            wire  [FIFO_AW:0] dma_w_cnt   = dma_w_wr_ptr - dma_w_rd_ptr;
            wire              dma_w_full  = (dma_w_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
            wire              dma_w_empty = (dma_w_cnt == '0);

            logic        dma_b_fifo_final [0:OUTSTANDING_DEPTH-1];
            logic [3:0]  dma_b_fifo_id    [0:OUTSTANDING_DEPTH-1];
            logic [FIFO_AW:0] dma_b_wr_ptr, dma_b_rd_ptr;
            wire  [FIFO_AW:0] dma_b_cnt   = dma_b_wr_ptr - dma_b_rd_ptr;
            wire              dma_b_full  = (dma_b_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
            wire              dma_b_empty = (dma_b_cnt == '0);

            wire dma_aw_needs_split   = dma_vram_awlen[7];
            wire dma_aw_fifos_ready   = !dma_w_full && !dma_b_full;
            assign dma_vram_awready   = !dma_aw_split_pend && dma_aw_fifos_ready && dma64_awready;
            assign dma64_awvalid      = dma_aw_fifos_ready && (dma_aw_split_pend || dma_vram_awvalid);
            assign dma64_awaddr       = dma_aw_split_pend ? dma_aw_split_addr : dma_vram_awaddr;
            assign dma64_awlen        = dma_aw_split_pend ? dma_aw_split_len64
                                      : (dma_aw_needs_split ? 8'd255 : {dma_vram_awlen[6:0], 1'b1});

            wire dma64_aw_fire        = dma64_awvalid && dma64_awready;
            wire dma64_aw_is_final    = dma_aw_split_pend ? 1'b1 : !dma_aw_needs_split;
            wire [3:0] dma64_aw_oid   = dma_aw_split_pend ? dma_aw_split_id : dma_vram_awid;
            wire [7:0] dma64_aw_b128  = dma_aw_split_pend ? dma_aw_split_beats128
                                      : (dma_aw_needs_split ? 8'd128 : ({1'b0, dma_vram_awlen[6:0]} + 8'd1));

            logic       dma_w_sub_active;
            logic [7:0] dma_w_sub_rem;
            logic       dma_w_phase;

            assign dma64_wvalid    = dma_vram_wvalid && dma_w_sub_active;
            assign dma64_wdata     = dma_w_phase ? dma_vram_wdata[127:64] : dma_vram_wdata[63:0];
            assign dma64_wstrb     = dma_w_phase ? dma_vram_wstrb[15:8]   : dma_vram_wstrb[7:0];
            assign dma64_wlast     = dma_w_phase && (dma_w_sub_rem == 8'd1);
            assign dma_vram_wready = dma_w_sub_active && dma_w_phase && dma64_wready;

            wire dma64_w_fire = dma64_wvalid && dma64_wready;

            logic [1:0] dma_b_acc_resp;
            wire        dma_b_head_final = dma_b_fifo_final[dma_b_rd_ptr[FIFO_AW-1:0]];
            assign dma_vram_bvalid = dma64_bvalid && !dma_b_empty && dma_b_head_final;
            assign dma_vram_bid    = dma_b_fifo_id[dma_b_rd_ptr[FIFO_AW-1:0]];
            assign dma_vram_bresp  = dma_b_acc_resp | dma64_bresp;
            assign dma64_bready    = !dma_b_empty && (!dma_b_head_final || dma_vram_bready);

            wire dma64_b_fire = dma64_bvalid && dma64_bready;

            wire unused_dma_attr = &{1'b0,
                dma_vram_arsize, dma_vram_arburst,
                dma_vram_awsize, dma_vram_awburst,
                dma_vram_wlast
            };

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    dma_ar_split_pend     <= 1'b0;
                    dma_ar_split_addr     <= 32'd0;
                    dma_ar_split_len64    <= 8'd0;
                    dma_ar_split_id       <= 4'd0;
                    dma_r_wr_ptr          <= '0;
                    dma_r_rd_ptr          <= '0;
                    dma_r_phase           <= 1'b0;
                    dma_r_lo_data         <= 64'd0;
                    dma_r_lo_resp         <= 2'b00;

                    dma_aw_split_pend     <= 1'b0;
                    dma_aw_split_addr     <= 32'd0;
                    dma_aw_split_len64    <= 8'd0;
                    dma_aw_split_beats128 <= 8'd0;
                    dma_aw_split_id       <= 4'd0;
                    dma_w_wr_ptr          <= '0;
                    dma_w_rd_ptr          <= '0;
                    dma_b_wr_ptr          <= '0;
                    dma_b_rd_ptr          <= '0;
                    dma_w_sub_active      <= 1'b0;
                    dma_w_sub_rem         <= 8'd0;
                    dma_w_phase           <= 1'b0;
                    dma_b_acc_resp        <= 2'b00;
                end else begin
                    if (dma64_ar_fire) begin
                        dma_r_fifo_final[dma_r_wr_ptr[FIFO_AW-1:0]] <= dma64_ar_is_final;
                        dma_r_fifo_id[dma_r_wr_ptr[FIFO_AW-1:0]]    <= dma64_ar_oid;
                        dma_r_wr_ptr <= dma_r_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};

                        if (dma_ar_split_pend) begin
                            dma_ar_split_pend <= 1'b0;
                        end else if (dma_ar_needs_split) begin
                            dma_ar_split_pend  <= 1'b1;
                            dma_ar_split_addr  <= dma_vram_araddr + 32'd2048;
                            dma_ar_split_len64 <= {dma_vram_arlen[6:0], 1'b1};
                            dma_ar_split_id    <= dma_vram_arid;
                        end
                    end

                    if (dma64_r_fire) begin
                        if (!dma_r_phase) begin
                            dma_r_lo_data <= dma64_rdata;
                            dma_r_lo_resp <= dma64_rresp;
                            dma_r_phase   <= 1'b1;
                        end else begin
                            dma_r_phase <= 1'b0;
                            if (dma64_rlast) begin
                                dma_r_rd_ptr <= dma_r_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                            end
                        end
                    end

                    if (dma64_aw_fire) begin
                        dma_w_fifo_beats[dma_w_wr_ptr[FIFO_AW-1:0]] <= dma64_aw_b128;
                        dma_w_wr_ptr <= dma_w_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};

                        dma_b_fifo_final[dma_b_wr_ptr[FIFO_AW-1:0]] <= dma64_aw_is_final;
                        dma_b_fifo_id[dma_b_wr_ptr[FIFO_AW-1:0]]    <= dma64_aw_oid;
                        dma_b_wr_ptr <= dma_b_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};

                        if (dma_aw_split_pend) begin
                            dma_aw_split_pend <= 1'b0;
                        end else if (dma_aw_needs_split) begin
                            dma_aw_split_pend     <= 1'b1;
                            dma_aw_split_addr     <= dma_vram_awaddr + 32'd2048;
                            dma_aw_split_len64    <= {dma_vram_awlen[6:0], 1'b1};
                            dma_aw_split_beats128 <= {1'b0, dma_vram_awlen[6:0]} + 8'd1;
                            dma_aw_split_id       <= dma_vram_awid;
                        end
                    end

                    if (!dma_w_sub_active) begin
                        if (!dma_w_empty) begin
                            dma_w_sub_active <= 1'b1;
                            dma_w_sub_rem    <= dma_w_fifo_beats[dma_w_rd_ptr[FIFO_AW-1:0]];
                            dma_w_phase      <= 1'b0;
                            dma_w_rd_ptr     <= dma_w_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                        end
                    end else if (dma64_w_fire) begin
                        if (!dma_w_phase) begin
                            dma_w_phase <= 1'b1;
                        end else begin
                            dma_w_phase <= 1'b0;
                            if (dma_w_sub_rem == 8'd1) begin
                                if (!dma_w_empty) begin
                                    dma_w_sub_active <= 1'b1;
                                    dma_w_sub_rem    <= dma_w_fifo_beats[dma_w_rd_ptr[FIFO_AW-1:0]];
                                    dma_w_rd_ptr     <= dma_w_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                                end else begin
                                    dma_w_sub_active <= 1'b0;
                                    dma_w_sub_rem    <= 8'd0;
                                end
                            end else begin
                                dma_w_sub_rem <= dma_w_sub_rem - 8'd1;
                            end
                        end
                    end

                    if (dma64_b_fire) begin
                        dma_b_rd_ptr <= dma_b_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                        if (dma_b_head_final) begin
                            dma_b_acc_resp <= 2'b00;
                        end else begin
                            dma_b_acc_resp <= dma_b_acc_resp | dma64_bresp;
                        end
                    end
                end
            end
        end else begin : g_no_dma
            assign dma_vram_arready = 1'b0;
            assign dma_vram_rvalid  = 1'b0;
            assign dma_vram_rid     = 4'd0;
            assign dma_vram_rdata   = 128'd0;
            assign dma_vram_rresp   = 2'b00;
            assign dma_vram_rlast   = 1'b0;
            assign dma_vram_awready = 1'b0;
            assign dma_vram_wready  = 1'b0;
            assign dma_vram_bvalid  = 1'b0;
            assign dma_vram_bid     = 4'd0;
            assign dma_vram_bresp   = 2'b00;

            assign dma64_arvalid    = 1'b0;
            assign dma64_araddr     = 32'd0;
            assign dma64_arlen      = 8'd0;
            assign dma64_rready     = 1'b1;
            assign dma64_awvalid    = 1'b0;
            assign dma64_awaddr     = 32'd0;
            assign dma64_awlen      = 8'd0;
            assign dma64_wvalid     = 1'b0;
            assign dma64_wdata      = 64'd0;
            assign dma64_wstrb      = 8'd0;
            assign dma64_wlast      = 1'b0;
            assign dma64_bready     = 1'b1;

            wire unused_no_dma = &{1'b0,
                dma_vram_arvalid, dma_vram_arid, dma_vram_araddr, dma_vram_arlen,
                dma_vram_arsize, dma_vram_arburst, dma_vram_rready,
                dma_vram_awvalid, dma_vram_awid, dma_vram_awaddr, dma_vram_awlen,
                dma_vram_awsize, dma_vram_awburst, dma_vram_wvalid, dma_vram_wdata,
                dma_vram_wstrb, dma_vram_wlast, dma_vram_bready,
                dma64_arready, dma64_rvalid, dma64_rdata, dma64_rresp, dma64_rlast,
                dma64_awready, dma64_wready, dma64_bvalid, dma64_bresp
            };
        end
    endgenerate

    // =========================================================================
    // 1c. Optional External GPU (nicoGPU) 64-bit AXI4 ID-Tracking Adapter
    //     Sends fixed sub-ID {SEL_GPU, 2'b00} on m_vram so AXI4 in-order return
    //     guarantees exact GPU_ID_W-bit RID/BID restoration via lightweight FIFOs.
    // =========================================================================
    logic        gpu64_arvalid;
    logic        gpu64_arready;
    logic [31:0] gpu64_araddr;
    logic [7:0]  gpu64_arlen;
    logic [2:0]  gpu64_arsize;
    logic [1:0]  gpu64_arburst;
    logic        gpu64_rvalid;
    logic        gpu64_rready;
    logic [63:0] gpu64_rdata;
    logic [1:0]  gpu64_rresp;
    logic        gpu64_rlast;

    logic        gpu64_awvalid;
    logic        gpu64_awready;
    logic [31:0] gpu64_awaddr;
    logic [7:0]  gpu64_awlen;
    logic [2:0]  gpu64_awsize;
    logic [1:0]  gpu64_awburst;
    logic        gpu64_wvalid;
    logic        gpu64_wready;
    logic [63:0] gpu64_wdata;
    logic [7:0]  gpu64_wstrb;
    logic        gpu64_wlast;
    logic        gpu64_bvalid;
    logic        gpu64_bready;
    logic [1:0]  gpu64_bresp;

    generate
        if (HAS_EXT_GPU_MST) begin : g_ext_gpu_mst
            logic [GPU_ID_W-1:0] gpu_r_fifo_id [0:OUTSTANDING_DEPTH-1];
            logic [FIFO_AW:0]    gpu_r_wr_ptr, gpu_r_rd_ptr;
            wire  [FIFO_AW:0]    gpu_r_cnt   = gpu_r_wr_ptr - gpu_r_rd_ptr;
            wire                 gpu_r_full  = (gpu_r_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
            wire                 gpu_r_empty = (gpu_r_cnt == '0);

            logic [GPU_ID_W-1:0] gpu_b_fifo_id [0:OUTSTANDING_DEPTH-1];
            logic [FIFO_AW:0]    gpu_b_wr_ptr, gpu_b_rd_ptr;
            wire  [FIFO_AW:0]    gpu_b_cnt   = gpu_b_wr_ptr - gpu_b_rd_ptr;
            wire                 gpu_b_full  = (gpu_b_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
            wire                 gpu_b_empty = (gpu_b_cnt == '0);

            assign gpu64_arvalid = gpu_arvalid && !gpu_r_full;
            assign gpu_arready   = gpu64_arready && !gpu_r_full;
            assign gpu64_araddr  = gpu_araddr[31:0];
            assign gpu64_arlen   = gpu_arlen;
            assign gpu64_arsize  = gpu_arsize;
            assign gpu64_arburst = gpu_arburst;

            assign gpu_rvalid    = gpu64_rvalid && !gpu_r_empty;
            assign gpu_rid       = gpu_r_fifo_id[gpu_r_rd_ptr[FIFO_AW-1:0]];
            assign gpu_rdata     = gpu64_rdata;
            assign gpu_rresp     = gpu64_rresp;
            assign gpu_rlast     = gpu64_rlast;
            assign gpu64_rready  = !gpu_r_empty && gpu_rready;

            assign gpu64_awvalid = gpu_awvalid && !gpu_b_full;
            assign gpu_awready   = gpu64_awready && !gpu_b_full;
            assign gpu64_awaddr  = gpu_awaddr[31:0];
            assign gpu64_awlen   = gpu_awlen;
            assign gpu64_awsize  = gpu_awsize;
            assign gpu64_awburst = gpu_awburst;

            assign gpu64_wvalid  = gpu_wvalid;
            assign gpu_wready    = gpu64_wready;
            assign gpu64_wdata   = gpu_wdata;
            assign gpu64_wstrb   = gpu_wstrb;
            assign gpu64_wlast   = gpu_wlast;

            assign gpu_bvalid    = gpu64_bvalid && !gpu_b_empty;
            assign gpu_bid       = gpu_b_fifo_id[gpu_b_rd_ptr[FIFO_AW-1:0]];
            assign gpu_bresp     = gpu64_bresp;
            assign gpu64_bready  = !gpu_b_empty && gpu_bready;

            wire gpu_ar_fire    = gpu64_arvalid && gpu64_arready;
            wire gpu_rlast_fire = gpu64_rvalid && gpu64_rready && gpu64_rlast;
            wire gpu_aw_fire    = gpu64_awvalid && gpu64_awready;
            wire gpu_b_fire     = gpu64_bvalid && gpu64_bready;

            // Absorb any upper address bits if GPU_ADDR_W > 32
            wire unused_gpu_hi = &{1'b0, gpu_araddr, gpu_awaddr};

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    gpu_r_wr_ptr <= '0;
                    gpu_r_rd_ptr <= '0;
                    gpu_b_wr_ptr <= '0;
                    gpu_b_rd_ptr <= '0;
                end else begin
                    if (gpu_ar_fire) begin
                        gpu_r_fifo_id[gpu_r_wr_ptr[FIFO_AW-1:0]] <= gpu_arid;
                        gpu_r_wr_ptr <= gpu_r_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                    end
                    if (gpu_rlast_fire) begin
                        gpu_r_rd_ptr <= gpu_r_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                    end
                    if (gpu_aw_fire) begin
                        gpu_b_fifo_id[gpu_b_wr_ptr[FIFO_AW-1:0]] <= gpu_awid;
                        gpu_b_wr_ptr <= gpu_b_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                    end
                    if (gpu_b_fire) begin
                        gpu_b_rd_ptr <= gpu_b_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
                    end
                end
            end
        end else begin : g_no_ext_gpu_mst
            assign gpu_arready   = 1'b0;
            assign gpu_rvalid    = 1'b0;
            assign gpu_rid       = '0;
            assign gpu_rdata     = 64'd0;
            assign gpu_rresp     = 2'b00;
            assign gpu_rlast     = 1'b0;
            assign gpu_awready   = 1'b0;
            assign gpu_wready    = 1'b0;
            assign gpu_bvalid    = 1'b0;
            assign gpu_bid       = '0;
            assign gpu_bresp     = 2'b00;

            assign gpu64_arvalid = 1'b0;
            assign gpu64_araddr  = 32'd0;
            assign gpu64_arlen   = 8'd0;
            assign gpu64_arsize  = 3'b011;
            assign gpu64_arburst = 2'b01;
            assign gpu64_rready  = 1'b1;
            assign gpu64_awvalid = 1'b0;
            assign gpu64_awaddr  = 32'd0;
            assign gpu64_awlen   = 8'd0;
            assign gpu64_awsize  = 3'b011;
            assign gpu64_awburst = 2'b01;
            assign gpu64_wvalid  = 1'b0;
            assign gpu64_wdata   = 64'd0;
            assign gpu64_wstrb   = 8'd0;
            assign gpu64_wlast   = 1'b0;
            assign gpu64_bready  = 1'b1;

            wire unused_no_gpu = &{1'b0,
                gpu_arvalid, gpu_arid, gpu_araddr, gpu_arlen, gpu_arsize, gpu_arburst, gpu_rready,
                gpu_awvalid, gpu_awid, gpu_awaddr, gpu_awlen, gpu_awsize, gpu_awburst,
                gpu_wvalid, gpu_wdata, gpu_wstrb, gpu_wlast, gpu_bready,
                gpu64_arready, gpu64_rvalid, gpu64_rdata, gpu64_rresp, gpu64_rlast,
                gpu64_awready, gpu64_wready, gpu64_bvalid, gpu64_bresp
            };
        end
    endgenerate

    // =========================================================================
    // 2. Dynamic Runtime Routing Guards for dc_rd and dc_wb
    // =========================================================================
    logic [5:0] dc_rd_vram_inflight;
    logic [5:0] dc_rd_sys_inflight;
    logic [5:0] dc_wb_vram_inflight;
    logic [5:0] dc_wb_sys_inflight;
    logic [5:0] dc_wb_sys_w_pending;

    wire dc_rd_to_vram_req = dc_rd_arvalid && !mem_route_rd && (dc_rd_sys_inflight == 6'd0);
    wire dc_rd_to_sys_req  = dc_rd_arvalid &&  mem_route_rd && (dc_rd_vram_inflight == 6'd0);
    wire [3:0] dc_rd_eff_qos = urgent_boost ? 4'hF : dc_rd_arqos;
    wire       dc_rd_urgent  = dc_rd_eff_qos[3];

    wire dc_wb_to_vram_req = dc_wb_awvalid && !mem_route_wb && (dc_wb_sys_inflight == 6'd0);
    wire dc_wb_to_sys_req  = dc_wb_awvalid &&  mem_route_wb && (dc_wb_vram_inflight == 6'd0);

    // =========================================================================
    // 3. m_vram Read Arbitration (Up to 4 Masters: dc_rd, dma64, host_vram, gpu64)
    //    Strict Urgent QoS Priority for dc_rd; locked until arready!
    // =========================================================================
    logic       vram_ar_lock;
    logic [1:0] vram_ar_locked_sel;
    logic [1:0] vram_ar_rr_ptr;

    logic [1:0] vram_ar_sel_comb;
    logic       vram_ar_any;

    always_comb begin
        vram_ar_any      = dc_rd_to_vram_req || dma64_arvalid || host_vram_arvalid || gpu64_arvalid;
        vram_ar_sel_comb = SEL_DC;

        if (dc_rd_to_vram_req && dc_rd_urgent) begin
            // Strict highest priority for urgent display scanout reads (preempts GPU/DMA/Host)
            vram_ar_sel_comb = SEL_DC;
        end else begin
            // 4-way round-robin among active requesters
            case (vram_ar_rr_ptr)
                SEL_DC: begin
                    if (dc_rd_to_vram_req)      vram_ar_sel_comb = SEL_DC;
                    else if (dma64_arvalid)     vram_ar_sel_comb = SEL_DMA;
                    else if (host_vram_arvalid) vram_ar_sel_comb = SEL_HOST;
                    else                        vram_ar_sel_comb = SEL_GPU;
                end
                SEL_DMA: begin
                    if (dma64_arvalid)          vram_ar_sel_comb = SEL_DMA;
                    else if (host_vram_arvalid) vram_ar_sel_comb = SEL_HOST;
                    else if (gpu64_arvalid)     vram_ar_sel_comb = SEL_GPU;
                    else                        vram_ar_sel_comb = SEL_DC;
                end
                SEL_HOST: begin
                    if (host_vram_arvalid)      vram_ar_sel_comb = SEL_HOST;
                    else if (gpu64_arvalid)     vram_ar_sel_comb = SEL_GPU;
                    else if (dc_rd_to_vram_req) vram_ar_sel_comb = SEL_DC;
                    else                        vram_ar_sel_comb = SEL_DMA;
                end
                default: begin // SEL_GPU
                    if (gpu64_arvalid)          vram_ar_sel_comb = SEL_GPU;
                    else if (dc_rd_to_vram_req) vram_ar_sel_comb = SEL_DC;
                    else if (dma64_arvalid)     vram_ar_sel_comb = SEL_DMA;
                    else                        vram_ar_sel_comb = SEL_HOST;
                end
            endcase
        end
    end

    wire [1:0] vram_ar_sel = vram_ar_lock ? vram_ar_locked_sel : vram_ar_sel_comb;

    always_comb begin
        m_vram_arvalid = 1'b0;
        m_vram_arid    = 4'd0;
        m_vram_araddr  = 32'd0;
        m_vram_arlen   = 8'd0;
        m_vram_arsize  = 3'b011;
        m_vram_arburst = 2'b01;
        m_vram_arqos   = 4'h0;

        if (vram_ar_lock || vram_ar_any) begin
            case (vram_ar_sel)
                SEL_DC: begin
                    m_vram_arvalid = dc_rd_to_vram_req;
                    m_vram_arid    = {SEL_DC, dc_rd_arid};
                    m_vram_araddr  = dc_rd_araddr[31:0];
                    m_vram_arlen   = dc_rd_arlen;
                    m_vram_arsize  = dc_rd_arsize;
                    m_vram_arburst = dc_rd_arburst;
                    m_vram_arqos   = dc_rd_eff_qos;
                end
                SEL_DMA: begin
                    m_vram_arvalid = dma64_arvalid;
                    m_vram_arid    = {SEL_DMA, 2'b00};
                    m_vram_araddr  = dma64_araddr;
                    m_vram_arlen   = dma64_arlen;
                    m_vram_arsize  = 3'b011;
                    m_vram_arburst = 2'b01;
                    m_vram_arqos   = 4'h0;
                end
                SEL_HOST: begin
                    m_vram_arvalid = host_vram_arvalid;
                    m_vram_arid    = {SEL_HOST, host_vram_arid};
                    m_vram_araddr  = host_vram_araddr;
                    m_vram_arlen   = host_vram_arlen;
                    m_vram_arsize  = host_vram_arsize;
                    m_vram_arburst = host_vram_arburst;
                    m_vram_arqos   = 4'h0;
                end
                default: begin // SEL_GPU
                    m_vram_arvalid = gpu64_arvalid;
                    m_vram_arid    = {SEL_GPU, 2'b00};
                    m_vram_araddr  = gpu64_araddr;
                    m_vram_arlen   = gpu64_arlen;
                    m_vram_arsize  = gpu64_arsize;
                    m_vram_arburst = gpu64_arburst;
                    m_vram_arqos   = 4'h0;
                end
            endcase
        end
    end

    wire vram_ar_fire        = m_vram_arvalid && m_vram_arready;
    wire dc_rd_vram_ar       = vram_ar_fire && (vram_ar_sel == SEL_DC);
    assign dma64_arready     = m_vram_arready && (vram_ar_sel == SEL_DMA)  && (vram_ar_lock || vram_ar_any);
    assign host_vram_arready = m_vram_arready && (vram_ar_sel == SEL_HOST) && (vram_ar_lock || vram_ar_any);
    assign gpu64_arready     = m_vram_arready && (vram_ar_sel == SEL_GPU)  && (vram_ar_lock || vram_ar_any);

    // ---- m_vram R-Channel Demux (by rid[3:2]) ----
    wire vram_r_to_dc   = m_vram_rvalid && (m_vram_rid[3:2] == SEL_DC);
    wire vram_r_to_dma  = m_vram_rvalid && (m_vram_rid[3:2] == SEL_DMA);
    wire vram_r_to_host = m_vram_rvalid && (m_vram_rid[3:2] == SEL_HOST);
    wire vram_r_to_gpu  = m_vram_rvalid && (m_vram_rid[3:2] == SEL_GPU);

    assign dma64_rvalid = vram_r_to_dma;
    assign dma64_rdata  = m_vram_rdata;
    assign dma64_rresp  = m_vram_rresp;
    assign dma64_rlast  = m_vram_rlast;

    assign host_vram_rvalid = vram_r_to_host;
    assign host_vram_rid    = m_vram_rid[1:0];
    assign host_vram_rdata  = m_vram_rdata;
    assign host_vram_rresp  = m_vram_rresp;
    assign host_vram_rlast  = m_vram_rlast;

    assign gpu64_rvalid = vram_r_to_gpu;
    assign gpu64_rdata  = m_vram_rdata;
    assign gpu64_rresp  = m_vram_rresp;
    assign gpu64_rlast  = m_vram_rlast;

    assign m_vram_rready = (m_vram_rid[3:2] == SEL_DC)   ? dc_rd_rready
                         : (m_vram_rid[3:2] == SEL_DMA)  ? dma64_rready
                         : (m_vram_rid[3:2] == SEL_HOST) ? host_vram_rready
                         : gpu64_rready;

    wire dc_rd_vram_rlast_fire = vram_r_to_dc && dc_rd_rready && m_vram_rlast;

    // =========================================================================
    // 4. m_sys_mem Read Path (Direct System Memory Scanout for dc_rd)
    // =========================================================================
    assign m_sys_mem_arvalid = dc_rd_to_sys_req;
    assign m_sys_mem_arid    = {SEL_DC, dc_rd_arid};
    assign m_sys_mem_araddr  = dc_rd_araddr;
    assign m_sys_mem_arlen   = dc_rd_arlen;
    assign m_sys_mem_arsize  = dc_rd_arsize;
    assign m_sys_mem_arburst = dc_rd_arburst;
    assign m_sys_mem_arqos   = dc_rd_eff_qos;
    assign m_sys_mem_rready  = dc_rd_rready;

    wire dc_rd_sys_ar         = m_sys_mem_arvalid && m_sys_mem_arready;
    wire dc_rd_sys_rlast_fire = m_sys_mem_rvalid && m_sys_mem_rready && m_sys_mem_rlast;

    // Combine dc_rd ARREADY and R channel from active target (mutually exclusive via inflight guard!)
    assign dc_rd_arready = mem_route_rd
                         ? ((dc_rd_vram_inflight == 6'd0) && m_sys_mem_arready)
                         : ((dc_rd_sys_inflight  == 6'd0) && m_vram_arready &&
                            (vram_ar_sel == SEL_DC) && (vram_ar_lock || vram_ar_any));

    wire dc_rd_from_sys = (dc_rd_sys_inflight != 6'd0);
    assign dc_rd_rvalid = dc_rd_from_sys ? m_sys_mem_rvalid : vram_r_to_dc;
    assign dc_rd_rid    = dc_rd_from_sys ? m_sys_mem_rid[1:0] : m_vram_rid[1:0];
    assign dc_rd_rdata  = dc_rd_from_sys ? m_sys_mem_rdata    : m_vram_rdata;
    assign dc_rd_rlast  = dc_rd_from_sys ? m_sys_mem_rlast    : m_vram_rlast;
    assign dc_rd_rresp  = dc_rd_from_sys ? m_sys_mem_rresp    : m_vram_rresp;

    // =========================================================================
    // 5. m_vram Write Arbitration (Up to 4 Masters: dc_wb, dma64, host_vram, gpu64)
    //    AW-order W-channel grant FIFO guarantees strict AXI4 non-interleaving!
    // =========================================================================
    logic [1:0] vram_w_fifo [0:OUTSTANDING_DEPTH-1];
    logic [FIFO_AW:0] vram_w_wr_ptr, vram_w_rd_ptr;
    wire  [FIFO_AW:0] vram_w_cnt   = vram_w_wr_ptr - vram_w_rd_ptr;
    wire              vram_w_full  = (vram_w_cnt == OUTSTANDING_DEPTH[FIFO_AW:0]);
    wire              vram_w_empty = (vram_w_cnt == '0);
    wire  [1:0]       vram_w_owner = vram_w_fifo[vram_w_rd_ptr[FIFO_AW-1:0]];

    logic       vram_aw_lock;
    logic [1:0] vram_aw_locked_sel;
    logic [1:0] vram_aw_rr_ptr;

    logic [1:0] vram_aw_sel_comb;
    logic       vram_aw_any;

    always_comb begin
        vram_aw_any      = !vram_w_full && (dc_wb_to_vram_req || dma64_awvalid || host_vram_awvalid || gpu64_awvalid);
        vram_aw_sel_comb = SEL_DC;
        case (vram_aw_rr_ptr)
            SEL_DC: begin
                if (dc_wb_to_vram_req)      vram_aw_sel_comb = SEL_DC;
                else if (dma64_awvalid)     vram_aw_sel_comb = SEL_DMA;
                else if (host_vram_awvalid) vram_aw_sel_comb = SEL_HOST;
                else                        vram_aw_sel_comb = SEL_GPU;
            end
            SEL_DMA: begin
                if (dma64_awvalid)          vram_aw_sel_comb = SEL_DMA;
                else if (host_vram_awvalid) vram_aw_sel_comb = SEL_HOST;
                else if (gpu64_awvalid)     vram_aw_sel_comb = SEL_GPU;
                else                        vram_aw_sel_comb = SEL_DC;
            end
            SEL_HOST: begin
                if (host_vram_awvalid)      vram_aw_sel_comb = SEL_HOST;
                else if (gpu64_awvalid)     vram_aw_sel_comb = SEL_GPU;
                else if (dc_wb_to_vram_req) vram_aw_sel_comb = SEL_DC;
                else                        vram_aw_sel_comb = SEL_DMA;
            end
            default: begin // SEL_GPU
                if (gpu64_awvalid)          vram_aw_sel_comb = SEL_GPU;
                else if (dc_wb_to_vram_req) vram_aw_sel_comb = SEL_DC;
                else if (dma64_awvalid)     vram_aw_sel_comb = SEL_DMA;
                else                        vram_aw_sel_comb = SEL_HOST;
            end
        endcase
    end

    wire [1:0] vram_aw_sel = vram_aw_lock ? vram_aw_locked_sel : vram_aw_sel_comb;

    always_comb begin
        m_vram_awvalid = 1'b0;
        m_vram_awid    = 4'd0;
        m_vram_awaddr  = 32'd0;
        m_vram_awlen   = 8'd0;
        m_vram_awsize  = 3'b011;
        m_vram_awburst = 2'b01;

        if ((vram_aw_lock || vram_aw_any) && !vram_w_full) begin
            case (vram_aw_sel)
                SEL_DC: begin
                    m_vram_awvalid = dc_wb_to_vram_req;
                    m_vram_awid    = {SEL_DC, 2'b00};
                    m_vram_awaddr  = dc_wb_awaddr[31:0];
                    m_vram_awlen   = dc_wb_awlen;
                    m_vram_awsize  = dc_wb_awsize;
                    m_vram_awburst = dc_wb_awburst;
                end
                SEL_DMA: begin
                    m_vram_awvalid = dma64_awvalid;
                    m_vram_awid    = {SEL_DMA, 2'b00};
                    m_vram_awaddr  = dma64_awaddr;
                    m_vram_awlen   = dma64_awlen;
                    m_vram_awsize  = 3'b011;
                    m_vram_awburst = 2'b01;
                end
                SEL_HOST: begin
                    m_vram_awvalid = host_vram_awvalid;
                    m_vram_awid    = {SEL_HOST, host_vram_awid};
                    m_vram_awaddr  = host_vram_awaddr;
                    m_vram_awlen   = host_vram_awlen;
                    m_vram_awsize  = host_vram_awsize;
                    m_vram_awburst = host_vram_awburst;
                end
                default: begin // SEL_GPU
                    m_vram_awvalid = gpu64_awvalid;
                    m_vram_awid    = {SEL_GPU, 2'b00};
                    m_vram_awaddr  = gpu64_awaddr;
                    m_vram_awlen   = gpu64_awlen;
                    m_vram_awsize  = gpu64_awsize;
                    m_vram_awburst = gpu64_awburst;
                end
            endcase
        end
    end

    wire vram_aw_fire        = m_vram_awvalid && m_vram_awready;
    wire dc_wb_vram_aw       = vram_aw_fire && (vram_aw_sel == SEL_DC);
    assign dma64_awready     = !vram_w_full && m_vram_awready && (vram_aw_sel == SEL_DMA)  && (vram_aw_lock || vram_aw_any);
    assign host_vram_awready = !vram_w_full && m_vram_awready && (vram_aw_sel == SEL_HOST) && (vram_aw_lock || vram_aw_any);
    assign gpu64_awready     = !vram_w_full && m_vram_awready && (vram_aw_sel == SEL_GPU)  && (vram_aw_lock || vram_aw_any);

    // ---- m_vram W-Channel Mux (strictly follows vram_w_fifo head) ----
    always_comb begin
        m_vram_wvalid = 1'b0;
        m_vram_wdata  = 64'd0;
        m_vram_wstrb  = 8'h00;
        m_vram_wlast  = 1'b0;
        if (!vram_w_empty) begin
            case (vram_w_owner)
                SEL_DC: begin
                    m_vram_wvalid = dc_wb_wvalid;
                    m_vram_wdata  = dc_wb_wdata;
                    m_vram_wstrb  = dc_wb_wstrb;
                    m_vram_wlast  = dc_wb_wlast;
                end
                SEL_DMA: begin
                    m_vram_wvalid = dma64_wvalid;
                    m_vram_wdata  = dma64_wdata;
                    m_vram_wstrb  = dma64_wstrb;
                    m_vram_wlast  = dma64_wlast;
                end
                SEL_HOST: begin
                    m_vram_wvalid = host_vram_wvalid;
                    m_vram_wdata  = host_vram_wdata;
                    m_vram_wstrb  = host_vram_wstrb;
                    m_vram_wlast  = host_vram_wlast;
                end
                default: begin // SEL_GPU
                    m_vram_wvalid = gpu64_wvalid;
                    m_vram_wdata  = gpu64_wdata;
                    m_vram_wstrb  = gpu64_wstrb;
                    m_vram_wlast  = gpu64_wlast;
                end
            endcase
        end
    end

    wire vram_w_last_fire   = m_vram_wvalid && m_vram_wready && m_vram_wlast;
    assign dma64_wready     = !vram_w_empty && (vram_w_owner == SEL_DMA)  && m_vram_wready;
    assign host_vram_wready = !vram_w_empty && (vram_w_owner == SEL_HOST) && m_vram_wready;
    assign gpu64_wready     = !vram_w_empty && (vram_w_owner == SEL_GPU)  && m_vram_wready;

    // ---- m_vram B-Channel Demux (by bid[3:2]) ----
    wire vram_b_to_dc   = m_vram_bvalid && (m_vram_bid[3:2] == SEL_DC);
    wire vram_b_to_dma  = m_vram_bvalid && (m_vram_bid[3:2] == SEL_DMA);
    wire vram_b_to_host = m_vram_bvalid && (m_vram_bid[3:2] == SEL_HOST);
    wire vram_b_to_gpu  = m_vram_bvalid && (m_vram_bid[3:2] == SEL_GPU);

    assign dma64_bvalid     = vram_b_to_dma;
    assign dma64_bresp      = m_vram_bresp;
    assign host_vram_bvalid = vram_b_to_host;
    assign host_vram_bid    = m_vram_bid[1:0];
    assign host_vram_bresp  = m_vram_bresp;
    assign gpu64_bvalid     = vram_b_to_gpu;
    assign gpu64_bresp      = m_vram_bresp;

    assign m_vram_bready = (m_vram_bid[3:2] == SEL_DC)   ? dc_wb_bready
                         : (m_vram_bid[3:2] == SEL_DMA)  ? dma64_bready
                         : (m_vram_bid[3:2] == SEL_HOST) ? host_vram_bready
                         : gpu64_bready;

    wire dc_wb_vram_b_fire = vram_b_to_dc && dc_wb_bready;

    // =========================================================================
    // 6. m_sys_mem Write Path (Direct System Memory Writeback for dc_wb)
    // =========================================================================
    assign m_sys_mem_awvalid = dc_wb_to_sys_req;
    assign m_sys_mem_awid    = {SEL_DC, 2'b00};
    assign m_sys_mem_awaddr  = dc_wb_awaddr;
    assign m_sys_mem_awlen   = dc_wb_awlen;
    assign m_sys_mem_awsize  = dc_wb_awsize;
    assign m_sys_mem_awburst = dc_wb_awburst;

    assign m_sys_mem_wvalid  = (dc_wb_sys_w_pending != 6'd0) && dc_wb_wvalid;
    assign m_sys_mem_wdata   = dc_wb_wdata;
    assign m_sys_mem_wstrb   = dc_wb_wstrb;
    assign m_sys_mem_wlast   = dc_wb_wlast;
    assign m_sys_mem_bready  = dc_wb_bready;

    wire dc_wb_sys_aw         = m_sys_mem_awvalid && m_sys_mem_awready;
    wire dc_wb_sys_wlast_fire = m_sys_mem_wvalid && m_sys_mem_wready && m_sys_mem_wlast;
    wire dc_wb_sys_b_fire     = m_sys_mem_bvalid && m_sys_mem_bready;

    // Combine dc_wb AWREADY, WREADY, B channel from active target (mutually exclusive!)
    assign dc_wb_awready = mem_route_wb
                         ? ((dc_wb_vram_inflight == 6'd0) && m_sys_mem_awready)
                         : ((dc_wb_sys_inflight  == 6'd0) && !vram_w_full && m_vram_awready &&
                            (vram_aw_sel == SEL_DC) && (vram_aw_lock || vram_aw_any));

    wire dc_wb_w_on_sys = (dc_wb_sys_w_pending != 6'd0);
    assign dc_wb_wready = dc_wb_w_on_sys
                        ? m_sys_mem_wready
                        : (!vram_w_empty && (vram_w_owner == SEL_DC) && m_vram_wready);

    wire dc_wb_b_from_sys = (dc_wb_sys_inflight != 6'd0);
    assign dc_wb_bvalid   = dc_wb_b_from_sys ? m_sys_mem_bvalid : vram_b_to_dc;
    assign dc_wb_bresp    = dc_wb_b_from_sys ? m_sys_mem_bresp  : m_vram_bresp;

    // Suppress unused signal warnings for Verilator -Wall
    wire unused_ok = &{1'b0,
        m_sys_mem_rid[3:2], m_sys_mem_bid
    };

    // =========================================================================
    // 7. Sequential State Updates (Routing Inflight Guards & Arbiters)
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Routing inflight guards
            dc_rd_vram_inflight   <= 6'd0;
            dc_rd_sys_inflight    <= 6'd0;
            dc_wb_vram_inflight   <= 6'd0;
            dc_wb_sys_inflight    <= 6'd0;
            dc_wb_sys_w_pending   <= 6'd0;

            // Arbiters & W-order FIFO
            vram_ar_lock          <= 1'b0;
            vram_ar_locked_sel    <= SEL_DC;
            vram_ar_rr_ptr        <= SEL_DC;
            vram_aw_lock          <= 1'b0;
            vram_aw_locked_sel    <= SEL_DC;
            vram_aw_rr_ptr        <= SEL_DC;
            vram_w_wr_ptr         <= '0;
            vram_w_rd_ptr         <= '0;
        end else begin
            // -----------------------------------------------------------------
            // Dynamic Runtime Routing In-Flight Counters
            // -----------------------------------------------------------------
            dc_rd_vram_inflight <= dc_rd_vram_inflight
                                 + (dc_rd_vram_ar         ? 6'd1 : 6'd0)
                                 - (dc_rd_vram_rlast_fire ? 6'd1 : 6'd0);

            dc_rd_sys_inflight  <= dc_rd_sys_inflight
                                 + (dc_rd_sys_ar         ? 6'd1 : 6'd0)
                                 - (dc_rd_sys_rlast_fire ? 6'd1 : 6'd0);

            dc_wb_vram_inflight <= dc_wb_vram_inflight
                                 + (dc_wb_vram_aw     ? 6'd1 : 6'd0)
                                 - (dc_wb_vram_b_fire ? 6'd1 : 6'd0);

            dc_wb_sys_inflight  <= dc_wb_sys_inflight
                                 + (dc_wb_sys_aw     ? 6'd1 : 6'd0)
                                 - (dc_wb_sys_b_fire ? 6'd1 : 6'd0);

            dc_wb_sys_w_pending <= dc_wb_sys_w_pending
                                 + (dc_wb_sys_aw         ? 6'd1 : 6'd0)
                                 - (dc_wb_sys_wlast_fire ? 6'd1 : 6'd0);

            // -----------------------------------------------------------------
            // m_vram AR & AW Arbiters (AXI4 valid-stability lock)
            // -----------------------------------------------------------------
            if (vram_ar_fire) begin
                vram_ar_lock   <= 1'b0;
                vram_ar_rr_ptr <= vram_ar_sel + 2'd1;
            end else if (!vram_ar_lock && m_vram_arvalid && !m_vram_arready) begin
                vram_ar_lock       <= 1'b1;
                vram_ar_locked_sel <= vram_ar_sel_comb;
            end

            if (vram_aw_fire) begin
                vram_aw_lock   <= 1'b0;
                vram_aw_rr_ptr <= vram_aw_sel + 2'd1;
                vram_w_fifo[vram_w_wr_ptr[FIFO_AW-1:0]] <= vram_aw_sel;
                vram_w_wr_ptr <= vram_w_wr_ptr + {{FIFO_AW{1'b0}}, 1'b1};
            end else if (!vram_aw_lock && m_vram_awvalid && !m_vram_awready) begin
                vram_aw_lock       <= 1'b1;
                vram_aw_locked_sel <= vram_aw_sel_comb;
            end

            if (vram_w_last_fire) begin
                vram_w_rd_ptr <= vram_w_rd_ptr + {{FIFO_AW{1'b0}}, 1'b1};
            end
        end
    end
endmodule
