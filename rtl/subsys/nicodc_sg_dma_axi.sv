// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_sg_dma_axi.sv
// Vendor-neutral Bidirectional AXI4 Scatter-Gather DMA Engine & Dual-Mode Memory Router.
// Target: ICS55 55nm ASIC / FPGA / Simulation (zero initial blocks, zero vendor attributes).
//
// Features:
//   - Bidirectional 128-bit AXI4 streaming:
//       * DIR_PUSH = 0 (Pull): Host AXI4 (48-bit) -> Local VRAM AXI4 (32-bit)
//       * DIR_PUSH = 1 (Push): Local VRAM AXI4 (32-bit) -> Host AXI4 (48-bit)
//   - 16-byte (128-bit) Scatter-Gather Descriptor format (always fetched from Host AXI4):
//       * word[ 47:  0] : host_addr[47:0]  16-byte aligned Host DMA byte address
//       * word[ 63: 48] : reserved (0)
//       * word[ 95: 64] : vram_addr[31:0]  16-byte aligned Local VRAM byte address
//       * word[119: 96] : len_bytes[23:0]  Transfer length in bytes (multiple of 16)
//       * word[127:120] : flags[7:0]       Reserved (0)
//   - Strict 4 KiB AXI4 boundary splitting on all descriptor, read, and write bursts.
//   - Credit-based 512 x 128-bit (8 KiB) data FIFO built on nicodc_prim_ram_2p + 2-entry skid.
//   - Up to MAX_INFLIGHT_BEATS (256 beats = 4 KiB) pipelined read beats in flight.
//   - 32-bit AXI4-Lite CSR Slave implementing SG_DMA block (0x2100..0x21FF) from nicodc_regs_pkg,
//     exporting mem_route_rd, mem_route_wb, urgent_boost, and dma_irq.

module nicodc_sg_dma_axi #(
    parameter int DATA_FIFO_DEPTH    = 512,
    parameter int DESC_FIFO_DEPTH    = 64,
    parameter int MAX_BURST_BEATS    = 32,   // 32 x 16 B = 512 B (<= 256)
    parameter int MAX_INFLIGHT_BEATS = 256,  // Up to 4 KiB in flight
    parameter int MAX_WR_OUTSTANDING = 16
) (
    input  logic         clk,
    input  logic         rst_n,

    // ---- DFT Controls ----
    input  logic         dft_mbist_en,
    input  logic [2:0]   dft_ema,

    // ---- 32-bit AXI4-Lite CSR Slave (SG_DMA block 0x2100..0x21FF) ----
    input  logic         s_axil_awvalid,
    output logic         s_axil_awready,
    input  logic [15:0]  s_axil_awaddr,
    input  logic         s_axil_wvalid,
    output logic         s_axil_wready,
    input  logic [31:0]  s_axil_wdata,
    input  logic [3:0]   s_axil_wstrb,
    output logic         s_axil_bvalid,
    input  logic         s_axil_bready,
    output logic [1:0]   s_axil_bresp,
    input  logic         s_axil_arvalid,
    output logic         s_axil_arready,
    input  logic [15:0]  s_axil_araddr,
    output logic         s_axil_rvalid,
    input  logic         s_axil_rready,
    output logic [31:0]  s_axil_rdata,
    output logic [1:0]   s_axil_rresp,

    // ---- Exported Memory Routing & Interrupt Outputs ----
    output logic         mem_route_rd,       // 0 = Local VRAM, 1 = Direct System Memory
    output logic         mem_route_wb,       // 0 = Local VRAM, 1 = Direct System Memory
    output logic         urgent_boost,       // 1 = force ARQOS=4'hF for DC reads
    output logic         dma_irq,            // Level-high interrupt (done_sticky && irq_en)

    // ---- 128-bit AXI4 Host Master (48-bit byte address) ----
    output logic         m_axi_host_arvalid,
    input  logic         m_axi_host_arready,
    output logic [3:0]   m_axi_host_arid,
    output logic [47:0]  m_axi_host_araddr,
    output logic [7:0]   m_axi_host_arlen,
    output logic [2:0]   m_axi_host_arsize,
    output logic [1:0]   m_axi_host_arburst,
    input  logic         m_axi_host_rvalid,
    output logic         m_axi_host_rready,
    input  logic [3:0]   m_axi_host_rid,
    input  logic [127:0] m_axi_host_rdata,
    input  logic [1:0]   m_axi_host_rresp,
    input  logic         m_axi_host_rlast,

    output logic         m_axi_host_awvalid,
    input  logic         m_axi_host_awready,
    output logic [3:0]   m_axi_host_awid,
    output logic [47:0]  m_axi_host_awaddr,
    output logic [7:0]   m_axi_host_awlen,
    output logic [2:0]   m_axi_host_awsize,
    output logic [1:0]   m_axi_host_awburst,
    output logic         m_axi_host_wvalid,
    input  logic         m_axi_host_wready,
    output logic [127:0] m_axi_host_wdata,
    output logic [15:0]  m_axi_host_wstrb,
    output logic         m_axi_host_wlast,
    input  logic         m_axi_host_bvalid,
    output logic         m_axi_host_bready,
    input  logic [3:0]   m_axi_host_bid,
    input  logic [1:0]   m_axi_host_bresp,

    // ---- 128-bit AXI4 Local VRAM Master (32-bit byte address) ----
    output logic         m_axi_vram_arvalid,
    input  logic         m_axi_vram_arready,
    output logic [3:0]   m_axi_vram_arid,
    output logic [31:0]  m_axi_vram_araddr,
    output logic [7:0]   m_axi_vram_arlen,
    output logic [2:0]   m_axi_vram_arsize,
    output logic [1:0]   m_axi_vram_arburst,
    input  logic         m_axi_vram_rvalid,
    output logic         m_axi_vram_rready,
    input  logic [3:0]   m_axi_vram_rid,
    input  logic [127:0] m_axi_vram_rdata,
    input  logic [1:0]   m_axi_vram_rresp,
    input  logic         m_axi_vram_rlast,

    output logic         m_axi_vram_awvalid,
    input  logic         m_axi_vram_awready,
    output logic [3:0]   m_axi_vram_awid,
    output logic [31:0]  m_axi_vram_awaddr,
    output logic [7:0]   m_axi_vram_awlen,
    output logic [2:0]   m_axi_vram_awsize,
    output logic [1:0]   m_axi_vram_awburst,
    output logic         m_axi_vram_wvalid,
    input  logic         m_axi_vram_wready,
    output logic [127:0] m_axi_vram_wdata,
    output logic [15:0]  m_axi_vram_wstrb,
    output logic         m_axi_vram_wlast,
    input  logic         m_axi_vram_bvalid,
    output logic         m_axi_vram_bready,
    input  logic [3:0]   m_axi_vram_bid,
    input  logic [1:0]   m_axi_vram_bresp
);
    import nicodc_regs_pkg::*;

    localparam int DATA_AW = $clog2(DATA_FIFO_DEPTH); // 9 for 512
    localparam int DESC_AW = $clog2(DESC_FIFO_DEPTH); // 6 for 64

    // =========================================================================
    // 1. AXI4-Lite CSR Slave (0x2100..0x21FF)
    // =========================================================================
    logic        aw_latched;
    logic [5:0]  aw_word_addr_q;
    logic        w_latched;
    logic [31:0] w_data_q;
    logic [3:0]  w_strb_q;

    logic        reg_irq_en;
    logic        reg_dir_push;
    logic [31:0] reg_desc_addr_lo;
    logic [15:0] reg_desc_addr_hi;
    logic [15:0] reg_desc_count;
    logic        reg_mem_route_rd;
    logic        reg_mem_route_wb;
    logic        reg_urgent_boost;

    logic        start_pulse;
    logic        irq_clr_pulse;
    logic        soft_rst_pulse;

    // Engine status signals fed back to CSR reads
    logic        busy;
    logic        done_sticky;
    logic        err_sticky;
    logic [3:0]  fsm_state_out;
    logic [15:0] descs_done;
    logic [31:0] bytes_done;
    logic [31:0] cycles_last;

    assign mem_route_rd = reg_mem_route_rd;
    assign mem_route_wb = reg_mem_route_wb;
    assign urgent_boost = reg_urgent_boost;
    assign dma_irq      = done_sticky && reg_irq_en;

    assign s_axil_awready = !aw_latched && !s_axil_bvalid;
    assign s_axil_wready  = !w_latched  && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00;
    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;

    wire [47:0] desc_base_addr = {reg_desc_addr_hi, reg_desc_addr_lo};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_latched       <= 1'b0;
            aw_word_addr_q   <= 6'd0;
            w_latched        <= 1'b0;
            w_data_q         <= 32'd0;
            w_strb_q         <= 4'd0;
            s_axil_bvalid    <= 1'b0;
            s_axil_rvalid    <= 1'b0;
            s_axil_rdata     <= 32'd0;

            reg_irq_en       <= 1'b0;
            reg_dir_push     <= 1'b0;
            reg_desc_addr_lo <= 32'd0;
            reg_desc_addr_hi <= 16'd0;
            reg_desc_count   <= 16'd0;
            reg_mem_route_rd <= 1'b0;
            reg_mem_route_wb <= 1'b0;
            reg_urgent_boost <= 1'b0;

            start_pulse      <= 1'b0;
            irq_clr_pulse    <= 1'b0;
            soft_rst_pulse   <= 1'b0;
        end else begin
            // Default: 1-cycle WO command pulses clear automatically
            start_pulse    <= 1'b0;
            irq_clr_pulse  <= 1'b0;
            soft_rst_pulse <= 1'b0;

            // Write address/data capture
            if (s_axil_awvalid && s_axil_awready) begin
                aw_latched     <= 1'b1;
                aw_word_addr_q <= s_axil_awaddr[7:2];
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_latched <= 1'b1;
                w_data_q  <= s_axil_wdata;
                w_strb_q  <= s_axil_wstrb;
            end

            // Write response handshake
            if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
            end

            // Commit write when both AW and W latched
            if (aw_latched && w_latched && !s_axil_bvalid) begin
                aw_latched    <= 1'b0;
                w_latched     <= 1'b0;
                s_axil_bvalid <= 1'b1;

                case (aw_word_addr_q)
                    6'h01: begin // 0x04 DMA_CTRL
                        if (w_strb_q[0]) begin
                            start_pulse    <= w_data_q[NICODC_SG_DMA_DMA_CTRL_START_SHIFT];
                            reg_irq_en     <= w_data_q[NICODC_SG_DMA_DMA_CTRL_IRQ_EN_SHIFT];
                            irq_clr_pulse  <= w_data_q[NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_SHIFT];
                            soft_rst_pulse <= w_data_q[NICODC_SG_DMA_DMA_CTRL_SOFT_RST_SHIFT];
                            reg_dir_push   <= w_data_q[NICODC_SG_DMA_DMA_CTRL_DIR_PUSH_SHIFT];
                        end
                    end
                    6'h03: begin // 0x0C DESC_ADDR_LO
                        if (w_strb_q[0]) reg_desc_addr_lo[7:0]   <= w_data_q[7:0];
                        if (w_strb_q[1]) reg_desc_addr_lo[15:8]  <= w_data_q[15:8];
                        if (w_strb_q[2]) reg_desc_addr_lo[23:16] <= w_data_q[23:16];
                        if (w_strb_q[3]) reg_desc_addr_lo[31:24] <= w_data_q[31:24];
                    end
                    6'h04: begin // 0x10 DESC_ADDR_HI
                        if (w_strb_q[0]) reg_desc_addr_hi[7:0]  <= w_data_q[7:0];
                        if (w_strb_q[1]) reg_desc_addr_hi[15:8] <= w_data_q[15:8];
                    end
                    6'h05: begin // 0x14 DESC_COUNT
                        if (w_strb_q[0]) reg_desc_count[7:0]  <= w_data_q[7:0];
                        if (w_strb_q[1]) reg_desc_count[15:8] <= w_data_q[15:8];
                    end
                    6'h08: begin // 0x20 MEM_ROUTE_CFG
                        if (w_strb_q[0]) begin
                            reg_mem_route_rd <= w_data_q[NICODC_SG_DMA_MEM_ROUTE_CFG_DC_RD_ROUTE_SHIFT];
                            reg_mem_route_wb <= w_data_q[NICODC_SG_DMA_MEM_ROUTE_CFG_DC_WB_ROUTE_SHIFT];
                            reg_urgent_boost <= w_data_q[NICODC_SG_DMA_MEM_ROUTE_CFG_URGENT_BOOST_SHIFT];
                        end
                    end
                    default: ;
                endcase
            end

            // Read channel
            if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end else if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                case (s_axil_araddr[7:2])
                    6'h00: s_axil_rdata <= NICODC_SG_DMA_DMA_ID_RESET; // "NDMA"
                    6'h01: s_axil_rdata <= {27'd0, reg_dir_push, 2'b00, reg_irq_en, 1'b0};
                    6'h02: s_axil_rdata <= {descs_done, 8'd0, fsm_state_out, dma_irq, err_sticky, done_sticky, busy};
                    6'h03: s_axil_rdata <= reg_desc_addr_lo;
                    6'h04: s_axil_rdata <= {16'd0, reg_desc_addr_hi};
                    6'h05: s_axil_rdata <= {16'd0, reg_desc_count};
                    6'h06: s_axil_rdata <= bytes_done;
                    6'h07: s_axil_rdata <= cycles_last;
                    6'h08: s_axil_rdata <= {27'd0, reg_urgent_boost, 2'b00, reg_mem_route_wb, reg_mem_route_rd};
                    default: s_axil_rdata <= 32'd0;
                endcase
            end
        end
    end

    // =========================================================================
    // 2. Top-Level Batch FSM State & Direction Latch
    // =========================================================================
    typedef enum logic [3:0] {
        ST_IDLE         = 4'd0,
        ST_DESC_REQ     = 4'd1,
        ST_DESC_WAIT    = 4'd2,
        ST_STREAM_RUN   = 4'd3,
        ST_STREAM_DRAIN = 4'd4
    } state_t;

    state_t state;
    logic   dir_push_active; // Latched on start_pulse: 0=Pull(Host->VRAM), 1=Push(VRAM->Host)

    assign fsm_state_out = state;
    assign busy          = (state != ST_IDLE);

    logic [47:0] cur_desc_addr;
    logic [15:0] total_descs;
    logic [15:0] fetched_descs;
    logic [5:0]  desc_rx_rem;
    logic [31:0] cycle_cnt;

    // =========================================================================
    // 3. Dual Descriptor FIFOs (64 x 64-bit each via nicodc_prim_ram_2p)
    //    Entry format: {addr[47:4] (44b), len_beats[19:0] (20b)} = 64 bits
    // =========================================================================
    logic [DESC_AW:0] rd_desc_wr_ptr, rd_desc_rd_ptr;
    wire  [DESC_AW:0] rd_desc_cnt   = rd_desc_wr_ptr - rd_desc_rd_ptr;
    wire              rd_desc_empty = (rd_desc_cnt == '0);

    logic [DESC_AW:0] wr_desc_wr_ptr, wr_desc_rd_ptr;
    wire  [DESC_AW:0] wr_desc_cnt   = wr_desc_wr_ptr - wr_desc_rd_ptr;
    wire              wr_desc_empty = (wr_desc_cnt == '0);

    logic        desc_wr_en;
    logic [63:0] rd_desc_wdata;
    logic [63:0] wr_desc_wdata;
    logic        rd_desc_ren;
    logic [63:0] rd_desc_rdata;
    logic        wr_desc_ren;
    logic [63:0] wr_desc_rdata;

    logic        rd_desc_fetching;
    logic        wr_desc_fetching;

    nicodc_prim_ram_2p #(
        .DEPTH         (DESC_FIFO_DEPTH),
        .DATA_W        (64),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("MLAB")
    ) u_rd_desc_ram (
        .wr_clk       (clk),
        .wr_en        (desc_wr_en),
        .wr_addr      (rd_desc_wr_ptr[DESC_AW-1:0]),
        .wr_data      (rd_desc_wdata),
        .rd_clk       (clk),
        .rd_en        (rd_desc_ren),
        .rd_addr      (rd_desc_rd_ptr[DESC_AW-1:0]),
        .rd_data      (rd_desc_rdata),
        .dft_mbist_en (dft_mbist_en),
        .dft_ema      (dft_ema)
    );

    nicodc_prim_ram_2p #(
        .DEPTH         (DESC_FIFO_DEPTH),
        .DATA_W        (64),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("MLAB")
    ) u_wr_desc_ram (
        .wr_clk       (clk),
        .wr_en        (desc_wr_en),
        .wr_addr      (wr_desc_wr_ptr[DESC_AW-1:0]),
        .wr_data      (wr_desc_wdata),
        .rd_clk       (clk),
        .rd_en        (wr_desc_ren),
        .rd_addr      (wr_desc_rd_ptr[DESC_AW-1:0]),
        .rd_data      (wr_desc_rdata),
        .dft_mbist_en (dft_mbist_en),
        .dft_ema      (dft_ema)
    );

    // =========================================================================
    // 4. Credit-Based Data FIFO (512 x 128-bit nicodc_prim_ram_2p + 2-Entry Skid)
    // =========================================================================
    logic [DATA_AW:0] data_wr_ptr, data_rd_ptr;
    wire  [DATA_AW:0] data_ram_cnt   = data_wr_ptr - data_rd_ptr;
    wire              data_ram_empty = (data_ram_cnt == '0);

    logic [127:0] data_ram_rdata;
    logic [127:0] skid_data [0:1];
    logic [1:0]   skid_cnt;
    logic         skid_rd_idx, skid_wr_idx;
    logic         ram_rd_in_flight;

    logic         data_pop;
    logic         stream_r_fire;
    logic [127:0] active_rdata;

    wire [1:0] skid_after_pop = skid_cnt - (data_pop ? 2'd1 : 2'd0);
    wire       ram_can_issue  = !data_ram_empty &&
                                (({1'b0, skid_after_pop} + {2'd0, ram_rd_in_flight}) < 3'd2);

    wire [DATA_AW:0] total_buffered = data_ram_cnt + {{(DATA_AW-1){1'b0}}, skid_cnt} +
                                      {{DATA_AW{1'b0}}, ram_rd_in_flight};

    nicodc_prim_ram_2p #(
        .DEPTH         (DATA_FIFO_DEPTH),
        .DATA_W        (128),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("M20K")
    ) u_data_ram (
        .wr_clk       (clk),
        .wr_en        (stream_r_fire),
        .wr_addr      (data_wr_ptr[DATA_AW-1:0]),
        .wr_data      (active_rdata),
        .rd_clk       (clk),
        .rd_en        (ram_can_issue),
        .rd_addr      (data_rd_ptr[DATA_AW-1:0]),
        .rd_data      (data_ram_rdata),
        .dft_mbist_en (dft_mbist_en),
        .dft_ema      (dft_ema)
    );

    // =========================================================================
    // 5. Internal Unified AXI4 Read & Write Channel Muxes
    // =========================================================================
    // Read channel selection:
    //   Descriptors (ST_DESC_REQ/ST_DESC_WAIT) ALWAYS read from Host AXI4.
    //   Stream data reads from Host when Pull (dir_push_active=0), from VRAM when Push (=1).
    wire rd_on_vram = (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN) && dir_push_active;
    wire wr_on_host = dir_push_active;

    // Registered AR command outputs
    logic        ar_valid_r;
    logic [47:0] ar_addr_r;
    logic [5:0]  ar_beats_r; // 1..MAX_BURST_BEATS

    wire         active_arready = rd_on_vram ? m_axi_vram_arready : m_axi_host_arready;
    wire         active_rvalid  = rd_on_vram ? m_axi_vram_rvalid  : m_axi_host_rvalid;
    wire [1:0]   active_rresp   = rd_on_vram ? m_axi_vram_rresp   : m_axi_host_rresp;
    assign       active_rdata   = rd_on_vram ? m_axi_vram_rdata   : m_axi_host_rdata;

    wire         ar_cmd_fire    = ar_valid_r && active_arready;
    wire         ar_cmd_free    = !ar_valid_r || active_arready;

    wire         desc_r_fire    = (state == ST_DESC_WAIT) && m_axi_host_rvalid;
    assign       stream_r_fire  = (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN) && active_rvalid;

    // Host AXI4 Read outputs
    assign m_axi_host_arvalid = ar_valid_r && !rd_on_vram;
    assign m_axi_host_arid    = 4'd0;
    assign m_axi_host_araddr  = ar_addr_r;
    assign m_axi_host_arlen   = {2'b00, (ar_beats_r - 6'd1)};
    assign m_axi_host_arsize  = 3'b100; // 16 bytes/beat
    assign m_axi_host_arburst = 2'b01;  // INCR
    assign m_axi_host_rready  = !rd_on_vram && (state == ST_DESC_WAIT || state == ST_STREAM_RUN || state == ST_STREAM_DRAIN);

    // VRAM AXI4 Read outputs
    assign m_axi_vram_arvalid = ar_valid_r && rd_on_vram;
    assign m_axi_vram_arid    = 4'd0;
    assign m_axi_vram_araddr  = ar_addr_r[31:0];
    assign m_axi_vram_arlen   = {2'b00, (ar_beats_r - 6'd1)};
    assign m_axi_vram_arsize  = 3'b100; // 16 bytes/beat
    assign m_axi_vram_arburst = 2'b01;  // INCR
    assign m_axi_vram_rready  = rd_on_vram && (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN);

    // =========================================================================
    // 6. Read Engine & Credit / In-Flight Tracking
    // =========================================================================
    logic [DATA_AW:0] data_credits;
    logic [DATA_AW:0] inflight_data_beats;

    logic        rd_active;
    logic [47:4] rd_addr_q;
    logic [19:0] rd_rem_beats;

    wire [8:0]  rd_beats_to_4k = 9'd256 - {1'b0, rd_addr_q[11:4]};
    wire [19:0] rd_lim_4k      = (rd_rem_beats < {11'd0, rd_beats_to_4k}) ?
                                  rd_rem_beats : {11'd0, rd_beats_to_4k};
    wire [5:0]  rd_burst_cand  = (rd_lim_4k > MAX_BURST_BEATS[19:0]) ?
                                  MAX_BURST_BEATS[5:0] : rd_lim_4k[5:0];

    wire        rd_has_credit  = (data_credits >= {{(DATA_AW-5){1'b0}}, rd_burst_cand});
    wire        rd_has_flight  = ((inflight_data_beats + {{(DATA_AW-5){1'b0}}, rd_burst_cand})
                                  <= MAX_INFLIGHT_BEATS[DATA_AW:0]);

    wire        data_rd_issue  = (state == ST_STREAM_RUN) && rd_active && ar_cmd_free &&
                                 rd_has_credit && rd_has_flight && (rd_burst_cand != 6'd0);

    // Descriptor batch burst calculation (clamped to 4 KiB & MAX_BURST_BEATS)
    wire [15:0] desc_rem_all    = total_descs - fetched_descs;
    wire [8:0]  desc_to_4k      = 9'd256 - {1'b0, cur_desc_addr[11:4]};
    wire [15:0] desc_lim_4k     = (desc_rem_all < {7'd0, desc_to_4k}) ?
                                   desc_rem_all : {7'd0, desc_to_4k};
    wire [5:0]  desc_burst_cand = (desc_lim_4k > MAX_BURST_BEATS[15:0]) ?
                                   MAX_BURST_BEATS[5:0] : desc_lim_4k[5:0];

    // Descriptor unpack wires during ST_DESC_WAIT
    wire [47:0] rx_host_addr = m_axi_host_rdata[47:0];
    wire [31:0] rx_vram_addr = m_axi_host_rdata[95:64];
    wire [23:0] rx_len_bytes = m_axi_host_rdata[119:96];
    wire        rx_misalign  = (rx_host_addr[3:0] != 4'd0) ||
                               (rx_vram_addr[3:0] != 4'd0) ||
                               (rx_len_bytes[3:0] != 4'd0);
    wire [19:0] rx_len_beats = rx_len_bytes[23:4];
    wire        rx_rresp_err = (m_axi_host_rresp != 2'b00);

    assign desc_wr_en    = desc_r_fire && !rx_misalign && !rx_rresp_err && !err_sticky && (rx_len_beats != 20'd0);
    assign rd_desc_wdata = dir_push_active ? {16'd0, rx_vram_addr[31:4], rx_len_beats}
                                           : {rx_host_addr[47:4], rx_len_beats};
    assign wr_desc_wdata = dir_push_active ? {rx_host_addr[47:4], rx_len_beats}
                                           : {16'd0, rx_vram_addr[31:4], rx_len_beats};

    assign rd_desc_ren = (state == ST_STREAM_RUN) && !rd_active && !rd_desc_fetching && !rd_desc_empty;

    // =========================================================================
    // 7. AXI4 Write Sub-Engine (AW, W, B independent channels, store-and-forward)
    // =========================================================================
    logic        wr_desc_active;
    logic [47:4] wr_addr_q;
    logic [19:0] wr_rem_beats;

    logic        wr_aw_pending;
    logic [47:4] wr_aw_addr_q;
    logic [5:0]  wr_aw_beats_q;

    logic        wr_w_active;
    logic [5:0]  wr_w_rem;
    logic [4:0]  wr_b_inflight;

    wire [5:0] wr_cand_max = (wr_rem_beats > MAX_BURST_BEATS[19:0]) ?
                              MAX_BURST_BEATS[5:0] : wr_rem_beats[5:0];
    wire [8:0] wr_to_4k    = 9'd256 - {1'b0, wr_addr_q[11:4]};
    wire [5:0] wr_cand_4k  = ({3'd0, wr_cand_max} > wr_to_4k) ?
                              wr_to_4k[5:0] : wr_cand_max;

    wire wr_can_start = (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN) &&
                        wr_desc_active && !wr_aw_pending && !wr_w_active &&
                        (wr_b_inflight < MAX_WR_OUTSTANDING[4:0]) &&
                        (skid_cnt != 2'd0) && (wr_cand_4k != 6'd0) &&
                        (total_buffered >= {{(DATA_AW-5){1'b0}}, wr_cand_4k});

    assign wr_desc_ren = (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN) &&
                         !wr_desc_active && !wr_desc_fetching && !wr_desc_empty;

    wire active_awready = wr_on_host ? m_axi_host_awready : m_axi_vram_awready;
    wire active_wready  = wr_on_host ? m_axi_host_wready  : m_axi_vram_wready;
    wire active_bvalid  = wr_on_host ? m_axi_host_bvalid  : m_axi_vram_bvalid;
    wire [1:0] active_bresp = wr_on_host ? m_axi_host_bresp : m_axi_vram_bresp;

    wire wr_aw_fire   = wr_aw_pending && active_awready;
    wire wr_w_valid   = wr_w_active && (skid_cnt != 2'd0);
    wire wr_w_fire    = wr_w_valid && active_wready;
    wire wr_w_last    = (wr_w_rem == 6'd1);
    wire wr_b_fire    = active_bvalid; // bready is always 1 when expecting B

    assign data_pop = wr_w_fire;

    // Host AXI4 Write outputs (active when Push: wr_on_host=1)
    assign m_axi_host_awvalid = wr_aw_pending && wr_on_host;
    assign m_axi_host_awid    = 4'd0;
    assign m_axi_host_awaddr  = {wr_aw_addr_q, 4'b0000};
    assign m_axi_host_awlen   = {2'b00, (wr_aw_beats_q - 6'd1)};
    assign m_axi_host_awsize  = 3'b100; // 16 bytes/beat
    assign m_axi_host_awburst = 2'b01;  // INCR
    assign m_axi_host_wvalid  = wr_w_valid && wr_on_host;
    assign m_axi_host_wdata   = skid_data[skid_rd_idx];
    assign m_axi_host_wstrb   = 16'hFFFF;
    assign m_axi_host_wlast   = wr_w_last;
    assign m_axi_host_bready  = wr_on_host;

    // VRAM AXI4 Write outputs (active when Pull: wr_on_host=0)
    assign m_axi_vram_awvalid = wr_aw_pending && !wr_on_host;
    assign m_axi_vram_awid    = 4'd0;
    assign m_axi_vram_awaddr  = {wr_aw_addr_q[31:4], 4'b0000};
    assign m_axi_vram_awlen   = {2'b00, (wr_aw_beats_q - 6'd1)};
    assign m_axi_vram_awsize  = 3'b100; // 16 bytes/beat
    assign m_axi_vram_awburst = 2'b01;  // INCR
    assign m_axi_vram_wvalid  = wr_w_valid && !wr_on_host;
    assign m_axi_vram_wdata   = skid_data[skid_rd_idx];
    assign m_axi_vram_wstrb   = 16'hFFFF;
    assign m_axi_vram_wlast   = wr_w_last;
    assign m_axi_vram_bready  = !wr_on_host;

    // Suppress unused signal warnings for Verilator -Wall
    wire unused_ok = &{1'b0,
        s_axil_awaddr[15:8], s_axil_awaddr[1:0],
        s_axil_araddr[15:8], s_axil_araddr[1:0],
        m_axi_host_rid, m_axi_host_rlast, m_axi_host_bid,
        m_axi_vram_rid, m_axi_vram_rlast, m_axi_vram_bid,
        m_axi_host_rdata[63:48], m_axi_host_rdata[127:120]
    };

    // =========================================================================
    // 8. Sequential Logic
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state               <= ST_IDLE;
            dir_push_active     <= 1'b0;
            done_sticky         <= 1'b0;
            err_sticky          <= 1'b0;
            descs_done          <= 16'd0;
            bytes_done          <= 32'd0;
            cycles_last         <= 32'd0;
            cycle_cnt           <= 32'd0;
            cur_desc_addr       <= 48'd0;
            total_descs         <= 16'd0;
            fetched_descs       <= 16'd0;
            desc_rx_rem         <= 6'd0;

            rd_desc_wr_ptr      <= '0;
            rd_desc_rd_ptr      <= '0;
            wr_desc_wr_ptr      <= '0;
            wr_desc_rd_ptr      <= '0;
            rd_desc_fetching    <= 1'b0;
            wr_desc_fetching    <= 1'b0;

            data_wr_ptr         <= '0;
            data_rd_ptr         <= '0;
            skid_data[0]        <= 128'd0;
            skid_data[1]        <= 128'd0;
            skid_cnt            <= 2'd0;
            skid_rd_idx         <= 1'b0;
            skid_wr_idx         <= 1'b0;
            ram_rd_in_flight    <= 1'b0;

            data_credits        <= DATA_FIFO_DEPTH[DATA_AW:0];
            inflight_data_beats <= '0;

            ar_valid_r          <= 1'b0;
            ar_addr_r           <= 48'd0;
            ar_beats_r          <= 6'd1;

            rd_active           <= 1'b0;
            rd_addr_q           <= '0;
            rd_rem_beats        <= 20'd0;

            wr_desc_active      <= 1'b0;
            wr_addr_q           <= '0;
            wr_rem_beats        <= 20'd0;
            wr_aw_pending       <= 1'b0;
            wr_aw_addr_q        <= '0;
            wr_aw_beats_q       <= 6'd1;
            wr_w_active         <= 1'b0;
            wr_w_rem            <= 6'd0;
            wr_b_inflight       <= 5'd0;
        end else if (soft_rst_pulse) begin
            state               <= ST_IDLE;
            done_sticky         <= 1'b0;
            err_sticky          <= 1'b0;
            rd_desc_wr_ptr      <= '0;
            rd_desc_rd_ptr      <= '0;
            wr_desc_wr_ptr      <= '0;
            wr_desc_rd_ptr      <= '0;
            rd_desc_fetching    <= 1'b0;
            wr_desc_fetching    <= 1'b0;
            data_wr_ptr         <= '0;
            data_rd_ptr         <= '0;
            skid_cnt            <= 2'd0;
            skid_rd_idx         <= 1'b0;
            skid_wr_idx         <= 1'b0;
            ram_rd_in_flight    <= 1'b0;
            data_credits        <= DATA_FIFO_DEPTH[DATA_AW:0];
            inflight_data_beats <= '0;
            ar_valid_r          <= 1'b0;
            rd_active           <= 1'b0;
            wr_desc_active      <= 1'b0;
            wr_aw_pending       <= 1'b0;
            wr_w_active         <= 1'b0;
            wr_w_rem            <= 6'd0;
            wr_b_inflight       <= 5'd0;
        end else begin
            // Clear sticky flags on SW IRQ_CLR
            if (irq_clr_pulse) begin
                done_sticky <= 1'b0;
                err_sticky  <= 1'b0;
            end

            // Cycle counter while busy
            if (state != ST_IDLE) begin
                cycle_cnt <= cycle_cnt + 32'd1;
            end

            // Clear AR valid once accepted (may be re-asserted below)
            if (ar_cmd_fire) begin
                ar_valid_r <= 1'b0;
            end

            // Clear AW pending once accepted (may be re-asserted below)
            if (wr_aw_fire) begin
                wr_aw_pending <= 1'b0;
            end

            // Track B responses & bus errors
            if (wr_b_fire && (active_bresp != 2'b00)) begin
                err_sticky <= 1'b1;
            end
            wr_b_inflight <= wr_b_inflight + (wr_can_start ? 5'd1 : 5'd0)
                                           - (wr_b_fire    ? 5'd1 : 5'd0);

            // -----------------------------------------------------------------
            // Data FIFO 2P-SRAM Read -> 2-Entry Skid Buffer
            // -----------------------------------------------------------------
            ram_rd_in_flight <= ram_can_issue;
            if (ram_can_issue) begin
                data_rd_ptr <= data_rd_ptr + {{DATA_AW{1'b0}}, 1'b1};
            end

            case ({ram_rd_in_flight, data_pop})
                2'b10: begin
                    skid_data[skid_wr_idx] <= data_ram_rdata;
                    skid_wr_idx            <= ~skid_wr_idx;
                    skid_cnt               <= skid_cnt + 2'd1;
                end
                2'b01: begin
                    skid_rd_idx <= ~skid_rd_idx;
                    skid_cnt    <= skid_cnt - 2'd1;
                end
                2'b11: begin
                    skid_data[skid_wr_idx] <= data_ram_rdata;
                    skid_wr_idx            <= ~skid_wr_idx;
                    skid_rd_idx            <= ~skid_rd_idx;
                end
                default: ;
            endcase

            // -----------------------------------------------------------------
            // Data FIFO Writes, Credits, & In-Flight Read Counters
            // -----------------------------------------------------------------
            if (stream_r_fire) begin
                data_wr_ptr <= data_wr_ptr + {{DATA_AW{1'b0}}, 1'b1};
                if (active_rresp != 2'b00) begin
                    err_sticky <= 1'b1;
                end
            end

            data_credits <= data_credits
                          - (data_rd_issue ? {{(DATA_AW-5){1'b0}}, rd_burst_cand} : '0)
                          + (data_pop      ? {{DATA_AW{1'b0}}, 1'b1} : '0);

            inflight_data_beats <= inflight_data_beats
                                 + (data_rd_issue ? {{(DATA_AW-5){1'b0}}, rd_burst_cand} : '0)
                                 - (stream_r_fire ? {{DATA_AW{1'b0}}, 1'b1} : '0);

            // -----------------------------------------------------------------
            // Write Data Beat Tracking
            // -----------------------------------------------------------------
            if (wr_w_fire) begin
                bytes_done <= bytes_done + 32'd16;
                if (wr_w_rem == 6'd1) begin
                    wr_w_active <= 1'b0;
                    wr_w_rem    <= 6'd0;
                end else begin
                    wr_w_rem    <= wr_w_rem - 6'd1;
                end
            end

            // -----------------------------------------------------------------
            // Write Descriptor Fetch & Burst Launcher
            // -----------------------------------------------------------------
            if (wr_desc_ren) begin
                wr_desc_rd_ptr   <= wr_desc_rd_ptr + {{DESC_AW{1'b0}}, 1'b1};
                wr_desc_fetching <= 1'b1;
            end else if (wr_desc_fetching) begin
                wr_desc_fetching <= 1'b0;
                wr_addr_q        <= wr_desc_rdata[63:20];
                wr_rem_beats     <= wr_desc_rdata[19:0];
                wr_desc_active   <= (wr_desc_rdata[19:0] != 20'd0);
            end else if (wr_can_start) begin
                wr_aw_pending <= 1'b1;
                wr_aw_addr_q  <= wr_addr_q;
                wr_aw_beats_q <= wr_cand_4k;
                wr_w_active   <= 1'b1;
                wr_w_rem      <= wr_cand_4k;
                wr_addr_q     <= wr_addr_q + {{38{1'b0}}, wr_cand_4k};
                if (wr_rem_beats == {14'd0, wr_cand_4k}) begin
                    wr_rem_beats   <= 20'd0;
                    wr_desc_active <= 1'b0;
                    descs_done     <= descs_done + 16'd1;
                end else begin
                    wr_rem_beats   <= wr_rem_beats - {14'd0, wr_cand_4k};
                end
            end

            // -----------------------------------------------------------------
            // Read Descriptor 2P-SRAM 1-Cycle Fetch Pipe
            // -----------------------------------------------------------------
            if (rd_desc_ren) begin
                rd_desc_rd_ptr   <= rd_desc_rd_ptr + {{DESC_AW{1'b0}}, 1'b1};
                rd_desc_fetching <= 1'b1;
            end else if (rd_desc_fetching) begin
                rd_desc_fetching <= 1'b0;
                rd_addr_q        <= rd_desc_rdata[63:20];
                rd_rem_beats     <= rd_desc_rdata[19:0];
                rd_active        <= (rd_desc_rdata[19:0] != 20'd0);
            end

            // -----------------------------------------------------------------
            // Main Batch FSM
            // -----------------------------------------------------------------
            case (state)
                ST_IDLE: begin
                    if (start_pulse) begin
                        done_sticky     <= 1'b0;
                        err_sticky      <= 1'b0;
                        descs_done      <= 16'd0;
                        bytes_done      <= 32'd0;
                        cycle_cnt       <= 32'd0;
                        dir_push_active <= reg_dir_push;

                        if (reg_desc_count == 16'd0 || desc_base_addr[3:0] != 4'd0) begin
                            err_sticky  <= 1'b1;
                            done_sticky <= 1'b1;
                            cycles_last <= 32'd0;
                        end else begin
                            cur_desc_addr <= desc_base_addr;
                            total_descs   <= reg_desc_count;
                            fetched_descs <= 16'd0;
                            state         <= ST_DESC_REQ;
                        end
                    end
                end

                ST_DESC_REQ: begin
                    if (ar_cmd_free && (desc_burst_cand != 6'd0)) begin
                        ar_valid_r    <= 1'b1;
                        ar_addr_r     <= cur_desc_addr;
                        ar_beats_r    <= desc_burst_cand;
                        desc_rx_rem   <= desc_burst_cand;
                        cur_desc_addr <= cur_desc_addr + {38'd0, desc_burst_cand, 4'b0000};
                        fetched_descs <= fetched_descs + {10'd0, desc_burst_cand};
                        state         <= ST_DESC_WAIT;
                    end
                end

                ST_DESC_WAIT: begin
                    if (desc_r_fire) begin
                        if (rx_misalign || rx_rresp_err) begin
                            err_sticky <= 1'b1;
                        end else if (!err_sticky && (rx_len_beats != 20'd0)) begin
                            rd_desc_wr_ptr <= rd_desc_wr_ptr + {{DESC_AW{1'b0}}, 1'b1};
                            wr_desc_wr_ptr <= wr_desc_wr_ptr + {{DESC_AW{1'b0}}, 1'b1};
                        end else if (!err_sticky) begin
                            descs_done <= descs_done + 16'd1;
                        end

                        if (desc_rx_rem == 6'd1) begin
                            desc_rx_rem <= 6'd0;
                            state       <= ST_STREAM_RUN;
                        end else begin
                            desc_rx_rem <= desc_rx_rem - 6'd1;
                        end
                    end
                end

                ST_STREAM_RUN: begin
                    if (data_rd_issue) begin
                        ar_valid_r <= 1'b1;
                        ar_addr_r  <= {rd_addr_q, 4'b0000};
                        ar_beats_r <= rd_burst_cand;
                        rd_addr_q  <= rd_addr_q + {{38{1'b0}}, rd_burst_cand};
                        if (rd_rem_beats == {14'd0, rd_burst_cand}) begin
                            rd_rem_beats <= 20'd0;
                            rd_active    <= 1'b0;
                        end else begin
                            rd_rem_beats <= rd_rem_beats - {14'd0, rd_burst_cand};
                        end
                    end else if (!rd_active && !rd_desc_fetching && rd_desc_empty && !ar_valid_r) begin
                        state <= ST_STREAM_DRAIN;
                    end
                end

                ST_STREAM_DRAIN: begin
                    if (!ar_valid_r &&
                        (inflight_data_beats == '0) &&
                        wr_desc_empty && !wr_desc_fetching && !wr_desc_active &&
                        !wr_aw_pending && !wr_w_active && (wr_b_inflight == 5'd0) &&
                        data_ram_empty && !ram_rd_in_flight && (skid_cnt == 2'd0)) begin
                        if (err_sticky || (fetched_descs >= total_descs)) begin
                            done_sticky <= 1'b1;
                            cycles_last <= cycle_cnt;
                            state       <= ST_IDLE;
                        end else begin
                            state <= ST_DESC_REQ;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
