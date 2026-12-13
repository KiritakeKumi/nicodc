// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_pull_dma.sv
// PCIe Gen3 x4 Bus-Master Scatter-Gather Pull DMA Engine for Microsoft 1768 (Arria 10).
// Streams linear/tiled framebuffers from Host System RAM (dma-buf sg_table) via
// altera_pcie_a10_hip 128-bit 48-bit-addressed TXS port directly into TOP DDR4 EMIF.
//
// Clock domain: pcie_coreclk (250 MHz, 128-bit -> 4.0 GB/s interface peak).
//
// 16-byte (128-bit) Scatter-Gather Descriptor format in Host RAM (little-endian):
//   word[ 47:  0] : src_addr[47:0]   Host DMA byte address (16-byte aligned)
//   word[ 63: 48] : reserved (0)
//   word[ 95: 64] : dst_addr[31:0]   Local DDR4 VRAM byte offset (16-byte aligned, bits [30:0] used)
//   word[119: 96] : len_bytes[23:0]  Transfer length in bytes (multiple of 16, up to 16 MiB - 16)
//   word[127:120] : flags[7:0]       Reserved (0)
//
// Hardware invariants:
//   - Never crosses a 4 KiB PCIe address boundary on descriptor or data reads.
//   - Max TXS burst = 32 beats (512 B); max DDR write burst = 32 beats (512 B).
//   - Credit-based 512 x 128-bit (8 KiB, M20K) data FIFO guarantees zero dropped TXS completions.
//   - Store-and-forward write burst gating guarantees zero mid-burst bubbles on DDR4 EMIF.
//   - Pipelines up to MAX_INFLIGHT_BEATS (256 beats = 4 KiB) of TXS read requests to hide PCIe RTT.

module nicodc_pull_dma #(
    parameter int DATA_FIFO_DEPTH    = 512, // 512 x 128-bit = 8 KiB (4x M20K)
    parameter int DESC_FIFO_DEPTH    = 64,  // 64 x 128-bit descriptors per batch
    parameter int MAX_TXS_BURST      = 32,  // 32 x 16 B = 512 B (6-bit burstcount)
    parameter int MAX_DDR_BURST      = 32,  // 32 x 16 B = 512 B (6-bit burstcount)
    parameter int MAX_INFLIGHT_BEATS = 256  // Up to 4 KiB of pipelined TXS reads in flight
) (
    input  logic         clk,               // pcie_coreclk (250 MHz)
    input  logic         rst_n,             // pcie_app_nreset

    // Control / Configuration (pcie_coreclk domain, synced from Shell CSR)
    input  logic         start_pulse,       // 1-cycle start kick
    input  logic         irq_clr_pulse,     // 1-cycle clear done/err/irq sticky flags
    input  logic         soft_rst_pulse,    // 1-cycle synchronous FSM/FIFO reset
    input  logic         irq_en,            // 1 = assert dma_irq when done_sticky=1
    input  logic [47:0]  desc_base_addr,    // 16-byte aligned Host DMA address of SG array
    input  logic [15:0]  desc_count,        // Number of 16-byte descriptors (1..65535)

    // Status / Telemetry (pcie_coreclk domain)
    output logic         busy,
    output logic         done_sticky,
    output logic         err_sticky,
    output logic         dma_irq,           // Level-high MSI interrupt request (pcie_rxm_irq[1])
    output logic [3:0]   fsm_state_out,
    output logic [15:0]  descs_done,
    output logic [31:0]  bytes_done,
    output logic [31:0]  cycles_last,

    // PCIe HIP TXS Avalon-MM Master (128-bit Read-Only, 48-bit direct byte address)
    output logic [47:0]  txs_address,
    output logic         txs_chipselect,
    output logic [15:0]  txs_byteenable,
    output logic         txs_read,
    output logic         txs_write,
    output logic [127:0] txs_writedata,
    output logic [5:0]   txs_burstcount,
    input  logic [127:0] txs_readdata,
    input  logic         txs_readdatavalid,
    input  logic         txs_waitrequest,

    // Local TOP DDR4 Avalon-MM Write Master (128-bit Write-Only, 31-bit byte address)
    output logic [30:0]  ddr_address,
    output logic         ddr_write,
    output logic [127:0] ddr_writedata,
    output logic [15:0]  ddr_byteenable,
    output logic [5:0]   ddr_burstcount,
    input  logic         ddr_waitrequest
);
    localparam int DATA_AW = $clog2(DATA_FIFO_DEPTH); // 9
    localparam int DESC_AW = $clog2(DESC_FIFO_DEPTH); // 6

    // Fixed unused TXS write outputs
    assign txs_write      = 1'b0;
    assign txs_writedata  = 128'd0;
    assign txs_byteenable = 16'hFFFF;
    assign txs_chipselect = txs_read;
    assign ddr_byteenable = 16'hFFFF;

    // =========================================================================
    // 1. Top-Level Batch FSM
    // =========================================================================
    typedef enum logic [3:0] {
        ST_IDLE           = 4'd0,
        ST_DESC_REQ       = 4'd1,
        ST_DESC_WAIT      = 4'd2,
        ST_STREAM_RUN     = 4'd3,
        ST_STREAM_DRAIN   = 4'd4
    } state_t;

    state_t state;
    assign fsm_state_out = state;
    assign busy          = (state != ST_IDLE);
    assign dma_irq       = done_sticky && irq_en;

    logic [47:0] cur_desc_addr;
    logic [15:0] total_descs;
    logic [15:0] fetched_descs;
    logic [5:0]  desc_rx_rem;
    logic [31:0] cycle_cnt;

    // =========================================================================
    // 2. Dual Descriptor FIFOs (64-deep: one for TXS reader, one for DDR writer)
    // =========================================================================
    // Read-side descriptor entry: {src_addr[47:4] (44b), len_beats[19:0] (20b)} = 64 bits
    (* ramstyle = "MLAB" *) logic [63:0] rd_desc_mem [0:DESC_FIFO_DEPTH-1];
    logic [DESC_AW:0] rd_desc_wr_ptr, rd_desc_rd_ptr;
    wire [DESC_AW:0]  rd_desc_cnt   = rd_desc_wr_ptr - rd_desc_rd_ptr;
    wire              rd_desc_empty = (rd_desc_cnt == 0);

    // Write-side descriptor entry: {dst_addr[30:4] (27b), len_beats[19:0] (20b)} = 47 bits
    (* ramstyle = "MLAB" *) logic [46:0] wr_desc_mem [0:DESC_FIFO_DEPTH-1];
    logic [DESC_AW:0] wr_desc_wr_ptr, wr_desc_rd_ptr;
    wire [DESC_AW:0]  wr_desc_cnt   = wr_desc_wr_ptr - wr_desc_rd_ptr;
    wire              wr_desc_empty = (wr_desc_cnt == 0);

    // =========================================================================
    // 3. Data FIFO (512 x 128-bit M20K) + Registered Show-Ahead Output Stage
    // =========================================================================
    (* ramstyle = "M20K" *) logic [127:0] data_mem [0:DATA_FIFO_DEPTH-1];
    logic [DATA_AW:0] data_wr_ptr, data_rd_ptr;
    wire [DATA_AW:0]  data_ram_cnt = data_wr_ptr - data_rd_ptr;
    wire              data_ram_empty = (data_ram_cnt == 0);

    // 1-word output register for clean 250 MHz timing from M20K to DDR4 bridge
    logic         out_buf_valid;
    logic [127:0] out_buf_data;
    logic         ram_rd_valid_q; // 1-cycle M20K read latency pipe

    // Actually, for 100% bubble-free 1-beat/cycle sustained DDR4 writes at 250 MHz,
    // use a standard 2-entry skid buffer in front of M20K read port!
    logic [127:0] m20k_rdata;
    logic [127:0] skid_data [0:1];
    logic [1:0]   skid_cnt; // 0, 1, or 2 valid words in skid buffer
    logic         skid_rd_idx, skid_wr_idx;
    logic         m20k_rd_in_flight;

    wire          data_pop;
    wire [DATA_AW:0] total_avail_data = data_ram_cnt + {{(DATA_AW-1){1'b0}}, skid_cnt} +
                                        {{DATA_AW{1'b0}}, m20k_rd_in_flight};
    // Number of words ready in skid + RAM (actually for burst start, check data_ram_cnt + skid_cnt)
    wire [DATA_AW:0] data_fifo_cnt    = data_ram_cnt + {{(DATA_AW-1){1'b0}}, skid_cnt};

    // Issue M20K read whenever RAM has data and skid buffer + in-flight has room (<= 1 + data_pop)
    wire [1:0] skid_after_pop = skid_cnt - (data_pop ? 2'd1 : 2'd0);
    wire       m20k_can_issue = !data_ram_empty &&
                                (({1'b0, skid_after_pop} + {2'd0, m20k_rd_in_flight}) < 3'd2);

    // =========================================================================
    // 4. Credit & In-Flight Read Tracking
    // =========================================================================
    // Total reserved slots in Data FIFO = data_fifo_cnt + m20k_rd_in_flight + inflight_data_beats
    // We maintain data_credits directly: init = DATA_FIFO_DEPTH, -req_beats on TXS data req, +1 on data_pop
    logic [DATA_AW:0] data_credits;
    logic [DATA_AW:0] inflight_data_beats;

    // =========================================================================
    // 5. TXS Data Reader Sub-Engine (runs in ST_STREAM_RUN)
    // =========================================================================
    logic        rd_active;
    logic [47:4] rd_addr_q;      // 16-byte word address
    logic [19:0] rd_rem_beats;   // remaining 16-byte beats for current descriptor

    // Burst calculation for current data descriptor (clamped to 4 KiB boundary & MAX_TXS_BURST)
    wire [8:0]  rd_beats_to_4k = 9'd256 - {1'b0, rd_addr_q[11:4]}; // 1..256 beats to next 4 KiB
    wire [19:0] rd_lim_4k      = (rd_rem_beats < {11'd0, rd_beats_to_4k}) ?
                                  rd_rem_beats : {11'd0, rd_beats_to_4k};
    wire [5:0]  rd_burst_cand  = (rd_lim_4k > MAX_TXS_BURST[19:0]) ?
                                  MAX_TXS_BURST[5:0] : rd_lim_4k[5:0];

    wire        rd_has_credit  = (data_credits >= {{(DATA_AW-5){1'b0}}, rd_burst_cand});
    wire        rd_has_flight  = ((inflight_data_beats + {{(DATA_AW-5){1'b0}}, rd_burst_cand})
                                  <= MAX_INFLIGHT_BEATS[DATA_AW:0]);

    // Descriptor batch burst calculation (clamped to 4 KiB boundary & MAX_TXS_BURST & free desc FIFO)
    wire [15:0] desc_rem_all   = total_descs - fetched_descs;
    wire [8:0]  desc_to_4k     = 9'd256 - {1'b0, cur_desc_addr[11:4]};
    wire [15:0] desc_lim_4k    = (desc_rem_all < {7'd0, desc_to_4k}) ?
                                  desc_rem_all : {7'd0, desc_to_4k};
    wire [5:0]  desc_burst_cand = (desc_lim_4k > MAX_TXS_BURST[15:0]) ?
                                   MAX_TXS_BURST[5:0] : desc_lim_4k[5:0];

    // Registered TXS command output for clean 250 MHz timing
    logic        txs_read_r;
    logic [47:0] txs_addr_r;
    logic [5:0]  txs_bcnt_r;

    assign txs_read       = txs_read_r;
    assign txs_address    = txs_addr_r;
    assign txs_burstcount = txs_bcnt_r;

    wire txs_cmd_fire = txs_read_r && !txs_waitrequest;
    wire txs_cmd_free = !txs_read_r || !txs_waitrequest;

    // =========================================================================
    // 6. DDR4 Write Burst Sub-Engine (runs in ST_STREAM_RUN / ST_STREAM_DRAIN)
    // =========================================================================
    logic        wr_desc_active;
    logic [30:4] wr_addr_q;      // 16-byte aligned DDR4 address
    logic [19:0] wr_rem_beats;

    logic        wr_burst_active;
    logic [30:4] wr_burst_addr;
    logic [5:0]  wr_burst_cnt_reg;
    logic [5:0]  wr_burst_rem;

    // Calculate next DDR write burst (store-and-forward: only start when skid+RAM >= burst)
    wire [5:0] wr_cand_max   = (wr_rem_beats > MAX_DDR_BURST[19:0]) ?
                                MAX_DDR_BURST[5:0] : wr_rem_beats[5:0];
    // Don't cross 4 KiB boundary on DDR writes either (keeps EMIF row efficiency clean)
    wire [8:0] wr_to_4k      = 9'd256 - {1'b0, wr_addr_q[11:4]};
    wire [5:0] wr_cand_4k    = ({3'd0, wr_cand_max} > wr_to_4k) ?
                                wr_to_4k[5:0] : wr_cand_max;
    // Wait until either full wr_cand_4k beats are buffered OR reader is idle & remaining data buffered
    wire       wr_can_start  = wr_desc_active && !wr_burst_active && (skid_cnt != 2'd0) &&
                               (wr_cand_4k != 6'd0) &&
                               (data_fifo_cnt >= {{(DATA_AW-5){1'b0}}, wr_cand_4k});

    assign ddr_write      = wr_burst_active && (skid_cnt != 2'd0);
    assign ddr_address    = {wr_burst_addr, 4'b0000};
    assign ddr_burstcount = wr_burst_cnt_reg;
    assign ddr_writedata  = skid_data[skid_rd_idx];

    wire ddr_beat_fire = ddr_write && !ddr_waitrequest;
    assign data_pop    = ddr_beat_fire;

    // Unused helper signal warning suppression
    wire unused_ok = &{1'b0, total_avail_data, out_buf_valid, out_buf_data, ram_rd_valid_q};

    // =========================================================================
    // 7. Descriptor Unpack Wires (during ST_DESC_WAIT)
    // =========================================================================
    wire [47:0] rx_src_addr  = txs_readdata[47:0];
    wire [31:0] rx_dst_addr  = txs_readdata[95:64];
    wire [23:0] rx_len_bytes = txs_readdata[119:96];
    wire        rx_misalign  = (rx_src_addr[3:0] != 4'd0) ||
                               (rx_dst_addr[3:0] != 4'd0) ||
                               rx_dst_addr[31] ||
                               (rx_len_bytes[3:0] != 4'd0);
    wire [19:0] rx_len_beats = rx_len_bytes[23:4];

    // =========================================================================
    // 8. Sequential Logic
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state               <= ST_IDLE;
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

            data_wr_ptr         <= '0;
            data_rd_ptr         <= '0;
            skid_cnt            <= 2'd0;
            skid_rd_idx         <= 1'b0;
            skid_wr_idx         <= 1'b0;
            m20k_rd_in_flight   <= 1'b0;
            m20k_rdata          <= 128'd0;
            out_buf_valid       <= 1'b0;
            out_buf_data        <= 128'd0;
            ram_rd_valid_q      <= 1'b0;

            data_credits        <= DATA_FIFO_DEPTH[DATA_AW:0];
            inflight_data_beats <= '0;

            txs_read_r          <= 1'b0;
            txs_addr_r          <= 48'd0;
            txs_bcnt_r          <= 6'd0;

            rd_active           <= 1'b0;
            rd_addr_q           <= '0;
            rd_rem_beats        <= 20'd0;

            wr_desc_active      <= 1'b0;
            wr_addr_q           <= '0;
            wr_rem_beats        <= 20'd0;
            wr_burst_active     <= 1'b0;
            wr_burst_addr       <= '0;
            wr_burst_cnt_reg    <= 6'd0;
            wr_burst_rem        <= 6'd0;
        end else if (soft_rst_pulse) begin
            state               <= ST_IDLE;
            done_sticky         <= 1'b0;
            err_sticky          <= 1'b0;
            rd_desc_wr_ptr      <= '0;
            rd_desc_rd_ptr      <= '0;
            wr_desc_wr_ptr      <= '0;
            wr_desc_rd_ptr      <= '0;
            data_wr_ptr         <= '0;
            data_rd_ptr         <= '0;
            skid_cnt            <= 2'd0;
            skid_rd_idx         <= 1'b0;
            skid_wr_idx         <= 1'b0;
            m20k_rd_in_flight   <= 1'b0;
            data_credits        <= DATA_FIFO_DEPTH[DATA_AW:0];
            inflight_data_beats <= '0;
            txs_read_r          <= 1'b0;
            rd_active           <= 1'b0;
            wr_desc_active      <= 1'b0;
            wr_burst_active     <= 1'b0;
        end else begin
            // Clear sticky flags on SW IRQ_CLR
            if (irq_clr_pulse) begin
                done_sticky <= 1'b0;
                err_sticky  <= 1'b0;
            end

            // Cycle counter while busy
            if (state != ST_IDLE)
                cycle_cnt <= cycle_cnt + 32'd1;

            // Default: drop txs_read_r once accepted unless re-asserted below
            if (txs_cmd_fire)
                txs_read_r <= 1'b0;

            // -----------------------------------------------------------------
            // Data FIFO M20K Read -> 2-Entry Skid Buffer
            // -----------------------------------------------------------------
            m20k_rd_in_flight <= m20k_can_issue;
            if (m20k_can_issue) begin
                m20k_rdata  <= data_mem[data_rd_ptr[DATA_AW-1:0]];
                data_rd_ptr <= data_rd_ptr + {{DATA_AW{1'b0}}, 1'b1};
            end

            case ({m20k_rd_in_flight, data_pop})
                2'b10: begin
                    skid_data[skid_wr_idx] <= m20k_rdata;
                    skid_wr_idx            <= ~skid_wr_idx;
                    skid_cnt               <= skid_cnt + 2'd1;
                end
                2'b01: begin
                    skid_rd_idx <= ~skid_rd_idx;
                    skid_cnt    <= skid_cnt - 2'd1;
                end
                2'b11: begin
                    skid_data[skid_wr_idx] <= m20k_rdata;
                    skid_wr_idx            <= ~skid_wr_idx;
                    skid_rd_idx            <= ~skid_rd_idx;
                end
                default: ;
            endcase

            // -----------------------------------------------------------------
            // Credit & In-Flight Tracking Updates
            // -----------------------------------------------------------------
            // Data FIFO credit: return +1 on data_pop, spend -req on new TXS data issue
            if (data_pop)
                data_credits <= data_credits + {{DATA_AW{1'b0}}, 1'b1};

            // Handle TXS data completions (only during ST_STREAM_RUN / ST_STREAM_DRAIN)
            if (txs_readdatavalid && (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN)) begin
                data_mem[data_wr_ptr[DATA_AW-1:0]] <= txs_readdata;
                data_wr_ptr                        <= data_wr_ptr + {{DATA_AW{1'b0}}, 1'b1};
                inflight_data_beats                <= inflight_data_beats - {{DATA_AW{1'b0}}, 1'b1};
            end

            // -----------------------------------------------------------------
            // DDR4 Write Sub-Engine (active during ST_STREAM_RUN / ST_STREAM_DRAIN)
            // -----------------------------------------------------------------
            if (ddr_beat_fire) begin
                bytes_done <= bytes_done + 32'd16;
                if (wr_burst_rem == 6'd1) begin
                    wr_burst_active <= 1'b0;
                    wr_burst_rem    <= 6'd0;
                end else begin
                    wr_burst_rem    <= wr_burst_rem - 6'd1;
                end
            end

            if (state == ST_STREAM_RUN || state == ST_STREAM_DRAIN) begin
                if (!wr_desc_active && !wr_desc_empty) begin
                    logic [46:0] wde;
                    wde            = wr_desc_mem[wr_desc_rd_ptr[DESC_AW-1:0]];
                    wr_desc_rd_ptr <= wr_desc_rd_ptr + {{DESC_AW{1'b0}}, 1'b1};
                    wr_addr_q      <= wde[46:20];
                    wr_rem_beats   <= wde[19:0];
                    wr_desc_active <= (wde[19:0] != 20'd0);
                end else if (wr_can_start) begin
                    wr_burst_active  <= 1'b1;
                    wr_burst_addr    <= wr_addr_q;
                    wr_burst_cnt_reg <= wr_cand_4k;
                    wr_burst_rem     <= wr_cand_4k;
                    wr_addr_q        <= wr_addr_q + {{21{1'b0}}, wr_cand_4k};
                    if (wr_rem_beats == {14'd0, wr_cand_4k}) begin
                        wr_rem_beats   <= 20'd0;
                        wr_desc_active <= 1'b0;
                        descs_done     <= descs_done + 16'd1;
                    end else begin
                        wr_rem_beats   <= wr_rem_beats - {14'd0, wr_cand_4k};
                    end
                end
            end

            // -----------------------------------------------------------------
            // Main Batch FSM
            // -----------------------------------------------------------------
            case (state)
                ST_IDLE: begin
                    if (start_pulse) begin
                        done_sticky <= 1'b0;
                        err_sticky  <= 1'b0;
                        descs_done  <= 16'd0;
                        bytes_done  <= 32'd0;
                        cycle_cnt   <= 32'd0;

                        if (desc_count == 16'd0 || desc_base_addr[3:0] != 4'd0) begin
                            err_sticky  <= 1'b1;
                            done_sticky <= 1'b1;
                            cycles_last <= 32'd0;
                        end else begin
                            cur_desc_addr <= desc_base_addr;
                            total_descs   <= desc_count;
                            fetched_descs <= 16'd0;
                            state         <= ST_DESC_REQ;
                        end
                    end
                end

                ST_DESC_REQ: begin
                    if (txs_cmd_free && (desc_burst_cand != 6'd0)) begin
                        txs_read_r     <= 1'b1;
                        txs_addr_r     <= cur_desc_addr;
                        txs_bcnt_r     <= desc_burst_cand;
                        desc_rx_rem    <= desc_burst_cand;
                        cur_desc_addr  <= cur_desc_addr + {38'd0, desc_burst_cand, 4'b0000};
                        fetched_descs  <= fetched_descs + {10'd0, desc_burst_cand};
                        state          <= ST_DESC_WAIT;
                    end
                end

                ST_DESC_WAIT: begin
                    if (txs_readdatavalid) begin
                        if (rx_misalign) begin
                            err_sticky <= 1'b1;
                        end else if (!err_sticky && (rx_len_beats != 20'd0)) begin
                            rd_desc_mem[rd_desc_wr_ptr[DESC_AW-1:0]] <= {rx_src_addr[47:4], rx_len_beats};
                            rd_desc_wr_ptr                           <= rd_desc_wr_ptr + {{DESC_AW{1'b0}}, 1'b1};
                            wr_desc_mem[wr_desc_wr_ptr[DESC_AW-1:0]] <= {rx_dst_addr[30:4], rx_len_beats};
                            wr_desc_wr_ptr                           <= wr_desc_wr_ptr + {{DESC_AW{1'b0}}, 1'b1};
                        end else if (!err_sticky) begin
                            // Zero-length descriptor counts as immediately completed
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
                    // Load next read descriptor when idle
                    if (!rd_active) begin
                        if (!rd_desc_empty) begin
                            logic [63:0] rde;
                            rde            = rd_desc_mem[rd_desc_rd_ptr[DESC_AW-1:0]];
                            rd_desc_rd_ptr <= rd_desc_rd_ptr + {{DESC_AW{1'b0}}, 1'b1};
                            rd_addr_q      <= rde[63:20];
                            rd_rem_beats   <= rde[19:0];
                            rd_active      <= (rde[19:0] != 20'd0);
                        end else if (!txs_read_r) begin
                            // All read requests for this batch have been issued
                            state <= ST_STREAM_DRAIN;
                        end
                    end else if (txs_cmd_free && rd_has_credit && rd_has_flight && (rd_burst_cand != 6'd0)) begin
                        // Issue pipelined TXS data read
                        txs_read_r    <= 1'b1;
                        txs_addr_r    <= {rd_addr_q, 4'b0000};
                        txs_bcnt_r    <= rd_burst_cand;

                        // Update credit & in-flight counters (combining with concurrent data_pop / txs_readdatavalid!)
                        data_credits <= data_credits - {{(DATA_AW-5){1'b0}}, rd_burst_cand} +
                                        (data_pop ? {{DATA_AW{1'b0}}, 1'b1} : '0);
                        inflight_data_beats <= inflight_data_beats + {{(DATA_AW-5){1'b0}}, rd_burst_cand} -
                                               (txs_readdatavalid ? {{DATA_AW{1'b0}}, 1'b1} : '0);

                        rd_addr_q <= rd_addr_q + {{38{1'b0}}, rd_burst_cand};
                        if (rd_rem_beats == {14'd0, rd_burst_cand}) begin
                            rd_rem_beats <= 20'd0;
                            rd_active    <= 1'b0;
                        end else begin
                            rd_rem_beats <= rd_rem_beats - {14'd0, rd_burst_cand};
                        end
                    end
                end

                ST_STREAM_DRAIN: begin
                    // Wait until all TXS data completions arrived AND all DDR4 writes finished
                    if (!txs_read_r &&
                        (inflight_data_beats == '0) &&
                        wr_desc_empty && !wr_desc_active && !wr_burst_active &&
                        data_ram_empty && !m20k_rd_in_flight && (skid_cnt == 2'd0)) begin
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
