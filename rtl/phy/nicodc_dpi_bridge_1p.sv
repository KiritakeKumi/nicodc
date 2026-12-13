// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_dpi_bridge_1p.sv
// ICS55 55nm ASIC 1-pixel/cycle asynchronous display bridge (dc_clk -> pix_clk)
// connecting nicodc_core to external parallel DPI / HDMI TX bridges.
//
// Architecture (zero vendor-specific attributes, zero multi-bit CDC violations):
//   - Pixel path (dc_clk -> pix_clk):
//       nicodc_prim_fifo_async #(DEPTH=FIFO_DEPTH, DATA_W=25) storing {sof, r[7:0], g[7:0], b[7:0]}
//       (512 x 25b = 1.6 KiB default — 7x smaller than the 4-pixel 1024 x 97b FPGA FIFO).
//   - Timing & DPI config path (dc_clk -> pix_clk):
//       nicodc_prim_mcp (155-bit closed-loop toggle-ack MCP) atomically transferring
//       {h_active, h_fp, h_sync, h_bp, v_active, v_fp, v_sync, v_bp, polarity,
//        vrr_en, vfp_max, dpi_en, dpi_mode, dpi_pclk_inv_cfg, fallback_pat}.
//   - Control & feedback paths:
//       nicodc_prim_sync for single-bit controls (live_scanout_en, commit_pending),
//       toggle-CDC for physical vblank_pulse & underrun_pulse, level-sync for in_vblank,
//       and registered Gray-coded multi-bit sync for cur_line[15:0] & tx_frame_cnt[31:0].
//   - Pixel-domain pipeline:
//       nicodc_timing_gen_1p (canonical active-high internal syncs + VRR + fallback bars)
//       -> SOF frame-lock + fallback mux (registered) -> nicodc_dpi_out (RGB24_SDR / RGB12_DDR / YUV422_16_DDR).

module nicodc_dpi_bridge_1p #(
    parameter int    FIFO_DEPTH    = 512,
    parameter int    URGENT_THRESH = 128,
    parameter string FPGA_RAMSTYLE = "M20K"
) (
    // ---- Display Core Clock Domain (dc_clk, e.g. 150 MHz) ----
    input  logic        dc_clk,
    input  logic        dc_rst_n,

    // Pixel stream from nicodc_core (1 pixel/cycle)
    input  logic        pix_valid,
    output logic        pix_ready,
    input  logic [9:0]  pix_r,
    input  logic [9:0]  pix_g,
    input  logic [9:0]  pix_b,
    input  logic        pix_sof,
    input  logic        pix_eol,
    input  logic        pix_eof,
    input  logic        pix_bpc10,            // 0: 8-bit in [7:0] (BPC8/6), 1: 10-bit in [9:2] (BPC10)

    // Programmable CRTC timing & control (dc_clk domain)
    input  logic        crtc_en,
    input  logic [15:0] h_active,
    input  logic [15:0] h_fp,
    input  logic [15:0] h_sync,
    input  logic [15:0] h_bp,
    input  logic [15:0] v_active,
    input  logic [15:0] v_fp,
    input  logic [15:0] v_sync,
    input  logic [15:0] v_bp,
    input  logic [2:0]  polarity,             // [0]=hs_pol, [1]=vs_pol, [2]=de_pol (1=active high)
    input  logic        vrr_en              = 1'b0,
    input  logic [15:0] vfp_max             = 16'd0,
    input  logic        commit_pending      = 1'b0,
    input  logic        timing_commit_pulse = 1'b0,

    // DPI output configuration & fallback controls (dc_clk domain)
    input  logic        dpi_en              = 1'b1,
    input  logic [1:0]  dpi_mode            = 2'd0, // 0=RGB24_SDR, 1=RGB12_DDR, 2=YUV422_16_DDR
    input  logic        dpi_pclk_inv_cfg    = 1'b0,
    input  logic        force_fallback      = 1'b0,
    input  logic [2:0]  fallback_pat        = 3'd0,

    // Feedback & telemetry back to nicodc_core (dc_clk domain)
    output logic        pix_fifo_urgent,
    output logic        underrun_pulse,
    output logic [31:0] underrun_cnt,
    output logic [$clog2(FIFO_DEPTH):0] fifo_fill_dc,
    output logic        vblank_pulse_dc,      // REAL physical 1-cycle start-of-vblank pulse
    output logic        in_vblank_dc,         // REAL physical vblank level
    output logic [15:0] cur_line_dc,          // Gray-synced physical scanline
    output logic [31:0] tx_frame_cnt_dc,      // Gray-synced physical frame counter

    // DFT / SRAM hooks
    input  logic        dft_mbist_en        = 1'b0,
    input  logic [2:0]  dft_ema             = 3'd0,

    // ---- Physical Pixel Clock Domain (pix_clk, up to 148.5 MHz for 1080p60) ----
    input  logic        pix_clk,
    input  logic        pix_rst_n,

    output logic        dpi_de,
    output logic        dpi_hsync,
    output logic        dpi_vsync,
    output logic [23:0] dpi_data_hi,
    output logic [23:0] dpi_data_lo,
    output logic        dpi_ddr_mode,
    output logic        dpi_pclk_inv,
    output logic [31:0] tx_frame_cnt
);

    localparam int PW = $clog2(FIFO_DEPTH) + 1;

    // 155-bit MCP configuration bundle:
    //   [154:139] h_active (16)
    //   [138:123] h_fp     (16)
    //   [122:107] h_sync   (16)
    //   [106: 91] h_bp     (16)
    //   [ 90: 75] v_active (16)
    //   [ 74: 59] v_fp     (16)
    //   [ 58: 43] v_sync   (16)
    //   [ 42: 27] v_bp     (16)
    //   [ 26: 24] polarity (3)
    //   [     23] vrr_en   (1)
    //   [ 22:  7] vfp_max  (16)
    //   [      6] dpi_en   (1)
    //   [  5:  4] dpi_mode (2)
    //   [      3] pclk_inv (1)
    //   [  2:  0] fb_pat   (3)
    localparam int CFG_W = 155;
    localparam logic [127:0] DEFAULT_TIMING = {
        16'd1920, 16'd88, 16'd44, 16'd148,
        16'd1080, 16'd4,  16'd5,  16'd36
    };
    localparam logic [CFG_W-1:0] CFG_RST_VAL = {
        DEFAULT_TIMING,
        3'b111, // hs_pol=1, vs_pol=1, de_pol=1
        1'b0,   // vrr_en
        16'd0,  // vfp_max
        1'b1,   // dpi_en
        2'd0,   // dpi_mode = RGB24_SDR
        1'b0,   // pclk_inv
        3'd0    // fallback_pat
    };

    // Absorb unused 1p stream sideband signals cleanly
    logic unused_dc;
    assign unused_dc = &{1'b0, pix_eol, pix_eof};

    // Gray code conversion helpers
    function automatic logic [15:0] bin2gray16(input logic [15:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [15:0] gray2bin16(input logic [15:0] g);
        logic [15:0] b;
        b[15] = g[15];
        for (int i = 14; i >= 0; i = i - 1) begin
            b[i] = b[i + 1] ^ g[i];
        end
        return b;
    endfunction

    function automatic logic [31:0] bin2gray32(input logic [31:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [31:0] gray2bin32(input logic [31:0] g);
        logic [31:0] b;
        b[31] = g[31];
        for (int i = 30; i >= 0; i = i - 1) begin
            b[i] = b[i + 1] ^ g[i];
        end
        return b;
    endfunction

    // =========================================================================
    // 1. dc_clk Side: Pixel Input & Async FIFO Write Port
    // =========================================================================
    wire live_scanout_en = crtc_en && !force_fallback;

    wire [7:0] p8_r = pix_bpc10 ? pix_r[9:2] : pix_r[7:0];
    wire [7:0] p8_g = pix_bpc10 ? pix_g[9:2] : pix_g[7:0];
    wire [7:0] p8_b = pix_bpc10 ? pix_b[9:2] : pix_b[7:0];
    wire [24:0] fifo_wr_data = {pix_sof, p8_r, p8_g, p8_b};

    logic          fifo_wr_full;
    logic [PW-1:0] fifo_wr_fill;
    logic          fifo_rd_en;
    logic [24:0]   fifo_rd_data;
    logic          fifo_rd_empty;
    logic          fifo_rd_valid;

    wire fifo_almost_full = (fifo_wr_fill >= (FIFO_DEPTH[PW-1:0] - {{(PW-2){1'b0}}, 2'd3}));

    // Register pix_ready to break cross-chip combinational fanout into nicodc_core.pipe_ce
    logic pix_ready_r;
    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n)
            pix_ready_r <= 1'b0;
        else
            pix_ready_r <= (!live_scanout_en) || (!fifo_almost_full);
    end

    wire fifo_wr_en = live_scanout_en && pix_valid && pix_ready_r;

    assign pix_ready       = pix_ready_r;
    assign fifo_fill_dc    = fifo_wr_fill;
    assign pix_fifo_urgent = live_scanout_en && (fifo_wr_fill < URGENT_THRESH[PW-1:0]);

    logic unused_fifo_flags;
    assign unused_fifo_flags = &{1'b0, fifo_wr_full, fifo_rd_empty};

    nicodc_prim_fifo_async #(
        .DEPTH         (FIFO_DEPTH),
        .DATA_W        (25),
        .FPGA_RAMSTYLE (FPGA_RAMSTYLE)
    ) u_pix_fifo (
        .wr_clk        (dc_clk),
        .wr_rst_n      (dc_rst_n),
        .wr_en         (fifo_wr_en),
        .wr_data       (fifo_wr_data),
        .wr_full       (fifo_wr_full),
        .wr_fill       (fifo_wr_fill),
        .rd_clk        (pix_clk),
        .rd_rst_n      (pix_rst_n),
        .rd_en         (fifo_rd_en),
        .rd_data       (fifo_rd_data),
        .rd_empty      (fifo_rd_empty),
        .rd_valid_fwft (fifo_rd_valid),
        .dft_mbist_en  (dft_mbist_en),
        .dft_ema       (dft_ema)
    );

    // =========================================================================
    // 2. Multi-Bit Timing & DPI Config CDC: dc_clk -> pix_clk via nicodc_prim_mcp
    // =========================================================================
    wire [CFG_W-1:0] cfg_bus_dc = {
        h_active, h_fp, h_sync, h_bp,
        v_active, v_fp, v_sync, v_bp,
        polarity,
        vrr_en,
        vfp_max,
        dpi_en,
        dpi_mode,
        dpi_pclk_inv_cfg,
        fallback_pat
    };

    logic [CFG_W-1:0] cfg_sent_dc;
    logic             cfg_dirty_dc;
    logic             mcp_src_ready;
    logic             mcp_dst_valid;
    logic [CFG_W-1:0] mcp_dst_data;

    wire cfg_changed_dc = (cfg_bus_dc != cfg_sent_dc);
    wire mcp_src_send   = (cfg_dirty_dc || cfg_changed_dc) && mcp_src_ready;

    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            cfg_sent_dc  <= CFG_RST_VAL;
            cfg_dirty_dc <= 1'b1; // push initial timing right after reset
        end else begin
            if (mcp_src_send) begin
                cfg_sent_dc  <= cfg_bus_dc;
                cfg_dirty_dc <= 1'b0;
            end else if (timing_commit_pulse) begin
                cfg_dirty_dc <= 1'b1;
            end
        end
    end

    nicodc_prim_mcp #(
        .WIDTH   (CFG_W),
        .RST_VAL (CFG_RST_VAL)
    ) u_mcp_cfg (
        .src_clk   (dc_clk),
        .src_rst_n (dc_rst_n),
        .src_send  (mcp_src_send),
        .src_data  (cfg_bus_dc),
        .src_ready (mcp_src_ready),
        .dst_clk   (pix_clk),
        .dst_rst_n (pix_rst_n),
        .dst_valid (mcp_dst_valid),
        .dst_data  (mcp_dst_data)
    );

    // Single-bit controls: dc_clk -> pix_clk
    logic live_scanout_en_pix;
    logic commit_pending_pix;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_live_en (
        .clk   (pix_clk),
        .rst_n (pix_rst_n),
        .d     (live_scanout_en),
        .q     (live_scanout_en_pix)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_commit_pend (
        .clk   (pix_clk),
        .rst_n (pix_rst_n),
        .d     (commit_pending),
        .q     (commit_pending_pix)
    );

    // =========================================================================
    // 3. pix_clk Side: Timing Generator, SOF Frame-Lock & DPI Output Stage
    // =========================================================================
    wire [15:0] p_h_active = mcp_dst_data[154:139];
    wire [15:0] p_h_fp     = mcp_dst_data[138:123];
    wire [15:0] p_h_sync   = mcp_dst_data[122:107];
    wire [15:0] p_h_bp     = mcp_dst_data[106: 91];
    wire [15:0] p_v_active = mcp_dst_data[ 90: 75];
    wire [15:0] p_v_fp     = mcp_dst_data[ 74: 59];
    wire [15:0] p_v_sync   = mcp_dst_data[ 58: 43];
    wire [15:0] p_v_bp     = mcp_dst_data[ 42: 27];
    wire [2:0]  p_polarity = mcp_dst_data[ 26: 24];
    wire        p_vrr_en   = mcp_dst_data[ 23];
    wire [15:0] p_vfp_max  = mcp_dst_data[ 22:  7];
    wire        p_dpi_en   = mcp_dst_data[  6];
    wire [1:0]  p_dpi_mode = mcp_dst_data[  5:  4];
    wire        p_pclk_inv = mcp_dst_data[  3];
    wire [2:0]  p_fb_pat   = mcp_dst_data[  2:  0];

    // Restart timing counters cleanly only when active/blanking dimensions change
    logic [127:0] prev_timing_pix;
    wire          tg_reinit = mcp_dst_valid && (mcp_dst_data[154:27] != prev_timing_pix);

    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            prev_timing_pix <= DEFAULT_TIMING;
        end else if (mcp_dst_valid) begin
            prev_timing_pix <= mcp_dst_data[154:27];
        end
    end

    logic        tg_de, tg_hs, tg_vs;
    logic [7:0]  tg_r, tg_g, tg_b;
    logic        tg_vblank_pulse;
    logic        tg_in_vblank;
    logic [15:0] tg_cur_line;
    logic [31:0] tg_frame_cnt;

    // Internal timing signals are canonical active-high; final pin polarity is applied in nicodc_dpi_out
    nicodc_timing_gen_1p u_timing_gen (
        .clk            (pix_clk),
        .rst_n          (pix_rst_n),
        .en             (1'b1),
        .reinit         (tg_reinit),
        .h_active       (p_h_active),
        .h_fp           (p_h_fp),
        .h_sync         (p_h_sync),
        .h_bp           (p_h_bp),
        .v_active       (p_v_active),
        .v_fp           (p_v_fp),
        .v_sync         (p_v_sync),
        .v_bp           (p_v_bp),
        .hs_pol         (1'b1),
        .vs_pol         (1'b1),
        .de_pol         (1'b1),
        .vrr_en         (p_vrr_en),
        .vfp_max        (p_vfp_max),
        .commit_pending (commit_pending_pix),
        .pat_sel        (p_fb_pat),
        .pix_de         (tg_de),
        .pix_hs         (tg_hs),
        .pix_vs         (tg_vs),
        .pix_r          (tg_r),
        .pix_g          (tg_g),
        .pix_b          (tg_b),
        .vblank_pulse   (tg_vblank_pulse),
        .in_vblank      (tg_in_vblank),
        .cur_line       (tg_cur_line),
        .frame_cnt      (tg_frame_cnt)
    );

    assign tx_frame_cnt = tg_frame_cnt;

    // SOF Frame-Lock FSM (pix_clk domain)
    logic seen_de_this_frame;
    logic pix_locked;
    logic live_pop_active;
    logic live_use_fifo;
    logic underrun_evt_pix;

    wire is_first_active_pix = tg_de && !seen_de_this_frame;
    wire head_is_sof         = fifo_rd_data[24];

    always_comb begin
        fifo_rd_en       = 1'b0;
        live_pop_active  = 1'b0;
        live_use_fifo    = 1'b0;
        underrun_evt_pix = 1'b0;

        if (!live_scanout_en_pix) begin
            // Drain FIFO continuously while in fallback mode so pointers stay coherent
            fifo_rd_en = fifo_rd_valid;
        end else if (pix_locked) begin
            if (tg_de) begin
                if (fifo_rd_valid) begin
                    fifo_rd_en      = 1'b1;
                    live_pop_active = 1'b1;
                    live_use_fifo   = 1'b1;
                end else begin
                    underrun_evt_pix = 1'b1;
                end
            end
        end else begin
            // Unlocked: lock on SOF at exact frame start; drain stale non-SOF pixels otherwise
            if (is_first_active_pix) begin
                if (fifo_rd_valid && head_is_sof) begin
                    fifo_rd_en      = 1'b1;
                    live_pop_active = 1'b1;
                    live_use_fifo   = 1'b1;
                end else if (!fifo_rd_valid) begin
                    underrun_evt_pix = 1'b1;
                end else begin
                    fifo_rd_en = 1'b1; // discard stale non-SOF at frame start
                end
            end else if (fifo_rd_valid && !head_is_sof) begin
                fifo_rd_en = 1'b1; // drain stale non-SOF pixels during blanking
            end
        end
    end

    // Pipeline stage between FIFO/timing mux and nicodc_dpi_out (breaks SRAM -> CSC path for 55nm 148.5 MHz)
    logic       mux_de, mux_hs, mux_vs;
    logic [7:0] mux_r, mux_g, mux_b;

    // CDC source registers in pix_clk domain
    logic        vblank_tog_pix;
    logic        underrun_tog_pix;
    logic [15:0] cur_line_gray_pix;
    logic [31:0] frame_cnt_gray_pix;

    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            seen_de_this_frame <= 1'b0;
            pix_locked         <= 1'b0;
            mux_de             <= 1'b0;
            mux_hs             <= 1'b0;
            mux_vs             <= 1'b0;
            mux_r              <= 8'd0;
            mux_g              <= 8'd0;
            mux_b              <= 8'd0;
            vblank_tog_pix     <= 1'b0;
            underrun_tog_pix   <= 1'b0;
            cur_line_gray_pix  <= 16'd0;
            frame_cnt_gray_pix <= 32'd0;
        end else begin
            // Frame boundary & SOF lock tracking
            if (tg_reinit || tg_in_vblank) begin
                seen_de_this_frame <= 1'b0;
            end else if (tg_de) begin
                seen_de_this_frame <= 1'b1;
            end

            if (tg_reinit || !live_scanout_en_pix || tg_in_vblank) begin
                pix_locked <= 1'b0;
            end else if (!pix_locked && is_first_active_pix && live_pop_active) begin
                pix_locked <= 1'b1;
            end

            // Registered pixel mux feeding DPI output stage
            mux_de <= tg_de;
            mux_hs <= tg_hs;
            mux_vs <= tg_vs;
            if (!live_scanout_en_pix) begin
                mux_r <= tg_r;
                mux_g <= tg_g;
                mux_b <= tg_b;
            end else if (tg_de && live_use_fifo) begin
                mux_r <= fifo_rd_data[23:16];
                mux_g <= fifo_rd_data[15: 8];
                mux_b <= fifo_rd_data[ 7: 0];
            end else begin
                mux_r <= 8'd0;
                mux_g <= 8'd0;
                mux_b <= 8'd0;
            end

            // CDC source toggles & registered Gray codes
            if (tg_vblank_pulse) begin
                vblank_tog_pix <= ~vblank_tog_pix;
            end
            if (underrun_evt_pix) begin
                underrun_tog_pix <= ~underrun_tog_pix;
            end
            cur_line_gray_pix  <= bin2gray16(tg_cur_line);
            frame_cnt_gray_pix <= bin2gray32(tg_frame_cnt);
        end
    end

    nicodc_dpi_out u_dpi_out (
        .pix_clk      (pix_clk),
        .pix_rst_n    (pix_rst_n),
        .dpi_en       (p_dpi_en),
        .dpi_mode     (p_dpi_mode),
        .pclk_inv     (p_pclk_inv),
        .de_pol       (p_polarity[2]),
        .hs_pol       (p_polarity[0]),
        .vs_pol       (p_polarity[1]),
        .in_r         (mux_r),
        .in_g         (mux_g),
        .in_b         (mux_b),
        .in_de        (mux_de),
        .in_hs        (mux_hs),
        .in_vs        (mux_vs),
        .dpi_de       (dpi_de),
        .dpi_hsync    (dpi_hsync),
        .dpi_vsync    (dpi_vsync),
        .dpi_data_hi  (dpi_data_hi),
        .dpi_data_lo  (dpi_data_lo),
        .dpi_ddr_mode (dpi_ddr_mode),
        .dpi_pclk_inv (dpi_pclk_inv)
    );

    // =========================================================================
    // 4. Physical Telemetry CDC: pix_clk -> dc_clk via nicodc_prim_sync
    // =========================================================================
    logic        vblank_tog_sync_dc, vblank_tog_d_dc;
    logic        underrun_tog_sync_dc, underrun_tog_d_dc;
    logic [15:0] cur_line_gray_dc;
    logic [31:0] frame_cnt_gray_dc;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_vblank_tog (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (vblank_tog_pix),
        .q     (vblank_tog_sync_dc)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_in_vblank (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (tg_in_vblank),
        .q     (in_vblank_dc)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_underrun_tog (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (underrun_tog_pix),
        .q     (underrun_tog_sync_dc)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (16),
        .RST_VAL (16'd0)
    ) u_sync_cur_line (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (cur_line_gray_pix),
        .q     (cur_line_gray_dc)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (32),
        .RST_VAL (32'd0)
    ) u_sync_frame_cnt (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (frame_cnt_gray_pix),
        .q     (frame_cnt_gray_dc)
    );

    assign cur_line_dc     = gray2bin16(cur_line_gray_dc);
    assign tx_frame_cnt_dc = gray2bin32(frame_cnt_gray_dc);

    wire vblank_edge_dc   = vblank_tog_sync_dc ^ vblank_tog_d_dc;
    wire underrun_edge_dc = underrun_tog_sync_dc ^ underrun_tog_d_dc;

    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            vblank_tog_d_dc   <= 1'b0;
            vblank_pulse_dc   <= 1'b0;
            underrun_tog_d_dc <= 1'b0;
            underrun_pulse    <= 1'b0;
            underrun_cnt      <= 32'd0;
        end else begin
            vblank_tog_d_dc   <= vblank_tog_sync_dc;
            vblank_pulse_dc   <= vblank_edge_dc;
            underrun_tog_d_dc <= underrun_tog_sync_dc;
            underrun_pulse    <= underrun_edge_dc;
            if (underrun_edge_dc) begin
                underrun_cnt <= underrun_cnt + 32'd1;
            end
        end
    end

endmodule
