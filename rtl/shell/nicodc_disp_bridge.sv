// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_disp_bridge.sv
// Dual-clock display scanout bridge from nicodc_core (1 pixel/cycle @ dc_clk ~150 MHz)
// to nicodc_tmds_4pix_phy (4 pixels/cycle @ tx_clk ~37.125 MHz).
//
// Features:
//   - Packs 4 consecutive 8-bit RGB pixels + SOF flag (bit 96 = pixel 0 had pix_sof)
//     into a 1024-deep x 97-bit Gray-coded dual-clock async FIFO built on vendor-neutral
//     primitives (nicodc_prim_ram_2p, nicodc_prim_sync, nicodc_prim_mcp).
//   - Supports both 8-bpc (nicodc_dither BPC8/BPC6 in pix_*[7:0], pix_bpc10=0) and
//     10-bpc (MSB-aligned pix_*[9:2], pix_bpc10=1).
//   - dc_clk side:
//       * When !live_scanout_en (!crtc_en || force_fallback): holds pix_ready=1 so
//         headless writeback runs unthrottled, stops FIFO writes, and clears urgent.
//       * When live_scanout_en: packs 4 pixels (flushing partial groups on pix_eol/pix_eof),
//         asserts pix_fifo_urgent when FIFO fill < 256 words (1024 pixels), and receives
//         toggle-synchronized underrun_pulse & underrun_cnt[31:0] from tx_clk.
//   - tx_clk side:
//       * Instantiates nicodc_timing_gen_4p with auto mode selection:
//           mode 0: 1080p60 (1920x1080, 1x oversample)
//           mode 1:  720p60 (1280x720,  2x oversample)
//           mode 2: 1080p30 (1920x1080, 2x oversample)
//           mode 3: custom  (crtc_h_active x crtc_v_active compact timing, 1x, override only)
//       * When !live_scanout_en_tx: outputs Phase 0 fallback pattern (8-color bars + white
//         border + moving white box when fallback_pat=0) while draining FIFO cleanly.
//       * When live_scanout_en_tx: frame-locks on sof==1 at frame start (draining stale
//         non-SOF words until sof==1 sits at FIFO head), then pops 1 word/beat during de==1;
//         outputs black and pulses underrun if FIFO is empty during active display.

module nicodc_disp_bridge #(
    parameter int FIFO_DEPTH = 1024
) (
    // ---- Display Core Clock Domain (~150 MHz) ----
    input  logic        dc_clk,
    input  logic        dc_rst_n,

    input  logic        pix_valid,
    output logic        pix_ready,
    input  logic [9:0]  pix_r,
    input  logic [9:0]  pix_g,
    input  logic [9:0]  pix_b,
    input  logic        pix_sof,
    input  logic        pix_eol,
    input  logic        pix_eof,
    input  logic        pix_bpc10,        // 0: 8-bit in [7:0] (BPC8/6), 1: 10-bit in [9:2] (BPC10)

    input  logic        crtc_en,
    input  logic [15:0] crtc_h_active,
    input  logic [15:0] crtc_v_active,

    input  logic        force_fallback,   // 1: force fallback test pattern & free-run pix_ready
    input  logic [1:0]  fallback_mode,    // 0=1080p60(1x), 1=720p60(2x), 2=1080p30(2x)
    input  logic [2:0]  fallback_pat,     // 0=Phase0 8-color bars+border+moving box
    input  logic        mode_override_en, // 1: force timing mode to mode_override
    input  logic [1:0]  mode_override,    // 0=1080p60, 1=720p60, 2=1080p30, 3=custom(crtc_h/v)

    output logic        pix_fifo_urgent,
    output logic        underrun_pulse,
    output logic [31:0] underrun_cnt,
    output logic [10:0] fifo_fill_dc,

    // ---- TMDS PHY Clock Domain (~37.125 MHz) ----
    input  logic        tx_clk,
    input  logic        tx_rst_n,
    input  logic        tx_pix_ready,     // Connect to nicodc_tmds_4pix_phy.pix_ready (1'b1 in 1x)

    output logic [7:0]  out_r0,
    output logic [7:0]  out_r1,
    output logic [7:0]  out_r2,
    output logic [7:0]  out_r3,
    output logic [7:0]  out_g0,
    output logic [7:0]  out_g1,
    output logic [7:0]  out_g2,
    output logic [7:0]  out_g3,
    output logic [7:0]  out_b0,
    output logic [7:0]  out_b1,
    output logic [7:0]  out_b2,
    output logic [7:0]  out_b3,
    output logic        out_de,
    output logic        out_hsync,
    output logic        out_vsync,
    output logic [2:0]  out_oversample,   // 3'd1=1x, 3'd2=2x
    output logic [31:0] tx_frame_cnt
);

    localparam int AW = $clog2(FIFO_DEPTH); // 10 for 1024
    localparam int PW = AW + 1;             // 11-bit wrap-aware pointers

    // Absorb upper unused bits cleanly
    logic unused_dims;
    assign unused_dims = &{1'b0, crtc_h_active[15:14], crtc_v_active[15:14]};

    // Gray code helpers
    function automatic logic [PW-1:0] bin2gray(input logic [PW-1:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [PW-1:0] gray2bin(input logic [PW-1:0] g);
        logic [PW-1:0] b;
        b[PW-1] = g[PW-1];
        for (int i = PW - 2; i >= 0; i = i - 1) begin
            b[i] = b[i + 1] ^ g[i];
        end
        return b;
    endfunction

    // =========================================================================
    // 1. dc_clk Side: Live Control, 4-Pixel Packer & Async FIFO Write Port
    // =========================================================================
    wire live_scanout_en = crtc_en && !force_fallback;

    // Mode selection resolved on dc_clk and synchronized cleanly to tx_clk
    logic [1:0] mode_sel_dc;
    always_comb begin
        if (mode_override_en) begin
            mode_sel_dc = mode_override;
        end else if (!live_scanout_en) begin
            mode_sel_dc = fallback_mode;
        end else if (crtc_h_active <= 16'd1280) begin
            mode_sel_dc = 2'd1; // 720p60 (2x)
        end else begin
            mode_sel_dc = 2'd0; // 1080p60 (1x)
        end
    end

    // Async FIFO write & read Gray pointers
    logic [PW-1:0] wr_bin, wr_gray;
    logic [PW-1:0] rd_bin, rd_gray;
    logic [PW-1:0] rd_gray_s2;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (PW),
        .RST_VAL ({PW{1'b0}})
    ) u_sync_rd_gray (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (rd_gray),
        .q     (rd_gray_s2)
    );

    wire [PW-1:0] rd_bin_sync      = gray2bin(rd_gray_s2);
    wire [PW-1:0] fill_calc        = wr_bin - rd_bin_sync;
    wire          fifo_almost_full = (fill_calc >= (FIFO_DEPTH[PW-1:0] - {{(PW-2){1'b0}}, 2'd2}));

    // Register pix_ready to cut cross-chip combinational fanout into nicodc_core.pipe_ce
    logic pix_ready_r;
    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n)
            pix_ready_r <= 1'b0;
        else
            pix_ready_r <= (!live_scanout_en) || (!fifo_almost_full);
    end

    assign fifo_fill_dc    = fill_calc;
    assign pix_fifo_urgent = live_scanout_en && (fill_calc < 11'd256);
    assign pix_ready       = pix_ready_r;

    // 8-bit channel selection (BPC8/6 in [7:0], BPC10 in [9:2])
    wire [7:0] p8_r = pix_bpc10 ? pix_r[9:2] : pix_r[7:0];
    wire [7:0] p8_g = pix_bpc10 ? pix_g[9:2] : pix_g[7:0];
    wire [7:0] p8_b = pix_bpc10 ? pix_b[9:2] : pix_b[7:0];
    wire [23:0] cur_pix = {p8_r, p8_g, p8_b};

    logic [1:0]  pack_idx;
    logic        pack_sof;
    logic [23:0] pack_p0, pack_p1, pack_p2;

    wire pix_fire = live_scanout_en && pix_valid && pix_ready;
    wire [1:0] eff_idx = pix_sof ? 2'd0 : pack_idx;
    wire flush_group = (eff_idx == 2'd3) || pix_eol || pix_eof;
    wire fifo_wr_en  = pix_fire && flush_group;

    logic [96:0] fifo_wr_data;
    always_comb begin
        case (eff_idx)
            2'd0:    fifo_wr_data = {pix_sof,  24'd0,   24'd0,   24'd0,   cur_pix};
            2'd1:    fifo_wr_data = {pack_sof, 24'd0,   24'd0,   cur_pix, pack_p0};
            2'd2:    fifo_wr_data = {pack_sof, 24'd0,   cur_pix, pack_p1, pack_p0};
            default: fifo_wr_data = {pack_sof, cur_pix, pack_p2, pack_p1, pack_p0};
        endcase
    end

    wire [PW-1:0] wr_bin_next = wr_bin + {{(PW-1){1'b0}}, 1'b1};

    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            pack_idx <= 2'd0;
            pack_sof <= 1'b0;
            pack_p0  <= 24'd0;
            pack_p1  <= 24'd0;
            pack_p2  <= 24'd0;
            wr_bin   <= {PW{1'b0}};
            wr_gray  <= {PW{1'b0}};
        end else if (!live_scanout_en) begin
            pack_idx <= 2'd0;
            pack_sof <= 1'b0;
        end else if (pix_fire) begin
            if (flush_group) begin
                pack_idx <= 2'd0;
                pack_sof <= 1'b0;
                wr_bin   <= wr_bin_next;
                wr_gray  <= bin2gray(wr_bin_next);
            end else begin
                case (eff_idx)
                    2'd0: begin
                        pack_p0  <= cur_pix;
                        pack_sof <= pix_sof;
                    end
                    2'd1: pack_p1 <= cur_pix;
                    2'd2: pack_p2 <= cur_pix;
                    default: ;
                endcase
                pack_idx <= eff_idx + 2'd1;
            end
        end
    end

    // =========================================================================
    // 2. Simple Dual-Port Async FIFO RAM (1024 x 97 via nicodc_prim_ram_2p)
    // =========================================================================
    logic        ram_rd_en;
    logic [96:0] rd_buf_data;

    nicodc_prim_ram_2p #(
        .DEPTH         (FIFO_DEPTH),
        .DATA_W        (97),
        .INIT_ZERO     (1'b0),
        .FPGA_RAMSTYLE ("M20K")
    ) u_fifo_ram (
        .wr_clk       (dc_clk),
        .wr_en        (fifo_wr_en),
        .wr_addr      (wr_bin[AW-1:0]),
        .wr_data      (fifo_wr_data),
        .rd_clk       (tx_clk),
        .rd_en        (ram_rd_en),
        .rd_addr      (rd_bin[AW-1:0]),
        .rd_data      (rd_buf_data),
        .dft_mbist_en (1'b0),
        .dft_ema      (3'd0)
    );

    // =========================================================================
    // 3. Control & Pointer CDC: dc_clk -> tx_clk (nicodc_prim_sync + nicodc_prim_mcp)
    // =========================================================================
    logic [PW-1:0] wr_gray_s2;
    logic          live_scanout_en_tx;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (PW),
        .RST_VAL ({PW{1'b0}})
    ) u_sync_wr_gray (
        .clk   (tx_clk),
        .rst_n (tx_rst_n),
        .d     (wr_gray),
        .q     (wr_gray_s2)
    );

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_live_en (
        .clk   (tx_clk),
        .rst_n (tx_rst_n),
        .d     (live_scanout_en),
        .q     (live_scanout_en_tx)
    );

    // Multi-bit mode & dimension bus transferred atomically via closed-loop MCP
    localparam int          CFG_W       = 33;
    localparam logic [32:0] CFG_RST_VAL = {2'd0, 3'd0, 14'd1920, 14'd1080};

    wire [CFG_W-1:0] cfg_dc = {
        mode_sel_dc,
        fallback_pat,
        crtc_h_active[13:0],
        crtc_v_active[13:0]
    };

    logic [CFG_W-1:0] cfg_sent_dc;
    logic             cfg_init_pending;
    logic             mcp_src_ready;
    logic             mcp_dst_valid;
    logic [CFG_W-1:0] mcp_dst_data;

    wire mcp_src_send = (cfg_init_pending || (cfg_dc != cfg_sent_dc)) && mcp_src_ready;

    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            cfg_sent_dc      <= CFG_RST_VAL;
            cfg_init_pending <= 1'b1;
        end else if (mcp_src_send) begin
            cfg_sent_dc      <= cfg_dc;
            cfg_init_pending <= 1'b0;
        end
    end

    nicodc_prim_mcp #(
        .WIDTH   (CFG_W),
        .RST_VAL (CFG_RST_VAL)
    ) u_mcp_cfg (
        .src_clk   (dc_clk),
        .src_rst_n (dc_rst_n),
        .src_send  (mcp_src_send),
        .src_data  (cfg_dc),
        .src_ready (mcp_src_ready),
        .dst_clk   (tx_clk),
        .dst_rst_n (tx_rst_n),
        .dst_valid (mcp_dst_valid),
        .dst_data  (mcp_dst_data)
    );

    wire [1:0]  mode_sel_s2 = mcp_dst_data[32:31];
    wire [2:0]  fb_pat_s2   = mcp_dst_data[30:28];
    wire [13:0] h_act_s2    = mcp_dst_data[27:14];
    wire [13:0] v_act_s2    = mcp_dst_data[13: 0];

    logic unused_mcp;
    assign unused_mcp = &{1'b0, mcp_dst_valid};

    // =========================================================================
    // 4. tx_clk Side: Timing Generator & Mode LUT
    // =========================================================================
    logic [13:0] tg_h_active, tg_h_fp, tg_h_sync, tg_h_bp;
    logic [13:0] tg_v_active, tg_v_fp, tg_v_sync, tg_v_bp;
    logic        tg_hs_pol, tg_vs_pol;

    always_comb begin
        case (mode_sel_s2)
            2'd0: begin // 1080p60 (1x @ 37.125 MHz -> 148.5 MHz pixel clock)
                tg_h_active    = 14'd1920;
                tg_h_fp        = 14'd88;
                tg_h_sync      = 14'd44;
                tg_h_bp        = 14'd148;
                tg_v_active    = 14'd1080;
                tg_v_fp        = 14'd4;
                tg_v_sync      = 14'd5;
                tg_v_bp        = 14'd36;
                tg_hs_pol      = 1'b1;
                tg_vs_pol      = 1'b1;
                out_oversample = 3'd1;
            end
            2'd1: begin // 720p60 (2x @ 37.125 MHz -> 74.25 MHz pixel clock; H mult of 4)
                tg_h_active    = 14'd1280;
                tg_h_fp        = 14'd112;
                tg_h_sync      = 14'd40;
                tg_h_bp        = 14'd220;
                tg_v_active    = 14'd720;
                tg_v_fp        = 14'd5;
                tg_v_sync      = 14'd5;
                tg_v_bp        = 14'd20;
                tg_hs_pol      = 1'b1;
                tg_vs_pol      = 1'b1;
                out_oversample = 3'd2;
            end
            2'd2: begin // 1080p30 (2x @ 37.125 MHz -> 74.25 MHz pixel clock)
                tg_h_active    = 14'd1920;
                tg_h_fp        = 14'd88;
                tg_h_sync      = 14'd44;
                tg_h_bp        = 14'd148;
                tg_v_active    = 14'd1080;
                tg_v_fp        = 14'd4;
                tg_v_sync      = 14'd5;
                tg_v_bp        = 14'd36;
                tg_hs_pol      = 1'b1;
                tg_vs_pol      = 1'b1;
                out_oversample = 3'd2;
            end
            default: begin // Mode 3: Custom compact timing (for simulation/custom override)
                tg_h_active    = (h_act_s2 >= 14'd4) ? {h_act_s2[13:2], 2'b00} : 14'd16;
                tg_h_fp        = 14'd4;
                tg_h_sync      = 14'd4;
                tg_h_bp        = 14'd4;
                tg_v_active    = (v_act_s2 >= 14'd1) ? v_act_s2 : 14'd8;
                tg_v_fp        = 14'd2;
                tg_v_sync      = 14'd2;
                tg_v_bp        = 14'd2;
                tg_hs_pol      = 1'b1;
                tg_vs_pol      = 1'b1;
                out_oversample = 3'd1;
            end
        endcase
    end

    logic [3:0]  tg_de, tg_hs, tg_vs;
    logic [31:0] tg_r, tg_g, tg_b;

    nicodc_timing_gen_4p u_timing_gen (
        .clk       (tx_clk),
        .rst_n     (tx_rst_n),
        .pix_ready (tx_pix_ready),
        .h_active  (tg_h_active),
        .h_fp      (tg_h_fp),
        .h_sync    (tg_h_sync),
        .h_bp      (tg_h_bp),
        .v_active  (tg_v_active),
        .v_fp      (tg_v_fp),
        .v_sync    (tg_v_sync),
        .v_bp      (tg_v_bp),
        .hs_pol    (tg_hs_pol),
        .vs_pol    (tg_vs_pol),
        .pat_sel   (fb_pat_s2),
        .pix_de    (tg_de),
        .pix_hs    (tg_hs),
        .pix_vs    (tg_vs),
        .pix_r     (tg_r),
        .pix_g     (tg_g),
        .pix_b     (tg_b),
        .frame_cnt (tx_frame_cnt)
    );

    // Absorb duplicated lanes [3:1] of timing gen control signals cleanly
    logic unused_tg;
    assign unused_tg = &{1'b0, tg_de[3:1], tg_hs[3:1], tg_vs[3:1]};

    // =========================================================================
    // 5. Async FIFO Read Port (1-Stage FWFT Register) & SOF Frame-Lock FSM
    // =========================================================================
    logic        rd_buf_valid;

    wire fifo_ram_empty = (rd_gray == wr_gray_s2);

    logic        seen_de_this_frame;
    logic        tx_locked;
    logic        underrun_tog_tx;

    wire tg_vs_active        = (tg_vs[0] == tg_vs_pol);
    wire is_first_active_beat = tg_de[0] && !seen_de_this_frame;
    wire head_is_sof          = rd_buf_data[96];

    // Decide whether to consume the current FWFT head word on this tx_clk cycle
    logic rd_buf_consume;
    logic live_pop_active;
    logic live_use_fifo;
    logic underrun_evt_tx;

    always_comb begin
        rd_buf_consume  = 1'b0;
        live_pop_active = 1'b0;
        live_use_fifo   = 1'b0;
        underrun_evt_tx = 1'b0;

        if (!live_scanout_en_tx) begin
            // Drain FIFO continuously while in fallback mode so pointers stay coherent
            rd_buf_consume = rd_buf_valid;
        end else if (tx_locked) begin
            // Locked to current frame: pop 1 word per active 4-pixel beat
            if (tx_pix_ready && tg_de[0]) begin
                if (rd_buf_valid) begin
                    rd_buf_consume  = 1'b1;
                    live_pop_active = 1'b1;
                    live_use_fifo   = 1'b1;
                end else begin
                    underrun_evt_tx = 1'b1;
                end
            end
        end else begin
            // Unlocked: try to lock on SOF at exact frame_start; otherwise drain stale non-SOF words
            if (tx_pix_ready && is_first_active_beat) begin
                if (rd_buf_valid && head_is_sof) begin
                    rd_buf_consume  = 1'b1;
                    live_pop_active = 1'b1;
                    live_use_fifo   = 1'b1;
                end else begin
                    if (!rd_buf_valid) begin
                        underrun_evt_tx = 1'b1;
                    end else begin
                        // Head is stale non-SOF at frame_start: discard it
                        rd_buf_consume = 1'b1;
                    end
                end
            end else if (rd_buf_valid && !head_is_sof) begin
                // Drain stale non-SOF words during blanking until SOF sits at head
                rd_buf_consume = 1'b1;
            end
        end
    end

    assign ram_rd_en = (!fifo_ram_empty) && ((!rd_buf_valid) || rd_buf_consume);
    wire [PW-1:0] rd_bin_next = rd_bin + {{(PW-1){1'b0}}, 1'b1};

    always_ff @(posedge tx_clk or negedge tx_rst_n) begin
        if (!tx_rst_n) begin
            rd_bin             <= {PW{1'b0}};
            rd_gray            <= {PW{1'b0}};
            rd_buf_valid       <= 1'b0;
            seen_de_this_frame <= 1'b0;
            tx_locked          <= 1'b0;
            underrun_tog_tx    <= 1'b0;
            out_r0             <= 8'd0;
            out_r1             <= 8'd0;
            out_r2             <= 8'd0;
            out_r3             <= 8'd0;
            out_g0             <= 8'd0;
            out_g1             <= 8'd0;
            out_g2             <= 8'd0;
            out_g3             <= 8'd0;
            out_b0             <= 8'd0;
            out_b1             <= 8'd0;
            out_b2             <= 8'd0;
            out_b3             <= 8'd0;
            out_de             <= 1'b0;
            out_hsync          <= 1'b0;
            out_vsync          <= 1'b0;
        end else begin
            // Async FIFO read pointer & FWFT valid
            if (ram_rd_en) begin
                rd_bin       <= rd_bin_next;
                rd_gray      <= bin2gray(rd_bin_next);
                rd_buf_valid <= 1'b1;
            end else if (rd_buf_consume) begin
                rd_buf_valid <= 1'b0;
            end

            // Underrun toggle for CDC to dc_clk
            if (underrun_evt_tx) begin
                underrun_tog_tx <= ~underrun_tog_tx;
            end

            // Track frame boundaries and lock state on active timing beats
            if (tx_pix_ready) begin
                if (tg_vs_active) begin
                    seen_de_this_frame <= 1'b0;
                end else if (tg_de[0]) begin
                    seen_de_this_frame <= 1'b1;
                end

                if (!live_scanout_en_tx) begin
                    tx_locked <= 1'b0;
                end else if (tg_vs_active) begin
                    // Re-verify SOF lock at every frame boundary
                    tx_locked <= 1'b0;
                end else if (!tx_locked && is_first_active_beat && live_pop_active) begin
                    tx_locked <= 1'b1;
                end

                // Registered 4-pixel output stage aligned with timing generator
                out_de    <= tg_de[0];
                out_hsync <= tg_hs[0];
                out_vsync <= tg_vs[0];

                if (!live_scanout_en_tx) begin
                    // Phase 0 fallback pattern (8-color bars + white border + moving box)
                    out_r0 <= tg_r[ 7: 0];
                    out_r1 <= tg_r[15: 8];
                    out_r2 <= tg_r[23:16];
                    out_r3 <= tg_r[31:24];
                    out_g0 <= tg_g[ 7: 0];
                    out_g1 <= tg_g[15: 8];
                    out_g2 <= tg_g[23:16];
                    out_g3 <= tg_g[31:24];
                    out_b0 <= tg_b[ 7: 0];
                    out_b1 <= tg_b[15: 8];
                    out_b2 <= tg_b[23:16];
                    out_b3 <= tg_b[31:24];
                end else if (tg_de[0] && live_use_fifo) begin
                    // Live scanout pixels from async FIFO:
                    // word = {sof[96], p3[95:72], p2[71:48], p1[47:24], p0[23:0]}
                    // each p = {r[23:16], g[15:8], b[7:0]}
                    out_r0 <= rd_buf_data[23:16];
                    out_g0 <= rd_buf_data[15: 8];
                    out_b0 <= rd_buf_data[ 7: 0];
                    out_r1 <= rd_buf_data[47:40];
                    out_g1 <= rd_buf_data[39:32];
                    out_b1 <= rd_buf_data[31:24];
                    out_r2 <= rd_buf_data[71:64];
                    out_g2 <= rd_buf_data[63:56];
                    out_b2 <= rd_buf_data[55:48];
                    out_r3 <= rd_buf_data[95:88];
                    out_g3 <= rd_buf_data[87:80];
                    out_b3 <= rd_buf_data[79:72];
                end else begin
                    // Blanking, waiting for SOF lock, or FIFO underrun -> black
                    out_r0 <= 8'd0;
                    out_r1 <= 8'd0;
                    out_r2 <= 8'd0;
                    out_r3 <= 8'd0;
                    out_g0 <= 8'd0;
                    out_g1 <= 8'd0;
                    out_g2 <= 8'd0;
                    out_g3 <= 8'd0;
                    out_b0 <= 8'd0;
                    out_b1 <= 8'd0;
                    out_b2 <= 8'd0;
                    out_b3 <= 8'd0;
                end
            end
        end
    end

    // =========================================================================
    // 6. Underrun CDC: tx_clk -> dc_clk (toggle synchronizer via nicodc_prim_sync)
    // =========================================================================
    logic underrun_s2, underrun_s3;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_underrun (
        .clk   (dc_clk),
        .rst_n (dc_rst_n),
        .d     (underrun_tog_tx),
        .q     (underrun_s2)
    );

    wire underrun_edge_dc = underrun_s2 ^ underrun_s3;

    always_ff @(posedge dc_clk or negedge dc_rst_n) begin
        if (!dc_rst_n) begin
            underrun_s3    <= 1'b0;
            underrun_pulse <= 1'b0;
            underrun_cnt   <= 32'd0;
        end else begin
            underrun_s3    <= underrun_s2;
            underrun_pulse <= underrun_edge_dc;
            if (underrun_edge_dc) begin
                underrun_cnt <= underrun_cnt + 32'd1;
            end
        end
    end

endmodule
