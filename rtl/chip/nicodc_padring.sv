// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_padring.sv
// ICS55 (ICsprout 55nm LL-ULP 1P6M) Wire-Bond IO Pad Ring Wrapper for Standalone nicodc ASIC.
// Instantiates nicodc_standalone_top with HOST_IF_MODE=0 (24-pin CMOS Parallel Host Bus).
//
// ============================================================================
// Wire-Bond Pad Budget Summary (116 Total Pads @ 55 um minimum pitch, 180 um depth)
// ============================================================================
//   Group                                   | Signal Pads | IO Cell Type / Voltage
//   ----------------------------------------+-------------+---------------------------------
//   1. Clocks & Reset                       |      4      | 3.3V Schmitt IN (refclk, ext_pixclk, por_n, ext_rst_n)
//   2. Host Parallel Bus (HOST_IF_MODE=0)   |     24      | 3.3V CMOS 8mA (hb_clk/rst_n/cs_n/wr/valid/ready/last/irq_n, hb_ad[15:0])
//   3. External Local VRAM/PSRAM Bus        |   23 / 41   | 3.3V CMOS 8mA (cs_n/adv_n/we_n/oe_n/wait, be[W/8-1:0], dq[W-1:0])
//                                           |  (16b/32b)  |   16-bit: 23 pads (116 total); 32-bit: 41 pads (134 total)
//   4. Parallel DPI Display Output          |     28      | 3.3V High-Speed 12mA / ODDR (pclk, de, hsync, vsync, d[23:0])
//   5. DDC/EDID I2C + HPD (HDMI Bridge)     |      3      | 5V-Tolerant Open-Drain IO (scl, sda) + 5V-Tolerant IN (hpd)
//   6. SPI Boot Flash Master (Mode 0)       |      4      | 3.3V CMOS 4mA (spi_cs_n, spi_sck, spi_mosi, spi_miso)
//   7. IEEE 1149.1 JTAG TAP                 |      5      | 3.3V CMOS (tck, trst_n, tms, tdi, tdo tristate)
//   8. DFT / MBIST / Boot Straps / Status   |      9      | 3.3V CMOS (scan_mode, scan_en, mbist_start, strap[3:0], stat[1:0])
//   ----------------------------------------+-------------+---------------------------------
//   Total Signal Pads                       |    100      |
//   Power / Ground Pads (Physical Ring)     |     16      | 4x VDD_CORE (1.2V), 4x VSS_CORE,
//                                           |             | 3x VDD_IO (3.3V),   3x VSS_IO,
//                                           |             | 1x AVDD_PLL (1.2V), 1x AVSS_PLL
//   ----------------------------------------+-------------+---------------------------------
//   GRAND TOTAL WIRE-BOND PADS              |    116      | (~2.04 mm x 2.04 mm min pad-limited)
// ============================================================================
//
// Strap / DFT Pin Multiplexing:
//   - pad_strap[0] : Boot memory mode (0 = LOCAL_VRAM, 1 = SYS_DIRECT)
//   - pad_strap[1] : Hardware PLL escape bypass (1 = force bypass to refclk/ext_pixclk)
//   - pad_strap[2] : Default DPI DDR mode (0 = 24b SDR, 1 = 12b RGB DDR)
//   - pad_strap[3] : Reserved boot option
//   - When pad_dft_scan_mode == 1 or pad_dft_mbist_start == 1:
//       pad_strap[2:0] also drive SRAM EMA margin controls (dft_ema_cfg[2:0]).
//   - pad_stat_done: Outputs mbist_done when MBIST active/complete, else boot_done.
//   - pad_stat_pass: Outputs mbist_pass when MBIST active/complete, else (core_pll_locked & pix_pll_locked).

module nicodc_padring #(
    parameter logic [1:0]  PROFILE_ID       = 2'd0,   // 0=FULL (default), 1=MPW_BASIC
    parameter bit          HAS_WRITEBACK    = 1'b1,
    parameter int          EXT_VRAM_DATA_W  = 16,     // 16 (23 pads, 116 total) or 32 (41 pads, 134 total)
    parameter bit          HAS_SG_DMA       = 1'b1,
    parameter bit          CDC_USE_REGFILE  = 1'b0,
    parameter int          VRAM_READ_LAT    = 2,
    parameter int unsigned PLL_LOCK_CYCLES  = 16,
    parameter int unsigned SPI_CLK_DIV      = 2,
    parameter int unsigned OTP_RD_LATENCY   = 3,
    parameter int          I2C_CLK_DIV      = 250,
    parameter int          HPD_DEBOUNCE_CYC = 200000
) (
    // ---- 1. Clocks & Reset (4 pads) ----
    input  wire        pad_refclk,
    input  wire        pad_ext_pixclk,
    input  wire        pad_por_n,
    input  wire        pad_ext_rst_n,

    // ---- 2. Host Parallel Bus (24 pads, HOST_IF_MODE=0) ----
    input  wire        pad_hb_clk,
    input  wire        pad_hb_rst_n,
    input  wire        pad_hb_cs_n,
    input  wire        pad_hb_wr,
    input  wire        pad_hb_valid,
    output wire        pad_hb_ready,
    input  wire        pad_hb_last,
    output wire        pad_hb_irq_n,
    inout  wire [15:0] pad_hb_ad,

    // ---- 3. External Local VRAM / ADMUX PSRAM Bus (23 pads @ 16b, 41 pads @ 32b) ----
    output wire                         pad_vram_cs_n,
    output wire                         pad_vram_adv_n,
    output wire                         pad_vram_we_n,
    output wire                         pad_vram_oe_n,
    input  wire                         pad_vram_wait,
    output wire [EXT_VRAM_DATA_W/8-1:0] pad_vram_be,
    inout  wire [EXT_VRAM_DATA_W-1:0]   pad_vram_dq,

    // ---- 4. Parallel DPI Display Output (28 pads: 24b SDR / 16b DDR / 12b DDR) ----
    output wire        pad_dpi_pclk,
    output wire        pad_dpi_de,
    output wire        pad_dpi_hsync,
    output wire        pad_dpi_vsync,
    output wire [23:0] pad_dpi_d,

    // ---- 5. 5V-Tolerant Open-Drain DDC I2C + HPD (3 pads) ----
    inout  wire        pad_ddc_scl,
    inout  wire        pad_ddc_sda,
    input  wire        pad_hpd,

    // ---- 6. SPI Boot Flash Master (4 pads) ----
    output wire        pad_spi_cs_n,
    output wire        pad_spi_sck,
    output wire        pad_spi_mosi,
    input  wire        pad_spi_miso,

    // ---- 7. IEEE 1149.1 JTAG TAP (5 pads) ----
    input  wire        pad_jtag_tck,
    input  wire        pad_jtag_trst_n,
    input  wire        pad_jtag_tms,
    input  wire        pad_jtag_tdi,
    output wire        pad_jtag_tdo,

    // ---- 8. DFT / MBIST / Boot Straps / Status Mux (9 pads) ----
    input  wire        pad_dft_scan_mode,
    input  wire        pad_dft_scan_en,
    input  wire        pad_dft_mbist_start,
    input  wire [3:0]  pad_strap,
    output wire        pad_stat_done,
    output wire        pad_stat_pass
);

    // =========================================================================
    // Internal Core-Side Signals
    // =========================================================================
    logic        refclk_i;
    logic        ext_pixclk_i;
    logic        por_n_i;
    logic        ext_rst_n_i;

    logic        hb_clk_i;
    logic        hb_rst_n_i;
    logic        hb_cs_n_i;
    logic        hb_wr_i;
    logic        hb_valid_i;
    logic        hb_ready_o;
    logic        hb_last_i;
    logic        hb_irq_n_o;
    logic [15:0] hb_ad_i;
    logic [15:0] hb_ad_o;
    logic        hb_oe_o;

    logic                         vram_cs_n_o;
    logic                         vram_adv_n_o;
    logic                         vram_we_n_o;
    logic                         vram_oe_n_o;
    logic                         vram_wait_i;
    logic [EXT_VRAM_DATA_W/8-1:0] vram_be_o;
    logic [EXT_VRAM_DATA_W-1:0]   vram_dq_i;
    logic [EXT_VRAM_DATA_W-1:0]   vram_dq_o;
    logic                         vram_dq_oe_o;

    logic        clk_core_int;
    logic        clk_pix_int;
    logic        rst_sys_n_int;
    logic        rst_core_n_int;
    logic        rst_disp_n_int;
    logic        core_pll_locked_int;
    logic        pix_pll_locked_int;
    logic        boot_done_int;
    logic        irq_int;

    logic        dpi_de_o;
    logic        dpi_hsync_o;
    logic        dpi_vsync_o;
    logic [23:0] dpi_data_hi_o;
    logic [23:0] dpi_data_lo_o;
    logic        dpi_ddr_mode_o;
    logic        dpi_pclk_inv_o;

    logic        i2c_scl_oe_o;
    logic        i2c_sda_oe_o;
    logic        i2c_scl_i;
    logic        i2c_sda_i;
    logic        hpd_i;

    logic        spi_cs_n_o;
    logic        spi_sck_o;
    logic        spi_mosi_o;
    logic        spi_miso_i;

    logic        jtag_tck_i;
    logic        jtag_trst_n_i;
    logic        jtag_tms_i;
    logic        jtag_tdi_i;
    logic        jtag_tdo_o;
    logic        jtag_tdo_oe_o;

    logic        dft_scan_mode_i;
    logic        dft_scan_en_i;
    logic        dft_mbist_start_i;
    logic [3:0]  strap_i;
    logic        mbist_done_o;
    logic        mbist_pass_o;
    logic        scan_active_o;

    wire [2:0]   dft_ema_mux = (dft_scan_mode_i || dft_mbist_start_i) ? strap_i[2:0] : 3'd0;
    wire         stat_sel_mbist = dft_mbist_start_i || mbist_done_o;
    wire         stat_done_o    = stat_sel_mbist ? mbist_done_o : boot_done_int;
    wire         stat_pass_o    = stat_sel_mbist ? mbist_pass_o : (core_pll_locked_int & pix_pll_locked_int);

    // =========================================================================
    // IO Pad Cells (ICS55 Foundry Pad Hooks under SYNTHESIS, Behavioral otherwise)
    // =========================================================================
`ifdef NICODC_TARGET_ICS55
`ifdef SYNTHESIS
    // ---- Official ICS55 3.3V GPIO Pad Ring (IC055L_GPIO3P3V_CDG: PDISDU / PDBSDU, 30 um x 119.5 um) ----
    // PDISDU(PAD, PU, PD, C, IE, ST)
    // PDBSDU(PAD, OE, PU, PD, A, S0, S1, S2, C, IE, ST)  -- S[2:0] selects drive strength (011=8mA, 111=12mA)
    PDISDU u_pad_refclk        (.PAD(pad_refclk),          .PU(1'b0), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(refclk_i));
    PDISDU u_pad_ext_pixclk    (.PAD(pad_ext_pixclk),      .PU(1'b0), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(ext_pixclk_i));
    PDISDU u_pad_por_n         (.PAD(pad_por_n),           .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(por_n_i));
    PDISDU u_pad_ext_rst_n     (.PAD(pad_ext_rst_n),       .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(ext_rst_n_i));

    PDISDU u_pad_hb_clk        (.PAD(pad_hb_clk),          .PU(1'b0), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(hb_clk_i));
    PDISDU u_pad_hb_rst_n      (.PAD(pad_hb_rst_n),        .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(hb_rst_n_i));
    PDISDU u_pad_hb_cs_n       (.PAD(pad_hb_cs_n),         .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b0), .C(hb_cs_n_i));
    PDISDU u_pad_hb_wr         (.PAD(pad_hb_wr),           .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(hb_wr_i));
    PDISDU u_pad_hb_valid      (.PAD(pad_hb_valid),        .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(hb_valid_i));
    PDBSDU u_pad_hb_ready      (.PAD(pad_hb_ready),        .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(hb_ready_o), .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDISDU u_pad_hb_last       (.PAD(pad_hb_last),         .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(hb_last_i));
    PDBSDU u_pad_hb_irq_n      (.PAD(pad_hb_irq_n),        .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(hb_irq_n_o), .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());

    genvar gi;
    for (gi = 0; gi < 16; gi = gi + 1) begin : gen_pad_hb_ad
        PDBSDU u_pad_hb_ad (
            .PAD (pad_hb_ad[gi]),
            .OE  (hb_oe_o),
            .PU  (1'b0),
            .PD  (1'b1),
            .A   (hb_ad_o[gi]),
            .S0  (1'b1),
            .S1  (1'b1),
            .S2  (1'b0),
            .IE  (1'b1),
            .ST  (1'b0),
            .C   (hb_ad_i[gi])
        );
    end

    PDBSDU u_pad_vram_cs_n     (.PAD(pad_vram_cs_n),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(vram_cs_n_o),  .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_vram_adv_n    (.PAD(pad_vram_adv_n),      .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(vram_adv_n_o), .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_vram_we_n     (.PAD(pad_vram_we_n),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(vram_we_n_o),  .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_vram_oe_n     (.PAD(pad_vram_oe_n),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(vram_oe_n_o),  .S0(1'b1), .S1(1'b1), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDISDU u_pad_vram_wait     (.PAD(pad_vram_wait),       .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(vram_wait_i));
    for (gi = 0; gi < (EXT_VRAM_DATA_W / 8); gi = gi + 1) begin : gen_pad_vram_be
        PDBSDU u_pad_vram_be (
            .PAD (pad_vram_be[gi]),
            .OE  (1'b1),
            .PU  (1'b0),
            .PD  (1'b0),
            .A   (vram_be_o[gi]),
            .S0  (1'b1),
            .S1  (1'b1),
            .S2  (1'b0),
            .IE  (1'b0),
            .ST  (1'b0),
            .C   ()
        );
    end

    for (gi = 0; gi < EXT_VRAM_DATA_W; gi = gi + 1) begin : gen_pad_vram_dq
        PDBSDU u_pad_vram_dq (
            .PAD (pad_vram_dq[gi]),
            .OE  (vram_dq_oe_o),
            .PU  (1'b0),
            .PD  (1'b1),
            .A   (vram_dq_o[gi]),
            .S0  (1'b1),
            .S1  (1'b1),
            .S2  (1'b0),
            .IE  (1'b1),
            .ST  (1'b0),
            .C   (vram_dq_i[gi])
        );
    end

    wire dpi_pclk_drv = dpi_pclk_inv_o ? ~clk_pix_int : clk_pix_int;
    PDBSDU u_pad_dpi_pclk      (.PAD(pad_dpi_pclk),        .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(dpi_pclk_drv), .S0(1'b1), .S1(1'b1), .S2(1'b1), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_dpi_de        (.PAD(pad_dpi_de),          .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(dpi_de_o),     .S0(1'b1), .S1(1'b1), .S2(1'b1), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_dpi_hsync     (.PAD(pad_dpi_hsync),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(dpi_hsync_o),  .S0(1'b1), .S1(1'b1), .S2(1'b1), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_dpi_vsync     (.PAD(pad_dpi_vsync),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(dpi_vsync_o),  .S0(1'b1), .S1(1'b1), .S2(1'b1), .IE(1'b0), .ST(1'b0), .C());

    for (gi = 0; gi < 24; gi = gi + 1) begin : gen_pad_dpi_d
        wire dpi_d_mux = dpi_ddr_mode_o
                         ? (clk_pix_int ? dpi_data_hi_o[gi] : dpi_data_lo_o[gi])
                         : dpi_data_hi_o[gi];
        PDBSDU u_pad_dpi_d (
            .PAD (pad_dpi_d[gi]),
            .OE  (1'b1),
            .PU  (1'b0),
            .PD  (1'b0),
            .A   (dpi_d_mux),
            .S0  (1'b1),
            .S1  (1'b1),
            .S2  (1'b1),
            .IE  (1'b0),
            .ST  (1'b0),
            .C   ()
        );
    end

    // Open-drain DDC I2C (external 3.3V<->5V level shifter e.g. TXS0102/PCA9306 on board) + HPD
    PDBSDU u_pad_ddc_scl       (.PAD(pad_ddc_scl),         .OE(i2c_scl_oe_o), .PU(1'b1), .PD(1'b0), .A(1'b0), .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b1), .ST(1'b1), .C(i2c_scl_i));
    PDBSDU u_pad_ddc_sda       (.PAD(pad_ddc_sda),         .OE(i2c_sda_oe_o), .PU(1'b1), .PD(1'b0), .A(1'b0), .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b1), .ST(1'b1), .C(i2c_sda_i));
    PDISDU u_pad_hpd           (.PAD(pad_hpd),             .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b1), .C(hpd_i));

    PDBSDU u_pad_spi_cs_n      (.PAD(pad_spi_cs_n),        .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(spi_cs_n_o),   .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_spi_sck       (.PAD(pad_spi_sck),         .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(spi_sck_o),    .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_spi_mosi      (.PAD(pad_spi_mosi),        .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(spi_mosi_o),   .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDISDU u_pad_spi_miso      (.PAD(pad_spi_miso),        .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b0), .C(spi_miso_i));

    PDISDU u_pad_jtag_tck      (.PAD(pad_jtag_tck),        .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b1), .C(jtag_tck_i));
    PDISDU u_pad_jtag_trst_n   (.PAD(pad_jtag_trst_n),     .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b1), .C(jtag_trst_n_i));
    PDISDU u_pad_jtag_tms      (.PAD(pad_jtag_tms),        .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b0), .C(jtag_tms_i));
    PDISDU u_pad_jtag_tdi      (.PAD(pad_jtag_tdi),        .PU(1'b1), .PD(1'b0), .IE(1'b1), .ST(1'b0), .C(jtag_tdi_i));
    PDBSDU u_pad_jtag_tdo      (.PAD(pad_jtag_tdo),        .OE(jtag_tdo_oe_o), .PU(1'b0), .PD(1'b0), .A(jtag_tdo_o), .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());

    PDISDU u_pad_dft_scan_mode (.PAD(pad_dft_scan_mode),   .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(dft_scan_mode_i));
    PDISDU u_pad_dft_scan_en   (.PAD(pad_dft_scan_en),     .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(dft_scan_en_i));
    PDISDU u_pad_dft_mbist     (.PAD(pad_dft_mbist_start), .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(dft_mbist_start_i));
    for (gi = 0; gi < 4; gi = gi + 1) begin : gen_pad_strap
        PDISDU u_pad_strap     (.PAD(pad_strap[gi]),       .PU(1'b0), .PD(1'b1), .IE(1'b1), .ST(1'b0), .C(strap_i[gi]));
    end
    PDBSDU u_pad_stat_done     (.PAD(pad_stat_done),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(stat_done_o),  .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
    PDBSDU u_pad_stat_pass     (.PAD(pad_stat_pass),       .OE(1'b1), .PU(1'b0), .PD(1'b0), .A(stat_pass_o),  .S0(1'b1), .S1(1'b0), .S2(1'b0), .IE(1'b0), .ST(1'b0), .C());
`else
    // ---- Behavioral Pad Ring Model (Simulation & Lint) ----
    assign refclk_i          = pad_refclk;
    assign ext_pixclk_i      = pad_ext_pixclk;
    assign por_n_i           = pad_por_n;
    assign ext_rst_n_i       = pad_ext_rst_n;

    assign hb_clk_i          = pad_hb_clk;
    assign hb_rst_n_i        = pad_hb_rst_n;
    assign hb_cs_n_i         = pad_hb_cs_n;
    assign hb_wr_i           = pad_hb_wr;
    assign hb_valid_i        = pad_hb_valid;
    assign pad_hb_ready      = hb_ready_o;
    assign hb_last_i         = pad_hb_last;
    assign pad_hb_irq_n      = hb_irq_n_o;
    assign pad_hb_ad         = hb_oe_o ? hb_ad_o : 16'bz;
    assign hb_ad_i           = pad_hb_ad;

    assign pad_vram_cs_n     = vram_cs_n_o;
    assign pad_vram_adv_n    = vram_adv_n_o;
    assign pad_vram_we_n     = vram_we_n_o;
    assign pad_vram_oe_n     = vram_oe_n_o;
    assign vram_wait_i       = pad_vram_wait;
    assign pad_vram_be       = vram_be_o;
    assign pad_vram_dq       = vram_dq_oe_o ? vram_dq_o : {EXT_VRAM_DATA_W{1'bz}};
    assign vram_dq_i         = pad_vram_dq;

    assign pad_dpi_pclk      = dpi_pclk_inv_o ? ~clk_pix_int : clk_pix_int;
    assign pad_dpi_de        = dpi_de_o;
    assign pad_dpi_hsync     = dpi_hsync_o;
    assign pad_dpi_vsync     = dpi_vsync_o;
    assign pad_dpi_d         = dpi_ddr_mode_o
                               ? (clk_pix_int ? dpi_data_hi_o : dpi_data_lo_o)
                               : dpi_data_hi_o;

    // 5V-tolerant Open-Drain DDC I2C: oe=1 drives low, oe=0 releases Hi-Z
    assign pad_ddc_scl       = i2c_scl_oe_o ? 1'b0 : 1'bz;
    assign pad_ddc_sda       = i2c_sda_oe_o ? 1'b0 : 1'bz;
    assign i2c_scl_i         = pad_ddc_scl;
    assign i2c_sda_i         = pad_ddc_sda;
    assign hpd_i             = pad_hpd;

    assign pad_spi_cs_n      = spi_cs_n_o;
    assign pad_spi_sck       = spi_sck_o;
    assign pad_spi_mosi      = spi_mosi_o;
    assign spi_miso_i        = pad_spi_miso;

    assign jtag_tck_i        = pad_jtag_tck;
    assign jtag_trst_n_i     = pad_jtag_trst_n;
    assign jtag_tms_i        = pad_jtag_tms;
    assign jtag_tdi_i        = pad_jtag_tdi;
    assign pad_jtag_tdo      = jtag_tdo_oe_o ? jtag_tdo_o : 1'bz;

    assign dft_scan_mode_i   = pad_dft_scan_mode;
    assign dft_scan_en_i     = pad_dft_scan_en;
    assign dft_mbist_start_i = pad_dft_mbist_start;
    assign strap_i           = pad_strap;
    assign pad_stat_done     = stat_done_o;
    assign pad_stat_pass     = stat_pass_o;
`endif
`else
    // ---- Default Behavioral Pad Ring Model (Simulation & Lint) ----
    assign refclk_i          = pad_refclk;
    assign ext_pixclk_i      = pad_ext_pixclk;
    assign por_n_i           = pad_por_n;
    assign ext_rst_n_i       = pad_ext_rst_n;

    assign hb_clk_i          = pad_hb_clk;
    assign hb_rst_n_i        = pad_hb_rst_n;
    assign hb_cs_n_i         = pad_hb_cs_n;
    assign hb_wr_i           = pad_hb_wr;
    assign hb_valid_i        = pad_hb_valid;
    assign pad_hb_ready      = hb_ready_o;
    assign hb_last_i         = pad_hb_last;
    assign pad_hb_irq_n      = hb_irq_n_o;
    assign pad_hb_ad         = hb_oe_o ? hb_ad_o : 16'bz;
    assign hb_ad_i           = pad_hb_ad;

    assign pad_vram_cs_n     = vram_cs_n_o;
    assign pad_vram_adv_n    = vram_adv_n_o;
    assign pad_vram_we_n     = vram_we_n_o;
    assign pad_vram_oe_n     = vram_oe_n_o;
    assign vram_wait_i       = pad_vram_wait;
    assign pad_vram_be       = vram_be_o;
    assign pad_vram_dq       = vram_dq_oe_o ? vram_dq_o : {EXT_VRAM_DATA_W{1'bz}};
    assign vram_dq_i         = pad_vram_dq;

    assign pad_dpi_pclk      = dpi_pclk_inv_o ? ~clk_pix_int : clk_pix_int;
    assign pad_dpi_de        = dpi_de_o;
    assign pad_dpi_hsync     = dpi_hsync_o;
    assign pad_dpi_vsync     = dpi_vsync_o;
    assign pad_dpi_d         = dpi_ddr_mode_o
                               ? (clk_pix_int ? dpi_data_hi_o : dpi_data_lo_o)
                               : dpi_data_hi_o;

    // 5V-tolerant Open-Drain DDC I2C: oe=1 drives low, oe=0 releases Hi-Z
    assign pad_ddc_scl       = i2c_scl_oe_o ? 1'b0 : 1'bz;
    assign pad_ddc_sda       = i2c_sda_oe_o ? 1'b0 : 1'bz;
    assign i2c_scl_i         = pad_ddc_scl;
    assign i2c_sda_i         = pad_ddc_sda;
    assign hpd_i             = pad_hpd;

    assign pad_spi_cs_n      = spi_cs_n_o;
    assign pad_spi_sck       = spi_sck_o;
    assign pad_spi_mosi      = spi_mosi_o;
    assign spi_miso_i        = pad_spi_miso;

    assign jtag_tck_i        = pad_jtag_tck;
    assign jtag_trst_n_i     = pad_jtag_trst_n;
    assign jtag_tms_i        = pad_jtag_tms;
    assign jtag_tdi_i        = pad_jtag_tdi;
    assign pad_jtag_tdo      = jtag_tdo_oe_o ? jtag_tdo_o : 1'bz;

    assign dft_scan_mode_i   = pad_dft_scan_mode;
    assign dft_scan_en_i     = pad_dft_scan_en;
    assign dft_mbist_start_i = pad_dft_mbist_start;
    assign strap_i           = pad_strap;
    assign pad_stat_done     = stat_done_o;
    assign pad_stat_pass     = stat_pass_o;
`endif

    // =========================================================================
    // Standalone ASIC Core Top Instance (HOST_IF_MODE = 0, ICS55 CMOS IO)
    // =========================================================================
    // Unused PCIe output wires (inactive in HOST_IF_MODE = 0)
    logic        un_bar2_awr, un_bar2_wr, un_bar2_bv, un_bar2_arr, un_bar2_rv, un_bar2_rl;
    logic [3:0]  un_bar2_bid, un_bar2_rid;
    logic [1:0]  un_bar2_br,  un_bar2_rr;
    logic [63:0] un_bar2_rd;
    logic        un_bar4_awr, un_bar4_wr, un_bar4_bv, un_bar4_arr, un_bar4_rv, un_bar4_rl;
    logic [3:0]  un_bar4_bid, un_bar4_rid;
    logic [1:0]  un_bar4_br,  un_bar4_rr;
    logic [63:0] un_bar4_rd;
    logic        un_mst_arv, un_mst_rr, un_mst_awv, un_mst_wv, un_mst_wl, un_mst_br;
    logic [3:0]  un_mst_arid, un_mst_arqos, un_mst_awid;
    logic [47:0] un_mst_ara, un_mst_awa;
    logic [7:0]  un_mst_arl, un_mst_awl;
    logic [2:0]  un_mst_ars, un_mst_aws;
    logic [1:0]  un_mst_arb, un_mst_awb;
    logic [127:0] un_mst_wd;
    logic [15:0] un_mst_ws;
    logic [3:0]  un_pcie_irq;
    logic        un_pcie_msi_req, un_pcie_flr_done;
    logic [2:0]  un_pcie_msi_vec;

    // Unused external GPU wires (inactive in standalone DC padring)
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
        .PROFILE_ID       (PROFILE_ID),
        .HOST_IF_MODE     (1'b0),
        .HAS_WRITEBACK    (HAS_WRITEBACK),
        .EXT_VRAM_DATA_W  (EXT_VRAM_DATA_W),
        .VRAM_READ_LAT    (VRAM_READ_LAT),
        .HAS_SG_DMA       (HAS_SG_DMA),
        .HAS_EXT_GPU      (1'b0),
        .CDC_USE_REGFILE  (CDC_USE_REGFILE),
        .PLL_LOCK_CYCLES  (PLL_LOCK_CYCLES),
        .SIM_USE_EXT_VCO  (1'b0),
        .SPI_CLK_DIV      (SPI_CLK_DIV),
        .OTP_RD_LATENCY   (OTP_RD_LATENCY),
        .I2C_CLK_DIV      (I2C_CLK_DIV),
        .HPD_DEBOUNCE_CYC (HPD_DEBOUNCE_CYC)
    ) u_core_top (
        .refclk              (refclk_i),
        .ext_pixclk          (ext_pixclk_i),
        .por_n               (por_n_i),
        .ext_rst_n           (ext_rst_n_i),
        .ext_clk_bypass_i    (1'b0),
        .sim_core_vco_clk    (1'b0),
        .sim_pix_vco_clk     (1'b0),
        .strap_pins_i        (strap_i),
        .dft_scan_mode_i     (dft_scan_mode_i),
        .dft_scan_en_i       (dft_scan_en_i),
        .dft_mbist_start_i   (dft_mbist_start_i),
        .dft_ema_cfg_i       (dft_ema_mux),
        .mbist_done_o        (mbist_done_o),
        .mbist_pass_o        (mbist_pass_o),
        .scan_active_o       (scan_active_o),
        .jtag_tck            (jtag_tck_i),
        .jtag_trst_n         (jtag_trst_n_i),
        .jtag_tms            (jtag_tms_i),
        .jtag_tdi            (jtag_tdi_i),
        .jtag_tdo            (jtag_tdo_o),
        .jtag_tdo_oe         (jtag_tdo_oe_o),
        .spi_cs_n            (spi_cs_n_o),
        .spi_sck             (spi_sck_o),
        .spi_mosi            (spi_mosi_o),
        .spi_miso            (spi_miso_i),
        .vram_mem_cs_n       (vram_cs_n_o),
        .vram_mem_adv_n      (vram_adv_n_o),
        .vram_mem_we_n       (vram_we_n_o),
        .vram_mem_oe_n       (vram_oe_n_o),
        .vram_mem_dq_in      (vram_dq_i),
        .vram_mem_dq_out     (vram_dq_o),
        .vram_mem_dq_oe      (vram_dq_oe_o),
        .vram_mem_be         (vram_be_o),
        .vram_mem_wait       (vram_wait_i),
        .dpi_de              (dpi_de_o),
        .dpi_hsync           (dpi_hsync_o),
        .dpi_vsync           (dpi_vsync_o),
        .dpi_data_hi         (dpi_data_hi_o),
        .dpi_data_lo         (dpi_data_lo_o),
        .dpi_ddr_mode        (dpi_ddr_mode_o),
        .dpi_pclk_inv        (dpi_pclk_inv_o),
        .i2c_scl_oe          (i2c_scl_oe_o),
        .i2c_sda_oe          (i2c_sda_oe_o),
        .i2c_scl_in          (i2c_scl_i),
        .i2c_sda_in          (i2c_sda_i),
        .hpd_in              (hpd_i),
        .hb_clk              (hb_clk_i),
        .hb_rst_n            (hb_rst_n_i),
        .hb_cs_n             (hb_cs_n_i),
        .hb_wr               (hb_wr_i),
        .hb_valid            (hb_valid_i),
        .hb_ready            (hb_ready_o),
        .hb_last             (hb_last_i),
        .hb_addr_or_data_in  (hb_ad_i),
        .hb_data_out         (hb_ad_o),
        .hb_oe               (hb_oe_o),
        .hb_irq_n            (hb_irq_n_o),
        .s_pcie_bar2_awready (un_bar2_awr),
        .s_pcie_bar2_wready  (un_bar2_wr),
        .s_pcie_bar2_bvalid  (un_bar2_bv),
        .s_pcie_bar2_bid     (un_bar2_bid),
        .s_pcie_bar2_bresp   (un_bar2_br),
        .s_pcie_bar2_arready (un_bar2_arr),
        .s_pcie_bar2_rvalid  (un_bar2_rv),
        .s_pcie_bar2_rid     (un_bar2_rid),
        .s_pcie_bar2_rdata   (un_bar2_rd),
        .s_pcie_bar2_rresp   (un_bar2_rr),
        .s_pcie_bar2_rlast   (un_bar2_rl),
        .s_pcie_bar4_awready (un_bar4_awr),
        .s_pcie_bar4_wready  (un_bar4_wr),
        .s_pcie_bar4_bvalid  (un_bar4_bv),
        .s_pcie_bar4_bid     (un_bar4_bid),
        .s_pcie_bar4_bresp   (un_bar4_br),
        .s_pcie_bar4_arready (un_bar4_arr),
        .s_pcie_bar4_rvalid  (un_bar4_rv),
        .s_pcie_bar4_rid     (un_bar4_rid),
        .s_pcie_bar4_rdata   (un_bar4_rd),
        .s_pcie_bar4_rresp   (un_bar4_rr),
        .s_pcie_bar4_rlast   (un_bar4_rl),
        .m_pcie_mst_arvalid  (un_mst_arv),
        .m_pcie_mst_arid     (un_mst_arid),
        .m_pcie_mst_araddr   (un_mst_ara),
        .m_pcie_mst_arlen    (un_mst_arl),
        .m_pcie_mst_arsize   (un_mst_ars),
        .m_pcie_mst_arburst  (un_mst_arb),
        .m_pcie_mst_arqos    (un_mst_arqos),
        .m_pcie_mst_rready   (un_mst_rr),
        .m_pcie_mst_awvalid  (un_mst_awv),
        .m_pcie_mst_awid     (un_mst_awid),
        .m_pcie_mst_awaddr   (un_mst_awa),
        .m_pcie_mst_awlen    (un_mst_awl),
        .m_pcie_mst_awsize   (un_mst_aws),
        .m_pcie_mst_awburst  (un_mst_awb),
        .m_pcie_mst_wvalid   (un_mst_wv),
        .m_pcie_mst_wdata    (un_mst_wd),
        .m_pcie_mst_wstrb    (un_mst_ws),
        .m_pcie_mst_wlast    (un_mst_wl),
        .m_pcie_mst_bready   (un_mst_br),
        .pcie_irq_vec        (un_pcie_irq),
        .pcie_msi_req        (un_pcie_msi_req),
        .pcie_msi_vec        (un_pcie_msi_vec),
        .pcie_flr_done       (un_pcie_flr_done),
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
        .clk_core_o          (clk_core_int),
        .clk_pix_o           (clk_pix_int),
        .rst_sys_n_o         (rst_sys_n_int),
        .rst_core_n_o        (rst_core_n_int),
        .rst_disp_n_o        (rst_disp_n_int),
        .core_pll_locked_o   (core_pll_locked_int),
        .pix_pll_locked_o    (pix_pll_locked_int),
        .boot_done_o         (boot_done_int),
        .irq_o               (irq_int)
    );

    // Absorb internal telemetry & unused inactive PCIe / ext-GPU wires cleanly for -Wall lint
    logic unused_padring_sigs;
    assign unused_padring_sigs = &{
        1'b0,
        clk_core_int, rst_sys_n_int, rst_core_n_int, rst_disp_n_int, irq_int, scan_active_o,
        un_bar2_awr, un_bar2_wr, un_bar2_bv, un_bar2_bid, un_bar2_br,
        un_bar2_arr, un_bar2_rv, un_bar2_rid, un_bar2_rd, un_bar2_rr, un_bar2_rl,
        un_bar4_awr, un_bar4_wr, un_bar4_bv, un_bar4_bid, un_bar4_br,
        un_bar4_arr, un_bar4_rv, un_bar4_rid, un_bar4_rd, un_bar4_rr, un_bar4_rl,
        un_mst_arv, un_mst_arid, un_mst_ara, un_mst_arl, un_mst_ars, un_mst_arb, un_mst_arqos,
        un_mst_rr, un_mst_awv, un_mst_awid, un_mst_awa, un_mst_awl, un_mst_aws, un_mst_awb,
        un_mst_wv, un_mst_wd, un_mst_ws, un_mst_wl, un_mst_br,
        un_pcie_irq, un_pcie_msi_req, un_pcie_msi_vec, un_pcie_flr_done,
        un_gpu_csr_awv, un_gpu_csr_awa, un_gpu_csr_wv, un_gpu_csr_wd, un_gpu_csr_ws, un_gpu_csr_br,
        un_gpu_csr_arv, un_gpu_csr_ara, un_gpu_csr_rr,
        un_gpu_axi_arr, un_gpu_axi_rv, un_gpu_axi_rid, un_gpu_axi_rd, un_gpu_axi_rr, un_gpu_axi_rl,
        un_gpu_axi_awr, un_gpu_axi_wr, un_gpu_axi_bv, un_gpu_axi_bid, un_gpu_axi_br,
        un_clk_gpu, un_rst_gpu_n, un_dft_sm, un_dft_se, un_dft_icg, un_mbist_en, un_dft_ema
    };

endmodule
