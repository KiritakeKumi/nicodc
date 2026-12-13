// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_boot_otp.sv
// ICS55 55nm ASIC Chip System Block (CHIP_SYS: 0x2200..0x22FF):
//   - CHIP_SYS CSR block over 32-bit AXI4-Lite (CHIP_ID="NI55", BOOT_STATUS,
//     OTP_CTRL/ADDR/RDATA, WDOG_CTRL, DFT_STATUS)
//   - Power-on Boot Sequencer + SPI Mode 0 Flash Master reader (reads optional
//     16-byte header/trim from external SPI flash; gracefully falls back to
//     OTP/strap defaults if flash is absent or blank so chip always boots < 1 ms)
//   - 64x32-bit OTP/eFuse macro wrapper (zero `initial` under SYNTHESIS; foundry
//     macro hook under `NICODC_TARGET_ICS55` + `SYNTHESIS`)
//   - 4-bit boot/memory-mode strap pin latcher (bit0=SYS_DIRECT vs LOCAL_VRAM,
//     bit1=bypass PLL, bit2=DPI DDR default, bit3=reserved/boot-opt)
//   - AXI bus-hang Watchdog timer emitting wdog_timeout_pulse

module nicodc_boot_otp #(
    parameter int unsigned SPI_CLK_DIV    = 2,   // Half-period in clk cycles (SCK = clk / (2*SPI_CLK_DIV))
    parameter int unsigned OTP_RD_LATENCY = 3    // OTP macro read latency in clk cycles
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- External Strap Pins (latched once immediately after reset release) ----
    input  logic [3:0]  strap_pins_i,

    // ---- External SPI Flash Master Interface (Mode 0: CPOL=0, CPHA=0) ----
    output logic        spi_cs_n,
    output logic        spi_sck,
    output logic        spi_mosi,
    input  logic        spi_miso,

    // ---- DFT / MBIST Status Inputs (from nicodc_dft_ctrl) ----
    input  logic        dft_mbist_done_i = 1'b0,
    input  logic        dft_mbist_pass_i = 1'b0,
    input  logic        dft_scan_active_i = 1'b0,

    // ---- AXI Bus Watchdog Activity Monitor ----
    input  logic        bus_txn_active_i = 1'b0,
    output logic        wdog_en_o,
    output logic [4:0]  wdog_timeout_shift_o,
    output logic        wdog_timeout_pulse_o,

    // ---- Boot & Configuration Outputs ----
    output logic        boot_done_o,
    output logic        boot_spi_ok_o,
    output logic        boot_otp_ok_o,
    output logic [3:0]  strap_mode_o,
    output logic        boot_mem_mode_o,      // 0 = LOCAL_VRAM, 1 = SYS_DIRECT
    output logic        boot_bypass_pll_o,    // 1 = bypass PLL (strap bit 1)
    output logic        boot_dpi_ddr_o,       // 1 = DPI DDR default (strap bit 2 or SPI override)
    output logic [31:0] boot_trim_o,          // Loaded trim word (SPI header > OTP word 0 > default)

    // ---- 32-bit AXI4-Lite CSR Slave (0x2200..0x22FF) ----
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

    localparam logic [31:0] SPI_HDR_MAGIC     = 32'h4E49_3535; // "NI55"
    localparam logic [31:0] SPI_HDR_XOR_SALT  = 32'hA5A5_5A5A;
    localparam logic [31:0] DEFAULT_TRIM_WORD = 32'h0055_0000;

    // =========================================================================
    // 1. 64x32-bit OTP / eFuse Macro Wrapper
    // =========================================================================
    logic        otp_req_start;
    logic [5:0]  otp_req_addr;
    logic        otp_busy_q;
    logic        otp_done_pulse;
    logic [31:0] otp_rdata_q;
    logic [31:0] otp_macro_q;
    logic        otp_macro_rd_en;

`ifdef NICODC_TARGET_ICS55
`ifdef SYNTHESIS
    // Foundry ICS55 2Kb (64x32-bit) OTP/eFuse hard macro hook (black-box)
    logic otp_macro_valid_unused;
    (* dont_touch = "true" *)
    ics55_efuse_64x32 u_ics55_efuse_otp (
        .CLK      (clk),
        .RSTN     (rst_n),
        .RD_EN    (otp_macro_rd_en),
        .ADDR     (otp_req_addr),
        .Q        (otp_macro_q),
        .RD_VALID (otp_macro_valid_unused)
    );
`else
    // ICS55 simulation behavioral model (non-synthesis)
    logic [31:0] otp_mem [0:63];
    initial begin
        otp_mem[0] = 32'h5452_494D; // "TRIM" - valid default factory trim
        otp_mem[1] = 32'h4943_5335; // "ICS5" - foundry/lot identifier
        for (int i = 2; i < 64; i++) begin
            otp_mem[i] = 32'h0550_0000 | (32'(i) << 8) | (32'(i) ^ 32'h0000_005A);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            otp_macro_q <= 32'd0;
        end else if (otp_macro_rd_en) begin
            otp_macro_q <= otp_mem[otp_req_addr];
        end
    end
`endif
`else
`ifdef SYNTHESIS
    // Synthesizable non-ICS55 fallback (zero `initial` blocks)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            otp_macro_q <= 32'd0;
        end else if (otp_macro_rd_en) begin
            case (otp_req_addr)
                6'd0:    otp_macro_q <= 32'h5452_494D;
                6'd1:    otp_macro_q <= 32'h4943_5335;
                default: otp_macro_q <= {16'h0550, 2'b00, otp_req_addr, (8'(otp_req_addr) ^ 8'h5A)};
            endcase
        end
    end
`else
    // Default Verilator / behavioral simulation OTP array
    logic [31:0] otp_mem [0:63];
    initial begin
        otp_mem[0] = 32'h5452_494D; // "TRIM" - valid default factory trim
        otp_mem[1] = 32'h4943_5335; // "ICS5" - foundry/lot identifier
        for (int i = 2; i < 64; i++) begin
            otp_mem[i] = 32'h0550_0000 | (32'(i) << 8) | (32'(i) ^ 32'h0000_005A);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            otp_macro_q <= 32'd0;
        end else if (otp_macro_rd_en) begin
            otp_macro_q <= otp_mem[otp_req_addr];
        end
    end
`endif
`endif

    // OTP Read Sequencer (handles deterministic read latency and BUSY flag)
    localparam int unsigned OTP_CNT_W = (OTP_RD_LATENCY <= 2) ? 2 : $clog2(OTP_RD_LATENCY + 1);
    logic [OTP_CNT_W-1:0] otp_lat_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            otp_busy_q      <= 1'b0;
            otp_done_pulse  <= 1'b0;
            otp_macro_rd_en <= 1'b0;
            otp_lat_cnt     <= '0;
            otp_rdata_q     <= 32'd0;
        end else begin
            otp_done_pulse  <= 1'b0;
            otp_macro_rd_en <= 1'b0;

            if (!otp_busy_q) begin
                if (otp_req_start) begin
                    otp_busy_q      <= 1'b1;
                    otp_macro_rd_en <= 1'b1;
                    otp_lat_cnt     <= OTP_CNT_W'(OTP_RD_LATENCY - 1);
                end
            end else begin
                if (otp_lat_cnt == '0) begin
                    otp_busy_q     <= 1'b0;
                    otp_done_pulse <= 1'b1;
                    otp_rdata_q    <= otp_macro_q;
                end else begin
                    otp_lat_cnt <= otp_lat_cnt - OTP_CNT_W'(1);
                end
            end
        end
    end

    // =========================================================================
    // 2. Power-On Boot Sequencer & SPI Flash Master (Mode 0, 16-Byte Header)
    // =========================================================================
    typedef enum logic [2:0] {
        BOOT_LATCH_STRAPS = 3'd0,
        BOOT_OTP_START    = 3'd1,
        BOOT_OTP_WAIT     = 3'd2,
        BOOT_SPI_SETUP    = 3'd3,
        BOOT_SPI_XFER     = 3'd4,
        BOOT_SPI_CHECK    = 3'd5,
        BOOT_DONE         = 3'd6
    } boot_state_t;

    boot_state_t boot_st;

    logic [3:0]  strap_mode_q;
    logic        boot_done_q;
    logic        spi_ok_q;
    logic        otp_ok_q;
    logic [31:0] boot_trim_q;
    logic        boot_mem_mode_q;
    logic        boot_dpi_ddr_q;

    // SPI Master state (20 bytes total: 4 cmd+addr + 16 header bytes = 160 bits)
    localparam int unsigned SPI_DIV_W = (SPI_CLK_DIV <= 2) ? 2 : $clog2(SPI_CLK_DIV + 1);
    logic [SPI_DIV_W-1:0] spi_div_cnt;
    logic [4:0]           spi_byte_idx;    // 0..19
    logic [2:0]           spi_bit_idx;     // 7..0 (MSB first)
    logic [7:0]           spi_tx_shift;
    logic [7:0]           spi_rx_shift;
    logic                 spi_sck_q;
    logic                 spi_cs_n_q;
    logic                 spi_mosi_q;
    logic [31:0]          spi_hdr_words [0:3];

    // Software OTP control registers (accessible once boot OTP read completes)
    logic        sw_otp_start_pulse;
    logic [5:0]  reg_otp_addr;

    assign otp_req_start = (boot_st == BOOT_OTP_START) ? 1'b1 :
                           ((boot_st == BOOT_DONE) ? sw_otp_start_pulse : 1'b0);
    assign otp_req_addr  = (boot_st == BOOT_OTP_START || boot_st == BOOT_OTP_WAIT) ? 6'd0 :
                           reg_otp_addr;

    function automatic logic [7:0] spi_cmd_byte(input logic [4:0] bidx);
        case (bidx)
            5'd0:    return 8'h03; // Standard NOR Flash READ
            default: return 8'h00; // 24-bit addr 0x000000 + dummy TX during 16-byte RX
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            boot_st         <= BOOT_LATCH_STRAPS;
            strap_mode_q    <= 4'd0;
            boot_done_q     <= 1'b0;
            spi_ok_q        <= 1'b0;
            otp_ok_q        <= 1'b0;
            boot_trim_q     <= DEFAULT_TRIM_WORD;
            boot_mem_mode_q <= 1'b0;
            boot_dpi_ddr_q  <= 1'b0;

            spi_div_cnt     <= '0;
            spi_byte_idx    <= 5'd0;
            spi_bit_idx     <= 3'd7;
            spi_tx_shift    <= 8'd0;
            spi_rx_shift    <= 8'd0;
            spi_sck_q       <= 1'b0;
            spi_cs_n_q      <= 1'b1;
            spi_mosi_q      <= 1'b0;
            for (int w = 0; w < 4; w++) begin
                spi_hdr_words[w] <= 32'd0;
            end
        end else begin
            case (boot_st)
                BOOT_LATCH_STRAPS: begin
                    strap_mode_q    <= strap_pins_i;
                    boot_mem_mode_q <= strap_pins_i[0];
                    boot_dpi_ddr_q  <= strap_pins_i[2];
                    boot_st         <= BOOT_OTP_START;
                end

                BOOT_OTP_START: begin
                    boot_st <= BOOT_OTP_WAIT;
                end

                BOOT_OTP_WAIT: begin
                    if (otp_done_pulse) begin
                        if ((otp_rdata_q != 32'h0000_0000) && (otp_rdata_q != 32'hFFFF_FFFF)) begin
                            otp_ok_q    <= 1'b1;
                            boot_trim_q <= otp_rdata_q;
                        end else begin
                            otp_ok_q <= 1'b0;
                        end
                        boot_st <= BOOT_SPI_SETUP;
                    end
                end

                BOOT_SPI_SETUP: begin
                    spi_cs_n_q   <= 1'b0;
                    spi_sck_q    <= 1'b0;
                    spi_byte_idx <= 5'd0;
                    spi_bit_idx  <= 3'd7;
                    spi_tx_shift <= 8'h03;
                    spi_mosi_q   <= 1'b0; // MSB of 8'h03
                    spi_rx_shift <= 8'd0;
                    spi_div_cnt  <= SPI_DIV_W'(SPI_CLK_DIV - 1);
                    boot_st      <= BOOT_SPI_XFER;
                end

                BOOT_SPI_XFER: begin
                    if (spi_div_cnt != '0) begin
                        spi_div_cnt <= spi_div_cnt - SPI_DIV_W'(1);
                    end else begin
                        spi_div_cnt <= SPI_DIV_W'(SPI_CLK_DIV - 1);
                        if (!spi_sck_q) begin
                            // Rising edge of SCK: sample MISO (Mode 0)
                            spi_sck_q    <= 1'b1;
                            spi_rx_shift <= {spi_rx_shift[6:0], spi_miso};
                        end else begin
                            // Falling edge of SCK: advance bit/byte and drive next MOSI
                            spi_sck_q <= 1'b0;
                            if (spi_bit_idx == 3'd0) begin
                                // Store received header bytes 4..19 into spi_hdr_words[0..3] (big-endian)
                                if (spi_byte_idx >= 5'd4) begin
                                    automatic logic [1:0] w_idx = 2'(spi_byte_idx[4:2] - 3'd1);
                                    spi_hdr_words[w_idx] <= {spi_hdr_words[w_idx][23:0], spi_rx_shift};
                                end

                                if (spi_byte_idx == 5'd19) begin
                                    spi_cs_n_q <= 1'b1;
                                    spi_mosi_q <= 1'b0;
                                    boot_st    <= BOOT_SPI_CHECK;
                                end else begin
                                    automatic logic [4:0] nxt_byte = spi_byte_idx + 5'd1;
                                    automatic logic [7:0] nxt_tx   = spi_cmd_byte(nxt_byte);
                                    spi_byte_idx <= nxt_byte;
                                    spi_bit_idx  <= 3'd7;
                                    spi_tx_shift <= nxt_tx;
                                    spi_mosi_q   <= nxt_tx[7];
                                end
                            end else begin
                                automatic logic [2:0] nxt_bit = spi_bit_idx - 3'd1;
                                spi_bit_idx <= nxt_bit;
                                spi_mosi_q  <= spi_tx_shift[nxt_bit];
                            end
                        end
                    end
                end

                BOOT_SPI_CHECK: begin
                    automatic logic [31:0] expected_csum =
                        spi_hdr_words[0] ^ spi_hdr_words[1] ^ spi_hdr_words[2] ^ SPI_HDR_XOR_SALT;
                    if ((spi_hdr_words[0] == SPI_HDR_MAGIC) && (spi_hdr_words[3] == expected_csum)) begin
                        spi_ok_q    <= 1'b1;
                        boot_trim_q <= spi_hdr_words[1];
                        // Optional boot flag overrides from word 2
                        if (spi_hdr_words[2][0]) begin
                            boot_mem_mode_q <= spi_hdr_words[2][1];
                        end
                        if (spi_hdr_words[2][2]) begin
                            boot_dpi_ddr_q <= spi_hdr_words[2][3];
                        end
                    end else begin
                        // Graceful fallback to OTP trim and latched strap defaults
                        spi_ok_q <= 1'b0;
                    end
                    boot_done_q <= 1'b1;
                    boot_st     <= BOOT_DONE;
                end

                BOOT_DONE: begin
                    spi_cs_n_q  <= 1'b1;
                    spi_sck_q   <= 1'b0;
                    boot_done_q <= 1'b1;
                end

                default: begin
                    boot_st <= BOOT_DONE;
                end
            endcase
        end
    end

    assign spi_cs_n          = spi_cs_n_q;
    assign spi_sck           = spi_sck_q;
    assign spi_mosi          = spi_mosi_q;
    assign boot_done_o       = boot_done_q;
    assign boot_spi_ok_o     = spi_ok_q;
    assign boot_otp_ok_o     = otp_ok_q;
    assign strap_mode_o      = strap_mode_q;
    assign boot_mem_mode_o   = boot_mem_mode_q;
    assign boot_bypass_pll_o = strap_mode_q[1];
    assign boot_dpi_ddr_o    = boot_dpi_ddr_q;
    assign boot_trim_o       = boot_trim_q;

    // =========================================================================
    // 3. AXI Bus Hang Watchdog Timer
    // =========================================================================
    logic       reg_wdog_en;
    logic [4:0] reg_wdog_timeout_shift;
    logic [31:0] wdog_cnt;
    logic        wdog_timeout_q;

    wire [31:0] wdog_threshold = (reg_wdog_timeout_shift == 5'd0)
                                 ? 32'd1
                                 : (32'd1 << reg_wdog_timeout_shift);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wdog_cnt       <= 32'd0;
            wdog_timeout_q <= 1'b0;
        end else begin
            wdog_timeout_q <= 1'b0;
            if (!reg_wdog_en || !bus_txn_active_i) begin
                wdog_cnt <= 32'd0;
            end else if (wdog_cnt >= (wdog_threshold - 32'd1)) begin
                wdog_cnt       <= 32'd0;
                wdog_timeout_q <= 1'b1;
            end else begin
                wdog_cnt <= wdog_cnt + 32'd1;
            end
        end
    end

    assign wdog_en_o            = reg_wdog_en;
    assign wdog_timeout_shift_o = reg_wdog_timeout_shift;
    assign wdog_timeout_pulse_o = wdog_timeout_q;

    // =========================================================================
    // 4. AXI4-Lite CSR Slave Logic (CHIP_SYS: 0x2200..0x22FF)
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

    wire otp_ctrl_busy_status = otp_busy_q || (boot_st != BOOT_DONE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_latched             <= 1'b0;
            aw_addr_q              <= 8'd0;
            w_latched              <= 1'b0;
            w_data_q               <= 32'd0;
            w_strb_q               <= 4'd0;
            s_axil_bvalid          <= 1'b0;
            s_axil_rvalid          <= 1'b0;
            s_axil_rdata           <= 32'd0;

            sw_otp_start_pulse     <= 1'b0;
            reg_otp_addr           <= NICODC_CHIP_SYS_OTP_ADDR_RESET[5:0];
            reg_wdog_en            <= NICODC_CHIP_SYS_WDOG_CTRL_RESET[NICODC_CHIP_SYS_WDOG_CTRL_ENABLE_SHIFT];
            reg_wdog_timeout_shift <= NICODC_CHIP_SYS_WDOG_CTRL_RESET[20:16];
        end else begin
            sw_otp_start_pulse <= 1'b0;

            if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
            end

            if (s_axil_awvalid && s_axil_awready) begin
                aw_latched <= 1'b1;
                aw_addr_q  <= s_axil_awaddr[7:0];
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_latched <= 1'b1;
                w_data_q  <= s_axil_wdata;
                w_strb_q  <= s_axil_wstrb;
            end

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
                    NICODC_CHIP_SYS_OTP_CTRL[7:0]: begin
                        if (wr_strb[0] && wr_data[NICODC_CHIP_SYS_OTP_CTRL_RD_START_SHIFT] &&
                            !otp_ctrl_busy_status) begin
                            sw_otp_start_pulse <= 1'b1;
                        end
                    end

                    NICODC_CHIP_SYS_OTP_ADDR[7:0]: begin
                        cur_reg = {26'd0, reg_otp_addr};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_otp_addr <= nxt_reg[5:0];
                    end

                    NICODC_CHIP_SYS_WDOG_CTRL[7:0]: begin
                        cur_reg = {11'd0, reg_wdog_timeout_shift, 15'd0, reg_wdog_en};
                        nxt_reg = apply_wstrb(cur_reg, wr_data, wr_strb);
                        reg_wdog_en            <= nxt_reg[NICODC_CHIP_SYS_WDOG_CTRL_ENABLE_SHIFT];
                        reg_wdog_timeout_shift <= nxt_reg[20:16];
                    end

                    default: begin
                        // Read-only or unmapped registers ignore writes cleanly
                    end
                endcase
            end

            if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                case (s_axil_araddr[7:0])
                    NICODC_CHIP_SYS_CHIP_ID[7:0]: begin
                        s_axil_rdata <= NICODC_CHIP_SYS_CHIP_ID_RESET; // "NI55" = 0x4E493535
                    end
                    NICODC_CHIP_SYS_BOOT_STATUS[7:0]: begin
                        s_axil_rdata <= {24'd0, strap_mode_q, 1'b0, otp_ok_q, spi_ok_q, boot_done_q};
                    end
                    NICODC_CHIP_SYS_OTP_CTRL[7:0]: begin
                        s_axil_rdata <= {15'd0, otp_ctrl_busy_status, 16'd0};
                    end
                    NICODC_CHIP_SYS_OTP_ADDR[7:0]: begin
                        s_axil_rdata <= {26'd0, reg_otp_addr};
                    end
                    NICODC_CHIP_SYS_OTP_RDATA[7:0]: begin
                        s_axil_rdata <= otp_rdata_q;
                    end
                    NICODC_CHIP_SYS_WDOG_CTRL[7:0]: begin
                        s_axil_rdata <= {11'd0, reg_wdog_timeout_shift, 15'd0, reg_wdog_en};
                    end
                    NICODC_CHIP_SYS_DFT_STATUS[7:0]: begin
                        s_axil_rdata <= {27'd0, dft_scan_active_i, 2'd0,
                                         dft_mbist_pass_i, dft_mbist_done_i};
                    end
                    default: begin
                        s_axil_rdata <= 32'd0;
                    end
                endcase
            end
        end
    end

    wire unused_boot_ok = unused_addr_hi;

endmodule
