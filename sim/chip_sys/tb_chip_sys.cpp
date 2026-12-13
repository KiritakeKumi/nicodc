// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_chip_sys.cpp
// Comprehensive Verilator testbench for ICS55 55nm Chip System Infrastructure:
//   1. CRU: POR -> Core/Pixel ECOS PLL lock -> dynamic POST_DIV & DDR_HALF_EN ratio check ->
//      bypass clock escape switch (SW & HW ext_clk_bypass_pin) -> isolated subsystem soft resets
//      (RST_CTRL) -> FLR/WDOG/EXT reset cause flags -> dft_scan_mode reset & clock bypass
//   2. Boot/OTP: (a) valid SPI NOR flash 16-byte header + trim + overrides,
//      (b) absent/blank (0xFF) & zeroed (0x00) SPI flash graceful fallback < 1 ms,
//      strap latching immunity after reset, 64x32-bit OTP software reads, bus watchdog timeout
//   3. DFT/MBIST: March-C- MBIST start -> mbist_en assertion -> done/pass reporting via
//      CHIP_SYS.DFT_STATUS, plus fault injection -> fail reporting
//   4. JTAG Debug: bit-banged IEEE 1149.1 TAP over independent async TCK <-> sys_clk:
//      shift out IDCODE (0x0550DC01), BYPASS check, JTAG-to-AXI4-Lite read of CHIP_ID ("NI55"),
//      and write/readback of WDOG_CTRL + CRU register peek

#include "Vnicodc_chip_sys_tb_wrap.h"
#include "verilated.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static int g_failures = 0;

double sc_time_stamp() { return 0.0; }

#define CHECK(cond, fmt, ...)                                                   \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, \
                         ##__VA_ARGS__);                                        \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

// Register addresses (matching nicodc_regs_pkg)
static constexpr uint16_t ADDR_CRU_PLL_CTRL     = 0x2000;
static constexpr uint16_t ADDR_CRU_PLL_STATUS   = 0x2004;
static constexpr uint16_t ADDR_CRU_PIX_PLL_CFG0 = 0x2008;
static constexpr uint16_t ADDR_CRU_PIX_PLL_CFG1 = 0x200C;
static constexpr uint16_t ADDR_CRU_PIX_DIV_CFG  = 0x2010;
static constexpr uint16_t ADDR_CRU_RST_CTRL     = 0x2014;
static constexpr uint16_t ADDR_CRU_RST_STATUS   = 0x2018;

static constexpr uint16_t ADDR_SYS_CHIP_ID      = 0x2200;
static constexpr uint16_t ADDR_SYS_BOOT_STATUS  = 0x2204;
static constexpr uint16_t ADDR_SYS_OTP_CTRL     = 0x2208;
static constexpr uint16_t ADDR_SYS_OTP_ADDR     = 0x220C;
static constexpr uint16_t ADDR_SYS_OTP_RDATA    = 0x2210;
static constexpr uint16_t ADDR_SYS_WDOG_CTRL    = 0x2214;
static constexpr uint16_t ADDR_SYS_DFT_STATUS   = 0x2218;

// JTAG 5-bit IR opcodes
static constexpr uint8_t IR_IDCODE     = 0x01;
static constexpr uint8_t IR_DEBUG_ADDR = 0x02;
static constexpr uint8_t IR_DEBUG_DATA = 0x03;
static constexpr uint8_t IR_DEBUG_CTRL = 0x04;
static constexpr uint8_t IR_BYPASS     = 0x1F;

// Multi-clock simulation harness with asynchronous base time ticks (1 tick = 1 ns)
//   sim_pix_vco_clk  : period 4 ns  (250 MHz modeled VCO) -> half-period 2 ns
//   sim_core_vco_clk : period 8 ns  (125 MHz modeled Core PLL) -> half-period 4 ns
//   ext_pixclk       : period 20 ns (50 MHz external pixel escape clock) -> half-period 10 ns
//   refclk           : period 32 ns (31.25 MHz crystal refclk) -> half-period 16 ns
//   tck              : driven asynchronously by JTAG bit-bang driver (~27 ns / 37 MHz async!)
struct SimEnv {
    Vnicodc_chip_sys_tb_wrap *dut;
    uint64_t sim_tick = 0;

    // Edge & pulse-width telemetry on clk_core and clk_pix
    uint8_t  prev_clk_core = 0;
    uint8_t  prev_clk_pix  = 0;
    uint64_t core_rise_cnt = 0;
    uint64_t pix_rise_cnt  = 0;
    uint64_t last_pix_edge_tick = 0;
    uint64_t min_pix_half_ticks = UINT64_MAX;
    bool     track_pix_glitches = false;

    explicit SimEnv(Vnicodc_chip_sys_tb_wrap *d) : dut(d) {
        dut->refclk             = 0;
        dut->ext_pixclk         = 0;
        dut->sim_core_vco_clk   = 0;
        dut->sim_pix_vco_clk    = 0;
        dut->por_n              = 0;
        dut->ext_rst_n          = 0;
        dut->flr_rst_pulse      = 0;
        dut->tb_wdog_rst_pulse  = 0;
        dut->ext_clk_bypass_pin = 0;

        dut->strap_pins_i       = 0;
        dut->spi_flash_mode_i   = 1;
        dut->bus_txn_active_i   = 0;

        dut->dft_scan_mode_i    = 0;
        dut->dft_scan_en_i      = 0;
        dut->dft_mbist_start_i  = 0;
        dut->dft_ema_cfg_i      = 0;
        dut->sram_mbist_fail_i  = 0;

        dut->tck                = 0;
        dut->trst_n             = 0;
        dut->tms                = 1;
        dut->tdi                = 0;

        dut->host_axil_awvalid  = 0;
        dut->host_axil_awaddr   = 0;
        dut->host_axil_wvalid   = 0;
        dut->host_axil_wdata    = 0;
        dut->host_axil_wstrb    = 0xF;
        dut->host_axil_bready   = 0;
        dut->host_axil_arvalid  = 0;
        dut->host_axil_araddr   = 0;
        dut->host_axil_rready   = 0;

        dut->eval();
        prev_clk_core = dut->clk_core_o;
        prev_clk_pix  = dut->clk_pix_o;
    }

    void step_tick() {
        sim_tick++;
        dut->sim_pix_vco_clk  = ((sim_tick / 2) & 1) ? 1 : 0;
        dut->sim_core_vco_clk = ((sim_tick / 4) & 1) ? 1 : 0;
        dut->ext_pixclk       = ((sim_tick / 10) & 1) ? 1 : 0;
        dut->refclk           = ((sim_tick / 16) & 1) ? 1 : 0;
        dut->eval();

        uint8_t cur_core = dut->clk_core_o;
        uint8_t cur_pix  = dut->clk_pix_o;

        if (!prev_clk_core && cur_core) {
            core_rise_cnt++;
        }
        if (prev_clk_pix != cur_pix) {
            if (!prev_clk_pix && cur_pix) {
                pix_rise_cnt++;
            }
            if (track_pix_glitches && last_pix_edge_tick != 0) {
                uint64_t half_w = sim_tick - last_pix_edge_tick;
                if (half_w < min_pix_half_ticks) {
                    min_pix_half_ticks = half_w;
                }
            }
            last_pix_edge_tick = sim_tick;
        }
        prev_clk_core = cur_core;
        prev_clk_pix  = cur_pix;
    }

    void advance_ticks(uint64_t n) {
        for (uint64_t i = 0; i < n; i++) {
            step_tick();
        }
    }

    void wait_core_cycles(uint64_t n) {
        uint64_t target = core_rise_cnt + n;
        uint64_t guard = 0;
        while (core_rise_cnt < target) {
            step_tick();
            if (++guard > n * 200 + 20000) {
                CHECK(false, "Timeout waiting for %llu clk_core cycles",
                      static_cast<unsigned long long>(n));
                break;
            }
        }
    }

    // Host AXI4-Lite Write (synchronous to clk_core_o)
    void axil_write(uint16_t addr, uint32_t data, uint8_t strb = 0xF) {
        // Align just after a clk_core rising edge
        wait_core_cycles(1);
        dut->host_axil_awvalid = 1;
        dut->host_axil_awaddr  = addr;
        dut->host_axil_wvalid  = 1;
        dut->host_axil_wdata   = data;
        dut->host_axil_wstrb   = strb;
        dut->host_axil_bready  = 1;
        dut->eval();

        bool aw_done = false, w_done = false, b_done = false;
        int timeout = 500;
        while (!b_done && timeout-- > 0) {
            // Sample ready/valid signals right before the rising edge of clk_core
            uint8_t pre_awready = 0, pre_wready = 0, pre_bvalid = 0, pre_bresp = 0;
            uint64_t c0 = core_rise_cnt;
            while (core_rise_cnt == c0) {
                pre_awready = dut->host_axil_awready;
                pre_wready  = dut->host_axil_wready;
                pre_bvalid  = dut->host_axil_bvalid;
                pre_bresp   = dut->host_axil_bresp;
                step_tick();
            }
            if (!aw_done && pre_awready) {
                aw_done = true;
                dut->host_axil_awvalid = 0;
            }
            if (!w_done && pre_wready) {
                w_done = true;
                dut->host_axil_wvalid = 0;
            }
            if (pre_bvalid) {
                CHECK(pre_bresp == 0, "AXI write 0x%04X unexpected bresp=%u",
                      addr, pre_bresp);
                b_done = true;
            }
            dut->eval();
        }
        dut->host_axil_awvalid = 0;
        dut->host_axil_wvalid  = 0;
        dut->host_axil_bready  = 0;
        dut->eval();
        CHECK(b_done, "AXI write timeout at 0x%04X", addr);
    }

    // Host AXI4-Lite Read (synchronous to clk_core_o)
    uint32_t axil_read(uint16_t addr) {
        wait_core_cycles(1);
        dut->host_axil_arvalid = 1;
        dut->host_axil_araddr  = addr;
        dut->host_axil_rready  = 1;
        dut->eval();

        bool ar_done = false, r_done = false;
        uint32_t rdata = 0;
        int timeout = 500;
        while (!r_done && timeout-- > 0) {
            uint8_t  pre_arready = 0, pre_rvalid = 0, pre_rresp = 0;
            uint32_t pre_rdata   = 0;
            uint64_t c0 = core_rise_cnt;
            while (core_rise_cnt == c0) {
                pre_arready = dut->host_axil_arready;
                pre_rvalid  = dut->host_axil_rvalid;
                pre_rdata   = dut->host_axil_rdata;
                pre_rresp   = dut->host_axil_rresp;
                step_tick();
            }
            if (!ar_done && pre_arready) {
                ar_done = true;
                dut->host_axil_arvalid = 0;
            }
            if (pre_rvalid) {
                rdata = pre_rdata;
                CHECK(pre_rresp == 0, "AXI read 0x%04X unexpected rresp=%u",
                      addr, pre_rresp);
                r_done = true;
            }
            dut->eval();
        }
        dut->host_axil_arvalid = 0;
        dut->host_axil_rready  = 0;
        dut->eval();
        CHECK(r_done, "AXI read timeout at 0x%04X", addr);
        return rdata;
    }

    // =========================================================================
    // Bit-Banged IEEE 1149.1 JTAG Driver (async TCK half-period = 13 ns -> ~38.5 MHz)
    // =========================================================================
    uint8_t jtag_clock_bit(uint8_t tms_val, uint8_t tdi_val, uint8_t *tdo_oe_obs = nullptr) {
        // Drive TMS/TDI while TCK is low
        dut->tck = 0;
        dut->tms = tms_val & 1;
        dut->tdi = tdi_val & 1;
        dut->eval();
        advance_ticks(13);

        // Sample TDO right before / at rising edge of TCK (IEEE 1149.1: TDO updated on negedge)
        uint8_t tdo_sample = dut->tdo & 1;
        if (tdo_oe_obs) *tdo_oe_obs = dut->tdo_oe & 1;

        dut->tck = 1;
        dut->eval();
        advance_ticks(14); // 13 + 14 = 27 ns (coprime to 4, 8, 20, 32 ns clocks!)

        dut->tck = 0;
        dut->eval();
        return tdo_sample;
    }

    void jtag_reset_to_rti() {
        dut->trst_n = 0;
        dut->tck    = 0;
        dut->tms    = 1;
        advance_ticks(40);
        dut->trst_n = 1;
        advance_ticks(20);
        // 5 cycles TMS=1 -> Test-Logic-Reset, then 1 cycle TMS=0 -> Run-Test/Idle
        for (int i = 0; i < 5; i++) jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0);
    }

    uint8_t jtag_scan_ir(uint8_t ir_val) {
        // From RTI: SEL_DR(1) -> SEL_IR(1) -> CAP_IR(0) -> SHIFT_IR(0)
        jtag_clock_bit(1, 0);
        jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0);
        jtag_clock_bit(0, 0);

        uint8_t captured = 0;
        for (int b = 0; b < 5; b++) {
            uint8_t oe = 0;
            uint8_t last = (b == 4) ? 1 : 0; // TMS=1 on last bit -> EXIT1_IR
            uint8_t bit_out = jtag_clock_bit(last, (ir_val >> b) & 1, &oe);
            CHECK(oe == 1, "JTAG tdo_oe must be 1 in SHIFT_IR (bit %d)", b);
            captured |= static_cast<uint8_t>(bit_out << b);
        }
        // EXIT1_IR -> UPDATE_IR(1) -> RTI(0)
        jtag_clock_bit(1, 0);
        uint8_t oe_after = 0;
        jtag_clock_bit(0, 0, &oe_after);
        CHECK(oe_after == 0, "JTAG tdo_oe must be 0 outside SHIFT states");
        return captured;
    }

    uint32_t jtag_scan_dr(uint32_t wr_val, int nbits = 32) {
        // From RTI: SEL_DR(1) -> CAP_DR(0) -> SHIFT_DR(0)
        jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0);
        jtag_clock_bit(0, 0);

        uint32_t rd_val = 0;
        for (int b = 0; b < nbits; b++) {
            uint8_t oe = 0;
            uint8_t last = (b == nbits - 1) ? 1 : 0; // TMS=1 on last bit -> EXIT1_DR
            uint8_t bit_out = jtag_clock_bit(last, (wr_val >> b) & 1U, &oe);
            CHECK(oe == 1, "JTAG tdo_oe must be 1 in SHIFT_DR (bit %d)", b);
            rd_val |= (static_cast<uint32_t>(bit_out) << b);
        }
        // EXIT1_DR -> UPDATE_DR(1) -> RTI(0)
        jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0);
        return rd_val;
    }

    uint32_t jtag_axil_read(uint16_t addr) {
        jtag_scan_ir(IR_DEBUG_ADDR);
        jtag_scan_dr(static_cast<uint32_t>(addr), 32);

        jtag_scan_ir(IR_DEBUG_CTRL);
        // START=1 (bit0), WRITE=0 (bit1)
        jtag_scan_dr(0x00000001U, 32);

        // Poll DEBUG_CTRL until DONE=1 and BUSY=0
        uint32_t st = 0;
        bool done = false;
        for (int tries = 0; tries < 40; tries++) {
            // Give async sys_clk + MCP a couple of idle TCK edges
            jtag_clock_bit(0, 0);
            st = jtag_scan_dr(0x00000000U, 32);
            if (((st & 0x1U) == 0U) && ((st & 0x2U) != 0U)) {
                done = true;
                break;
            }
        }
        CHECK(done, "JTAG AXI read timeout at 0x%04X (ctrl_status=0x%08X)", addr, st);
        CHECK((st & 0x4U) == 0U, "JTAG AXI read reported ERR at 0x%04X (status=0x%08X)", addr, st);

        jtag_scan_ir(IR_DEBUG_DATA);
        return jtag_scan_dr(0x00000000U, 32);
    }

    void jtag_axil_write(uint16_t addr, uint32_t data, uint8_t wstrb = 0xF) {
        jtag_scan_ir(IR_DEBUG_ADDR);
        jtag_scan_dr(static_cast<uint32_t>(addr), 32);

        jtag_scan_ir(IR_DEBUG_DATA);
        jtag_scan_dr(data, 32);

        jtag_scan_ir(IR_DEBUG_CTRL);
        // START=1 (bit0), WRITE=1 (bit1), WSTRB[5:2]
        uint32_t ctrl = 0x3U | (static_cast<uint32_t>(wstrb & 0xFU) << 2);
        jtag_scan_dr(ctrl, 32);

        uint32_t st = 0;
        bool done = false;
        for (int tries = 0; tries < 40; tries++) {
            jtag_clock_bit(0, 0);
            st = jtag_scan_dr(0x00000000U, 32);
            if (((st & 0x1U) == 0U) && ((st & 0x2U) != 0U)) {
                done = true;
                break;
            }
        }
        CHECK(done, "JTAG AXI write timeout at 0x%04X (ctrl_status=0x%08X)", addr, st);
        CHECK((st & 0x4U) == 0U, "JTAG AXI write reported ERR at 0x%04X (status=0x%08X)", addr, st);
    }
};

static uint64_t measure_pix_edges(SimEnv &env, uint64_t ticks) {
    uint64_t p0 = env.pix_rise_cnt;
    env.advance_ticks(ticks);
    return env.pix_rise_cnt - p0;
}

static uint64_t measure_core_edges(SimEnv &env, uint64_t ticks) {
    uint64_t c0 = env.core_rise_cnt;
    env.advance_ticks(ticks);
    return env.core_rise_cnt - c0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vnicodc_chip_sys_tb_wrap();
    SimEnv env(dut);

    // =========================================================================
    // TEST 1: CRU POR -> PLL Lock -> Dynamic POST_DIV + DDR_HALF_EN -> Escape Bypass
    // =========================================================================
    std::printf("=== [Test 1] CRU POR, ECOS PLL Lock, Dynamic Pixel Post-Div & Bypass ===\n");
    dut->strap_pins_i     = 0x5; // bit0=1 (SYS_DIRECT), bit1=0 (PLL), bit2=1 (DPI DDR), bit3=0
    dut->spi_flash_mode_i = 1;   // Valid NI55 SPI flash header present
    dut->por_n            = 0;
    dut->ext_rst_n        = 0;
    env.advance_ticks(128);

    CHECK(dut->rst_sys_n_o == 0 && dut->rst_core_n_o == 0 && dut->rst_disp_n_o == 0 &&
          dut->rst_dma_n_o == 0 && dut->rst_vram_n_o == 0,
          "All resets must be asserted low during POR");
    CHECK(dut->core_pll_locked_o == 0 && dut->pix_pll_locked_o == 0,
          "PLLs must be unlocked during POR");

    // Release POR & ext_rst_n
    dut->por_n     = 1;
    dut->ext_rst_n = 1;

    // Before PLLs lock (first few refclk cycles), clocks run on escape clocks (refclk/ext_pixclk)
    env.advance_ticks(200);
    CHECK(dut->rst_sys_n_o == 1, "rst_sys_n must release cleanly on escape clock before PLL lock");
    CHECK(dut->core_pll_locked_o == 0, "Core PLL should not lock before 16 refclk cycles");

    // Advance enough ticks for 16 refclk cycles (16 * 32 = 512 ns) + mux sync handshake
    env.advance_ticks(800);
    CHECK(dut->default_pll_lock_o == 1, "Default USE_SIM_VCO_CLK=0 PLL wrapper must lock");
    CHECK(dut->core_pll_locked_o == 1 && dut->pix_pll_locked_o == 1,
          "Core & Pixel PLLs must lock after deterministic refclk cycle count");
    CHECK(dut->core_on_pll_o == 1 && dut->pix_on_pll_o == 1,
          "Core & Pixel glitch-free muxes must switch onto PLL clocks");

    uint32_t pll_st = env.axil_read(ADDR_CRU_PLL_STATUS);
    CHECK(pll_st == 0x33U, "CRU PLL_STATUS expected 0x33, got 0x%08X", pll_st);

    uint32_t rst_st = env.axil_read(ADDR_CRU_RST_STATUS);
    CHECK((rst_st & 0x1U) == 0x1U, "CRU RST_STATUS.POR_CAUSE expected 1, got 0x%08X", rst_st);

    // Measure default POST_DIV=4, DDR_HALF_EN=0 on 4ns VCO -> 16ns period -> 100 edges in 1600 ns
    env.track_pix_glitches = true;
    env.min_pix_half_ticks = UINT64_MAX;
    uint64_t pix_div4 = measure_pix_edges(env, 1600);
    CHECK(pix_div4 >= 98 && pix_div4 <= 102,
          "POST_DIV=4 DDR_HALF_EN=0 expected ~100 edges/1600ns, got %llu",
          static_cast<unsigned long long>(pix_div4));

    // Dynamic update: enable DDR_HALF_EN=1 (POST_DIV=4 * 2 = /8 -> 32ns period -> ~50 edges/1600ns)
    env.axil_write(ADDR_CRU_PIX_DIV_CFG, (1U << 8) | 4U);
    env.advance_ticks(200); // settle MCP + period boundary reload
    uint64_t pix_div8 = measure_pix_edges(env, 1600);
    CHECK(pix_div8 >= 48 && pix_div8 <= 52,
          "POST_DIV=4 DDR_HALF_EN=1 (/8) expected ~50 edges/1600ns, got %llu",
          static_cast<unsigned long long>(pix_div8));

    // Dynamic update: POST_DIV=2, DDR_HALF_EN=0 (/2 -> 8ns period -> ~200 edges/1600ns)
    env.axil_write(ADDR_CRU_PIX_DIV_CFG, 2U);
    env.advance_ticks(200);
    uint64_t pix_div2 = measure_pix_edges(env, 1600);
    CHECK(pix_div2 >= 198 && pix_div2 <= 202,
          "POST_DIV=2 DDR_HALF_EN=0 (/2) expected ~200 edges/1600ns, got %llu",
          static_cast<unsigned long long>(pix_div2));

    // Dynamic update: POST_DIV=1, DDR_HALF_EN=0 (divide-by-1 bypass -> 4ns period -> ~400 edges/1600ns)
    env.axil_write(ADDR_CRU_PIX_DIV_CFG, 1U);
    env.advance_ticks(200);
    uint64_t pix_div1 = measure_pix_edges(env, 1600);
    CHECK(pix_div1 >= 396 && pix_div1 <= 404,
          "POST_DIV=1 DDR_HALF_EN=0 (/1) expected ~400 edges/1600ns, got %llu",
          static_cast<unsigned long long>(pix_div1));

    // Glitch check across all dynamic divider transitions (minimum half-period must be >= VCO half-period 2ns)
    CHECK(env.min_pix_half_ticks >= 2,
          "Glitch/runt pulse detected on clk_pix during dynamic divider change (min half=%llu ticks)",
          static_cast<unsigned long long>(env.min_pix_half_ticks));

    // Restore POST_DIV=4 and test software escape bypass (CORE_BYPASS & PIX_BYPASS)
    env.axil_write(ADDR_CRU_PIX_DIV_CFG, 4U);
    env.advance_ticks(160);
    uint64_t core_on_pll_edges = measure_core_edges(env, 1600); // 8ns period -> ~200 edges
    CHECK(core_on_pll_edges >= 196 && core_on_pll_edges <= 204,
          "Core on PLL expected ~200 edges/1600ns, got %llu",
          static_cast<unsigned long long>(core_on_pll_edges));

    // Enable SW bypass for both Core and Pixel clocks
    env.axil_write(ADDR_CRU_PLL_CTRL, 0x00000033U); // CORE_BYPASS=1, PIX_BYPASS=1, PLLs enabled
    env.advance_ticks(400);
    uint32_t pll_st_byp = env.axil_read(ADDR_CRU_PLL_STATUS);
    CHECK((pll_st_byp & 0x30U) == 0x00U && (pll_st_byp & 0x03U) == 0x03U,
          "SW bypass expected LOCKED=11 ON_PLL=00, got 0x%08X", pll_st_byp);

    uint64_t core_byp_edges = measure_core_edges(env, 1600); // refclk 32ns -> ~50 edges
    uint64_t pix_byp_edges  = measure_pix_edges(env, 1600);  // ext_pixclk 20ns -> ~80 edges
    CHECK(core_byp_edges >= 48 && core_byp_edges <= 52,
          "Core on refclk escape expected ~50 edges/1600ns, got %llu",
          static_cast<unsigned long long>(core_byp_edges));
    CHECK(pix_byp_edges >= 78 && pix_byp_edges <= 82,
          "Pixel on ext_pixclk escape expected ~80 edges/1600ns, got %llu",
          static_cast<unsigned long long>(pix_byp_edges));

    // Return to PLL, then assert hardware escape strap ext_clk_bypass_pin=1
    env.axil_write(ADDR_CRU_PLL_CTRL, 0x00000003U);
    env.advance_ticks(400);
    CHECK(dut->core_on_pll_o == 1 && dut->pix_on_pll_o == 1,
          "Clocks must return cleanly to PLL after clearing SW bypass");

    dut->ext_clk_bypass_pin = 1;
    env.advance_ticks(400);
    CHECK(dut->core_on_pll_o == 0 && dut->pix_on_pll_o == 0,
          "Hardware ext_clk_bypass_pin=1 must override SW and force escape clocks");
    dut->ext_clk_bypass_pin = 0;
    env.advance_ticks(400);
    CHECK(dut->core_on_pll_o == 1 && dut->pix_on_pll_o == 1,
          "Releasing ext_clk_bypass_pin must return clocks to PLL");

    // Test PIX_PLL_RST (reprogramming flow: PLL loses lock -> mux falls back cleanly with zero deadlock!)
    env.axil_write(ADDR_CRU_PLL_CTRL, (1U << 8) | 0x3U); // PIX_PLL_RST = 1
    env.axil_write(ADDR_CRU_PIX_PLL_CFG0, (32U << 16) | 2U);
    env.axil_write(ADDR_CRU_PIX_PLL_CFG1, (1U << 31) | 0x123456U);
    env.advance_ticks(300);
    CHECK(dut->pix_pll_locked_o == 0 && dut->pix_on_pll_o == 0,
          "PIX_PLL_RST=1 must unlock Pixel PLL and fall back to escape clock");
    uint64_t pix_fallback = measure_pix_edges(env, 400);
    CHECK(pix_fallback >= 18 && pix_fallback <= 22,
          "clk_pix must remain alive on escape clock during PIX_PLL_RST (got %llu edges)",
          static_cast<unsigned long long>(pix_fallback));
    CHECK(env.axil_read(ADDR_CRU_PIX_PLL_CFG0) == ((32U << 16) | 2U), "PIX_PLL_CFG0 readback mismatch");
    CHECK(env.axil_read(ADDR_CRU_PIX_PLL_CFG1) == ((1U << 31) | 0x123456U), "PIX_PLL_CFG1 readback mismatch");
    env.axil_write(ADDR_CRU_PLL_CTRL, 0x3U); // release PIX_PLL_RST
    env.advance_ticks(800);
    CHECK(dut->pix_pll_locked_o == 1 && dut->pix_on_pll_o == 1,
          "Pixel PLL must relock cleanly after releasing PIX_PLL_RST");

    // Test isolated subsystem software resets (RST_CTRL) & dft_scan_mode reset bypass
    env.axil_write(ADDR_CRU_RST_CTRL, 0x00000005U); // assert DC_CORE_RST (bit0) + SG_DMA_RST (bit2)
    env.wait_core_cycles(6);
    CHECK(dut->rst_sys_n_o == 1 && dut->rst_core_n_o == 0 && dut->rst_disp_n_o == 1 &&
          dut->rst_dma_n_o == 0 && dut->rst_vram_n_o == 1,
          "Isolated soft reset failed: sys=%u core=%u disp=%u dma=%u vram=%u",
          dut->rst_sys_n_o, dut->rst_core_n_o, dut->rst_disp_n_o, dut->rst_dma_n_o, dut->rst_vram_n_o);

    env.axil_write(ADDR_CRU_RST_CTRL, 0x0000000AU); // assert DISP_OUT_RST (bit1) + VRAM_CTRL_RST (bit3)
    env.wait_core_cycles(12);
    CHECK(dut->rst_sys_n_o == 1 && dut->rst_core_n_o == 1 && dut->rst_disp_n_o == 0 &&
          dut->rst_dma_n_o == 1 && dut->rst_vram_n_o == 0,
          "Isolated soft reset (disp+vram) failed: sys=%u core=%u disp=%u dma=%u vram=%u",
          dut->rst_sys_n_o, dut->rst_core_n_o, dut->rst_disp_n_o, dut->rst_dma_n_o, dut->rst_vram_n_o);

    // Assert ALL 4 software resets, then enable dft_scan_mode=1 -> ALL resets must bypass cleanly to 1!
    env.axil_write(ADDR_CRU_RST_CTRL, 0x0000000FU);
    env.wait_core_cycles(12);
    CHECK(dut->rst_core_n_o == 0 && dut->rst_disp_n_o == 0 &&
          dut->rst_dma_n_o == 0 && dut->rst_vram_n_o == 0,
          "All 4 subsystem soft resets should be asserted low");

    dut->dft_scan_mode_i = 1;
    dut->eval();
    CHECK(dut->rst_sys_n_o == 1 && dut->rst_core_n_o == 1 && dut->rst_disp_n_o == 1 &&
          dut->rst_dma_n_o == 1 && dut->rst_vram_n_o == 1,
          "dft_scan_mode=1 must bypass all internal/SW resets cleanly to por_n & ext_rst_n");
    CHECK(dut->dft_icg_test_en_o == 1 && dut->scan_active_o == 1,
          "dft_scan_mode=1 must assert dft_icg_test_en and scan_active");
    env.wait_core_cycles(4);
    CHECK(dut->core_on_pll_o == 0 && dut->pix_on_pll_o == 0,
          "dft_scan_mode=1 must bypass PLL clock muxes cleanly");
    dut->dft_scan_mode_i = 0;
    env.advance_ticks(400);
    env.axil_write(ADDR_CRU_RST_CTRL, 0x00000000U);
    env.wait_core_cycles(12);
    CHECK(dut->rst_core_n_o == 1 && dut->rst_disp_n_o == 1 &&
          dut->rst_dma_n_o == 1 && dut->rst_vram_n_o == 1,
          "Clearing RST_CTRL must release all subsystem resets");

    // Test FLR pulse -> isolated reset + FLR_CAUSE sticky bit
    dut->flr_rst_pulse = 1;
    env.wait_core_cycles(1);
    dut->flr_rst_pulse = 0;
    env.advance_ticks(200);
    CHECK(dut->rst_core_n_o == 0 && dut->rst_sys_n_o == 1,
          "FLR pulse must reset subsystems while preserving rst_sys_n");
    env.advance_ticks(600);
    CHECK(dut->rst_core_n_o == 1 && dut->rst_disp_n_o == 1,
          "Subsystems must automatically release after FLR reset stretch");
    uint32_t rst_st_flr = env.axil_read(ADDR_CRU_RST_STATUS);
    CHECK((rst_st_flr & 0x5U) == 0x5U, "CRU RST_STATUS expected POR+FLR (0x5), got 0x%08X", rst_st_flr);
    env.track_pix_glitches = false;
    std::printf("  [PASS] Test 1 complete (min_pix_half=%llu ns, PLL_STATUS=0x%02X, RST_STATUS=0x%02X)\n",
                static_cast<unsigned long long>(env.min_pix_half_ticks), pll_st, rst_st_flr);

    // =========================================================================
    // TEST 2: Boot Sequencer (Valid SPI Flash vs Absent/Blank Fallback) + OTP + Straps
    // =========================================================================
    std::printf("=== [Test 2] Boot Sequencer (Valid SPI & Absent Fallback), OTP & Straps ===\n");
    // (a) Boot with valid SPI flash already ran after POR; verify boot completion!
    int boot_wait = 0;
    while (!dut->boot_done_o && boot_wait < 2000) {
        env.wait_core_cycles(1);
        boot_wait++;
    }
    CHECK(dut->boot_done_o == 1, "Boot sequencer (valid SPI) did not complete");
    CHECK(dut->boot_spi_ok_o == 1, "Boot sequencer expected SPI_OK=1 with valid NI55 flash");
    CHECK(dut->boot_otp_ok_o == 1, "Boot sequencer expected OTP_OK=1");
    CHECK(dut->boot_trim_o == 0xCAFE5501U,
          "Boot trim expected 0xCAFE5501 from SPI header, got 0x%08X", dut->boot_trim_o);
    CHECK(dut->strap_mode_o == 0x5U, "Latched strap_mode expected 0x5, got 0x%X", dut->strap_mode_o);

    // Change strap pins after boot and confirm latched STRAP_MODE does NOT change!
    dut->strap_pins_i = 0xA;
    env.wait_core_cycles(4);
    uint32_t boot_st_valid = env.axil_read(ADDR_SYS_BOOT_STATUS);
    CHECK(boot_st_valid == 0x00000057U,
          "BOOT_STATUS (valid SPI, strap=0x5) expected 0x57, got 0x%08X", boot_st_valid);

    // Verify CHIP_ID == "NI55" (0x4E493535)
    uint32_t chip_id = env.axil_read(ADDR_SYS_CHIP_ID);
    CHECK(chip_id == 0x4E493535U, "CHIP_ID expected 0x4E493535 ('NI55'), got 0x%08X", chip_id);

    // Test software 64x32-bit OTP reads across multiple words (0, 1, 7, 63)
    const uint32_t otp_addrs[4]    = {0, 1, 7, 63};
    const uint32_t otp_expected[4] = {
        0x5452494DU,
        0x49435335U,
        0x05500000U | (7U << 8) | (7U ^ 0x5AU),
        0x05500000U | (63U << 8) | (63U ^ 0x5AU)
    };
    for (int i = 0; i < 4; i++) {
        env.axil_write(ADDR_SYS_OTP_ADDR, otp_addrs[i]);
        env.axil_write(ADDR_SYS_OTP_CTRL, 0x1U); // RD_START
        int poll = 0;
        while ((env.axil_read(ADDR_SYS_OTP_CTRL) & (1U << 16)) != 0U && poll < 32) {
            poll++;
        }
        uint32_t rdata = env.axil_read(ADDR_SYS_OTP_RDATA);
        CHECK(rdata == otp_expected[i], "OTP[%u] expected 0x%08X, got 0x%08X",
              otp_addrs[i], otp_expected[i], rdata);
    }

    // (b) Reset via ext_rst_n with ABSENT SPI flash (0xFF) and new strap pins = 0x4 (LOCAL_VRAM, DPI DDR)
    dut->strap_pins_i     = 0x4; // bit0=0 (LOCAL_VRAM), bit1=0, bit2=1 (DPI DDR)
    dut->spi_flash_mode_i = 0;   // Absent flash (MISO pulled high -> 0xFF)
    dut->ext_rst_n        = 0;
    env.advance_ticks(200);
    dut->ext_rst_n        = 1;
    uint64_t t_boot_start = env.sim_tick;
    boot_wait = 0;
    while (!dut->boot_done_o && boot_wait < 2000) {
        env.wait_core_cycles(1);
        boot_wait++;
    }
    uint64_t boot_elapsed_ns = env.sim_tick - t_boot_start;
    CHECK(dut->boot_done_o == 1, "Boot sequencer (absent SPI) must still finish cleanly");
    CHECK(dut->boot_spi_ok_o == 0, "Absent SPI flash must report SPI_OK=0");
    CHECK(dut->boot_otp_ok_o == 1, "OTP fallback must report OTP_OK=1");
    CHECK(dut->boot_trim_o == 0x5452494DU,
          "Absent SPI fallback trim expected OTP[0]=0x5452494D, got 0x%08X", dut->boot_trim_o);
    CHECK(dut->strap_mode_o == 0x4U && dut->boot_mem_mode_o == 0 && dut->boot_dpi_ddr_o == 1,
          "Absent SPI must preserve latched strap defaults (strap=0x%X mem=%u ddr=%u)",
          dut->strap_mode_o, dut->boot_mem_mode_o, dut->boot_dpi_ddr_o);
    CHECK(boot_elapsed_ns < 1000000ULL, "Boot time must be < 1 ms (got %llu ns)",
          static_cast<unsigned long long>(boot_elapsed_ns));

    // Also verify EXT_RST_CAUSE latched in CRU RST_STATUS!
    uint32_t rst_st_ext = env.axil_read(ADDR_CRU_RST_STATUS);
    CHECK((rst_st_ext & 0x7U) == 0x7U,
          "CRU RST_STATUS expected POR+EXT+FLR (0x7), got 0x%08X", rst_st_ext);

    // (c) Verify Bus Watchdog timeout triggers WDOG_CAUSE in CRU RST_STATUS
    env.axil_write(ADDR_SYS_WDOG_CTRL, (4U << 16) | 1U); // ENABLE=1, threshold=2^4=16 cycles
    dut->bus_txn_active_i = 1;
    env.wait_core_cycles(20);
    dut->bus_txn_active_i = 0;
    env.advance_ticks(400);
    uint32_t rst_st_wdog = env.axil_read(ADDR_CRU_RST_STATUS);
    CHECK((rst_st_wdog & 0xFU) == 0xFU,
          "CRU RST_STATUS expected POR+EXT+FLR+WDOG (0xF), got 0x%08X", rst_st_wdog);
    std::printf("  [PASS] Test 2 complete (valid SPI_OK=1 trim=0xCAFE5501; absent SPI_OK=0 fallback=%llu ns; OTP & WDOG OK)\n",
                static_cast<unsigned long long>(boot_elapsed_ns));

    // =========================================================================
    // TEST 3: DFT & March-C- MBIST Controller (Pass & Fault Injection)
    // =========================================================================
    std::printf("=== [Test 3] DFT & March-C- MBIST Controller ===\n");
    uint32_t dft_st0 = env.axil_read(ADDR_SYS_DFT_STATUS);
    CHECK(dft_st0 == 0x0U, "Initial DFT_STATUS expected 0, got 0x%08X", dft_st0);

    dut->sram_mbist_fail_i = 0x00;
    dut->dft_mbist_start_i = 1;
    bool saw_mbist_en = false;
    for (int cyc = 0; cyc < 250; cyc++) {
        env.wait_core_cycles(1);
        if (dut->mbist_en_o) {
            saw_mbist_en = true;
            CHECK(dut->mbist_bank_en_o == 0xFFU,
                  "All 8 SRAM banks must have mbist_bank_en asserted during MBIST");
        }
        if (dut->mbist_done_o) break;
    }
    dut->dft_mbist_start_i = 0;
    env.wait_core_cycles(4);

    CHECK(saw_mbist_en, "mbist_en_o was never asserted during March-C- MBIST run");
    CHECK(dut->mbist_en_o == 0, "mbist_en_o must deassert after MBIST completion");
    uint32_t dft_st_pass = env.axil_read(ADDR_SYS_DFT_STATUS);
    CHECK(dft_st_pass == 0x00000003U,
          "DFT_STATUS after clean MBIST expected 0x3 (DONE=1,PASS=1), got 0x%08X", dft_st_pass);

    // Re-run MBIST with fault injected on SRAM bank 3 -> must report DONE=1, PASS=0!
    dut->dft_mbist_start_i = 1;
    bool mbist2_started = false;
    for (int cyc = 0; cyc < 250; cyc++) {
        env.wait_core_cycles(1);
        if (dut->mbist_en_o) mbist2_started = true;
        dut->sram_mbist_fail_i = (cyc == 30) ? 0x08 : 0x00; // inject single-cycle bank-3 fail
        if (mbist2_started && dut->mbist_done_o) break;
    }
    dut->dft_mbist_start_i = 0;
    dut->sram_mbist_fail_i = 0;
    env.wait_core_cycles(4);
    CHECK(mbist2_started, "Second MBIST run did not start");
    uint32_t dft_st_fail = env.axil_read(ADDR_SYS_DFT_STATUS);
    CHECK(dft_st_fail == 0x00000001U,
          "DFT_STATUS after injected SRAM fault expected 0x1 (DONE=1,PASS=0), got 0x%08X",
          dft_st_fail);
    std::printf("  [PASS] Test 3 complete (clean DFT_STATUS=0x%X, fault-injected DFT_STATUS=0x%X)\n",
                dft_st_pass, dft_st_fail);

    // =========================================================================
    // TEST 4: IEEE 1149.1 JTAG TAP & Async JTAG-to-AXI4-Lite Debug Master
    // =========================================================================
    std::printf("=== [Test 4] JTAG TAP IDCODE, BYPASS & Async AXI4-Lite Peek/Poke ===\n");
    env.jtag_reset_to_rti();

    // 4a. Immediately after TAP reset, IR defaults to IDCODE -> shift out 32-bit IDCODE
    uint32_t idcode_default = env.jtag_scan_dr(0x00000000U, 32);
    CHECK(idcode_default == 0x0550DC01U,
          "Default JTAG IDCODE expected 0x0550DC01, got 0x%08X", idcode_default);

    // 4b. Explicitly load IR=IDCODE, verify IEEE 1149.1 CAPTURE_IR LSBs == 2'b01, re-read IDCODE
    uint8_t cap_ir = env.jtag_scan_ir(IR_IDCODE);
    CHECK((cap_ir & 0x3U) == 0x1U, "CAPTURE_IR expected LSBs=2'b01, got 0x%02X", cap_ir);
    uint32_t idcode_explicit = env.jtag_scan_dr(0x00000000U, 32);
    CHECK(idcode_explicit == 0x0550DC01U,
          "Explicit JTAG IDCODE expected 0x0550DC01, got 0x%08X", idcode_explicit);

    // 4c. Test 1-bit BYPASS register (shift 8 bits through 1-bit register -> delayed by 1 bit)
    env.jtag_scan_ir(IR_BYPASS);
    uint32_t bypass_out = env.jtag_scan_dr(0x000000A5U, 9);
    // Bit 0 captured 0, bits [8:1] equal input [7:0] = 0xA5 -> 0x14A
    CHECK(bypass_out == (0xA5U << 1),
          "JTAG BYPASS expected 0x%03X, got 0x%03X", (0xA5U << 1), bypass_out);

    // 4d. JTAG-to-AXI4-Lite READ of CHIP_SYS.CHIP_ID ("NI55" = 0x4E493535) across async tck <-> clk_core
    uint32_t jtag_chip_id = env.jtag_axil_read(ADDR_SYS_CHIP_ID);
    CHECK(jtag_chip_id == 0x4E493535U,
          "JTAG AXI read CHIP_ID expected 0x4E493535 ('NI55'), got 0x%08X", jtag_chip_id);

    // 4e. JTAG-to-AXI4-Lite WRITE & READBACK of CHIP_SYS.WDOG_CTRL
    uint32_t wdog_test_val = (0x12U << 16) | 0x1U; // TIMEOUT_SHIFT=18, ENABLE=1
    env.jtag_axil_write(ADDR_SYS_WDOG_CTRL, wdog_test_val);
    uint32_t jtag_wdog_rd = env.jtag_axil_read(ADDR_SYS_WDOG_CTRL);
    uint32_t host_wdog_rd = env.axil_read(ADDR_SYS_WDOG_CTRL);
    CHECK(jtag_wdog_rd == wdog_test_val,
          "JTAG AXI readback WDOG_CTRL expected 0x%08X, got 0x%08X", wdog_test_val, jtag_wdog_rd);
    CHECK(host_wdog_rd == wdog_test_val,
          "Host AXI readback WDOG_CTRL expected 0x%08X, got 0x%08X", wdog_test_val, host_wdog_rd);

    // 4f. Also poke/peek CRU register via JTAG (proves full chip MMIO reachability)
    uint32_t jtag_cru_st = env.jtag_axil_read(ADDR_CRU_PLL_STATUS);
    CHECK(jtag_cru_st == 0x33U,
          "JTAG AXI read CRU.PLL_STATUS expected 0x33, got 0x%08X", jtag_cru_st);

    std::printf("  [PASS] Test 4 complete (IDCODE=0x%08X, JTAG CHIP_ID=0x%08X, WDOG_CTRL=0x%08X, CRU_PLL_STATUS=0x%02X)\n",
                idcode_default, jtag_chip_id, jtag_wdog_rd, jtag_cru_st);

    delete dut;

    if (g_failures == 0) {
        std::printf("\nALL CHIP_SYS TESTS PASSED (0 failures)!\n");
        return 0;
    } else {
        std::fprintf(stderr, "\nCHIP_SYS TESTS FAILED with %d failure(s)!\n", g_failures);
        return 1;
    }
}
