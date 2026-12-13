// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_prim.cpp
// Comprehensive Verilator testbench for all 8 nicodc_prim_* ASIC/FPGA primitives:
//   1. nicodc_prim_ram_2p   (256x64 + 16x32 INIT_ZERO + NICODC_SIM_RAND_SRAM check)
//   2. nicodc_prim_ram_1p   (128x36 + NICODC_SIM_RAND_SRAM check)
//   3. nicodc_prim_icg      (gating, glitch immunity on en toggle during high phase, test_en override)
//   4. nicodc_prim_sync     (RST_VAL, exact 2-stage propagation)
//   5. nicodc_prim_mcp      (150 MHz <-> 37 MHz bidirectional async transfer, backpressure, zero tearing)
//   6. nicodc_prim_rst_sync (async assert, 3-stage sync deassert, test_mode bypass)
//   7. nicodc_prim_clk_mux  (multi-phase async switching, zero runt pulses, active_sel, test_mode)
//   8. nicodc_prim_fifo_async (512x64 fast->slow & 32x64 slow->fast: full/empty/fill/FWFT/wraparound)

#include "Vnicodc_prim_tb_wrap.h"
#include "verilated.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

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

static uint64_t expected_rand_word(int data_w, int addr) {
    uint64_t mask = (data_w == 64) ? ~0ULL : ((1ULL << data_w) - 1ULL);
    uint64_t pat  = 0xA5A5A5A5A5A5A5A5ULL & mask;
    uint64_t res  = (pat ^ (static_cast<uint64_t>(addr) & mask)) & mask;
    return (res == 0ULL) ? pat : res;
}

static uint64_t xorshift64(uint64_t &s) {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
}

static void init_all_inputs(Vnicodc_prim_tb_wrap *top) {
    top->ram2p_wr_clk      = 0;
    top->ram2p_wr_en       = 0;
    top->ram2p_wr_addr     = 0;
    top->ram2p_wr_data     = 0;
    top->ram2p_rd_clk      = 0;
    top->ram2p_rd_en       = 0;
    top->ram2p_rd_addr     = 0;
    top->ram2p_dft_mbist_en = 0;
    top->ram2p_dft_ema     = 0;

    top->ram2pz_clk        = 0;
    top->ram2pz_wr_en      = 0;
    top->ram2pz_wr_addr    = 0;
    top->ram2pz_wr_data    = 0;
    top->ram2pz_rd_en      = 0;
    top->ram2pz_rd_addr    = 0;

    top->ram1p_clk         = 0;
    top->ram1p_ce          = 0;
    top->ram1p_we          = 0;
    top->ram1p_addr        = 0;
    top->ram1p_wdata       = 0;

    top->icg_clk_in        = 0;
    top->icg_rst_n         = 1;
    top->icg_en            = 0;
    top->icg_test_en       = 0;

    top->sync_clk          = 0;
    top->sync_rst_n        = 1;
    top->sync_d            = 0;

    top->mcp_f2s_src_clk   = 0;
    top->mcp_f2s_src_rst_n = 1;
    top->mcp_f2s_src_send  = 0;
    top->mcp_f2s_src_data  = 0;
    top->mcp_f2s_dst_clk   = 0;
    top->mcp_f2s_dst_rst_n = 1;

    top->mcp_s2f_src_clk   = 0;
    top->mcp_s2f_src_rst_n = 1;
    top->mcp_s2f_src_send  = 0;
    top->mcp_s2f_src_data  = 0;
    top->mcp_s2f_dst_clk   = 0;
    top->mcp_s2f_dst_rst_n = 1;

    top->rsts_clk          = 0;
    top->rsts_arst_n       = 1;
    top->rsts_test_mode    = 0;

    top->mux_clk0          = 0;
    top->mux_clk1          = 0;
    top->mux_rst0_n        = 1;
    top->mux_rst1_n        = 1;
    top->mux_sel           = 0;
    top->mux_test_mode     = 0;

    top->ff1_wr_clk        = 0;
    top->ff1_wr_rst_n      = 1;
    top->ff1_wr_en         = 0;
    top->ff1_wr_data       = 0;
    top->ff1_rd_clk        = 0;
    top->ff1_rd_rst_n      = 1;
    top->ff1_rd_en         = 0;
    top->ff1_dft_mbist_en  = 0;

    top->ff2_wr_clk        = 0;
    top->ff2_wr_rst_n      = 1;
    top->ff2_wr_en         = 0;
    top->ff2_wr_data       = 0;
    top->ff2_rd_clk        = 0;
    top->ff2_rd_rst_n      = 1;
    top->ff2_rd_en         = 0;
    top->eval();
}

// =============================================================================
// Test 1: nicodc_prim_ram_2p & nicodc_prim_ram_1p
// =============================================================================
static void test_rams(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    auto tick_ram2p_wr = [&]() {
        top->ram2p_wr_clk = 1;
        top->eval();
        top->ram2p_wr_clk = 0;
        top->eval();
    };
    auto tick_ram2p_rd = [&]() {
        top->ram2p_rd_clk = 1;
        top->eval();
        top->ram2p_rd_clk = 0;
        top->eval();
    };
    auto tick_ram2pz = [&]() {
        top->ram2pz_clk = 1;
        top->eval();
        top->ram2pz_clk = 0;
        top->eval();
    };
    auto tick_ram1p = [&]() {
        top->ram1p_clk = 1;
        top->eval();
        top->ram1p_clk = 0;
        top->eval();
    };

#ifdef NICODC_SIM_RAND_SRAM
    // 1a. Verify deterministic non-zero random init BEFORE any writes!
    for (int addr : {0, 1, 7, 42, 0xA5, 255}) {
        top->ram2p_rd_en   = 1;
        top->ram2p_rd_addr = static_cast<uint8_t>(addr);
        tick_ram2p_rd();
        uint64_t exp = expected_rand_word(64, addr);
        CHECK(top->ram2p_rd_data == exp && top->ram2p_rd_data != 0ULL,
              "ram_2p RAND_SRAM addr=%d got=0x%016llx exp=0x%016llx",
              addr, (unsigned long long)top->ram2p_rd_data, (unsigned long long)exp);
    }
    for (int addr : {0, 1, 15, 63, 127}) {
        top->ram1p_ce   = 1;
        top->ram1p_we   = 0;
        top->ram1p_addr = static_cast<uint8_t>(addr);
        tick_ram1p();
        uint64_t exp = expected_rand_word(36, addr);
        CHECK(top->ram1p_rdata == exp && top->ram1p_rdata != 0ULL,
              "ram_1p RAND_SRAM addr=%d got=0x%09llx exp=0x%09llx",
              addr, (unsigned long long)top->ram1p_rdata, (unsigned long long)exp);
    }
    // Even INIT_ZERO=1 RAM gets RAND_SRAM when NICODC_SIM_RAND_SRAM is defined
    for (int addr = 0; addr < 16; ++addr) {
        top->ram2pz_rd_en   = 1;
        top->ram2pz_rd_addr = static_cast<uint8_t>(addr);
        tick_ram2pz();
        uint64_t exp = expected_rand_word(32, addr);
        CHECK(top->ram2pz_rd_data == exp && top->ram2pz_rd_data != 0U,
              "ram_2p_z RAND_SRAM addr=%d got=0x%08x exp=0x%08llx",
              addr, top->ram2pz_rd_data, (unsigned long long)exp);
    }
#else
    // Verify INIT_ZERO=1 RAM reads 0 before any writes
    for (int addr = 0; addr < 16; ++addr) {
        top->ram2pz_rd_en   = 1;
        top->ram2pz_rd_addr = static_cast<uint8_t>(addr);
        tick_ram2pz();
        CHECK(top->ram2pz_rd_data == 0U,
              "ram_2p INIT_ZERO=1 addr=%d got=0x%08x exp=0", addr, top->ram2pz_rd_data);
    }
#endif

    // 1b. Full write/read sweep on ram_2p (256 x 64)
    uint64_t rng = 0x123456789ABCDEF0ULL;
    std::vector<uint64_t> ref2p(256);
    top->ram2p_rd_en = 0;
    for (int i = 0; i < 256; ++i) {
        ref2p[i]           = xorshift64(rng);
        top->ram2p_wr_en   = 1;
        top->ram2p_wr_addr = static_cast<uint8_t>(i);
        top->ram2p_wr_data = ref2p[i];
        tick_ram2p_wr();
    }
    top->ram2p_wr_en = 0;

    for (int i = 0; i < 256; ++i) {
        top->ram2p_rd_en   = 1;
        top->ram2p_rd_addr = static_cast<uint8_t>(i);
        tick_ram2p_rd();
        CHECK(top->ram2p_rd_data == ref2p[i],
              "ram_2p mismatch addr=%d got=0x%016llx exp=0x%016llx",
              i, (unsigned long long)top->ram2p_rd_data, (unsigned long long)ref2p[i]);
    }
    // Verify rd_en=0 holds last rd_data
    uint64_t held2p = top->ram2p_rd_data;
    top->ram2p_rd_en   = 0;
    top->ram2p_rd_addr = 0;
    tick_ram2p_rd();
    CHECK(top->ram2p_rd_data == held2p, "ram_2p rd_en=0 did not hold rd_data");

    // 1c. Full write/read sweep on ram_1p (128 x 36)
    const uint64_t mask36 = (1ULL << 36) - 1ULL;
    std::vector<uint64_t> ref1p(128);
    for (int i = 0; i < 128; ++i) {
        ref1p[i]        = xorshift64(rng) & mask36;
        top->ram1p_ce   = 1;
        top->ram1p_we   = 1;
        top->ram1p_addr = static_cast<uint8_t>(i);
        top->ram1p_wdata = ref1p[i];
        tick_ram1p();
    }
    // Check ce=0 does not write or overwrite
    top->ram1p_ce    = 0;
    top->ram1p_we    = 1;
    top->ram1p_addr  = 0;
    top->ram1p_wdata = 0xDEADBEEF5ULL & mask36;
    tick_ram1p();

    for (int i = 0; i < 128; ++i) {
        top->ram1p_ce   = 1;
        top->ram1p_we   = 0;
        top->ram1p_addr = static_cast<uint8_t>(i);
        tick_ram1p();
        CHECK(top->ram1p_rdata == ref1p[i],
              "ram_1p mismatch addr=%d got=0x%09llx exp=0x%09llx",
              i, (unsigned long long)top->ram1p_rdata, (unsigned long long)ref1p[i]);
    }
    // Check ce=0 holds rdata
    uint64_t held1p = top->ram1p_rdata;
    top->ram1p_ce   = 0;
    top->ram1p_we   = 0;
    top->ram1p_addr = 0;
    tick_ram1p();
    CHECK(top->ram1p_rdata == held1p, "ram_1p ce=0 did not hold rdata");

    std::printf("[TEST 1] ram_2p & ram_1p (%s): %s\n",
#ifdef NICODC_SIM_RAND_SRAM
                "RAND_SRAM",
#else
                "DEFAULT",
#endif
                (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 2: nicodc_prim_icg
// =============================================================================
static void test_icg(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    // Reset gated counter
    top->icg_clk_in  = 0;
    top->icg_en      = 0;
    top->icg_test_en = 0;
    top->icg_rst_n   = 0;
    top->eval();
    top->icg_rst_n   = 1;
    top->eval();
    CHECK(top->icg_pulse_cnt == 0, "icg_pulse_cnt reset != 0");

    // 2a. Gated off (en=0, test_en=0): 20 clocks -> 0 pulses
    for (int i = 0; i < 20; ++i) {
        top->icg_clk_in = 1;
        top->eval();
        CHECK(top->icg_clk_out == 0, "icg_clk_out went high while en=0");
        top->icg_clk_in = 0;
        top->eval();
        CHECK(top->icg_clk_out == 0, "icg_clk_out non-zero during low phase");
    }
    CHECK(top->icg_pulse_cnt == 0, "icg_pulse_cnt incremented while gated off (%u)", top->icg_pulse_cnt);

    // 2b. Enabled (en=1): 10 clocks -> 10 pulses
    top->icg_en = 1;
    top->eval(); // latch captures en=1 while clk_in==0
    for (int i = 0; i < 10; ++i) {
        top->icg_clk_in = 1;
        top->eval();
        CHECK(top->icg_clk_out == 1, "icg_clk_out stayed low while en=1");
        top->icg_clk_in = 0;
        top->eval();
        CHECK(top->icg_clk_out == 0, "icg_clk_out stayed high when clk_in=0");
    }
    CHECK(top->icg_pulse_cnt == 10, "icg_pulse_cnt expected 10, got %u", top->icg_pulse_cnt);

    // 2c. Glitch immunity: drop en=0 while clk_in==1 -> clk_out MUST remain 1 until clk_in falls!
    top->icg_en     = 1;
    top->icg_clk_in = 0;
    top->eval();
    top->icg_clk_in = 1;
    top->eval();
    CHECK(top->icg_clk_out == 1, "icg_clk_out should be 1");
    top->icg_en = 0;
    top->eval();
    CHECK(top->icg_clk_out == 1, "icg GLITCH: clk_out dropped mid-high when en fell!");
    top->icg_clk_in = 0;
    top->eval();
    CHECK(top->icg_clk_out == 0, "icg_clk_out should fall with clk_in");
    // Now en=0 is latched; raise en=1 while clk_in==1 -> clk_out MUST stay 0 (no runt!)
    top->icg_clk_in = 1;
    top->eval();
    CHECK(top->icg_clk_out == 0, "icg should be gated on next cycle");
    top->icg_en = 1;
    top->eval();
    CHECK(top->icg_clk_out == 0, "icg GLITCH: clk_out rose mid-high when en rose!");
    top->icg_clk_in = 0;
    top->eval();
    CHECK(top->icg_pulse_cnt == 11, "icg_pulse_cnt expected 11, got %u", top->icg_pulse_cnt);

    // 2d. test_en=1 override while en=0: 10 clocks -> 10 pulses
    top->icg_en      = 0;
    top->icg_test_en = 1;
    top->eval();
    for (int i = 0; i < 10; ++i) {
        top->icg_clk_in = 1;
        top->eval();
        CHECK(top->icg_clk_out == 1, "icg test_en override did not pass clk_in");
        top->icg_clk_in = 0;
        top->eval();
    }
    CHECK(top->icg_pulse_cnt == 21, "icg_pulse_cnt expected 21 after test_en, got %u", top->icg_pulse_cnt);

    std::printf("[TEST 2] icg (gating + glitch immunity + test_en): %s\n",
                (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 3: nicodc_prim_sync (STAGES=2, WIDTH=4, RST_VAL=4'h5)
// =============================================================================
static void test_sync(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    auto tick = [&]() {
        top->sync_clk = 1;
        top->eval();
        top->sync_clk = 0;
        top->eval();
    };

    top->sync_clk   = 0;
    top->sync_d     = 0xA;
    top->sync_rst_n = 0;
    top->eval();
    CHECK(top->sync_q == 0x5, "sync reset value expected 0x5, got 0x%x", top->sync_q);

    top->sync_rst_n = 1;
    top->eval();
    CHECK(top->sync_q == 0x5, "sync_q changed before clock edge");

    // 1st posedge: stage 0 gets 0xA, stage 1 still 0x5
    tick();
    CHECK(top->sync_q == 0x5, "sync_q propagated in 1 cycle instead of 2 (got 0x%x)", top->sync_q);

    // 2nd posedge: stage 1 gets 0xA
    tick();
    CHECK(top->sync_q == 0xA, "sync_q expected 0xA after 2 stages, got 0x%x", top->sync_q);

    // Change d -> 0x3, check 2-cycle latency
    top->sync_d = 0x3;
    tick();
    CHECK(top->sync_q == 0xA, "sync_q changed too early (got 0x%x)", top->sync_q);
    tick();
    CHECK(top->sync_q == 0x3, "sync_q expected 0x3 after 2 stages, got 0x%x", top->sync_q);

    std::printf("[TEST 3] sync (RST_VAL + 2-stage propagation): %s\n",
                (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 4: nicodc_prim_mcp (150 MHz -> 37 MHz and 37 MHz -> 150 MHz)
// =============================================================================
static void test_mcp(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    // Reset both MCP instances
    top->mcp_f2s_src_clk   = 0;
    top->mcp_f2s_dst_clk   = 0;
    top->mcp_s2f_src_clk   = 0;
    top->mcp_s2f_dst_clk   = 0;
    top->mcp_f2s_src_rst_n = 0;
    top->mcp_f2s_dst_rst_n = 0;
    top->mcp_s2f_src_rst_n = 0;
    top->mcp_s2f_dst_rst_n = 0;
    top->mcp_f2s_src_send  = 0;
    top->mcp_s2f_src_send  = 0;
    top->eval();

    CHECK(top->mcp_f2s_dst_data == 0xCAFEBABEU, "mcp_f2s RST_VAL mismatch: 0x%08x", top->mcp_f2s_dst_data);
    CHECK(top->mcp_s2f_dst_data == 0x12345678U, "mcp_s2f RST_VAL mismatch: 0x%08x", top->mcp_s2f_dst_data);
    CHECK(top->mcp_f2s_dst_valid == 0 && top->mcp_s2f_dst_valid == 0, "mcp dst_valid high in reset");
    CHECK(top->mcp_f2s_src_ready == 1 && top->mcp_s2f_src_ready == 1, "mcp src_ready low in reset");

    top->mcp_f2s_src_rst_n = 1;
    top->mcp_f2s_dst_rst_n = 1;
    top->mcp_s2f_src_rst_n = 1;
    top->mcp_s2f_dst_rst_n = 1;
    top->eval();

    // Generate 200 distinct test words with extreme bit-toggle patterns
    const size_t N_WORDS = 200;
    std::vector<uint32_t> tx_f2s(N_WORDS), tx_s2f(N_WORDS);
    uint64_t rng = 0xA1B2C3D4E5F60718ULL;
    const uint32_t corners[8] = {
        0x00000000U, 0xFFFFFFFFU, 0xAAAAAAAAU, 0x55555555U,
        0x80000001U, 0x7FFFFFFEU, 0x0F0F0F0FU, 0xF0F0F0F0U
    };
    for (size_t i = 0; i < N_WORDS; ++i) {
        tx_f2s[i] = (i < 8) ? corners[i] : static_cast<uint32_t>(xorshift64(rng));
        tx_s2f[i] = (i < 8) ? corners[7 - i] : static_cast<uint32_t>(xorshift64(rng));
    }

    std::vector<uint32_t> rx_f2s, rx_s2f;
    size_t idx_f2s = 0, idx_s2f = 0;

    // Async clock time wheel:
    // fast = 150 MHz (half = 3333 ps / 3334 ps, period = 6667 ps)
    // slow =  37 MHz (half = 13513 ps / 13514 ps, period = 27027 ps)
    uint64_t t_ps     = 0;
    uint64_t next_f   = 3333;
    uint64_t next_s   = 5111; // non-zero initial phase offset
    uint8_t  clk_f    = 0;
    uint8_t  clk_s    = 0;
    bool     f_odd    = false;
    bool     s_odd    = false;

    const uint64_t max_t_ps = 200000000ULL; // 200 us safety bound
    while ((rx_f2s.size() < N_WORDS || rx_s2f.size() < N_WORDS) && t_ps < max_t_ps) {
        t_ps = std::min(next_f, next_s);
        bool f_edge = (t_ps == next_f);
        bool s_edge = (t_ps == next_s);

        bool f_rise = false, f_fall = false;
        bool s_rise = false, s_fall = false;

        if (f_edge) {
            clk_f ^= 1;
            f_rise = (clk_f == 1);
            f_fall = (clk_f == 0);
            next_f = t_ps + (f_odd ? 3334ULL : 3333ULL);
            f_odd  = !f_odd;
        }
        if (s_edge) {
            clk_s ^= 1;
            s_rise = (clk_s == 1);
            s_fall = (clk_s == 0);
            next_s = t_ps + (s_odd ? 13514ULL : 13513ULL);
            s_odd  = !s_odd;
        }

        // Track accepted sends BEFORE posedge
        bool f2s_accepted = f_rise && top->mcp_f2s_src_send && top->mcp_f2s_src_ready;
        bool s2f_accepted = s_rise && top->mcp_s2f_src_send && top->mcp_s2f_src_ready;

        top->mcp_f2s_src_clk = clk_f;
        top->mcp_s2f_dst_clk = clk_f;
        top->mcp_f2s_dst_clk = clk_s;
        top->mcp_s2f_src_clk = clk_s;
        top->eval();

        if (f2s_accepted) idx_f2s++;
        if (s2f_accepted) idx_s2f++;

        // Sample destination valid/data right after destination posedge
        if (s_rise && top->mcp_f2s_dst_valid) {
            rx_f2s.push_back(top->mcp_f2s_dst_data);
        }
        if (f_rise && top->mcp_s2f_dst_valid) {
            rx_s2f.push_back(top->mcp_s2f_dst_data);
        }

        // Drive next source inputs on falling edge of each source clock.
        // Intentionally present poison data when !src_ready while keeping src_send=1
        // to prove backpressure prevents overwriting src_data_hold (zero tearing)!
        if (f_fall) {
            if (idx_f2s < N_WORDS) {
                top->mcp_f2s_src_send = 1;
                top->mcp_f2s_src_data = top->mcp_f2s_src_ready ? tx_f2s[idx_f2s] : 0xDEADBEEFU;
            } else {
                top->mcp_f2s_src_send = 0;
                top->mcp_f2s_src_data = 0;
            }
            top->eval();
        }
        if (s_fall) {
            if (idx_s2f < N_WORDS) {
                top->mcp_s2f_src_send = 1;
                top->mcp_s2f_src_data = top->mcp_s2f_src_ready ? tx_s2f[idx_s2f] : 0xBAD0F00DU;
            } else {
                top->mcp_s2f_src_send = 0;
                top->mcp_s2f_src_data = 0;
            }
            top->eval();
        }
    }

    CHECK(rx_f2s.size() == N_WORDS, "mcp f2s received %zu words, expected %zu", rx_f2s.size(), N_WORDS);
    CHECK(rx_s2f.size() == N_WORDS, "mcp s2f received %zu words, expected %zu", rx_s2f.size(), N_WORDS);
    for (size_t i = 0; i < std::min(rx_f2s.size(), N_WORDS); ++i) {
        CHECK(rx_f2s[i] == tx_f2s[i], "mcp f2s[%zu] got=0x%08x exp=0x%08x", i, rx_f2s[i], tx_f2s[i]);
    }
    for (size_t i = 0; i < std::min(rx_s2f.size(), N_WORDS); ++i) {
        CHECK(rx_s2f[i] == tx_s2f[i], "mcp s2f[%zu] got=0x%08x exp=0x%08x", i, rx_s2f[i], tx_s2f[i]);
    }

    std::printf("[TEST 4] mcp (150MHz<->37MHz, %zu words each dir, zero tearing): %s\n",
                N_WORDS, (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 5: nicodc_prim_rst_sync (STAGES=3)
// =============================================================================
static void test_rst_sync(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    auto tick = [&]() {
        top->rsts_clk = 1;
        top->eval();
        top->rsts_clk = 0;
        top->eval();
    };

    top->rsts_clk       = 0;
    top->rsts_test_mode = 0;
    top->rsts_arst_n    = 1;
    top->eval();
    for (int i = 0; i < 4; ++i) tick();
    CHECK(top->rsts_rst_n_out == 1, "rst_sync should be deasserted (1)");

    // Async assert without any clock edge!
    top->rsts_arst_n = 0;
    top->eval();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync did NOT assert asynchronously!");

    // Release arst_n -> must stay 0 until 3rd posedge
    top->rsts_arst_n = 1;
    top->eval();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync deasserted without clock edge!");
    tick();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync deasserted after 1 cycle (expected 3)");
    tick();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync deasserted after 2 cycles (expected 3)");
    tick();
    CHECK(top->rsts_rst_n_out == 1, "rst_sync did NOT deassert after 3 cycles");

    // DFT test_mode bypass: arst_n propagates immediately with clk stopped
    top->rsts_arst_n = 0;
    top->eval();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync async assert failed");
    top->rsts_test_mode = 1;
    top->rsts_arst_n    = 1;
    top->eval();
    CHECK(top->rsts_rst_n_out == 1, "rst_sync test_mode=1 did NOT bypass arst_n=1");
    top->rsts_arst_n = 0;
    top->eval();
    CHECK(top->rsts_rst_n_out == 0, "rst_sync test_mode=1 did NOT bypass arst_n=0");
    top->rsts_test_mode = 0;
    top->eval();

    std::printf("[TEST 5] rst_sync (async assert + 3-stage sync deassert + test_mode): %s\n",
                (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 6: nicodc_prim_clk_mux (glitch-free async clock switching + test_mode)
// =============================================================================
static void test_clk_mux(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    const uint64_t HALF0 = 5000;  // clk0 = 100 MHz (10 ns period, 5 ns half)
    const uint64_t HALF1 = 13500; // clk1 = ~37.04 MHz (27 ns period, 13.5 ns half)

    top->mux_clk0      = 0;
    top->mux_clk1      = 0;
    top->mux_rst0_n    = 0;
    top->mux_rst1_n    = 0;
    top->mux_sel       = 0;
    top->mux_test_mode = 0;
    top->eval();

    top->mux_rst0_n = 1;
    top->mux_rst1_n = 1;
    top->eval();

    uint64_t t_ps     = 0;
    uint64_t next0    = HALF0;
    uint64_t next1    = 2300; // asymmetric phase offset
    uint8_t  c0       = 0;
    uint8_t  c1       = 0;
    uint8_t  prev_out = top->mux_clk_out;
    uint64_t last_rise = 0;
    uint64_t last_fall = 0;
    bool     have_rise = false;
    bool     have_fall = false;
    int      pulses_clk0 = 0;
    int      pulses_clk1 = 0;
    int      runt_count  = 0;

    // Schedule 8 switches at varied non-aligned timestamps to stress all relative clock phases
    const uint64_t switch_times[8] = {
        120000, 353000, 517000, 789000, 961000, 1212000, 1405000, 1680000
    };
    int sw_idx = 0;
    const uint64_t end_t_ps = 2000000ULL;

    while (t_ps < end_t_ps) {
        uint64_t next_sw = (sw_idx < 8) ? switch_times[sw_idx] : (end_t_ps + 1);
        t_ps = std::min({next0, next1, next_sw});

        if (t_ps == next0) {
            c0 ^= 1;
            next0 = t_ps + HALF0;
        }
        if (t_ps == next1) {
            c1 ^= 1;
            next1 = t_ps + HALF1;
        }
        if (t_ps == next_sw) {
            top->mux_sel ^= 1;
            sw_idx++;
        }

        top->mux_clk0 = c0;
        top->mux_clk1 = c1;
        top->eval();

        uint8_t cur_out = top->mux_clk_out;
        if (!prev_out && cur_out) {
            // Rising edge of clk_out
            if (have_fall) {
                uint64_t low_dur = t_ps - last_fall;
                if (low_dur < std::min(HALF0, HALF1)) {
                    runt_count++;
                    CHECK(false, "clk_mux RUNT LOW pulse %llu ps at t=%llu ps",
                          (unsigned long long)low_dur, (unsigned long long)t_ps);
                }
            }
            last_rise = t_ps;
            have_rise = true;
        } else if (prev_out && !cur_out) {
            // Falling edge of clk_out -> high pulse MUST be exact HALF0 or HALF1!
            if (have_rise) {
                uint64_t high_dur = t_ps - last_rise;
                if (high_dur == HALF0) {
                    pulses_clk0++;
                } else if (high_dur == HALF1) {
                    pulses_clk1++;
                } else {
                    runt_count++;
                    CHECK(false, "clk_mux RUNT HIGH pulse %llu ps at t=%llu ps (expected %llu or %llu)",
                          (unsigned long long)high_dur, (unsigned long long)t_ps,
                          (unsigned long long)HALF0, (unsigned long long)HALF1);
                }
            }
            last_fall = t_ps;
            have_fall = true;
        }
        prev_out = cur_out;

        // Verify active_sel settled after each switch (allow 150 ns settle window)
        if (sw_idx > 0 && t_ps > switch_times[sw_idx - 1] + 150000ULL && t_ps < next_sw) {
            CHECK(top->mux_active_sel == top->mux_sel,
                  "clk_mux active_sel=%u did not settle to sel=%u at t=%llu",
                  top->mux_active_sel, top->mux_sel, (unsigned long long)t_ps);
        }
    }

    CHECK(runt_count == 0, "clk_mux produced %d runt pulses!", runt_count);
    CHECK(pulses_clk0 >= 40 && pulses_clk1 >= 20,
          "clk_mux pulse counts too low: clk0=%d clk1=%d", pulses_clk0, pulses_clk1);

    // Test DFT test_mode=1 override while sel=1 is active on clk1
    top->mux_sel = 1;
    for (int i = 0; i < 20; ++i) {
        top->mux_clk0 = (i & 1);
        top->mux_clk1 = ((i >> 1) & 1);
        top->eval();
    }
    CHECK(top->mux_active_sel == 1, "clk_mux should have active_sel=1 before test_mode");

    top->mux_test_mode = 1;
    top->mux_clk1      = 1;
    top->mux_clk0      = 0;
    top->eval();
    CHECK(top->mux_active_sel == 0 && top->mux_clk_out == 0,
          "clk_mux test_mode=1 did not force clk0 (clk0=0)");
    top->mux_clk0 = 1;
    top->mux_clk1 = 0;
    top->eval();
    CHECK(top->mux_active_sel == 0 && top->mux_clk_out == 1,
          "clk_mux test_mode=1 did not force clk0 (clk0=1)");
    top->mux_test_mode = 0;
    top->eval();

    std::printf("[TEST 6] clk_mux (8 async switches, %d clk0 / %d clk1 pulses, 0 runts, test_mode): %s\n",
                pulses_clk0, pulses_clk1, (g_failures == before) ? "PASS" : "FAIL");
}

// =============================================================================
// Test 7: nicodc_prim_fifo_async (512x64 fast->slow & 32x64 slow->fast)
// =============================================================================
static void test_fifo_async(Vnicodc_prim_tb_wrap *top) {
    int before = g_failures;

    // 7a. Reset check
    top->ff1_wr_clk   = 0;
    top->ff1_rd_clk   = 0;
    top->ff1_wr_rst_n = 0;
    top->ff1_rd_rst_n = 0;
    top->ff1_wr_en    = 0;
    top->ff1_rd_en    = 0;
    top->ff2_wr_clk   = 0;
    top->ff2_rd_clk   = 0;
    top->ff2_wr_rst_n = 0;
    top->ff2_rd_rst_n = 0;
    top->ff2_wr_en    = 0;
    top->ff2_rd_en    = 0;
    top->eval();

    CHECK(top->ff1_wr_full == 0 && top->ff1_wr_fill == 0, "ff1 reset wr state wrong");
    CHECK(top->ff1_rd_empty == 1 && top->ff1_rd_valid_fwft == 0, "ff1 reset rd state wrong");
    CHECK(top->ff2_wr_full == 0 && top->ff2_wr_fill == 0, "ff2 reset wr state wrong");
    CHECK(top->ff2_rd_empty == 1 && top->ff2_rd_valid_fwft == 0, "ff2 reset rd state wrong");

    top->ff1_wr_rst_n = 1;
    top->ff1_rd_rst_n = 1;
    top->ff2_wr_rst_n = 1;
    top->ff2_rd_rst_n = 1;
    top->eval();

    // 7b. Exact Fill-to-Full (512 words), overflow protection, FWFT check, 0-bubble Drain-to-Empty
    auto tick_ff1_wr = [&]() {
        top->ff1_wr_clk = 1;
        top->eval();
        top->ff1_wr_clk = 0;
        top->eval();
    };
    auto tick_ff1_rd = [&]() {
        top->ff1_rd_clk = 1;
        top->eval();
        top->ff1_rd_clk = 0;
        top->eval();
    };

    std::vector<uint64_t> fill_ref(512);
    uint64_t rng = 0x55AA33CC77EE1199ULL;
    for (int i = 0; i < 512; ++i) {
        CHECK(top->ff1_wr_full == 0, "ff1 went full early at i=%d (fill=%u)", i, top->ff1_wr_fill);
        CHECK(top->ff1_wr_fill == static_cast<uint32_t>(i),
              "ff1 wr_fill=%u expected %d", top->ff1_wr_fill, i);
        fill_ref[i]      = xorshift64(rng);
        top->ff1_wr_en   = 1;
        top->ff1_wr_data = fill_ref[i];
        tick_ff1_wr();
    }
    CHECK(top->ff1_wr_full == 1, "ff1 NOT full after 512 writes!");
    CHECK(top->ff1_wr_fill == 512, "ff1 wr_fill expected 512, got %u", top->ff1_wr_fill);

    // Attempt 8 overflow writes while full — MUST be ignored!
    for (int i = 0; i < 8; ++i) {
        top->ff1_wr_en   = 1;
        top->ff1_wr_data = 0xDEAD0000DEAD0000ULL + static_cast<uint64_t>(i);
        tick_ff1_wr();
    }
    top->ff1_wr_en = 0;
    CHECK(top->ff1_wr_full == 1 && top->ff1_wr_fill == 512, "ff1 overflow corrupted fill!");

    // Clock rd_clk 4 cycles with rd_en=0 to let wr_gray sync + FWFT prefetch word 0
    top->ff1_rd_en = 0;
    for (int i = 0; i < 4; ++i) tick_ff1_rd();
    CHECK(top->ff1_rd_valid_fwft == 1 && top->ff1_rd_empty == 0,
          "ff1 FWFT did not present word 0");
    CHECK(top->ff1_rd_data == fill_ref[0],
          "ff1 FWFT word 0 mismatch got=0x%016llx exp=0x%016llx",
          (unsigned long long)top->ff1_rd_data, (unsigned long long)fill_ref[0]);
    // Because consumed read pointer hasn't advanced, wr_fill MUST still be 512!
    for (int i = 0; i < 4; ++i) tick_ff1_wr();
    CHECK(top->ff1_wr_fill == 512 && top->ff1_wr_full == 1,
          "ff1 wr_fill changed before word 0 was consumed (fill=%u)", top->ff1_wr_fill);

    // Drain ALL 512 words back-to-back at 1 word/cycle (0-bubble FWFT!)
    top->ff1_rd_en = 1;
    for (int i = 0; i < 512; ++i) {
        CHECK(top->ff1_rd_valid_fwft == 1 && top->ff1_rd_empty == 0,
              "ff1 bubble or premature empty at word %d", i);
        CHECK(top->ff1_rd_data == fill_ref[i],
              "ff1 drain[%d] got=0x%016llx exp=0x%016llx",
              i, (unsigned long long)top->ff1_rd_data, (unsigned long long)fill_ref[i]);
        tick_ff1_rd();
    }
    top->ff1_rd_en = 0;
    CHECK(top->ff1_rd_empty == 1 && top->ff1_rd_valid_fwft == 0,
          "ff1 NOT empty after draining 512 words");

    // Sync rd pointer back to wr_clk -> wr_fill must return to 0 and wr_full=0
    for (int i = 0; i < 4; ++i) tick_ff1_wr();
    CHECK(top->ff1_wr_full == 0 && top->ff1_wr_fill == 0,
          "ff1 wr_fill did not return to 0 after drain (fill=%u full=%u)",
          top->ff1_wr_fill, top->ff1_wr_full);

    // 7c. Concurrent async stress test (both FIFOs simultaneously, 2000 words each)
    //     ff1 (512x64): wr @ 150 MHz, rd @ 37 MHz (stresses full backpressure + wraparound)
    //     ff2 ( 32x64): wr @  37 MHz, rd @ 150 MHz (stresses empty starvation + FWFT + wraparound)
    const size_t N_STREAM = 2000;
    std::deque<uint64_t> q1, q2;
    size_t wr1_cnt = 0, rd1_cnt = 0;
    size_t wr2_cnt = 0, rd2_cnt = 0;

    uint64_t t_ps   = 0;
    uint64_t next_f = 3333;
    uint64_t next_s = 7777;
    uint8_t  clk_f  = 0;
    uint8_t  clk_s  = 0;
    bool     f_odd  = false;
    bool     s_odd  = false;
    uint64_t pat_rng = 0xCAFE1234BABE5678ULL;
    uint64_t ctl_rng = 0x9876543210FEDCBAULL;

    const uint64_t max_t_ps = 300000000ULL;
    while ((rd1_cnt < N_STREAM || rd2_cnt < N_STREAM) && t_ps < max_t_ps) {
        t_ps = std::min(next_f, next_s);
        bool f_edge = (t_ps == next_f);
        bool s_edge = (t_ps == next_s);

        bool f_rise = false, f_fall = false;
        bool s_rise = false, s_fall = false;

        if (f_edge) {
            clk_f ^= 1;
            f_rise = (clk_f == 1);
            f_fall = (clk_f == 0);
            next_f = t_ps + (f_odd ? 3334ULL : 3333ULL);
            f_odd  = !f_odd;
        }
        if (s_edge) {
            clk_s ^= 1;
            s_rise = (clk_s == 1);
            s_fall = (clk_s == 0);
            next_s = t_ps + (s_odd ? 13514ULL : 13513ULL);
            s_odd  = !s_odd;
        }

        // Check handshakes BEFORE posedge
        bool ff1_wr_fire = f_rise && top->ff1_wr_en && !top->ff1_wr_full;
        bool ff1_rd_fire = s_rise && top->ff1_rd_en && top->ff1_rd_valid_fwft;
        bool ff2_wr_fire = s_rise && top->ff2_wr_en && !top->ff2_wr_full;
        bool ff2_rd_fire = f_rise && top->ff2_rd_en && top->ff2_rd_valid_fwft;

        uint64_t ff1_wdata_cap = top->ff1_wr_data;
        uint64_t ff1_rdata_cap = top->ff1_rd_data;
        uint64_t ff2_wdata_cap = top->ff2_wr_data;
        uint64_t ff2_rdata_cap = top->ff2_rd_data;

        top->ff1_wr_clk = clk_f;
        top->ff2_rd_clk = clk_f;
        top->ff1_rd_clk = clk_s;
        top->ff2_wr_clk = clk_s;
        top->eval();

        // Check fill bounds on write clocks
        if (f_rise) {
            CHECK(top->ff1_wr_fill <= 512, "ff1 wr_fill out of range: %u", top->ff1_wr_fill);
        }
        if (s_rise) {
            CHECK(top->ff2_wr_fill <= 32, "ff2 wr_fill out of range: %u", top->ff2_wr_fill);
        }

        if (ff1_wr_fire) {
            q1.push_back(ff1_wdata_cap);
            wr1_cnt++;
        }
        if (ff1_rd_fire) {
            CHECK(!q1.empty(), "ff1 read when reference queue empty!");
            if (!q1.empty()) {
                uint64_t exp = q1.front();
                q1.pop_front();
                CHECK(ff1_rdata_cap == exp,
                      "ff1 stream[%zu] got=0x%016llx exp=0x%016llx",
                      rd1_cnt, (unsigned long long)ff1_rdata_cap, (unsigned long long)exp);
            }
            rd1_cnt++;
        }

        if (ff2_wr_fire) {
            q2.push_back(ff2_wdata_cap);
            wr2_cnt++;
        }
        if (ff2_rd_fire) {
            CHECK(!q2.empty(), "ff2 read when reference queue empty!");
            if (!q2.empty()) {
                uint64_t exp = q2.front();
                q2.pop_front();
                CHECK(ff2_rdata_cap == exp,
                      "ff2 stream[%zu] got=0x%016llx exp=0x%016llx",
                      rd2_cnt, (unsigned long long)ff2_rdata_cap, (unsigned long long)exp);
            }
            rd2_cnt++;
        }

        // Drive next inputs on falling edges (with bursty random enable/backpressure)
        if (f_fall) {
            uint64_t r = xorshift64(ctl_rng);
            if (wr1_cnt < N_STREAM && ((r & 3ULL) != 0ULL)) {
                top->ff1_wr_en   = 1;
                top->ff1_wr_data = xorshift64(pat_rng);
            } else {
                top->ff1_wr_en = 0;
            }
            // Also test trying to read when empty on ff2
            top->ff2_rd_en = ((r & 7ULL) < 5ULL) ? 1 : 0;
            top->eval();
        }
        if (s_fall) {
            uint64_t r = xorshift64(ctl_rng);
            if (wr2_cnt < N_STREAM && ((r & 3ULL) != 0ULL)) {
                top->ff2_wr_en   = 1;
                top->ff2_wr_data = xorshift64(pat_rng);
            } else {
                top->ff2_wr_en = 0;
            }
            top->ff1_rd_en = ((r & 7ULL) < 6ULL) ? 1 : 0;
            top->eval();
        }
    }

    CHECK(wr1_cnt == N_STREAM && rd1_cnt == N_STREAM && q1.empty(),
          "ff1 stream incomplete: wr=%zu rd=%zu q=%zu", wr1_cnt, rd1_cnt, q1.size());
    CHECK(wr2_cnt == N_STREAM && rd2_cnt == N_STREAM && q2.empty(),
          "ff2 stream incomplete: wr=%zu rd=%zu q=%zu", wr2_cnt, rd2_cnt, q2.size());
    CHECK(top->ff1_rd_empty == 1 && top->ff1_rd_valid_fwft == 0, "ff1 not empty at end");
    CHECK(top->ff2_rd_empty == 1 && top->ff2_rd_valid_fwft == 0, "ff2 not empty at end");

    std::printf("[TEST 7] fifo_async (512x64 f->s & 32x64 s->f, %zu words each, FWFT+full+empty): %s\n",
                N_STREAM, (g_failures == before) ? "PASS" : "FAIL");
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vnicodc_prim_tb_wrap *top = new Vnicodc_prim_tb_wrap;

    init_all_inputs(top);

    test_rams(top);
    test_icg(top);
    test_sync(top);
    test_mcp(top);
    test_rst_sync(top);
    test_clk_mux(top);
    test_fifo_async(top);

    delete top;

    if (g_failures == 0) {
        std::printf("ALL PRIM TESTS PASSED (0 failures)\n");
        return 0;
    } else {
        std::fprintf(stderr, "PRIM TESTS FAILED (%d failures)\n", g_failures);
        return 1;
    }
}
