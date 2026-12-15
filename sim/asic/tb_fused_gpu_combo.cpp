// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_fused_gpu_combo.cpp
// End-to-end Verilator verification for fused nicoGPU (xgpu) + nicodc (MPW_BASIC) ICS55 ASIC hooks:
//   [1] Parallel Host Bridge (CDC_USE_REGFILE=1) + 32-bit ADMUX Shared VRAM burst R/W
//   [2] Unified CSR 0x8000..0x9FFF GPU BAR0 access via BOTH Parallel Host Bridge AND JTAG TAP
//   [3] CRU independent GPU_RST (isolated from DC/DPI) + GPU_CLK_CTRL (DIV2 & ICG gate)
//   [4] HAS_SG_DMA=0 pruning check (DMA_ID=0, 0x2120 MEM_ROUTE_CFG URGENT_BOOST stub live)
//   [5] Shared 32-bit VRAM GPU 64-bit AXI4 R/W with multi-ID restoration + zero-copy DC scanout
//       under concurrent GPU VRAM traffic (0 underrun via ARQOS[3] preemption!)
//   [6] External GPU IRQ aggregation on hb_irq_n & OP_SYS_POLL bit[1]
//   [7] Shared nicodc_prim_ram_1p (HAS_WBE=1) byte write-enable verification

#include "Vnicodc_fused_gpu_tb_wrap.h"
#include "verilated.h"
#include "nicodc_regs.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

double sc_time_stamp() { return 0.0; }

struct FusedSim {
    Vnicodc_fused_gpu_tb_wrap *dut;
    uint64_t cyc = 0;

    explicit FusedSim(Vnicodc_fused_gpu_tb_wrap *d) : dut(d) {}

    void step_half(uint8_t clk_val) {
        dut->refclk     = clk_val;
        dut->ext_pixclk = clk_val;
        dut->hb_clk     = clk_val;
        dut->eval();
    }

    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) {
            step_half(0);
            step_half(1);
            cyc++;
        }
    }

    // ---- Parallel Host Bus (16-bit half-word) primitives ----
    void hb_tx(const std::vector<uint16_t> &words) {
        for (size_t i = 0; i < words.size(); ++i) {
            dut->hb_cs_n            = 0;
            dut->hb_wr              = 1;
            dut->hb_valid           = 1;
            dut->hb_last            = (i + 1 == words.size()) ? 1 : 0;
            dut->hb_addr_or_data_in = words[i];
            int guard = 0;
            while (true) {
                step_half(0);
                bool rdy = dut->hb_ready;
                step_half(1);
                cyc++;
                if (rdy) break;
                if (++guard > 2000) {
                    fprintf(stderr, "FATAL: hb_tx timeout at word %zu\n", i);
                    exit(1);
                }
            }
        }
        dut->hb_cs_n  = 1;
        dut->hb_wr    = 0;
        dut->hb_valid = 0;
        dut->hb_last  = 0;
    }

    std::vector<uint16_t> hb_rx(size_t nwords) {
        std::vector<uint16_t> out;
        out.reserve(nwords);
        for (size_t i = 0; i < nwords; ++i) {
            dut->hb_cs_n  = 0;
            dut->hb_wr    = 0;
            dut->hb_valid = 1;
            dut->hb_last  = 0;
            int guard = 0;
            while (true) {
                step_half(0);
                bool rdy = dut->hb_ready;
                uint16_t w = dut->hb_data_out;
                step_half(1);
                cyc++;
                if (rdy) {
                    out.push_back(w);
                    break;
                }
                if (++guard > 4000) {
                    fprintf(stderr, "FATAL: hb_rx timeout at word %zu\n", i);
                    exit(1);
                }
            }
        }
        dut->hb_cs_n  = 1;
        dut->hb_valid = 0;
        return out;
    }

    void host_csr_wr(uint16_t addr, uint32_t data, uint8_t strb = 0xF) {
        hb_tx({
            uint16_t((0x0u << 12) | ((strb & 0xFu) << 8)),
            addr,
            uint16_t(data & 0xFFFFu),
            uint16_t((data >> 16) & 0xFFFFu)
        });
        tick(16);
    }

    uint32_t host_csr_rd(uint16_t addr) {
        hb_tx({ uint16_t(0x1u << 12), addr });
        auto rx = hb_rx(2);
        return uint32_t(rx[0]) | (uint32_t(rx[1]) << 16);
    }

    void host_vram_wr(uint32_t addr, const std::vector<uint64_t> &beats) {
        uint8_t len = uint8_t(beats.size() - 1);
        std::vector<uint16_t> pk;
        pk.push_back(uint16_t((0x2u << 12) | len));
        pk.push_back(uint16_t(addr & 0xFFFFu));
        pk.push_back(uint16_t((addr >> 16) & 0xFFFFu));
        for (uint64_t w : beats) {
            pk.push_back(uint16_t(w & 0xFFFFu));
            pk.push_back(uint16_t((w >> 16) & 0xFFFFu));
            pk.push_back(uint16_t((w >> 32) & 0xFFFFu));
            pk.push_back(uint16_t((w >> 48) & 0xFFFFu));
        }
        hb_tx(pk);
        tick(32);
    }

    std::vector<uint64_t> host_vram_rd(uint32_t addr, size_t nbeats) {
        uint8_t len = uint8_t(nbeats - 1);
        hb_tx({
            uint16_t((0x3u << 12) | len),
            uint16_t(addr & 0xFFFFu),
            uint16_t((addr >> 16) & 0xFFFFu)
        });
        auto rx = hb_rx(nbeats * 4);
        std::vector<uint64_t> out(nbeats);
        for (size_t i = 0; i < nbeats; ++i) {
            out[i] = uint64_t(rx[i * 4 + 0])
                   | (uint64_t(rx[i * 4 + 1]) << 16)
                   | (uint64_t(rx[i * 4 + 2]) << 32)
                   | (uint64_t(rx[i * 4 + 3]) << 48);
        }
        return out;
    }

    uint16_t host_sys_poll() {
        hb_tx({ uint16_t(0x4u << 12) });
        auto rx = hb_rx(1);
        return rx[0];
    }

    // ---- IEEE 1149.1 JTAG TAP helpers (async TCK, 4 sys ticks per TCK half) ----
    uint8_t jtag_step(uint8_t tms, uint8_t tdi) {
        dut->jtag_tms = tms;
        dut->jtag_tdi = tdi;
        dut->jtag_tck = 0;
        tick(2);
        dut->jtag_tck = 1;
        dut->eval();
        uint8_t tdo = dut->jtag_tdo;
        tick(2);
        dut->jtag_tck = 0;
        dut->eval();
        return tdo;
    }

    void jtag_reset() {
        for (int i = 0; i < 6; ++i) jtag_step(1, 0);
        jtag_step(0, 0); // Run-Test/Idle
    }

    void jtag_write_ir(uint8_t ir) {
        jtag_step(1, 0); // Select-DR
        jtag_step(1, 0); // Select-IR
        jtag_step(0, 0); // Capture-IR
        jtag_step(0, 0); // Shift-IR
        for (int i = 0; i < 5; ++i) {
            jtag_step(i == 4 ? 1 : 0, (ir >> i) & 1);
        }
        jtag_step(1, 0); // Update-IR
        jtag_step(0, 0); // Run-Test/Idle
    }

    uint32_t jtag_rw_dr(uint32_t val, int bits = 32) {
        jtag_step(1, 0); // Select-DR
        jtag_step(0, 0); // Capture-DR
        jtag_step(0, 0); // Shift-DR
        uint32_t rx = 0;
        for (int i = 0; i < bits; ++i) {
            uint8_t b = jtag_step(i == (bits - 1) ? 1 : 0, (val >> i) & 1u);
            rx |= (uint32_t(b) << i);
        }
        jtag_step(1, 0); // Update-DR
        jtag_step(0, 0); // Run-Test/Idle
        return rx;
    }

    uint32_t jtag_csr_rd(uint16_t addr) {
        jtag_write_ir(0x02); // IR_DEBUG_ADDR
        jtag_rw_dr(addr, 32);
        jtag_write_ir(0x04); // IR_DEBUG_CTRL
        jtag_rw_dr(0x1u, 32);
        for (int t = 0; t < 40; ++t) {
            jtag_step(0, 0);
            uint32_t st = jtag_rw_dr(0, 32);
            if (((st & 1u) == 0) && ((st & 2u) != 0)) {
                jtag_write_ir(0x03); // IR_DEBUG_DATA
                return jtag_rw_dr(0, 32);
            }
        }
        fprintf(stderr, "FATAL: JTAG CSR read timeout at 0x%04x\n", addr);
        exit(1);
    }

    void jtag_csr_wr(uint16_t addr, uint32_t data) {
        jtag_write_ir(0x02); // IR_DEBUG_ADDR
        jtag_rw_dr(addr, 32);
        jtag_write_ir(0x03); // IR_DEBUG_DATA
        jtag_rw_dr(data, 32);
        jtag_write_ir(0x04); // IR_DEBUG_CTRL
        jtag_rw_dr(0x3u | (0xFu << 2), 32);
        for (int t = 0; t < 40; ++t) {
            jtag_step(0, 0);
            uint32_t st = jtag_rw_dr(0, 32);
            if (((st & 1u) == 0) && ((st & 2u) != 0)) return;
        }
        fprintf(stderr, "FATAL: JTAG CSR write timeout at 0x%04x\n", addr);
        exit(1);
    }

    // ---- GPU 64-bit AXI4 Shared VRAM burst R/W ----
    uint8_t gpu_axi_write(uint8_t id, uint64_t addr, const std::vector<uint64_t> &beats) {
        dut->gpu_awvalid = 1;
        dut->gpu_awid    = id & 0xF;
        dut->gpu_awaddr  = addr;
        dut->gpu_awlen   = uint8_t(beats.size() - 1);
        dut->gpu_awsize  = 3;
        dut->gpu_awburst = 1;
        dut->gpu_bready  = 1;

        bool aw_done = false;
        size_t w_idx = 0;
        int guard = 0;
        while (!aw_done || w_idx < beats.size()) {
            dut->gpu_wvalid = (w_idx < beats.size()) ? 1 : 0;
            dut->gpu_wdata  = (w_idx < beats.size()) ? beats[w_idx] : 0;
            dut->gpu_wstrb  = 0xFF;
            dut->gpu_wlast  = (w_idx + 1 == beats.size()) ? 1 : 0;
            step_half(0);
            bool aw_hs = dut->gpu_awvalid && dut->gpu_awready;
            bool w_hs  = dut->gpu_wvalid && dut->gpu_wready;
            step_half(1);
            cyc++;
            if (aw_hs) {
                aw_done = true;
                dut->gpu_awvalid = 0;
            }
            if (w_hs) {
                w_idx++;
            }
            if (++guard > 2000) {
                fprintf(stderr, "FATAL: gpu_axi_write AW/W timeout\n");
                exit(1);
            }
        }
        dut->gpu_wvalid = 0;
        dut->gpu_wlast  = 0;

        guard = 0;
        while (true) {
            step_half(0);
            bool b_hs = dut->gpu_bvalid;
            uint8_t bid = dut->gpu_bid;
            step_half(1);
            cyc++;
            if (b_hs) return bid;
            if (++guard > 2000) {
                fprintf(stderr, "FATAL: gpu_axi_write B timeout\n");
                exit(1);
            }
        }
    }

    std::vector<uint64_t> gpu_axi_read(uint8_t id, uint64_t addr, size_t nbeats, uint8_t &out_rid) {
        dut->gpu_arvalid = 1;
        dut->gpu_arid    = id & 0xF;
        dut->gpu_araddr  = addr;
        dut->gpu_arlen   = uint8_t(nbeats - 1);
        dut->gpu_arsize  = 3;
        dut->gpu_arburst = 1;
        dut->gpu_rready  = 1;

        int guard = 0;
        while (true) {
            step_half(0);
            bool ar_hs = dut->gpu_arready;
            step_half(1);
            cyc++;
            if (ar_hs) break;
            if (++guard > 2000) {
                fprintf(stderr, "FATAL: gpu_axi_read AR timeout\n");
                exit(1);
            }
        }
        dut->gpu_arvalid = 0;

        std::vector<uint64_t> out;
        out.reserve(nbeats);
        guard = 0;
        while (out.size() < nbeats) {
            step_half(0);
            bool r_hs = dut->gpu_rvalid;
            uint64_t d = dut->gpu_rdata;
            uint8_t rid = dut->gpu_rid;
            bool last = dut->gpu_rlast;
            step_half(1);
            cyc++;
            if (r_hs) {
                out.push_back(d);
                out_rid = rid;
                if (last) break;
            }
            if (++guard > 4000) {
                fprintf(stderr, "FATAL: gpu_axi_read R timeout\n");
                exit(1);
            }
        }
        return out;
    }
};

#define CHECK(cond, msg, ...) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL: " msg "\n", ##__VA_ARGS__); \
        return 1; \
    } \
} while (0)

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vnicodc_fused_gpu_tb_wrap;
    FusedSim sim(dut);

    // Initialize inputs
    dut->refclk = 0;
    dut->ext_pixclk = 0;
    dut->por_n = 0;
    dut->ext_rst_n = 0;
    dut->ext_clk_bypass_i = 0;
    dut->strap_pins_i = 0; // LOCAL_VRAM, RGB24_SDR
    dut->hb_clk = 0;
    dut->hb_rst_n = 0;
    dut->hb_cs_n = 1;
    dut->hb_wr = 0;
    dut->hb_valid = 0;
    dut->hb_last = 0;
    dut->hb_addr_or_data_in = 0;
    dut->jtag_tck = 0;
    dut->jtag_trst_n = 0;
    dut->jtag_tms = 0;
    dut->jtag_tdi = 0;
    dut->gpu_arvalid = 0;
    dut->gpu_rready = 1;
    dut->gpu_awvalid = 0;
    dut->gpu_wvalid = 0;
    dut->gpu_bready = 1;
    dut->ext_gpu_irq_i = 0;
    dut->ext_gpu_mbist_fail_i = 0;
    dut->dft_scan_mode_i = 0;
    dut->dft_mbist_start_i = 0;
    dut->vram_tb_wr_en = 0;
    dut->wbe_ram_ce = 0;
    dut->wbe_ram_we = 0;
    dut->wbe_ram_addr = 0;
    dut->wbe_ram_wdata = 0;
    dut->wbe_ram_wbe = 0;

    sim.tick(10);
    dut->por_n = 1;
    dut->ext_rst_n = 1;
    dut->hb_rst_n = 1;
    dut->jtag_trst_n = 1;
    sim.tick(80);

    // Wait for boot_done
    for (int i = 0; i < 4000 && !dut->boot_done_o; ++i) sim.tick(1);
    CHECK(dut->boot_done_o == 1, "boot_done_o never asserted");

    // -------------------------------------------------------------------------
    // [TEST 1] Parallel Host Bridge (CDC_USE_REGFILE=1) + 32-bit Shared VRAM
    // -------------------------------------------------------------------------
    uint32_t chip_id = sim.host_csr_rd(NICODC_CHIP_SYS_CHIP_ID);
    CHECK(chip_id == 0x4E493535u, "CHIP_ID mismatch: 0x%08x", chip_id);

    std::vector<uint64_t> hv_wr = {
        0x1122334455667788ULL, 0xAABBCCDDEEFF0011ULL,
        0xCAFEBABE12345678ULL, 0xDEADBEEF87654321ULL
    };
    sim.host_vram_wr(0x00001000u, hv_wr);
    auto hv_rd = sim.host_vram_rd(0x00001000u, hv_wr.size());
    for (size_t i = 0; i < hv_wr.size(); ++i) {
        CHECK(hv_rd[i] == hv_wr[i], "32-bit VRAM Host R/W beat %zu mismatch: got 0x%016llx exp 0x%016llx",
              i, (unsigned long long)hv_rd[i], (unsigned long long)hv_wr[i]);
    }
    printf("[PASS] TEST 1: Parallel Host Bridge (DFF CDC) + 32-bit ADMUX VRAM burst R/W OK\n");

    // -------------------------------------------------------------------------
    // [TEST 2] Unified CSR 0x8000..0x9FFF GPU BAR0 via Host Bridge AND JTAG TAP
    // -------------------------------------------------------------------------
    uint32_t gpu_id_host = sim.host_csr_rd(0x8000u);
    CHECK(gpu_id_host == 0x4E475055u, "Host GPU BAR0 ID mismatch: 0x%08x", gpu_id_host);
    sim.host_csr_wr(0x8810u, 0xA55A1234u);
    CHECK(sim.host_csr_rd(0x8810u) == 0xA55A1234u, "Host GPU BAR0 scratch R/W failed");

    sim.jtag_reset();
    uint32_t gpu_id_jtag = sim.jtag_csr_rd(0x8000u);
    CHECK(gpu_id_jtag == 0x4E475055u, "JTAG GPU BAR0 ID mismatch: 0x%08x", gpu_id_jtag);
    uint32_t dbg_jtag = sim.jtag_csr_rd(0x8810u);
    CHECK(dbg_jtag == 0xA55A1234u, "JTAG GPU BAR0 readback mismatch: 0x%08x", dbg_jtag);
    sim.jtag_csr_wr(0x8814u, 0x55AA9876u);
    CHECK(sim.host_csr_rd(0x8814u) == 0x55AA9876u, "JTAG->Host GPU BAR0 write mismatch");
    printf("[PASS] TEST 2: Unified 0x8000..0x9FFF GPU BAR0 via Host Bridge + JTAG TAP (\"NGPU\") OK\n");

    // -------------------------------------------------------------------------
    // [TEST 3] CRU Independent GPU_RST & GPU_CLK_CTRL (DIV2 + ICG Gate)
    // -------------------------------------------------------------------------
    sim.host_csr_wr(NICODC_CRU_RST_CTRL, NICODC_CRU_RST_CTRL_GPU_RST_MASK);
    sim.tick(10);
    CHECK(dut->rst_gpu_n_o == 0, "rst_gpu_n_o should be 0 when GPU_RST=1");
    CHECK(dut->rst_core_n_o == 1 && dut->rst_disp_n_o == 1, "DC/DPI resets must stay unaffected by GPU_RST");
    // Access GPU BAR0 while GPU is in reset: must NOT hang, returns 0 (SLVERR)
    uint32_t inrst_rd = sim.host_csr_rd(0x8000u);
    CHECK(inrst_rd == 0u, "GPU BAR0 read during GPU_RST expected 0, got 0x%08x", inrst_rd);

    // Release GPU_RST: GPU debug reg must have reset to 0, ID responds again
    sim.host_csr_wr(NICODC_CRU_RST_CTRL, 0u);
    sim.tick(10);
    CHECK(dut->rst_gpu_n_o == 1, "rst_gpu_n_o failed to deassert");
    CHECK(sim.host_csr_rd(0x8000u) == 0x4E475055u, "GPU BAR0 ID failed after GPU_RST release");
    CHECK(sim.host_csr_rd(0x8810u) == 0u, "GPU debug reg should be cleared by GPU_RST");

    // Test GPU_CLK_DIV2 (clk_gpu_o edges should be ~half of clk_core_o edges)
    sim.host_csr_wr(NICODC_CRU_GPU_CLK_CTRL,
                    NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_EN_MASK | NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_DIV2_MASK);
    sim.tick(16); // allow glitch-free clk_mux settle
    int core_edges = 0, gpu_edges = 0;
    uint8_t prev_c = dut->clk_core_o, prev_g = dut->clk_gpu_o;
    for (int i = 0; i < 64; ++i) {
        sim.step_half(0);
        if (!prev_c && dut->clk_core_o) core_edges++;
        if (!prev_g && dut->clk_gpu_o)  gpu_edges++;
        prev_c = dut->clk_core_o; prev_g = dut->clk_gpu_o;
        sim.step_half(1);
        if (!prev_c && dut->clk_core_o) core_edges++;
        if (!prev_g && dut->clk_gpu_o)  gpu_edges++;
        prev_c = dut->clk_core_o; prev_g = dut->clk_gpu_o;
    }
    CHECK(core_edges >= 60 && gpu_edges >= 28 && gpu_edges <= 34,
          "GPU_CLK_DIV2 ratio mismatch: core_edges=%d gpu_edges=%d", core_edges, gpu_edges);

    // Test GPU_CLK_EN = 0 (ICG gating)
    sim.host_csr_wr(NICODC_CRU_GPU_CLK_CTRL, 0u);
    sim.tick(8);
    int gated_edges = 0;
    prev_g = dut->clk_gpu_o;
    for (int i = 0; i < 20; ++i) {
        sim.step_half(0);
        if (!prev_g && dut->clk_gpu_o) gated_edges++;
        prev_g = dut->clk_gpu_o;
        sim.step_half(1);
        if (!prev_g && dut->clk_gpu_o) gated_edges++;
        prev_g = dut->clk_gpu_o;
    }
    CHECK(gated_edges == 0, "GPU_CLK_EN=0 should gate clk_gpu_o (saw %d edges)", gated_edges);

    // Restore clk_gpu = clk_core (EN=1, DIV2=0)
    sim.host_csr_wr(NICODC_CRU_GPU_CLK_CTRL, NICODC_CRU_GPU_CLK_CTRL_GPU_CLK_EN_MASK);
    sim.tick(16);
    printf("[PASS] TEST 3: CRU independent GPU_RST + GPU_CLK_DIV2 (%d/%d) + ICG gate OK\n",
           gpu_edges, core_edges);

    // -------------------------------------------------------------------------
    // [TEST 4] HAS_SG_DMA=0 Pruning + 0x2120 MEM_ROUTE_CFG Stub
    // -------------------------------------------------------------------------
    CHECK(sim.host_csr_rd(NICODC_SG_DMA_DMA_ID) == 0u, "DMA_ID should be 0 when HAS_SG_DMA=0");
    sim.host_csr_wr(NICODC_SG_DMA_MEM_ROUTE_CFG, NICODC_SG_DMA_MEM_ROUTE_CFG_URGENT_BOOST_MASK);
    uint32_t mrc = sim.host_csr_rd(NICODC_SG_DMA_MEM_ROUTE_CFG);
    CHECK(mrc == NICODC_SG_DMA_MEM_ROUTE_CFG_URGENT_BOOST_MASK,
          "MEM_ROUTE_CFG stub mismatch: 0x%08x", mrc);
    printf("[PASS] TEST 4: HAS_SG_DMA=0 pruned cleanly with live 0x2120 MEM_ROUTE_CFG stub OK\n");

    // -------------------------------------------------------------------------
    // [TEST 5] Shared 32-bit VRAM GPU 64-bit AXI4 Multi-ID R/W + Zero-Copy DC Scanout
    // -------------------------------------------------------------------------
    const uint32_t FB_BASE = 0x00010000u;
    const uint32_t W = 32, H = 16; // 32x16 XRGB8888 = 2048 bytes = 256 beats (64-bit)
    const uint8_t ids[4] = { 0x3, 0x7, 0xA, 0xF };
    for (int chunk = 0; chunk < 4; ++chunk) {
        std::vector<uint64_t> beats(64);
        for (int b = 0; b < 64; ++b) {
            uint32_t px_idx = chunk * 128 + b * 2;
            uint32_t p0 = 0x00000000u | ((px_idx & 0xFFu) << 16) | (((px_idx + 17) & 0xFFu) << 8) | 0x5Au;
            uint32_t p1 = 0x00000000u | (((px_idx + 1) & 0xFFu) << 16) | (((px_idx + 18) & 0xFFu) << 8) | 0xA5u;
            beats[b] = uint64_t(p0) | (uint64_t(p1) << 32);
        }
        uint64_t gpu_addr48 = 0x0000BEEF00000000ULL | uint64_t(FB_BASE + chunk * 512);
        uint8_t bid = sim.gpu_axi_write(ids[chunk], gpu_addr48, beats);
        CHECK(bid == ids[chunk], "GPU AXI BID mismatch: got %u exp %u", bid, ids[chunk]);

        uint8_t rid = 0xFF;
        auto rd = sim.gpu_axi_read(ids[chunk], gpu_addr48, 64, rid);
        CHECK(rid == ids[chunk], "GPU AXI RID mismatch: got %u exp %u", rid, ids[chunk]);
        CHECK(rd == beats, "GPU AXI shared VRAM readback mismatch on chunk %d", chunk);
    }

    // Program nicodc_core (MPW_BASIC) to scan out the GPU-written 32x16 XRGB8888 framebuffer
    sim.host_csr_wr(NICODC_CRTC0_H_ACTIVE,          W);
    sim.host_csr_wr(NICODC_CRTC0_H_FP,              12u);
    sim.host_csr_wr(NICODC_CRTC0_H_SYNC,            8u);
    sim.host_csr_wr(NICODC_CRTC0_H_BP,              12u);
    sim.host_csr_wr(NICODC_CRTC0_V_ACTIVE,          H);
    sim.host_csr_wr(NICODC_CRTC0_V_FP,              4u);
    sim.host_csr_wr(NICODC_CRTC0_V_SYNC,            2u);
    sim.host_csr_wr(NICODC_CRTC0_V_BP,              6u);
    sim.host_csr_wr(NICODC_CRTC0_POLARITY,          0x7u);
    sim.host_csr_wr(NICODC_QSFP_HDMI_PHY_DPI_CTRL,  0x1u); // DPI_EN=1, RGB24_SDR
    sim.host_csr_wr(NICODC_CRTC0_CTRL,              0u);
    sim.host_csr_wr(NICODC_CRTC0_COMMIT,            0x3u);
    sim.tick(40);

    sim.host_csr_wr(NICODC_PLANE0_CTRL,             0x1u); // enable
    sim.host_csr_wr(NICODC_PLANE0_FORMAT,           NICODC_PIXEL_FORMAT_XRGB8888);
    sim.host_csr_wr(NICODC_PLANE0_MODIFIER,         NICODC_MODIFIER_LINEAR);
    sim.host_csr_wr(NICODC_PLANE0_FB_ADDR0_LO,      FB_BASE);
    sim.host_csr_wr(NICODC_PLANE0_FB_ADDR0_HI,      0u);
    sim.host_csr_wr(NICODC_PLANE0_FB_PITCH0,        W * 4u);
    sim.host_csr_wr(NICODC_PLANE0_SRC_SIZE,         (W << 0) | (H << 16));
    sim.host_csr_wr(NICODC_PLANE0_DST_POS,          0u);
    sim.host_csr_wr(NICODC_PLANE0_DST_SIZE,         (W << 0) | (H << 16));
    sim.host_csr_wr(NICODC_PLANE0_ZPOS,             0u);
    sim.host_csr_wr(NICODC_PLANE0_ALPHA,            255u);
    sim.host_csr_wr(NICODC_PLANE0_BLEND_MODE,       NICODC_BLEND_MODE_NONE);
    sim.host_csr_wr(NICODC_CRTC0_CTRL,              0x1u); // CRTC_EN=1
    sim.host_csr_wr(NICODC_CRTC0_COMMIT,            0x3u);
    sim.host_csr_wr(NICODC_GLOBAL_IRQ_STATUS,       0xFFFFFFFFu);

    // Concurrently hammer shared VRAM with GPU reads while capturing DPI active pixels on posedge clk_pix_o
    std::vector<uint32_t> captured_px;
    bool in_frame = false;
    bool prev_vs = false;
    uint8_t prev_pix = dut->clk_pix_o;
    int gpu_bg_txns = 0;
    dut->gpu_arvalid = 0;
    dut->gpu_rready  = 1;
    bool gpu_rd_inflight = false;

    for (int cyc_i = 0; cyc_i < 60000 && captured_px.size() < W * H; ++cyc_i) {
        // Issue continuous background GPU VRAM reads to stress ARQOS[3] preemption
        if (!gpu_rd_inflight && !dut->gpu_arvalid) {
            dut->gpu_arvalid = 1;
            dut->gpu_arid    = uint8_t(gpu_bg_txns & 0xF);
            dut->gpu_araddr  = 0x00001000u;
            dut->gpu_arlen   = 7; // 8 beats
            dut->gpu_arsize  = 3;
            dut->gpu_arburst = 1;
        }
        sim.step_half(0);
        bool ar_hs = dut->gpu_arvalid && dut->gpu_arready;
        bool r_last = dut->gpu_rvalid && dut->gpu_rready && dut->gpu_rlast;
        uint8_t p0 = dut->clk_pix_o;
        bool pix_rise0 = (!prev_pix && p0);
        bool cur_vs0 = dut->dpi_vsync;
        bool cur_de0 = dut->dpi_de;
        uint32_t px0 = dut->dpi_data_hi & 0xFFFFFFu;
        prev_pix = p0;

        sim.step_half(1);
        sim.cyc++;
        uint8_t p1 = dut->clk_pix_o;
        bool pix_rise1 = (!prev_pix && p1);
        bool cur_vs1 = dut->dpi_vsync;
        bool cur_de1 = dut->dpi_de;
        uint32_t px1 = dut->dpi_data_hi & 0xFFFFFFu;
        prev_pix = p1;

        if (ar_hs) {
            dut->gpu_arvalid = 0;
            gpu_rd_inflight = true;
        }
        if (r_last) {
            gpu_rd_inflight = false;
            gpu_bg_txns++;
        }

        auto on_pix = [&](bool cur_vs, bool cur_de, uint32_t px) {
            if (cur_vs && !prev_vs && cyc_i > 2000) {
                in_frame = true;
                captured_px.clear();
            }
            prev_vs = cur_vs;
            if (in_frame && cur_de) {
                captured_px.push_back(px);
            }
        };
        if (pix_rise0) on_pix(cur_vs0, cur_de0, px0);
        if (pix_rise1) on_pix(cur_vs1, cur_de1, px1);
    }
    dut->gpu_arvalid = 0;
    // Drain any in-flight GPU read cleanly
    for (int d = 0; d < 200 && gpu_rd_inflight; ++d) {
        sim.step_half(0);
        if (dut->gpu_rvalid && dut->gpu_rlast) gpu_rd_inflight = false;
        sim.step_half(1);
    }

    CHECK(captured_px.size() == W * H, "Did not capture full DPI frame (got %zu / %u pixels)",
          captured_px.size(), W * H);
    CHECK(gpu_bg_txns > 5, "Expected concurrent GPU VRAM traffic (got %d txns)", gpu_bg_txns);
    int px_mismatches = 0;
    for (uint32_t i = 0; i < W * H; ++i) {
        uint32_t exp_px = ((i & 0xFFu) << 16) | (((i + 17) & 0xFFu) << 8) | ((i & 1u) ? 0xA5u : 0x5Au);
        if (captured_px[i] != exp_px) {
            if (px_mismatches < 4) {
                fprintf(stderr, "  pixel[%u] mismatch: got 0x%06x exp 0x%06x\n", i, captured_px[i], exp_px);
            }
            px_mismatches++;
        }
    }
    CHECK(px_mismatches == 0, "Zero-copy GPU->VRAM->DC DPI scanout had %d pixel mismatches", px_mismatches);
    uint32_t irq_stat = sim.host_csr_rd(NICODC_GLOBAL_IRQ_STATUS);
    CHECK((irq_stat & NICODC_GLOBAL_IRQ_STATUS_UNDERFLOW_MASK) == 0u,
          "Unexpected display underflow under GPU contention! IRQ_STATUS=0x%08x", irq_stat);
    printf("[PASS] TEST 5: Shared 32-bit VRAM GPU multi-ID R/W + zero-copy DC scanout (%u px, %d concurrent GPU bursts, 0 underrun) OK\n",
           W * H, gpu_bg_txns);

    // -------------------------------------------------------------------------
    // [TEST 6] External GPU IRQ Aggregation (hb_irq_n + OP_SYS_POLL bit[1])
    // -------------------------------------------------------------------------
    // Disable DC IRQ mask so only ext_gpu_irq_i drives hb_irq_n
    sim.host_csr_wr(NICODC_GLOBAL_IRQ_ENABLE, 0u);
    sim.host_csr_wr(NICODC_GLOBAL_IRQ_STATUS, 0xFFFFFFFFu);
    sim.tick(10);
    CHECK(dut->hb_irq_n == 1, "hb_irq_n should be high when no IRQ active");
    CHECK((sim.host_sys_poll() & 0x3u) == 0u, "OP_SYS_POLL should report 0 when idle");

    dut->ext_gpu_irq_i = 1;
    sim.tick(8);
    CHECK(dut->hb_irq_n == 0, "hb_irq_n should pull low when ext_gpu_irq_i=1");
    uint16_t poll_gpu = sim.host_sys_poll();
    CHECK((poll_gpu & 0x3u) == 0x2u, "OP_SYS_POLL expected bit[1]=1,bit[0]=0, got 0x%04x", poll_gpu);

    dut->ext_gpu_irq_i = 0;
    sim.tick(8);
    CHECK(dut->hb_irq_n == 1, "hb_irq_n should release high after ext_gpu_irq_i clears");
    printf("[PASS] TEST 6: External GPU IRQ aggregation on hb_irq_n & OP_SYS_POLL[1] OK\n");

    // -------------------------------------------------------------------------
    // [TEST 7] Shared nicodc_prim_ram_1p (HAS_WBE=1) Byte Write-Enable Check
    // -------------------------------------------------------------------------
    dut->wbe_ram_ce = 1; dut->wbe_ram_we = 1; dut->wbe_ram_addr = 5;
    dut->wbe_ram_wdata = 0x11223344u; dut->wbe_ram_wbe = 0xFu;
    sim.tick(1);
    // Overwrite only byte 1 and byte 3
    dut->wbe_ram_wdata = 0xAA00BB00u; dut->wbe_ram_wbe = 0xAu;
    sim.tick(1);
    // Read back
    dut->wbe_ram_we = 0;
    sim.tick(1);
    dut->wbe_ram_ce = 0;
    CHECK(dut->wbe_ram_rdata == 0xAA22BB44u,
          "prim_ram_1p HAS_WBE=1 mismatch: got 0x%08x exp 0xAA22BB44", dut->wbe_ram_rdata);
    printf("[PASS] TEST 7: nicodc_prim_ram_1p (HAS_WBE=1) byte write-enable OK (0x%08x)\n", dut->wbe_ram_rdata);

    printf("\nALL FUSED nicoGPU + nicodc ICS55 INTEGRATION TESTS PASSED (7/7)!\n");
    delete dut;
    return 0;
}
