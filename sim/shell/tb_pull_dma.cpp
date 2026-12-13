// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#include "Vnicodc_pull_dma.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <unordered_map>
#include <vector>

struct TxsBeat {
    uint64_t ready_cycle;
    uint32_t data[4];
};

struct SgDesc {
    uint64_t src_addr;
    uint32_t dst_addr;
    uint32_t len_bytes;
};

static uint64_t g_cycle = 0;
double sc_time_stamp() { return (double)g_cycle; }

// Sparse 16-byte-word Host RAM & DDR4 models (supports arbitrary 48-bit Host addresses!)
static std::unordered_map<uint64_t, std::array<uint32_t, 4>> g_host_mem;
static std::unordered_map<uint32_t, std::array<uint32_t, 4>> g_ddr_mem;

static void write_host_128(uint64_t byte_addr, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3) {
    g_host_mem[byte_addr >> 4] = {w0, w1, w2, w3};
}

static std::array<uint32_t, 4> read_host_128(uint64_t byte_addr) {
    auto it = g_host_mem.find(byte_addr >> 4);
    if (it != g_host_mem.end()) return it->second;
    return {0xDEADBEEFu, 0xCAFEBABEu, 0xBAD0F00Du, 0x12345678u};
}

static void write_desc(uint64_t desc_addr, const SgDesc &d) {
    uint32_t w0 = (uint32_t)(d.src_addr & 0xFFFFFFFFULL);
    uint32_t w1 = (uint32_t)((d.src_addr >> 32) & 0xFFFFULL);
    uint32_t w2 = d.dst_addr;
    uint32_t w3 = d.len_bytes & 0xFFFFFFu;
    write_host_128(desc_addr, w0, w1, w2, w3);
}

struct SimHarness {
    Vnicodc_pull_dma *dut;
    std::mt19937 rng{0x1768DC01u};
    std::deque<TxsBeat> txs_pipe;

    // DDR4 burst state tracker (checks protocol compliance!)
    bool ddr_in_burst = false;
    uint32_t ddr_burst_addr = 0;
    uint32_t ddr_burst_rem = 0;
    uint64_t ddr_bubble_violations = 0;
    uint64_t txs_4k_violations = 0;
    uint64_t txs_burst_violations = 0;

    int txs_stall_pct = 0;
    int ddr_stall_pct = 0;
    int txs_min_lat = 4;
    int txs_max_lat = 8;

    explicit SimHarness(Vnicodc_pull_dma *d) : dut(d) {}

    void reset() {
        dut->rst_n = 0;
        dut->start_pulse = 0;
        dut->irq_clr_pulse = 0;
        dut->soft_rst_pulse = 0;
        dut->irq_en = 1;
        dut->desc_base_addr = 0;
        dut->desc_count = 0;
        dut->txs_readdatavalid = 0;
        dut->txs_waitrequest = 0;
        dut->ddr_waitrequest = 0;
        for (int i = 0; i < 4; i++) dut->txs_readdata[i] = 0;
        txs_pipe.clear();
        ddr_in_burst = false;
        for (int i = 0; i < 8; i++) step();
        dut->rst_n = 1;
        for (int i = 0; i < 4; i++) step();
    }

    void step() {
        // Randomize waitrequest before posedge
        dut->txs_waitrequest = ((int)(rng() % 100) < txs_stall_pct) ? 1 : 0;
        dut->ddr_waitrequest = ((int)(rng() % 100) < ddr_stall_pct) ? 1 : 0;

        // Drive TXS completion if ready
        if (!txs_pipe.empty() && txs_pipe.front().ready_cycle <= g_cycle) {
            dut->txs_readdatavalid = 1;
            for (int i = 0; i < 4; i++) dut->txs_readdata[i] = txs_pipe.front().data[i];
            txs_pipe.pop_front();
        } else {
            dut->txs_readdatavalid = 0;
        }

        dut->clk = 0;
        dut->eval();

        // Sample master commands at posedge
        if (dut->rst_n) {
            // Check TXS read request
            if (dut->txs_read && !dut->txs_waitrequest) {
                uint64_t addr = dut->txs_address;
                uint32_t bcnt = dut->txs_burstcount;
                if (!dut->txs_chipselect) {
                    fprintf(stderr, "FAIL: txs_read without txs_chipselect!\n");
                    exit(1);
                }
                if (bcnt == 0 || bcnt > 32) {
                    txs_burst_violations++;
                }
                uint64_t end_off = (addr & 0xFFFull) + (uint64_t)bcnt * 16ull;
                if (end_off > 4096ull) {
                    txs_4k_violations++;
                    fprintf(stderr, "FAIL: TXS 4KiB boundary crossing addr=0x%llx bcnt=%u\n",
                            (unsigned long long)addr, bcnt);
                }
                uint64_t lat = (uint64_t)(txs_min_lat + (rng() % (txs_max_lat - txs_min_lat + 1)));
                uint64_t base_ready = g_cycle + lat;
                if (!txs_pipe.empty() && base_ready <= txs_pipe.back().ready_cycle) {
                    base_ready = txs_pipe.back().ready_cycle + 1;
                }
                for (uint32_t b = 0; b < bcnt; b++) {
                    auto w = read_host_128(addr + (uint64_t)b * 16ull);
                    TxsBeat beat;
                    beat.ready_cycle = base_ready + b;
                    for (int i = 0; i < 4; i++) beat.data[i] = w[i];
                    txs_pipe.push_back(beat);
                }
            }

            // Check DDR4 write burst
            if (ddr_in_burst && !dut->ddr_write) {
                ddr_bubble_violations++;
                fprintf(stderr, "FAIL: DDR4 mid-burst bubble! rem=%u\n", ddr_burst_rem);
            }
            if (dut->ddr_write && !dut->ddr_waitrequest) {
                if (!ddr_in_burst) {
                    ddr_in_burst = true;
                    ddr_burst_addr = dut->ddr_address;
                    ddr_burst_rem = dut->ddr_burstcount;
                    if (ddr_burst_rem == 0 || ddr_burst_rem > 32) {
                        fprintf(stderr, "FAIL: invalid DDR burstcount=%u\n", ddr_burst_rem);
                        exit(1);
                    }
                }
                std::array<uint32_t, 4> w;
                for (int i = 0; i < 4; i++) w[i] = dut->ddr_writedata[i];
                g_ddr_mem[ddr_burst_addr >> 4] = w;
                ddr_burst_addr += 16;
                ddr_burst_rem--;
                if (ddr_burst_rem == 0) {
                    ddr_in_burst = false;
                }
            }
        }

        dut->clk = 1;
        dut->eval();
        g_cycle++;
    }

    bool run_dma(uint64_t desc_addr, uint16_t count, int max_cycles = 500000) {
        dut->desc_base_addr = desc_addr;
        dut->desc_count = count;
        dut->irq_en = 1;
        dut->start_pulse = 1;
        step();
        dut->start_pulse = 0;

        for (int i = 0; i < max_cycles; i++) {
            step();
            if (dut->done_sticky && !dut->busy) {
                return true;
            }
        }
        return false;
    }

    void clear_irq() {
        dut->irq_clr_pulse = 1;
        step();
        dut->irq_clr_pulse = 0;
        step();
    }
};

static bool verify_descs(const std::vector<SgDesc> &descs) {
    for (size_t di = 0; di < descs.size(); di++) {
        const auto &d = descs[di];
        for (uint32_t off = 0; off < d.len_bytes; off += 16) {
            auto exp = read_host_128(d.src_addr + off);
            auto it = g_ddr_mem.find((d.dst_addr + off) >> 4);
            if (it == g_ddr_mem.end()) {
                fprintf(stderr, "MISMATCH desc[%zu] off=0x%x: DDR addr 0x%x never written!\n",
                        di, off, d.dst_addr + off);
                return false;
            }
            if (it->second != exp) {
                fprintf(stderr, "MISMATCH desc[%zu] off=0x%x: got %08x_%08x exp %08x_%08x\n",
                        di, off, it->second[0], it->second[1], exp[0], exp[1]);
                return false;
            }
        }
    }
    return true;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vnicodc_pull_dma;
    SimHarness sim(dut);
    sim.reset();

    int pass = 0;

    // -------------------------------------------------------------------------
    // Test 1: Single contiguous 64 KiB descriptor (fast path, 48-bit Host addr)
    // -------------------------------------------------------------------------
    {
        g_host_mem.clear();
        g_ddr_mem.clear();
        uint64_t desc_base = 0x000012345000ULL;
        uint64_t src_base  = 0x0000A5A50000ULL;
        uint32_t dst_base  = 0x00200000u;
        uint32_t len       = 65536u;
        for (uint32_t off = 0; off < len; off += 16) {
            write_host_128(src_base + off, 0x10000000u + off, 0x20000000u + off,
                           0x30000000u + off, 0x40000000u + off);
        }
        std::vector<SgDesc> descs = {{src_base, dst_base, len}};
        write_desc(desc_base, descs[0]);

        sim.txs_stall_pct = 0;
        sim.ddr_stall_pct = 0;
        sim.txs_min_lat = 12;
        sim.txs_max_lat = 12;

        bool ok = sim.run_dma(desc_base, 1);
        if (!ok || dut->err_sticky || !dut->dma_irq || dut->bytes_done != len ||
            dut->descs_done != 1 || !verify_descs(descs)) {
            fprintf(stderr, "Test 1 FAILED (ok=%d err=%d irq=%d bytes=%u descs=%u)\n",
                    ok, dut->err_sticky, dut->dma_irq, dut->bytes_done, dut->descs_done);
            return 1;
        }
        double gbps = ((double)len / ((double)dut->cycles_last * 4.0e-9)) / 1e9;
        printf("[PASS] Test 1: Single 64 KiB contiguous @ 48-bit addr (%u cycles @ 250 MHz -> %.2f GB/s)\n",
               dut->cycles_last, gbps);
        sim.clear_irq();
        if (dut->dma_irq || dut->done_sticky) {
            fprintf(stderr, "Test 1 IRQ clear failed!\n");
            return 1;
        }
        pass++;
    }

    // -------------------------------------------------------------------------
    // Test 2: 80 fragmented SG descriptors (>64 FIFO = 3 batches), crossing 4 KiB
    //         boundaries on BOTH descriptor table and source/dest buffers!
    // -------------------------------------------------------------------------
    {
        g_host_mem.clear();
        g_ddr_mem.clear();
        // Start descriptor table near 4 KiB boundary (0xFE0) so batch 0 crosses 4 KiB!
        uint64_t desc_base = 0x000033330FE0ULL;
        std::vector<SgDesc> descs;
        uint32_t dst_cur = 0x01000000u;
        uint32_t total_bytes = 0;
        for (int i = 0; i < 80; i++) {
            uint64_t src = (0x000080000000ULL + ((uint64_t)(i * 7 + 3) << 12)) +
                           ((i % 7) * 640u); // intentionally unaligned to 4 KiB!
            uint32_t len = (uint32_t)((1 + (i % 19)) * 256u + ((i % 3) * 16u));
            if (i == 17) len = 0; // include a zero-length descriptor!
            for (uint32_t off = 0; off < len; off += 16) {
                uint32_t tag = ((uint32_t)i << 20) | off;
                write_host_128(src + off, tag ^ 0xA5A50001u, tag ^ 0x5A5A0002u,
                               tag ^ 0x11223344u, tag ^ 0xCAFE0000u);
            }
            SgDesc d{src, dst_cur, len};
            descs.push_back(d);
            write_desc(desc_base + (uint64_t)i * 16ull, d);
            dst_cur += len;
            total_bytes += len;
        }

        sim.txs_stall_pct = 15;
        sim.ddr_stall_pct = 15;
        sim.txs_min_lat = 2;
        sim.txs_max_lat = 24;

        bool ok = sim.run_dma(desc_base, (uint16_t)descs.size());
        if (!ok || dut->err_sticky || dut->bytes_done != total_bytes ||
            dut->descs_done != descs.size() || !verify_descs(descs)) {
            fprintf(stderr, "Test 2 FAILED (ok=%d err=%d bytes=%u/%u descs=%u/%zu)\n",
                    ok, dut->err_sticky, dut->bytes_done, total_bytes,
                    dut->descs_done, descs.size());
            return 1;
        }
        printf("[PASS] Test 2: 80 fragmented SG descs (3 batches, 4KiB crossings, 0-len, %u B, %u cyc)\n",
               total_bytes, dut->cycles_last);
        sim.clear_irq();
        pass++;
    }

    // -------------------------------------------------------------------------
    // Test 3: Heavy Backpressure Torture (50% TXS stall, 50% DDR stall, 1..40 lat)
    // -------------------------------------------------------------------------
    {
        g_host_mem.clear();
        g_ddr_mem.clear();
        uint64_t desc_base = 0x000044440000ULL;
        std::vector<SgDesc> descs;
        uint32_t dst_cur = 0x02000FF0u; // crosses 4 KiB on DDR side too!
        uint32_t total_bytes = 0;
        for (int i = 0; i < 40; i++) {
            uint64_t src = 0x000090000F80ULL + (uint64_t)i * 4096ull;
            uint32_t len = (uint32_t)((1 + (i % 8)) * 512u + 48u);
            for (uint32_t off = 0; off < len; off += 16) {
                write_host_128(src + off, 0xBEEF0000u + i, off, ~off, 0x55AA55AAu ^ i);
            }
            SgDesc d{src, dst_cur, len};
            descs.push_back(d);
            write_desc(desc_base + (uint64_t)i * 16ull, d);
            dst_cur += len;
            total_bytes += len;
        }

        sim.txs_stall_pct = 50;
        sim.ddr_stall_pct = 50;
        sim.txs_min_lat = 1;
        sim.txs_max_lat = 40;

        bool ok = sim.run_dma(desc_base, (uint16_t)descs.size());
        if (!ok || dut->err_sticky || dut->bytes_done != total_bytes ||
            dut->descs_done != descs.size() || !verify_descs(descs)) {
            fprintf(stderr, "Test 3 FAILED (ok=%d err=%d bytes=%u/%u descs=%u/%zu)\n",
                    ok, dut->err_sticky, dut->bytes_done, total_bytes,
                    dut->descs_done, descs.size());
            return 1;
        }
        printf("[PASS] Test 3: Heavy 50%%/50%% backpressure torture (%u B, 0 bubbles, 0 4KiB violations)\n",
               total_bytes);
        sim.clear_irq();
        pass++;
    }

    // -------------------------------------------------------------------------
    // Test 4: Error Handling (count=0, misaligned desc, soft_rst recovery)
    // -------------------------------------------------------------------------
    {
        bool ok0 = sim.run_dma(0x1000, 0);
        if (!ok0 || !dut->err_sticky || !dut->done_sticky) {
            fprintf(stderr, "Test 4a (count=0) FAILED\n");
            return 1;
        }
        sim.clear_irq();

        g_host_mem.clear();
        g_ddr_mem.clear();
        write_desc(0x2000, SgDesc{0x3004, 0x1000, 64}); // misaligned src!
        bool ok1 = sim.run_dma(0x2000, 1);
        if (!ok1 || !dut->err_sticky || !dut->done_sticky) {
            fprintf(stderr, "Test 4b (misaligned desc) FAILED\n");
            return 1;
        }
        sim.clear_irq();

        // Soft reset recovery + fresh valid transfer
        dut->soft_rst_pulse = 1;
        sim.step();
        dut->soft_rst_pulse = 0;
        sim.step();

        write_host_128(0x5000, 0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u);
        std::vector<SgDesc> descs = {{0x5000, 0x6000, 16}};
        write_desc(0x4000, descs[0]);
        sim.txs_stall_pct = 0;
        sim.ddr_stall_pct = 0;
        bool ok2 = sim.run_dma(0x4000, 1);
        if (!ok2 || dut->err_sticky || dut->bytes_done != 16 || !verify_descs(descs)) {
            fprintf(stderr, "Test 4c (post-soft_rst transfer) FAILED\n");
            return 1;
        }
        printf("[PASS] Test 4: Error flagging (count=0, misaligned) + soft_rst clean recovery\n");
        sim.clear_irq();
        pass++;
    }

    // -------------------------------------------------------------------------
    // Test 5: Realistic 256 KiB fragmented 4 KiB-page dma-buf throughput check
    // -------------------------------------------------------------------------
    {
        g_host_mem.clear();
        g_ddr_mem.clear();
        uint64_t desc_base = 0x000070000000ULL;
        std::vector<SgDesc> descs;
        const int npages = 64; // 256 KiB = 64 x 4 KiB fragmented pages
        for (int i = 0; i < npages; i++) {
            uint64_t src = 0x0000B0000000ULL + (uint64_t)(i * 3 + 1) * 4096ull;
            uint32_t dst = 0x03000000u + (uint32_t)i * 4096u;
            for (uint32_t off = 0; off < 4096; off += 16) {
                write_host_128(src + off, (i << 12) | off, ~off, 0xDC010000u + i, 0x778899AAu);
            }
            descs.push_back({src, dst, 4096});
            write_desc(desc_base + (uint64_t)i * 16ull, descs.back());
        }

        sim.txs_stall_pct = 0;
        sim.ddr_stall_pct = 0;
        sim.txs_min_lat = 40; // realistic 160 ns PCIe Gen3 RTT!
        sim.txs_max_lat = 40;

        bool ok = sim.run_dma(desc_base, npages);
        if (!ok || dut->err_sticky || dut->bytes_done != (uint32_t)(npages * 4096) ||
            !verify_descs(descs)) {
            fprintf(stderr, "Test 5 FAILED\n");
            return 1;
        }
        double gbps = ((double)(npages * 4096) / ((double)dut->cycles_last * 4.0e-9)) / 1e9;
        double est_1080p_ms = (8294400.0 / (gbps * 1e9)) * 1000.0;
        printf("[PASS] Test 5: 64x 4KiB fragmented dma-buf @ 160ns PCIe RTT (%u cyc -> %.2f GB/s, est 1080p = %.2f ms)\n",
               dut->cycles_last, gbps, est_1080p_ms);
        pass++;
    }

    if (sim.txs_4k_violations || sim.txs_burst_violations || sim.ddr_bubble_violations) {
        fprintf(stderr, "PROTOCOL VIOLATIONS: 4k=%llu burst=%llu bubbles=%llu\n",
                (unsigned long long)sim.txs_4k_violations,
                (unsigned long long)sim.txs_burst_violations,
                (unsigned long long)sim.ddr_bubble_violations);
        return 1;
    }

    printf("\nALL %d/5 nicodc_pull_dma VERILATOR TESTS PASSED! (0 protocol violations)\n", pass);
    delete dut;
    return 0;
}
