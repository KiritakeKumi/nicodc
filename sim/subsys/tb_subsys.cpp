// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_subsys.cpp
// Comprehensive Verification Testbench for NICOWORKS-CHIPS-DC Standalone ASIC Host & Dual-Memory Subsystem:
//   - nicodc_sg_dma_axi      (Bidirectional Pull/Push AXI4 SG DMA + SG_DMA CSR block)
//   - nicodc_chip_xbar       (Dual-mode LOCAL_VRAM / SYS_DIRECT crossbar + strict urgent DC QoS)
//   - nicodc_host_par_bridge (24-pin async source-synchronous Host Parallel Bus Bridge)
//   - nicodc_host_pcie_adapt (PCIe BAR2/BAR4/Master/MSI/FLR adapter)
//   - nicodc_vram_stub_ctrl  (64-bit AXI4 -> 16-bit ADMUX external burst memory controller)

#include <verilated.h>
#include "Vnicodc_subsys_tb_wrap.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <vector>

// SG_DMA CSR offsets (base 0x2100)
static constexpr uint16_t REG_DMA_ID        = 0x2100;
static constexpr uint16_t REG_DMA_CTRL      = 0x2104;
static constexpr uint16_t REG_DMA_STATUS    = 0x2108;
static constexpr uint16_t REG_DESC_ADDR_LO  = 0x210C;
static constexpr uint16_t REG_DESC_ADDR_HI  = 0x2110;
static constexpr uint16_t REG_DESC_COUNT    = 0x2114;
static constexpr uint16_t REG_BYTES_DONE    = 0x2118;
static constexpr uint16_t REG_CYCLES_LAST   = 0x211C;
static constexpr uint16_t REG_MEM_ROUTE_CFG = 0x2120;

static constexpr uint32_t DMA_ID_MAGIC = 0x4E444D41u; // "NDMA"

static uint64_t g_sim_time = 0;
double sc_time_stamp() { return static_cast<double>(g_sim_time); }

static void fail(const char* msg, int line) {
    std::fprintf(stderr, "FAIL [line %d]: %s\n", line, msg);
    std::exit(1);
}
#define CHECK(cond, msg) do { if (!(cond)) fail((msg), __LINE__); } while (0)

// ============================================================================
// Behavioral 128-bit AXI4 Host System Memory (supports both 128b & 64b narrow!)
// Also enforces the 4 KiB boundary rule on all incoming bursts.
// ============================================================================
struct HostAxiMem {
    std::map<uint64_t, uint8_t> mem;
    uint64_t ar_count = 0;
    uint64_t aw_count = 0;
    uint64_t urgent_ar_count = 0;
    bool check_4k_boundary = true;

    struct RdBeat {
        uint8_t  id;
        uint32_t d[4];
        uint8_t  resp;
        bool     last;
        uint64_t ready_cycle;
    };
    struct WrCmd {
        uint8_t  id;
        uint64_t addr;
        uint8_t  size;
        uint8_t  rem_beats;
        uint64_t cur_addr;
    };
    struct BResp {
        uint8_t  id;
        uint8_t  resp;
        uint64_t ready_cycle;
    };

    std::deque<RdBeat> r_q;
    std::deque<WrCmd>  aw_q;
    std::deque<BResp>  b_q;
    uint64_t cycle = 0;

    void write_u8(uint64_t addr, uint8_t v) { mem[addr] = v; }
    uint8_t read_u8(uint64_t addr) const {
        auto it = mem.find(addr);
        return (it == mem.end()) ? 0 : it->second;
    }
    void write_u64(uint64_t addr, uint64_t v) {
        for (int i = 0; i < 8; i++) write_u8(addr + i, (v >> (i * 8)) & 0xFF);
    }
    uint64_t read_u64(uint64_t addr) const {
        uint64_t v = 0;
        for (int i = 0; i < 8; i++) v |= uint64_t(read_u8(addr + i)) << (i * 8);
        return v;
    }
    void write_desc(uint64_t desc_addr, uint64_t host_addr, uint32_t vram_addr, uint32_t len_bytes) {
        uint64_t lo = host_addr & 0x0000FFFFFFFFFFFFULL;
        uint64_t hi = uint64_t(vram_addr) | (uint64_t(len_bytes & 0xFFFFFFu) << 32);
        write_u64(desc_addr, lo);
        write_u64(desc_addr + 8, hi);
    }

    void drive_pre(Vnicodc_subsys_tb_wrap* dut) {
        // Introduce mild backpressure occasionally
        bool ar_rdy = ((cycle % 7) != 5) && (r_q.size() < 512);
        bool aw_rdy = ((cycle % 9) != 6) && (aw_q.size() < 32);
        bool w_rdy  = ((cycle % 5) != 3) && !aw_q.empty();

        dut->pcie_mst_arready = ar_rdy ? 1 : 0;
        dut->pcie_mst_awready = aw_rdy ? 1 : 0;
        dut->pcie_mst_wready  = w_rdy  ? 1 : 0;

        if (!r_q.empty() && cycle >= r_q.front().ready_cycle) {
            dut->pcie_mst_rvalid = 1;
            dut->pcie_mst_rid    = r_q.front().id;
            for (int w = 0; w < 4; w++) dut->pcie_mst_rdata[w] = r_q.front().d[w];
            dut->pcie_mst_rresp  = r_q.front().resp;
            dut->pcie_mst_rlast  = r_q.front().last ? 1 : 0;
        } else {
            dut->pcie_mst_rvalid = 0;
            dut->pcie_mst_rid    = 0;
            for (int w = 0; w < 4; w++) dut->pcie_mst_rdata[w] = 0;
            dut->pcie_mst_rresp  = 0;
            dut->pcie_mst_rlast  = 0;
        }

        if (!b_q.empty() && cycle >= b_q.front().ready_cycle) {
            dut->pcie_mst_bvalid = 1;
            dut->pcie_mst_bid    = b_q.front().id;
            dut->pcie_mst_bresp  = b_q.front().resp;
        } else {
            dut->pcie_mst_bvalid = 0;
            dut->pcie_mst_bid    = 0;
            dut->pcie_mst_bresp  = 0;
        }
    }

    void sample_post(Vnicodc_subsys_tb_wrap* dut) {
        // AR handshake
        if (dut->pcie_mst_arvalid && dut->pcie_mst_arready) {
            uint64_t addr  = dut->pcie_mst_araddr;
            uint32_t beats = uint32_t(dut->pcie_mst_arlen) + 1;
            uint32_t bpb   = 1u << dut->pcie_mst_arsize; // 8 or 16
            uint32_t total = beats * bpb;
            ar_count++;
            if (dut->pcie_mst_arqos == 0xF) urgent_ar_count++;

            if (check_4k_boundary) {
                uint64_t start_pg = addr >> 12;
                uint64_t end_pg   = (addr + total - 1) >> 12;
                if (start_pg != end_pg) {
                    std::fprintf(stderr, "4KiB boundary crossed on AR! addr=0x%llx bytes=%u\n",
                                 (unsigned long long)addr, total);
                    std::exit(1);
                }
            }

            uint64_t lat = (dut->pcie_mst_arid & 0x8) ? 3 : 6; // sys_mem slightly faster RTT
            for (uint32_t b = 0; b < beats; b++) {
                uint64_t beat_addr = addr + uint64_t(b) * bpb;
                uint64_t line_addr = beat_addr & ~0xFULL; // 16-byte aligned container
                RdBeat rb{};
                rb.id   = dut->pcie_mst_arid;
                rb.resp = 0;
                rb.last = (b == beats - 1);
                rb.ready_cycle = cycle + lat;
                for (int w = 0; w < 4; w++) {
                    uint32_t word = 0;
                    for (int k = 0; k < 4; k++) {
                        word |= uint32_t(read_u8(line_addr + w * 4 + k)) << (k * 8);
                    }
                    rb.d[w] = word;
                }
                r_q.push_back(rb);
            }
        }

        // R handshake
        if (dut->pcie_mst_rvalid && dut->pcie_mst_rready) {
            r_q.pop_front();
        }

        // AW handshake
        if (dut->pcie_mst_awvalid && dut->pcie_mst_awready) {
            uint64_t addr  = dut->pcie_mst_awaddr;
            uint32_t beats = uint32_t(dut->pcie_mst_awlen) + 1;
            uint32_t bpb   = 1u << dut->pcie_mst_awsize;
            uint32_t total = beats * bpb;
            aw_count++;

            if (check_4k_boundary) {
                uint64_t start_pg = addr >> 12;
                uint64_t end_pg   = (addr + total - 1) >> 12;
                if (start_pg != end_pg) {
                    std::fprintf(stderr, "4KiB boundary crossed on AW! addr=0x%llx bytes=%u\n",
                                 (unsigned long long)addr, total);
                    std::exit(1);
                }
            }

            WrCmd wc{};
            wc.id        = dut->pcie_mst_awid;
            wc.addr      = addr;
            wc.size      = dut->pcie_mst_awsize;
            wc.rem_beats = uint8_t(beats);
            wc.cur_addr  = addr;
            aw_q.push_back(wc);
        }

        // W handshake
        if (dut->pcie_mst_wvalid && dut->pcie_mst_wready) {
            CHECK(!aw_q.empty(), "W beat without AW");
            WrCmd& wc = aw_q.front();
            uint64_t line_addr = wc.cur_addr & ~0xFULL;
            uint32_t wstrb     = dut->pcie_mst_wstrb;
            for (int byte_i = 0; byte_i < 16; byte_i++) {
                if ((wstrb >> byte_i) & 1u) {
                    uint8_t val = (dut->pcie_mst_wdata[byte_i / 4] >> ((byte_i % 4) * 8)) & 0xFF;
                    write_u8(line_addr + byte_i, val);
                }
            }
            wc.cur_addr += (1ULL << wc.size);
            wc.rem_beats--;
            if (dut->pcie_mst_wlast) {
                CHECK(wc.rem_beats == 0, "WLAST mismatch with AWLEN");
                b_q.push_back(BResp{wc.id, 0, cycle + 2});
                aw_q.pop_front();
            }
        }

        // B handshake
        if (dut->pcie_mst_bvalid && dut->pcie_mst_bready) {
            b_q.pop_front();
        }
        cycle++;
    }
};

// ============================================================================
// Behavioral Subsystem B Responders (CSR + 64b VRAM for nicodc_host_par_bridge)
// ============================================================================
struct ParSubsysResponder {
    std::map<uint16_t, uint32_t> csr;
    std::map<uint32_t, uint64_t> vram;

    bool csr_aw_done = false, csr_w_done = false, csr_b_v = false, csr_r_v = false;
    uint16_t csr_awaddr_q = 0;
    uint32_t csr_wdata_q = 0, csr_rdata_q = 0;
    uint8_t  csr_wstrb_q = 0;

    bool v_wr_act = false, v_b_v = false, v_rd_act = false;
    uint32_t v_waddr = 0, v_raddr = 0;
    uint8_t  v_wid = 0, v_rid = 0;
    int      v_rrem = 0;

    void drive_pre(Vnicodc_subsys_tb_wrap* dut) {
        dut->par_csr_awready = (!csr_aw_done && !csr_b_v) ? 1 : 0;
        dut->par_csr_wready  = (!csr_w_done  && !csr_b_v) ? 1 : 0;
        dut->par_csr_bvalid  = csr_b_v ? 1 : 0;
        dut->par_csr_bresp   = 0;
        dut->par_csr_arready = (!csr_r_v) ? 1 : 0;
        dut->par_csr_rvalid  = csr_r_v ? 1 : 0;
        dut->par_csr_rdata   = csr_rdata_q;
        dut->par_csr_rresp   = 0;

        dut->par_vram_awready = (!v_wr_act && !v_b_v) ? 1 : 0;
        dut->par_vram_wready  = v_wr_act ? 1 : 0;
        dut->par_vram_bvalid  = v_b_v ? 1 : 0;
        dut->par_vram_bid     = v_wid;
        dut->par_vram_bresp   = 0;

        dut->par_vram_arready = (!v_rd_act) ? 1 : 0;
        dut->par_vram_rvalid  = v_rd_act ? 1 : 0;
        dut->par_vram_rid     = v_rid;
        dut->par_vram_rdata   = v_rd_act ? vram[v_raddr] : 0;
        dut->par_vram_rresp   = 0;
        dut->par_vram_rlast   = (v_rd_act && v_rrem == 1) ? 1 : 0;
    }

    void sample_post(Vnicodc_subsys_tb_wrap* dut) {
        if (dut->par_csr_awvalid && dut->par_csr_awready) {
            csr_aw_done  = true;
            csr_awaddr_q = dut->par_csr_awaddr;
        }
        if (dut->par_csr_wvalid && dut->par_csr_wready) {
            csr_w_done  = true;
            csr_wdata_q = dut->par_csr_wdata;
            csr_wstrb_q = dut->par_csr_wstrb;
        }
        if (csr_b_v && dut->par_csr_bready) csr_b_v = false;
        if (csr_aw_done && csr_w_done && !csr_b_v) {
            uint32_t cur = csr[csr_awaddr_q];
            for (int b = 0; b < 4; b++) {
                if ((csr_wstrb_q >> b) & 1) {
                    cur = (cur & ~(0xFFu << (b * 8))) | (csr_wdata_q & (0xFFu << (b * 8)));
                }
            }
            csr[csr_awaddr_q] = cur;
            csr_aw_done = false;
            csr_w_done  = false;
            csr_b_v     = true;
        }
        if (csr_r_v && dut->par_csr_rready) csr_r_v = false;
        if (dut->par_csr_arvalid && dut->par_csr_arready) {
            csr_rdata_q = csr[dut->par_csr_araddr];
            csr_r_v     = true;
        }

        if (dut->par_vram_awvalid && dut->par_vram_awready) {
            v_wr_act = true;
            v_waddr  = dut->par_vram_awaddr;
            v_wid    = dut->par_vram_awid;
        }
        if (dut->par_vram_wvalid && dut->par_vram_wready) {
            uint64_t cur = vram[v_waddr];
            for (int b = 0; b < 8; b++) {
                if ((dut->par_vram_wstrb >> b) & 1) {
                    cur = (cur & ~(0xFFULL << (b * 8))) | (dut->par_vram_wdata & (0xFFULL << (b * 8)));
                }
            }
            vram[v_waddr] = cur;
            v_waddr += 8;
            if (dut->par_vram_wlast) {
                v_wr_act = false;
                v_b_v    = true;
            }
        }
        if (v_b_v && dut->par_vram_bready) v_b_v = false;

        if (dut->par_vram_rvalid && dut->par_vram_rready) {
            v_raddr += 8;
            v_rrem--;
            if (v_rrem == 0) v_rd_act = false;
        }
        if (dut->par_vram_arvalid && dut->par_vram_arready) {
            v_rd_act = true;
            v_raddr  = dut->par_vram_araddr;
            v_rid    = dut->par_vram_arid;
            v_rrem   = int(dut->par_vram_arlen) + 1;
        }
    }
};

// ============================================================================
// Simulation Harness Driver
// ============================================================================
struct SimEnv {
    Vnicodc_subsys_tb_wrap* dut;
    HostAxiMem              host_mem;
    ParSubsysResponder      par_resp;
    uint64_t                clk_cnt = 0;
    uint64_t                hb_phase = 0; // async hb_clk generator (ratio 3:5 vs clk)

    SimEnv() {
        dut = new Vnicodc_subsys_tb_wrap;
        reset_inputs();
    }
    ~SimEnv() { delete dut; }

    void reset_inputs() {
        dut->clk = 0; dut->rst_n = 0;
        dut->hb_clk = 0; dut->hb_rst_n = 0;
        dut->bar2_awvalid = 0; dut->bar2_wvalid = 0; dut->bar2_bready = 1;
        dut->bar2_arvalid = 0; dut->bar2_rready = 1;
        dut->bar4_awvalid = 0; dut->bar4_wvalid = 0; dut->bar4_bready = 1;
        dut->bar4_arvalid = 0; dut->bar4_rready = 1;
        dut->dc_rd_arvalid = 0; dut->dc_rd_rready = 1;
        dut->dc_wb_awvalid = 0; dut->dc_wb_wvalid = 0; dut->dc_wb_bready = 1;
        dut->irq_dc = 0; dut->irq_wdog = 0; dut->irq_misc = 0;
        dut->pcie_msi_ack = 0; dut->pcie_flr_active = 0;
        dut->ext_vram_wait_en = 0;
        dut->ext_vram_tb_wr_en = 0; dut->ext_vram_tb_addr = 0; dut->ext_vram_tb_wdata = 0;
        dut->hb_cs_n = 1; dut->hb_wr = 1; dut->hb_valid = 0; dut->hb_last = 0;
        dut->hb_addr_or_data_in = 0; dut->par_irq_in = 0;
        dut->par_sys_arvalid = 0; dut->par_sys_rready = 1;
        dut->par_sys_awvalid = 0; dut->par_sys_wvalid = 0; dut->par_sys_bready = 1;
    }

    // Advance 1 clk cycle (also toggles async hb_clk when hb_async_tick=true)
    void tick_clk(bool toggle_hb = false) {
        host_mem.drive_pre(dut);
        par_resp.drive_pre(dut);
        dut->eval();

        // Sample all DUT outputs BEFORE posedge clk!
        host_mem.sample_post(dut);
        par_resp.sample_post(dut);

        // Rising edge of clk
        dut->clk = 1;
        dut->eval();

        // Falling edge of clk
        dut->clk = 0;
        dut->eval();
        clk_cnt++;

        if (toggle_hb) {
            dut->hb_clk = 1; dut->eval();
            dut->hb_clk = 0; dut->eval();
        }
    }

    void do_reset() {
        dut->rst_n = 0;
        dut->hb_rst_n = 0;
        for (int i = 0; i < 8; i++) tick_clk(true);
        dut->rst_n = 1;
        dut->hb_rst_n = 1;
        for (int i = 0; i < 4; i++) tick_clk(true);
    }

    // Direct External VRAM peek/poke
    void vram_poke64(uint32_t addr, uint64_t val) {
        dut->ext_vram_tb_wr_en = 1;
        dut->ext_vram_tb_addr  = addr;
        dut->ext_vram_tb_wdata = val;
        tick_clk();
        dut->ext_vram_tb_wr_en = 0;
    }
    uint64_t vram_peek64(uint32_t addr) {
        dut->ext_vram_tb_addr = addr;
        dut->eval();
        return dut->ext_vram_tb_rdata;
    }

    // ---- PCIe BAR2 32-bit CSR Write & Read ----
    void bar2_write32(uint16_t addr, uint32_t data, uint8_t id = 0x3) {
        bool hi = (addr & 4) != 0;
        dut->bar2_awvalid = 1;
        dut->bar2_awid    = id;
        dut->bar2_awaddr  = addr;
        dut->bar2_awlen   = 0;
        dut->bar2_awsize  = 2; // 4 bytes
        dut->bar2_awburst = 1;
        dut->bar2_wvalid  = 1;
        dut->bar2_wdata   = hi ? (uint64_t(data) << 32) : uint64_t(data);
        dut->bar2_wstrb   = hi ? 0xF0 : 0x0F;
        dut->bar2_wlast   = 1;
        dut->bar2_bready  = 1;

        bool aw_done = false, w_done = false;
        for (int t = 0; t < 100; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool aw_f = dut->bar2_awvalid && dut->bar2_awready;
            bool w_f  = dut->bar2_wvalid  && dut->bar2_wready;
            bool b_f  = dut->bar2_bvalid  && dut->bar2_bready;
            uint8_t bid = dut->bar2_bid;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (aw_f) { aw_done = true; dut->bar2_awvalid = 0; }
            if (w_f)  { w_done  = true; dut->bar2_wvalid  = 0; }
            if (b_f)  {
                CHECK(aw_done && w_done, "BAR2 B before AW/W");
                CHECK(bid == id, "BAR2 BID mismatch");
                return;
            }
        }
        fail("BAR2 write32 timeout", __LINE__);
    }

    void bar2_write64(uint16_t addr, uint64_t data, uint8_t id = 0x5) {
        dut->bar2_awvalid = 1;
        dut->bar2_awid    = id;
        dut->bar2_awaddr  = addr & ~7u;
        dut->bar2_awlen   = 0;
        dut->bar2_awsize  = 3; // 8 bytes
        dut->bar2_awburst = 1;
        dut->bar2_wvalid  = 1;
        dut->bar2_wdata   = data;
        dut->bar2_wstrb   = 0xFF;
        dut->bar2_wlast   = 1;
        dut->bar2_bready  = 1;

        for (int t = 0; t < 100; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool aw_f = dut->bar2_awvalid && dut->bar2_awready;
            bool w_f  = dut->bar2_wvalid  && dut->bar2_wready;
            bool b_f  = dut->bar2_bvalid  && dut->bar2_bready;
            uint8_t bid = dut->bar2_bid;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (aw_f) dut->bar2_awvalid = 0;
            if (w_f)  dut->bar2_wvalid  = 0;
            if (b_f)  { CHECK(bid == id, "BAR2 write64 BID mismatch"); return; }
        }
        fail("BAR2 write64 timeout", __LINE__);
    }

    uint32_t bar2_read32(uint16_t addr, uint8_t id = 0x7) {
        dut->bar2_arvalid = 1;
        dut->bar2_arid    = id;
        dut->bar2_araddr  = addr;
        dut->bar2_arlen   = 0;
        dut->bar2_arsize  = 2;
        dut->bar2_arburst = 1;
        dut->bar2_rready  = 1;

        for (int t = 0; t < 100; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool ar_f = dut->bar2_arvalid && dut->bar2_arready;
            bool r_f  = dut->bar2_rvalid  && dut->bar2_rready;
            uint64_t rd = dut->bar2_rdata;
            uint8_t rid = dut->bar2_rid;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (ar_f) dut->bar2_arvalid = 0;
            if (r_f) {
                CHECK(rid == id, "BAR2 RID mismatch");
                return (addr & 4) ? uint32_t(rd >> 32) : uint32_t(rd & 0xFFFFFFFFu);
            }
        }
        fail("BAR2 read32 timeout", __LINE__);
        return 0;
    }

    uint64_t bar2_read64(uint16_t addr, uint8_t id = 0x9) {
        dut->bar2_arvalid = 1;
        dut->bar2_arid    = id;
        dut->bar2_araddr  = addr & ~7u;
        dut->bar2_arlen   = 0;
        dut->bar2_arsize  = 3;
        dut->bar2_arburst = 1;
        dut->bar2_rready  = 1;

        for (int t = 0; t < 100; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool ar_f = dut->bar2_arvalid && dut->bar2_arready;
            bool r_f  = dut->bar2_rvalid  && dut->bar2_rready;
            uint64_t rd = dut->bar2_rdata;
            uint8_t rid = dut->bar2_rid;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (ar_f) dut->bar2_arvalid = 0;
            if (r_f) { CHECK(rid == id, "BAR2 read64 RID mismatch"); return rd; }
        }
        fail("BAR2 read64 timeout", __LINE__);
        return 0;
    }

    // ---- PCIe BAR4 64-bit VRAM Burst Write & Read ----
    void bar4_write_burst(uint32_t addr, const std::vector<uint64_t>& data,
                          const std::vector<uint8_t>& strbs, uint8_t id = 0xA) {
        CHECK(!data.empty() && data.size() == strbs.size(), "BAR4 write args");
        dut->bar4_awvalid = 1;
        dut->bar4_awid    = id;
        dut->bar4_awaddr  = addr;
        dut->bar4_awlen   = uint8_t(data.size() - 1);
        dut->bar4_awsize  = 3;
        dut->bar4_awburst = 1;
        dut->bar4_bready  = 1;

        size_t widx = 0;
        for (int t = 0; t < 4000; t++) {
            dut->bar4_wvalid = (widx < data.size()) ? 1 : 0;
            dut->bar4_wdata  = (widx < data.size()) ? data[widx] : 0;
            dut->bar4_wstrb  = (widx < data.size()) ? strbs[widx] : 0;
            dut->bar4_wlast  = (widx == data.size() - 1) ? 1 : 0;
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool aw_f = dut->bar4_awvalid && dut->bar4_awready;
            bool w_f  = dut->bar4_wvalid  && dut->bar4_wready;
            bool b_f  = dut->bar4_bvalid  && dut->bar4_bready;
            uint8_t bid = dut->bar4_bid;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (aw_f) dut->bar4_awvalid = 0;
            if (w_f)  widx++;
            if (b_f)  {
                dut->bar4_wvalid = 0;
                CHECK(widx == data.size(), "BAR4 B before all W");
                CHECK(bid == id, "BAR4 BID mismatch");
                return;
            }
        }
        fail("BAR4 write_burst timeout", __LINE__);
    }

    std::vector<uint64_t> bar4_read_burst(uint32_t addr, size_t beats, uint8_t id = 0xD) {
        std::vector<uint64_t> out;
        dut->bar4_arvalid = 1;
        dut->bar4_arid    = id;
        dut->bar4_araddr  = addr;
        dut->bar4_arlen   = uint8_t(beats - 1);
        dut->bar4_arsize  = 3;
        dut->bar4_arburst = 1;
        dut->bar4_rready  = 1;

        for (int t = 0; t < 4000; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool ar_f  = dut->bar4_arvalid && dut->bar4_arready;
            bool r_f   = dut->bar4_rvalid  && dut->bar4_rready;
            uint64_t d = dut->bar4_rdata;
            uint8_t rid = dut->bar4_rid;
            bool rlast = dut->bar4_rlast != 0;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (ar_f) dut->bar4_arvalid = 0;
            if (r_f) {
                CHECK(rid == id, "BAR4 RID mismatch");
                out.push_back(d);
                if (rlast) {
                    CHECK(out.size() == beats, "BAR4 RLAST beat count mismatch");
                    return out;
                }
            }
        }
        fail("BAR4 read_burst timeout", __LINE__);
        return out;
    }

    // ---- DC Read & Writeback Single Burst Helpers ----
    std::vector<uint64_t> dc_read_burst(uint64_t addr, size_t beats, uint8_t id, uint8_t qos) {
        std::vector<uint64_t> out;
        dut->dc_rd_arvalid = 1;
        dut->dc_rd_arid    = id;
        dut->dc_rd_araddr  = addr;
        dut->dc_rd_arlen   = uint8_t(beats - 1);
        dut->dc_rd_arsize  = 3;
        dut->dc_rd_arburst = 1;
        dut->dc_rd_arqos   = qos;
        dut->dc_rd_rready  = 1;

        for (int t = 0; t < 4000; t++) {
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool ar_f  = dut->dc_rd_arvalid && dut->dc_rd_arready;
            bool r_f   = dut->dc_rd_rvalid  && dut->dc_rd_rready;
            uint64_t d = dut->dc_rd_rdata;
            uint8_t rid = dut->dc_rd_rid;
            bool rlast = dut->dc_rd_rlast != 0;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (ar_f) dut->dc_rd_arvalid = 0;
            if (r_f) {
                CHECK(rid == id, "DC_RD RID mismatch");
                out.push_back(d);
                if (rlast) {
                    CHECK(out.size() == beats, "DC_RD RLAST beat count mismatch");
                    return out;
                }
            }
        }
        fail("DC_RD burst timeout", __LINE__);
        return out;
    }

    void dc_wb_burst(uint64_t addr, const std::vector<uint64_t>& data, const std::vector<uint8_t>& strbs) {
        dut->dc_wb_awvalid = 1;
        dut->dc_wb_awaddr  = addr;
        dut->dc_wb_awlen   = uint8_t(data.size() - 1);
        dut->dc_wb_awsize  = 3;
        dut->dc_wb_awburst = 1;
        dut->dc_wb_bready  = 1;

        size_t widx = 0;
        for (int t = 0; t < 4000; t++) {
            dut->dc_wb_wvalid = (widx < data.size()) ? 1 : 0;
            dut->dc_wb_wdata  = (widx < data.size()) ? data[widx] : 0;
            dut->dc_wb_wstrb  = (widx < data.size()) ? strbs[widx] : 0;
            dut->dc_wb_wlast  = (widx == data.size() - 1) ? 1 : 0;
            host_mem.drive_pre(dut); par_resp.drive_pre(dut); dut->eval();
            bool aw_f = dut->dc_wb_awvalid && dut->dc_wb_awready;
            bool w_f  = dut->dc_wb_wvalid  && dut->dc_wb_wready;
            bool b_f  = dut->dc_wb_bvalid  && dut->dc_wb_bready;
            host_mem.sample_post(dut); par_resp.sample_post(dut);
            dut->clk = 1; dut->eval();
            dut->clk = 0; dut->eval(); clk_cnt++;
            if (aw_f) dut->dc_wb_awvalid = 0;
            if (w_f)  widx++;
            if (b_f)  {
                dut->dc_wb_wvalid = 0;
                CHECK(widx == data.size(), "DC_WB B before all W");
                return;
            }
        }
        fail("DC_WB burst timeout", __LINE__);
    }

    // ---- Host Parallel Bus Bridge Async Clock Stepper (3:5 ratio hb_clk : clk) ----
    void step_async_both() {
        // Run 2 clk cycles per 1 hb_clk edge (tests true async CDC!)
        tick_clk(false);
        tick_clk(false);
        dut->hb_clk = 1; dut->eval();
        dut->hb_clk = 0; dut->eval();
    }

    void hb_send_word(uint16_t w, bool last) {
        dut->hb_cs_n = 0;
        dut->hb_wr   = 1;
        dut->hb_valid = 1;
        dut->hb_last = last ? 1 : 0;
        dut->hb_addr_or_data_in = w;
        for (int t = 0; t < 200; t++) {
            tick_clk(false);
            tick_clk(false);
            dut->eval();
            bool fire = dut->hb_ready != 0;
            CHECK(dut->hb_oe == 0, "hb_oe must be 0 during Host->Chip write");
            dut->hb_clk = 1; dut->eval();
            dut->hb_clk = 0; dut->eval();
            if (fire) {
                dut->hb_valid = 0;
                dut->hb_last  = 0;
                return;
            }
        }
        fail("hb_send_word timeout", __LINE__);
    }

    uint16_t hb_recv_word() {
        dut->hb_cs_n = 0;
        dut->hb_wr   = 0;
        dut->hb_valid = 1;
        dut->hb_last = 0;
        for (int t = 0; t < 400; t++) {
            tick_clk(false);
            tick_clk(false);
            dut->eval();
            bool fire = dut->hb_ready != 0;
            uint16_t d = dut->hb_data_out;
            CHECK(dut->hb_oe == 1, "hb_oe must be 1 during Chip->Host read");
            dut->hb_clk = 1; dut->eval();
            dut->hb_clk = 0; dut->eval();
            if (fire) {
                dut->hb_valid = 0;
                return d;
            }
        }
        fail("hb_recv_word timeout", __LINE__);
        return 0;
    }

    void hb_idle() {
        dut->hb_cs_n = 1;
        dut->hb_wr   = 1;
        dut->hb_valid = 0;
        step_async_both();
    }

    void hb_csr_write(uint16_t addr, uint32_t data, uint8_t strb = 0xF) {
        hb_send_word(uint16_t((0x0u << 12) | ((strb & 0xFu) << 8)), false);
        hb_send_word(addr, false);
        hb_send_word(uint16_t(data & 0xFFFFu), false);
        hb_send_word(uint16_t((data >> 16) & 0xFFFFu), true);
        hb_idle();
    }

    uint32_t hb_csr_read(uint16_t addr) {
        hb_send_word(uint16_t(0x1u << 12), false);
        hb_send_word(addr, true);
        uint16_t lo = hb_recv_word();
        uint16_t hi = hb_recv_word();
        hb_idle();
        return uint32_t(lo) | (uint32_t(hi) << 16);
    }

    void hb_vram_write(uint32_t addr, const std::vector<uint64_t>& data) {
        hb_send_word(uint16_t((0x2u << 12) | ((data.size() - 1) & 0xFFu)), false);
        hb_send_word(uint16_t(addr & 0xFFFFu), false);
        hb_send_word(uint16_t((addr >> 16) & 0xFFFFu), false);
        for (size_t i = 0; i < data.size(); i++) {
            for (int h = 0; h < 4; h++) {
                bool is_last = (i == data.size() - 1) && (h == 3);
                hb_send_word(uint16_t((data[i] >> (h * 16)) & 0xFFFFu), is_last);
            }
        }
        hb_idle();
    }

    std::vector<uint64_t> hb_vram_read(uint32_t addr, size_t beats) {
        std::vector<uint64_t> out(beats, 0);
        hb_send_word(uint16_t((0x3u << 12) | ((beats - 1) & 0xFFu)), false);
        hb_send_word(uint16_t(addr & 0xFFFFu), false);
        hb_send_word(uint16_t((addr >> 16) & 0xFFFFu), true);
        for (size_t i = 0; i < beats; i++) {
            uint64_t v = 0;
            for (int h = 0; h < 4; h++) {
                v |= uint64_t(hb_recv_word()) << (h * 16);
            }
            out[i] = v;
        }
        hb_idle();
        return out;
    }
};

// ============================================================================
// Main Test Sequence
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    SimEnv env;
    env.do_reset();

    // ========================================================================
    // TEST 1: PCIe BAR2 -> SG_DMA CSR, MEM_ROUTE_CFG, IRQ/MSI, FLR
    // ========================================================================
    {
        uint32_t id = env.bar2_read32(REG_DMA_ID);
        CHECK(id == DMA_ID_MAGIC, "DMA_ID != NDMA");

        // 64-bit QWORD write to DESC_ADDR_LO (0x210C) + DESC_ADDR_HI (0x2110) — wait 0x210C is not 8B-aligned!
        // Use 0x2108/0x210C or test 0x2110 (DESC_ADDR_HI) + 0x2114 (DESC_COUNT) as 64-bit QWORD!
        env.bar2_write64(REG_DESC_ADDR_HI, (uint64_t(0x00001234u) << 32) | 0x0000ABCDu);
        uint64_t q = env.bar2_read64(REG_DESC_ADDR_HI);
        CHECK((q & 0xFFFFu) == 0xABCDu, "BAR2 QWORD DESC_ADDR_HI mismatch");
        CHECK(((q >> 32) & 0xFFFFu) == 0x1234u, "BAR2 QWORD DESC_COUNT mismatch");

        // MEM_ROUTE_CFG export check
        env.bar2_write32(REG_MEM_ROUTE_CFG, 0x13u); // rd=1, wb=1, urgent_boost=1
        env.tick_clk();
        CHECK(env.dut->mem_route_rd_out == 1, "mem_route_rd export != 1");
        CHECK(env.dut->mem_route_wb_out == 1, "mem_route_wb export != 1");
        CHECK(env.dut->urgent_boost_out == 1, "urgent_boost export != 1");
        CHECK(env.bar2_read32(REG_MEM_ROUTE_CFG) == 0x13u, "MEM_ROUTE_CFG readback mismatch");

        env.bar2_write32(REG_MEM_ROUTE_CFG, 0x00u); // back to Local VRAM
        env.tick_clk();
        CHECK(env.dut->mem_route_rd_out == 0 && env.dut->mem_route_wb_out == 0, "MEM_ROUTE_CFG clear failed");

        // MSI vector aggregation test (irq_dc=vec0, irq_wdog=vec2, irq_misc=vec3)
        env.dut->irq_dc = 1;
        env.dut->irq_wdog = 1;
        env.tick_clk();
        CHECK(env.dut->pcie_irq_vec == 0x5, "pcie_irq_vec mismatch");
        CHECK(env.dut->pcie_msi_req == 1 && env.dut->pcie_msi_vec == 0, "MSI vec 0 priority failed");
        env.dut->pcie_msi_ack = 1; env.tick_clk(); env.dut->pcie_msi_ack = 0;
        CHECK(env.dut->pcie_msi_req == 1 && env.dut->pcie_msi_vec == 2, "MSI vec 2 next failed");
        env.dut->pcie_msi_ack = 1; env.tick_clk(); env.dut->pcie_msi_ack = 0;
        CHECK(env.dut->pcie_msi_req == 0, "MSI pend should clear after acks");
        env.dut->irq_dc = 0; env.dut->irq_wdog = 0;
        env.tick_clk();

        // FLR pulse extraction & drain handshake test
        env.dut->pcie_flr_active = 1;
        int flr_pulses = 0;
        bool saw_done = false;
        for (int i = 0; i < 40; i++) {
            env.dut->eval();
            if (env.dut->pcie_flr_rst_pulse) flr_pulses++;
            if (env.dut->pcie_flr_done) saw_done = true;
            env.tick_clk();
        }
        CHECK(flr_pulses == 1, "FLR reset pulse must be exactly 1 cycle");
        CHECK(saw_done, "FLR done never asserted");
        env.dut->pcie_flr_active = 0;
        for (int i = 0; i < 6; i++) env.tick_clk();
        CHECK(env.dut->pcie_flr_done == 0, "FLR done did not deassert");

        std::printf("[PASS] Test 1: PCIe BAR2->SG_DMA CSR, MEM_ROUTE_CFG, MSI, FLR\n");
    }

    // ========================================================================
    // TEST 2: PCIe BAR4 -> Xbar -> Local VRAM Stub Ctrl -> 16b Ext VRAM (with mem_wait!)
    // ========================================================================
    {
        env.dut->ext_vram_wait_en = 1; // Stress wait states on external 16b bus!
        const uint32_t base = 0x00001000u;
        std::vector<uint64_t> wdata(16), expected(16);
        std::vector<uint8_t>  wstrb(16, 0xFF);
        for (size_t i = 0; i < 16; i++) {
            wdata[i]    = 0xCAFE000000000000ULL | (uint64_t(i) << 32) | (0x11223344u + uint32_t(i) * 0x101u);
            expected[i] = wdata[i];
        }
        env.bar4_write_burst(base, wdata, wstrb, 0xA);

        // Partial byte-strobe overwrite on beat 3
        std::vector<uint64_t> patch_d = { 0xAABBCCDDEEFF0011ULL };
        std::vector<uint8_t>  patch_s = { 0x3C }; // bytes 2,3,4,5
        env.bar4_write_burst(base + 3 * 8, patch_d, patch_s, 0xB);
        expected[3] = (expected[3] & 0xFFFF00000000FFFFULL) | (patch_d[0] & 0x0000FFFFFFFF0000ULL);

        auto rdata = env.bar4_read_burst(base, 16, 0xD);
        for (size_t i = 0; i < 16; i++) {
            CHECK(rdata[i] == expected[i], "BAR4 VRAM burst readback mismatch");
        }
        std::printf("[PASS] Test 2: PCIe BAR4 -> Xbar -> VRAM Stub Ctrl -> 16b Ext VRAM (with mem_wait)\n");
    }

    // ========================================================================
    // TEST 3: SG DMA Pull (Host -> Local VRAM), Multi-Desc + 4 KiB Crossings + MSI
    // ========================================================================
    {
        env.dut->ext_vram_wait_en = 1;
        const uint64_t desc_base = 0x000020000FE0ULL; // Desc table itself crosses 4 KiB at +0x20!
        struct Seg { uint64_t h; uint32_t v; uint32_t len; };
        std::vector<Seg> segs = {
            { 0x000030000F80ULL, 0x00002F80u, 320  }, // Crosses 4 KiB on BOTH Host and VRAM!
            { 0x000030002000ULL, 0x00004000u, 1024 }, // Multi-burst (2 x 512 B)
            { 0x000030005000ULL, 0x00006000u, 0    }, // Zero-length descriptor
            { 0x000030006FC0ULL, 0x00007F90u, 704  }, // Odd 4 KiB crossing (64 B + 512 B + 128 B)
            { 0x000030009000ULL, 0x0000A000u, 16   }  // Single 16 B beat
        };
        uint32_t total_bytes = 0;
        for (size_t i = 0; i < segs.size(); i++) {
            env.host_mem.write_desc(desc_base + i * 16, segs[i].h, segs[i].v, segs[i].len);
            total_bytes += segs[i].len;
            for (uint32_t off = 0; off < segs[i].len; off += 8) {
                uint64_t pat = 0xD000000000000000ULL | (uint64_t(i) << 48) |
                               (uint64_t(off) << 16) | ((off * 13 + i * 7 + 0x5A) & 0xFFFFu);
                env.host_mem.write_u64(segs[i].h + off, pat);
            }
        }

        env.bar2_write32(REG_DESC_ADDR_LO, uint32_t(desc_base & 0xFFFFFFFFu));
        env.bar2_write32(REG_DESC_ADDR_HI, uint32_t((desc_base >> 32) & 0xFFFFu));
        env.bar2_write32(REG_DESC_COUNT,   uint32_t(segs.size()));
        env.bar2_write32(REG_DMA_CTRL,     0x03u); // START=1, IRQ_EN=1, DIR_PUSH=0 (Pull)

        uint32_t st = 0;
        for (int t = 0; t < 20000; t++) {
            st = env.bar2_read32(REG_DMA_STATUS);
            if ((st & 0x2u) && !(st & 0x1u)) break; // DONE=1, BUSY=0
        }
        CHECK((st & 0x2u) && !(st & 0x1u), "SG DMA Pull did not complete");
        CHECK((st & 0x4u) == 0, "SG DMA Pull reported ERR");
        CHECK((st & 0x8u) != 0 && env.dut->dma_irq_out == 1, "SG DMA Pull IRQ not asserted");
        CHECK(((st >> 16) & 0xFFFFu) == segs.size(), "SG DMA Pull DESCS_DONE mismatch");
        CHECK(env.bar2_read32(REG_BYTES_DONE) == total_bytes, "SG DMA Pull BYTES_DONE mismatch");
        CHECK(env.bar2_read32(REG_CYCLES_LAST) > 0, "SG DMA Pull CYCLES_LAST == 0");

        // Verify MSI vec 1 (SG_DMA) arrived
        CHECK(env.dut->pcie_msi_req == 1 && env.dut->pcie_msi_vec == 1, "SG DMA MSI vec 1 missing");
        env.dut->pcie_msi_ack = 1; env.tick_clk(); env.dut->pcie_msi_ack = 0;

        // Verify bit-exact data in external 16-bit VRAM
        for (size_t i = 0; i < segs.size(); i++) {
            for (uint32_t off = 0; off < segs[i].len; off += 8) {
                uint64_t exp = env.host_mem.read_u64(segs[i].h + off);
                uint64_t got = env.vram_peek64(segs[i].v + off);
                CHECK(got == exp, "SG DMA Pull VRAM data mismatch");
            }
        }

        // Clear IRQ
        env.bar2_write32(REG_DMA_CTRL, 0x06u); // IRQ_CLR=1, IRQ_EN=1
        st = env.bar2_read32(REG_DMA_STATUS);
        CHECK((st & 0xEu) == 0 && env.dut->dma_irq_out == 0, "SG DMA Pull IRQ_CLR failed");

        std::printf("[PASS] Test 3: SG DMA Pull (Host->VRAM, %u B, 5 descs, 4KiB crossings, MSI vec1)\n", total_bytes);
    }

    // ========================================================================
    // TEST 4: SG DMA Push (Local VRAM -> Host System Memory), Multi-Desc + 4 KiB Crossings
    // ========================================================================
    {
        const uint64_t desc_base = 0x000040001000ULL;
        struct Seg { uint64_t h; uint32_t v; uint32_t len; };
        std::vector<Seg> segs = {
            { 0x000050000FA0ULL, 0x00010FC0u, 384  }, // Crosses 4 KiB on BOTH VRAM and Host!
            { 0x000050003000ULL, 0x00012000u, 1088 }, // Multi-burst push (> 2x512 B)
            { 0x000050006000ULL, 0x00014000u, 48   }
        };
        uint32_t total_bytes = 0;
        for (size_t i = 0; i < segs.size(); i++) {
            env.host_mem.write_desc(desc_base + i * 16, segs[i].h, segs[i].v, segs[i].len);
            total_bytes += segs[i].len;
            for (uint32_t off = 0; off < segs[i].len; off += 8) {
                uint64_t pat = 0xB500000000000000ULL | (uint64_t(i) << 48) |
                               (uint64_t(off) << 16) | ((off * 29 + i * 17 + 0x33) & 0xFFFFu);
                env.vram_poke64(segs[i].v + off, pat);
                env.host_mem.write_u64(segs[i].h + off, 0x0ULL);
            }
        }

        env.bar2_write32(REG_DESC_ADDR_LO, uint32_t(desc_base & 0xFFFFFFFFu));
        env.bar2_write32(REG_DESC_ADDR_HI, uint32_t((desc_base >> 32) & 0xFFFFu));
        env.bar2_write32(REG_DESC_COUNT,   uint32_t(segs.size()));
        env.bar2_write32(REG_DMA_CTRL,     0x13u); // DIR_PUSH=1, IRQ_EN=1, START=1

        uint32_t st = 0;
        for (int t = 0; t < 20000; t++) {
            st = env.bar2_read32(REG_DMA_STATUS);
            if ((st & 0x2u) && !(st & 0x1u)) break;
        }
        if (!((st & 0x2u) && !(st & 0x1u))) {
            std::fprintf(stderr, "DEBUG Test4: st=0x%08x bytes=%u host_ar=%llu host_aw=%llu aw_q=%zu r_q=%zu b_q=%zu mst_awv=%d mst_wv=%d mst_wr=%d mst_wlast=%d vram_arv=%d\n",
                         st, env.bar2_read32(REG_BYTES_DONE),
                         (unsigned long long)env.host_mem.ar_count,
                         (unsigned long long)env.host_mem.aw_count,
                         env.host_mem.aw_q.size(), env.host_mem.r_q.size(), env.host_mem.b_q.size(),
                         (int)env.dut->pcie_mst_awvalid, (int)env.dut->pcie_mst_wvalid,
                         (int)env.dut->pcie_mst_wready, (int)env.dut->pcie_mst_wlast,
                         (int)env.dut->xbar_vram_arvalid_obs);
        }
        CHECK((st & 0x2u) && !(st & 0x1u), "SG DMA Push did not complete");
        CHECK((st & 0x4u) == 0, "SG DMA Push reported ERR");
        CHECK(((st >> 16) & 0xFFFFu) == segs.size(), "SG DMA Push DESCS_DONE mismatch");
        CHECK(env.bar2_read32(REG_BYTES_DONE) == total_bytes, "SG DMA Push BYTES_DONE mismatch");

        for (size_t i = 0; i < segs.size(); i++) {
            for (uint32_t off = 0; off < segs[i].len; off += 8) {
                uint64_t exp = env.vram_peek64(segs[i].v + off);
                uint64_t got = env.host_mem.read_u64(segs[i].h + off);
                CHECK(got == exp, "SG DMA Push Host RAM data mismatch");
            }
        }
        env.bar2_write32(REG_DMA_CTRL, 0x04u); // IRQ_CLR
        env.dut->pcie_msi_ack = 1; env.tick_clk(); env.dut->pcie_msi_ack = 0;

        std::printf("[PASS] Test 4: SG DMA Push (VRAM->Host, %u B, 3 descs, 4KiB crossings)\n", total_bytes);
    }

    // ========================================================================
    // TEST 5: SG DMA Alignment Errors & Soft Reset Recovery
    // ========================================================================
    {
        // 5a: Misaligned desc_base_addr
        env.bar2_write32(REG_DESC_ADDR_LO, 0x00001004u);
        env.bar2_write32(REG_DESC_ADDR_HI, 0x00000000u);
        env.bar2_write32(REG_DESC_COUNT,   1u);
        env.bar2_write32(REG_DMA_CTRL,     0x01u);
        uint32_t st = env.bar2_read32(REG_DMA_STATUS);
        CHECK((st & 0x6u) == 0x6u, "Misaligned desc_base_addr did not set DONE+ERR");

        // 5b: Zero desc_count
        env.bar2_write32(REG_DESC_ADDR_LO, 0x00001000u);
        env.bar2_write32(REG_DESC_COUNT,   0u);
        env.bar2_write32(REG_DMA_CTRL,     0x01u);
        st = env.bar2_read32(REG_DMA_STATUS);
        CHECK((st & 0x6u) == 0x6u, "Zero desc_count did not set DONE+ERR");

        // 5c: Misaligned descriptor entry (vram_addr[3:0] != 0)
        const uint64_t bad_desc = 0x000060000000ULL;
        env.host_mem.write_desc(bad_desc, 0x000060001000ULL, 0x00018008u, 64);
        env.bar2_write32(REG_DESC_ADDR_LO, uint32_t(bad_desc & 0xFFFFFFFFu));
        env.bar2_write32(REG_DESC_ADDR_HI, uint32_t((bad_desc >> 32) & 0xFFFFu));
        env.bar2_write32(REG_DESC_COUNT,   1u);
        env.bar2_write32(REG_DMA_CTRL,     0x01u);
        for (int t = 0; t < 2000; t++) {
            st = env.bar2_read32(REG_DMA_STATUS);
            if ((st & 0x2u) && !(st & 0x1u)) break;
        }
        CHECK((st & 0x6u) == 0x6u, "Misaligned descriptor entry did not set DONE+ERR");

        // 5d: SOFT_RST recovery + clean transfer
        env.bar2_write32(REG_DMA_CTRL, 0x08u); // SOFT_RST=1
        st = env.bar2_read32(REG_DMA_STATUS);
        CHECK((st & 0x7u) == 0, "SOFT_RST did not clear BUSY/DONE/ERR");

        const uint64_t ok_desc = 0x000060002000ULL;
        const uint64_t ok_src  = 0x000060003000ULL;
        const uint32_t ok_dst  = 0x00019000u;
        env.host_mem.write_desc(ok_desc, ok_src, ok_dst, 64);
        for (uint32_t o = 0; o < 64; o += 8) env.host_mem.write_u64(ok_src + o, 0x7777000000000000ULL + o);
        env.bar2_write32(REG_DESC_ADDR_LO, uint32_t(ok_desc & 0xFFFFFFFFu));
        env.bar2_write32(REG_DESC_ADDR_HI, uint32_t((ok_desc >> 32) & 0xFFFFu));
        env.bar2_write32(REG_DESC_COUNT,   1u);
        env.bar2_write32(REG_DMA_CTRL,     0x01u);
        for (int t = 0; t < 2000; t++) {
            st = env.bar2_read32(REG_DMA_STATUS);
            if ((st & 0x2u) && !(st & 0x1u)) break;
        }
        CHECK((st & 0x6u) == 0x2u, "Post-SOFT_RST Pull failed");
        for (uint32_t o = 0; o < 64; o += 8) {
            CHECK(env.vram_peek64(ok_dst + o) == (0x7777000000000000ULL + o), "Post-SOFT_RST data mismatch");
        }
        std::printf("[PASS] Test 5: SG DMA alignment error reporting & SOFT_RST recovery\n");
    }

    // ========================================================================
    // TEST 6: Xbar LOCAL_VRAM Mode Concurrent Traffic (DC Urgent + DC WB + DMA + BAR4)
    //         + Strict Urgent DC Priority Verification
    // ========================================================================
    {
        env.dut->ext_vram_wait_en = 0;
        env.bar2_write32(REG_MEM_ROUTE_CFG, 0x00u); // LOCAL_VRAM for rd & wb

        // Pre-populate VRAM scanout buffer for dc_rd
        const uint32_t dc_fb_addr  = 0x00020000u;
        const uint32_t dc_wb_addr  = 0x00022000u;
        const uint32_t bar4_addr   = 0x00024000u;
        const uint32_t dma_vram_a  = 0x00026000u;
        const uint64_t dma_host_a  = 0x000070000000ULL;
        const uint64_t dma_desc_a  = 0x000070004000ULL;

        for (uint32_t i = 0; i < 64; i++) {
            env.vram_poke64(dc_fb_addr + i * 8, 0xDC00000000000000ULL | i);
            env.vram_poke64(bar4_addr  + i * 8, 0xBA40000000000000ULL | i);
            env.host_mem.write_u64(dma_host_a + i * 8, 0xDA00000000000000ULL | i);
        }
        env.host_mem.write_desc(dma_desc_a, dma_host_a, dma_vram_a, 512);

        // Kick off SG DMA Pull in background
        env.bar2_write32(REG_DESC_ADDR_LO, uint32_t(dma_desc_a & 0xFFFFFFFFu));
        env.bar2_write32(REG_DESC_ADDR_HI, uint32_t((dma_desc_a >> 32) & 0xFFFFu));
        env.bar2_write32(REG_DESC_COUNT,   1u);
        env.bar2_write32(REG_DMA_CTRL,     0x01u); // START Pull

        // Simultaneously drive dc_rd (urgent arqos=0xF) + bar4_arvalid + dc_wb!
        env.dut->dc_rd_arvalid = 1; env.dut->dc_rd_arid = 2; env.dut->dc_rd_araddr = dc_fb_addr;
        env.dut->dc_rd_arlen   = 7; env.dut->dc_rd_arsize = 3; env.dut->dc_rd_arburst = 1;
        env.dut->dc_rd_arqos   = 0xF; // URGENT!
        env.dut->dc_rd_rready  = 1;

        env.dut->bar4_arvalid  = 1; env.dut->bar4_arid = 0xE; env.dut->bar4_araddr = bar4_addr;
        env.dut->bar4_arlen    = 7; env.dut->bar4_arsize = 3; env.dut->bar4_arburst = 1;
        env.dut->bar4_rready   = 1;

        env.dut->dc_wb_awvalid = 1; env.dut->dc_wb_awaddr = dc_wb_addr;
        env.dut->dc_wb_awlen   = 3; env.dut->dc_wb_awsize = 3; env.dut->dc_wb_awburst = 1;
        env.dut->dc_wb_bready  = 1;

        std::vector<uint64_t> dc_got, bar4_got;
        int dc_ar_cycle = -1, bar4_ar_cycle = -1;
        int wb_idx = 0; bool wb_done = false;
        bool saw_urgent_qos = false;

        for (int t = 0; t < 4000; t++) {
            env.dut->dc_wb_wvalid = (wb_idx < 4) ? 1 : 0;
            env.dut->dc_wb_wdata  = 0xBB00000000000000ULL | uint64_t(wb_idx);
            env.dut->dc_wb_wstrb  = 0xFF;
            env.dut->dc_wb_wlast  = (wb_idx == 3) ? 1 : 0;

            env.host_mem.drive_pre(env.dut); env.par_resp.drive_pre(env.dut); env.dut->eval();

            if (env.dut->xbar_vram_arvalid_obs && env.dut->xbar_vram_arready_obs &&
                ((env.dut->xbar_vram_arid_obs >> 2) == 0)) {
                if (env.dut->xbar_vram_arqos_obs == 0xF) saw_urgent_qos = true;
            }
            bool dc_ar_f   = env.dut->dc_rd_arvalid && env.dut->dc_rd_arready;
            bool bar4_ar_f = env.dut->bar4_arvalid  && env.dut->bar4_arready;
            bool dc_r_f    = env.dut->dc_rd_rvalid  && env.dut->dc_rd_rready;
            bool bar4_r_f  = env.dut->bar4_rvalid   && env.dut->bar4_rready;
            bool wb_aw_f   = env.dut->dc_wb_awvalid && env.dut->dc_wb_awready;
            bool wb_w_f    = env.dut->dc_wb_wvalid  && env.dut->dc_wb_wready;
            bool wb_b_f    = env.dut->dc_wb_bvalid  && env.dut->dc_wb_bready;

            uint64_t dc_d = env.dut->dc_rd_rdata;
            uint64_t b4_d = env.dut->bar4_rdata;

            env.host_mem.sample_post(env.dut); env.par_resp.sample_post(env.dut);
            env.dut->clk = 1; env.dut->eval();
            env.dut->clk = 0; env.dut->eval(); env.clk_cnt++;

            if (dc_ar_f)   { dc_ar_cycle   = t; env.dut->dc_rd_arvalid = 0; }
            if (bar4_ar_f) { bar4_ar_cycle = t; env.dut->bar4_arvalid  = 0; }
            if (dc_r_f)    dc_got.push_back(dc_d);
            if (bar4_r_f)  bar4_got.push_back(b4_d);
            if (wb_aw_f)   env.dut->dc_wb_awvalid = 0;
            if (wb_w_f)    wb_idx++;
            if (wb_b_f)    { wb_done = true; env.dut->dc_wb_wvalid = 0; }

            if (dc_got.size() == 8 && bar4_got.size() == 8 && wb_done) break;
        }

        CHECK(dc_ar_cycle >= 0 && bar4_ar_cycle >= 0, "Concurrent AR did not complete");
        CHECK(dc_ar_cycle < bar4_ar_cycle, "Urgent DC_RD MUST win arbitration before BAR4!");
        CHECK(saw_urgent_qos, "Xbar did not propagate ARQOS=0xF to m_vram");
        for (size_t i = 0; i < 8; i++) {
            CHECK(dc_got[i]   == (0xDC00000000000000ULL | i), "Concurrent DC_RD data mismatch");
            CHECK(bar4_got[i] == (0xBA40000000000000ULL | i), "Concurrent BAR4 data mismatch");
        }
        for (uint32_t i = 0; i < 4; i++) {
            CHECK(env.vram_peek64(dc_wb_addr + i * 8) == (0xBB00000000000000ULL | i), "Concurrent DC_WB VRAM mismatch");
        }
        // Wait for background SG DMA Pull to finish and verify
        for (int t = 0; t < 4000; t++) {
            uint32_t st = env.bar2_read32(REG_DMA_STATUS);
            if ((st & 0x2u) && !(st & 0x1u)) break;
        }
        for (uint32_t i = 0; i < 64; i++) {
            CHECK(env.vram_peek64(dma_vram_a + i * 8) == (0xDA00000000000000ULL | i), "Concurrent DMA VRAM mismatch");
        }
        std::printf("[PASS] Test 6: Xbar LOCAL_VRAM concurrent DC_RD(urgent, cyc=%d < BAR4 cyc=%d) + DC_WB + DMA + BAR4\n",
                    dc_ar_cycle, bar4_ar_cycle);
    }

    // ========================================================================
    // TEST 7: Xbar Runtime Switch to SYS_DIRECT Mode (Zero-Local-VRAM Direct Scanout & WB)
    //         Testing BOTH even (addr[3]==0) and odd (addr[3]==1) 64-bit narrow lanes + URGENT_BOOST
    // ========================================================================
    {
        // Enable Direct System Memory for BOTH DC Read & DC Writeback + URGENT_BOOST!
        env.bar2_write32(REG_MEM_ROUTE_CFG, 0x13u); // rd=1, wb=1, urgent_boost=1

        const uint64_t sys_fb_even = 0x000080001000ULL;
        const uint64_t sys_fb_odd  = 0x000080002008ULL; // Odd 8-byte offset -> stresses 64b->128b narrow lane!
        const uint64_t sys_wb_odd  = 0x000080003008ULL;

        for (uint64_t i = 0; i < 16; i++) {
            env.host_mem.write_u64(sys_fb_even + i * 8, 0x5E00000000000000ULL | i);
            env.host_mem.write_u64(sys_fb_odd  + i * 8, 0x5D00000000000000ULL | (i * 0x11));
        }

        uint64_t prev_urgent = env.host_mem.urgent_ar_count;

        // Read even offset with arqos=0 (URGENT_BOOST must boost to 0xF!)
        auto r_even = env.dc_read_burst(sys_fb_even, 8, 1, 0x0);
        for (size_t i = 0; i < 8; i++) {
            CHECK(r_even[i] == (0x5E00000000000000ULL | i), "SYS_DIRECT even read mismatch");
        }
        CHECK(env.host_mem.urgent_ar_count > prev_urgent, "URGENT_BOOST did not force ARQOS=0xF to PCIe Master");

        // Read odd 8-byte offset (7 beats crossing multiple 16B lines)
        auto r_odd = env.dc_read_burst(sys_fb_odd, 7, 3, 0x8);
        for (size_t i = 0; i < 7; i++) {
            CHECK(r_odd[i] == (0x5D00000000000000ULL | (i * 0x11)), "SYS_DIRECT odd-lane narrow read mismatch");
        }

        // Writeback directly to Host System Memory starting at odd 8-byte offset!
        std::vector<uint64_t> wb_d = {
            0xF001000000000001ULL, 0xF002000000000002ULL,
            0xF003000000000003ULL, 0xF004000000000004ULL,
            0xF005000000000005ULL
        };
        std::vector<uint8_t> wb_s = { 0xFF, 0xFF, 0x0F, 0xF0, 0xFF };
        env.host_mem.write_u64(sys_wb_odd + 2 * 8, 0x1122334455667788ULL);
        env.host_mem.write_u64(sys_wb_odd + 3 * 8, 0x99AABBCCDDEEFF00ULL);
        env.dc_wb_burst(sys_wb_odd, wb_d, wb_s);

        CHECK(env.host_mem.read_u64(sys_wb_odd + 0 * 8) == wb_d[0], "SYS_DIRECT WB beat 0 mismatch");
        CHECK(env.host_mem.read_u64(sys_wb_odd + 1 * 8) == wb_d[1], "SYS_DIRECT WB beat 1 mismatch");
        CHECK(env.host_mem.read_u64(sys_wb_odd + 2 * 8) == 0x1122334400000003ULL, "SYS_DIRECT WB beat 2 partial wstrb mismatch");
        CHECK(env.host_mem.read_u64(sys_wb_odd + 3 * 8) == 0xF0040000DDEEFF00ULL, "SYS_DIRECT WB beat 3 partial wstrb mismatch");
        CHECK(env.host_mem.read_u64(sys_wb_odd + 4 * 8) == wb_d[4], "SYS_DIRECT WB beat 4 mismatch");

        // Switch back to LOCAL_VRAM dynamically and verify dc_rd hits Local VRAM again!
        env.bar2_write32(REG_MEM_ROUTE_CFG, 0x00u);
        auto r_local = env.dc_read_burst(0x00020000u, 4, 0, 0xF);
        for (size_t i = 0; i < 4; i++) {
            CHECK(r_local[i] == (0xDC00000000000000ULL | i), "Runtime switch back to LOCAL_VRAM failed");
        }
        std::printf("[PASS] Test 7: Xbar SYS_DIRECT mode (even+odd 64b narrow lanes, URGENT_BOOST, WB, runtime switch)\n");
    }

    // ========================================================================
    // TEST 8: 24-Pin ICS55 Host Parallel Bus Bridge (Async hb_clk != clk)
    //         CSR R/W + VRAM Burst R/W + IRQ + Chip->Host Direct SysMem R/W
    // ========================================================================
    {
        // 8a: CSR write/read + partial wstrb
        env.hb_csr_write(0x0100, 0x12345678u, 0xF);
        env.hb_csr_write(0x0100, 0x00ABCD00u, 0x6); // update middle 2 bytes only
        uint32_t r_csr = env.hb_csr_read(0x0100);
        CHECK(r_csr == 0x12ABCD78u, "HostParBridge CSR partial-wstrb readback mismatch");

        // 8b: VRAM 64-bit burst write/read (8 beats = 64 B)
        std::vector<uint64_t> pv_w(8);
        for (size_t i = 0; i < 8; i++) pv_w[i] = 0xAA55000000000000ULL | (uint64_t(i) << 32) | (0x9000u + i);
        env.hb_vram_write(0x00004000u, pv_w);
        auto pv_r = env.hb_vram_read(0x00004000u, 8);
        for (size_t i = 0; i < 8; i++) {
            CHECK(pv_r[i] == pv_w[i], "HostParBridge VRAM burst readback mismatch");
        }

        // 8c: IRQ delivery & OP_SYS_POLL idle status
        CHECK(env.dut->hb_irq_n == 1, "hb_irq_n should be high when idle");
        env.dut->par_irq_in = 1;
        for (int i = 0; i < 6; i++) env.step_async_both();
        CHECK(env.dut->hb_irq_n == 0, "hb_irq_n did not assert low on par_irq_in");
        env.hb_send_word(uint16_t(0x4u << 12), true); // OP_SYS_POLL
        uint16_t poll_idle = env.hb_recv_word();
        env.hb_idle();
        CHECK((poll_idle >> 12) == 0 && (poll_idle & 1) == 1, "OP_SYS_POLL idle irq flag mismatch");
        env.dut->par_irq_in = 0;
        for (int i = 0; i < 6; i++) env.step_async_both();
        CHECK(env.dut->hb_irq_n == 1, "hb_irq_n did not return high");

        // 8d: Chip -> Host Direct System Memory READ over 16-bit parallel bus
        const uint64_t sys_rd_addr = 0x0000AABB12345678ULL;
        env.dut->par_sys_arvalid = 1;
        env.dut->par_sys_arid    = 0x6;
        env.dut->par_sys_araddr  = sys_rd_addr;
        env.dut->par_sys_arlen   = 3; // 4 beats
        env.dut->par_sys_arsize  = 3;
        env.dut->par_sys_arburst = 1;
        env.dut->par_sys_arqos   = 0xF;
        env.dut->par_sys_rready  = 1;

        for (int i = 0; i < 6; i++) env.step_async_both();
        CHECK(env.dut->hb_irq_n == 0, "hb_irq_n did not assert on pending sys_arvalid");

        // Host polls and receives SYS_RD_REQ header + 48-bit addr
        env.hb_send_word(uint16_t(0x4u << 12), true); // OP_SYS_POLL
        uint16_t h0 = env.hb_recv_word();
        uint16_t a0 = env.hb_recv_word();
        uint16_t a1 = env.hb_recv_word();
        uint16_t a2 = env.hb_recv_word();
        env.hb_idle();
        env.dut->par_sys_arvalid = 0; // AR was accepted during OP_SYS_POLL

        uint64_t got_addr = uint64_t(a0) | (uint64_t(a1) << 16) | (uint64_t(a2) << 32);
        CHECK((h0 >> 12) == 1, "Expected SYS_RD_REQ (type 1)");
        CHECK(((h0 >> 8) & 0xF) == 0x6, "SYS_RD_REQ arid mismatch");
        CHECK((h0 & 0xFF) == 3, "SYS_RD_REQ arlen mismatch");
        CHECK(got_addr == sys_rd_addr, "SYS_RD_REQ 48-bit addr mismatch");

        // Host sends OP_SYS_RD_CPL with 4 x 64-bit beats while collecting par_sys_r*
        std::vector<uint64_t> cpl_data = {
            0x1111222233334444ULL, 0x5555666677778888ULL,
            0x9999AAAABBBBCCCCULL, 0xDDDDEEEEFFFF0001ULL
        };
        std::vector<uint64_t> sys_r_got;
        auto send_w_watch_r = [&](uint16_t w, bool last) {
            env.dut->hb_cs_n = 0; env.dut->hb_wr = 1; env.dut->hb_valid = 1;
            env.dut->hb_last = last ? 1 : 0; env.dut->hb_addr_or_data_in = w;
            for (int t = 0; t < 200; t++) {
                for (int k = 0; k < 2; k++) {
                    env.host_mem.drive_pre(env.dut); env.par_resp.drive_pre(env.dut); env.dut->eval();
                    bool rf = env.dut->par_sys_rvalid && env.dut->par_sys_rready;
                    uint64_t rd = env.dut->par_sys_rdata;
                    uint8_t rid = env.dut->par_sys_rid;
                    env.host_mem.sample_post(env.dut); env.par_resp.sample_post(env.dut);
                    env.dut->clk = 1; env.dut->eval();
                    env.dut->clk = 0; env.dut->eval(); env.clk_cnt++;
                    if (rf) { CHECK(rid == 0x6, "par_sys_rid mismatch"); sys_r_got.push_back(rd); }
                }
                env.dut->eval();
                bool fire = env.dut->hb_ready != 0;
                env.dut->hb_clk = 1; env.dut->eval();
                env.dut->hb_clk = 0; env.dut->eval();
                if (fire) { env.dut->hb_valid = 0; env.dut->hb_last = 0; return; }
            }
            fail("OP_SYS_RD_CPL send timeout", __LINE__);
        };
        send_w_watch_r(uint16_t((0x5u << 12) | 3u), false);
        for (size_t i = 0; i < 4; i++) {
            for (int h = 0; h < 4; h++) {
                send_w_watch_r(uint16_t((cpl_data[i] >> (h * 16)) & 0xFFFFu), (i == 3 && h == 3));
            }
        }
        env.dut->hb_cs_n = 1;
        for (int t = 0; t < 100 && sys_r_got.size() < 4; t++) {
            env.host_mem.drive_pre(env.dut); env.par_resp.drive_pre(env.dut); env.dut->eval();
            bool rf = env.dut->par_sys_rvalid && env.dut->par_sys_rready;
            uint64_t rd = env.dut->par_sys_rdata;
            env.host_mem.sample_post(env.dut); env.par_resp.sample_post(env.dut);
            env.dut->clk = 1; env.dut->eval();
            env.dut->clk = 0; env.dut->eval(); env.clk_cnt++;
            if (rf) sys_r_got.push_back(rd);
        }
        CHECK(sys_r_got.size() == 4, "par_sys_r did not receive 4 beats");
        for (size_t i = 0; i < 4; i++) CHECK(sys_r_got[i] == cpl_data[i], "par_sys_rdata mismatch");

        // 8e: Chip -> Host Direct System Memory WRITE over 16-bit parallel bus
        const uint64_t sys_wr_addr = 0x0000CCDD87654320ULL;
        std::vector<uint64_t> sw_d = { 0xCAFEBABE11223344ULL, 0xDEADBEEF55667788ULL };
        std::vector<uint8_t>  sw_s = { 0xFF, 0x3C };
        env.dut->par_sys_awvalid = 1;
        env.dut->par_sys_awid    = 0xB;
        env.dut->par_sys_awaddr  = sys_wr_addr;
        env.dut->par_sys_awlen   = 1; // 2 beats
        env.dut->par_sys_awsize  = 3;
        env.dut->par_sys_awburst = 1;
        env.dut->par_sys_bready  = 1;

        size_t sw_idx = 0;
        bool sw_b_seen = false;
        auto recv_w_drive_w = [&]() -> uint16_t {
            env.dut->hb_cs_n = 0; env.dut->hb_wr = 0; env.dut->hb_valid = 1;
            for (int t = 0; t < 400; t++) {
                for (int k = 0; k < 2; k++) {
                    env.dut->par_sys_wvalid = (sw_idx < 2) ? 1 : 0;
                    env.dut->par_sys_wdata  = (sw_idx < 2) ? sw_d[sw_idx] : 0;
                    env.dut->par_sys_wstrb  = (sw_idx < 2) ? sw_s[sw_idx] : 0;
                    env.dut->par_sys_wlast  = (sw_idx == 1) ? 1 : 0;
                    env.host_mem.drive_pre(env.dut); env.par_resp.drive_pre(env.dut); env.dut->eval();
                    bool awf = env.dut->par_sys_awvalid && env.dut->par_sys_awready;
                    bool wf  = env.dut->par_sys_wvalid  && env.dut->par_sys_wready;
                    bool bf  = env.dut->par_sys_bvalid  && env.dut->par_sys_bready;
                    uint8_t bid = env.dut->par_sys_bid;
                    env.host_mem.sample_post(env.dut); env.par_resp.sample_post(env.dut);
                    env.dut->clk = 1; env.dut->eval();
                    env.dut->clk = 0; env.dut->eval(); env.clk_cnt++;
                    if (awf) env.dut->par_sys_awvalid = 0;
                    if (wf)  sw_idx++;
                    if (bf)  { CHECK(bid == 0xB, "par_sys_bid mismatch"); sw_b_seen = true; }
                }
                env.dut->eval();
                bool fire = env.dut->hb_ready != 0;
                uint16_t d = env.dut->hb_data_out;
                env.dut->hb_clk = 1; env.dut->eval();
                env.dut->hb_clk = 0; env.dut->eval();
                if (fire) { env.dut->hb_valid = 0; return d; }
            }
            fail("OP_SYS_POLL write relay recv timeout", __LINE__);
            return 0;
        };

        env.hb_send_word(uint16_t(0x4u << 12), true); // OP_SYS_POLL
        uint16_t wh0 = recv_w_drive_w();
        uint16_t wa0 = recv_w_drive_w();
        uint16_t wa1 = recv_w_drive_w();
        uint16_t wa2 = recv_w_drive_w();
        uint64_t got_waddr = uint64_t(wa0) | (uint64_t(wa1) << 16) | (uint64_t(wa2) << 32);
        CHECK((wh0 >> 12) == 2 && ((wh0 >> 8) & 0xF) == 0xB && (wh0 & 0xFF) == 1, "SYS_WR_REQ hdr mismatch");
        CHECK(got_waddr == sys_wr_addr, "SYS_WR_REQ 48-bit addr mismatch");

        for (size_t i = 0; i < 2; i++) {
            uint64_t d = 0;
            for (int h = 0; h < 4; h++) d |= uint64_t(recv_w_drive_w()) << (h * 16);
            uint16_t stw = recv_w_drive_w();
            CHECK(d == sw_d[i], "SYS_WR_REQ data mismatch");
            CHECK((stw & 0xFF) == sw_s[i], "SYS_WR_REQ wstrb mismatch");
        }
        env.hb_idle();
        for (int t = 0; t < 40 && !sw_b_seen; t++) {
            env.host_mem.drive_pre(env.dut); env.par_resp.drive_pre(env.dut); env.dut->eval();
            bool bf = env.dut->par_sys_bvalid && env.dut->par_sys_bready;
            uint8_t bid = env.dut->par_sys_bid;
            env.host_mem.sample_post(env.dut); env.par_resp.sample_post(env.dut);
            env.dut->clk = 1; env.dut->eval();
            env.dut->clk = 0; env.dut->eval(); env.clk_cnt++;
            if (bf) { CHECK(bid == 0xB, "par_sys_bid mismatch"); sw_b_seen = true; }
        }
        CHECK(sw_b_seen, "par_sys_bvalid never arrived");
        std::printf("[PASS] Test 8: 24-pin Host Parallel Bus Bridge (async CDC: CSR, VRAM burst, IRQ, SysMem R/W)\n");
    }

    std::printf("\nALL 8 SUBSYSTEM VERIFICATION TESTS PASSED! (total clk cycles=%llu, host AR=%llu, AW=%llu)\n",
                (unsigned long long)env.clk_cnt,
                (unsigned long long)env.host_mem.ar_count,
                (unsigned long long)env.host_mem.aw_count);
    return 0;
}
