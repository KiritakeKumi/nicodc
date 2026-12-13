// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_standalone_e2e.cpp
// Full-chip standalone ICS55 (55nm) ASIC end-to-end verification of nicodc_standalone_top:
//   1. Cold POR -> External SPI Boot Flash ("NI55") -> CRU Core & Pixel ECOS PLL Lock
//   2. IEEE 1149.1 JTAG TAP (async TCK) -> IDCODE (0x0550DC01) + JTAG-to-AXI4-Lite CSR R/W
//   3. LOCAL_VRAM Mode (MEM_ROUTE_CFG=0):
//      Host SysMem -> Bidirectional SG DMA Pull -> External 16-bit ADMUX Local VRAM ->
//      Multi-Plane Display Scanout -> DPI Capture (100% bit-exact vs nicodc::render_frame() + CRC32)
//   4. SYS_DIRECT Mode (MEM_ROUTE_CFG=0x13):
//      Runtime switch to Direct System Memory Scanout (48-bit Host Address > 4 GiB!) +
//      Direct System Memory Writeback -> DPI Capture + Host Writeback Buffer + CRC32
//      (100% bit-exact vs nicodc::render_frame())

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <random>
#include <utility>
#include <vector>

#include "Vnicodc_standalone_tb_wrap.h"
#include "verilated.h"

#include "nicodc/pipeline.hpp"
#include "nicodc_regs.h"

double sc_time_stamp() { return 0.0; }

namespace {

static constexpr uint8_t IR_IDCODE     = 0x01;
static constexpr uint8_t IR_DEBUG_ADDR = 0x02;
static constexpr uint8_t IR_DEBUG_DATA = 0x03;
static constexpr uint8_t IR_DEBUG_CTRL = 0x04;

// =============================================================================
// 1. 128-bit Host System Memory Model (supports 128b SG DMA & 64b narrow SysDirect)
// =============================================================================
struct HostSysMem {
    std::map<uint64_t, uint8_t> mem;
    uint64_t ar_cnt = 0, aw_cnt = 0, urgent_ar_cnt = 0;

    struct RdBeat {
        uint8_t  id;
        uint32_t d[4];
        bool     last;
        uint64_t ready_cyc;
    };
    struct WrCmd {
        uint8_t  id;
        uint64_t cur_addr;
        uint8_t  size;
        uint8_t  rem;
    };
    struct BResp {
        uint8_t  id;
        uint64_t ready_cyc;
    };

    std::deque<RdBeat> r_q;
    std::deque<WrCmd>  aw_q;
    std::deque<BResp>  b_q;
    uint64_t cyc = 0;

    void write_bytes(uint64_t addr, const uint8_t *src, size_t n) {
        for (size_t i = 0; i < n; ++i) mem[addr + i] = src[i];
    }
    uint8_t read_u8(uint64_t addr) const {
        auto it = mem.find(addr);
        return (it == mem.end()) ? 0 : it->second;
    }
    uint32_t read_u32(uint64_t addr) const {
        return uint32_t(read_u8(addr)) | (uint32_t(read_u8(addr + 1)) << 8) |
               (uint32_t(read_u8(addr + 2)) << 16) | (uint32_t(read_u8(addr + 3)) << 24);
    }
    void write_u64(uint64_t addr, uint64_t v) {
        for (int i = 0; i < 8; ++i) mem[addr + i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFFu);
    }
    void write_sg_desc(uint64_t desc_addr, uint64_t host_addr, uint32_t vram_addr, uint32_t len_bytes) {
        uint64_t lo = host_addr & 0x0000FFFFFFFFFFFFULL;
        uint64_t hi = uint64_t(vram_addr) | (uint64_t(len_bytes & 0xFFFFFFu) << 32);
        write_u64(desc_addr, lo);
        write_u64(desc_addr + 8, hi);
    }

    struct Snap {
        bool ar_hs, r_hs, aw_hs, w_hs, b_hs;
        uint64_t ar_addr, aw_addr;
        uint8_t ar_id, ar_len, ar_size, ar_qos;
        uint8_t aw_id, aw_len, aw_size;
        uint32_t w_data[4];
        uint16_t w_strb;
        bool w_last;
    } snap{};

    void drive_pre(Vnicodc_standalone_tb_wrap *dut) {
        dut->m_pcie_mst_arready = (r_q.size() < 256) ? 1 : 0;
        dut->m_pcie_mst_awready = (aw_q.size() < 32) ? 1 : 0;
        dut->m_pcie_mst_wready  = !aw_q.empty() ? 1 : 0;

        if (!r_q.empty() && cyc >= r_q.front().ready_cyc) {
            dut->m_pcie_mst_rvalid = 1;
            dut->m_pcie_mst_rid    = r_q.front().id;
            for (int w = 0; w < 4; ++w) dut->m_pcie_mst_rdata[w] = r_q.front().d[w];
            dut->m_pcie_mst_rresp  = 0;
            dut->m_pcie_mst_rlast  = r_q.front().last ? 1 : 0;
        } else {
            dut->m_pcie_mst_rvalid = 0;
            dut->m_pcie_mst_rid    = 0;
            for (int w = 0; w < 4; ++w) dut->m_pcie_mst_rdata[w] = 0;
            dut->m_pcie_mst_rresp  = 0;
            dut->m_pcie_mst_rlast  = 0;
        }

        if (!b_q.empty() && cyc >= b_q.front().ready_cyc) {
            dut->m_pcie_mst_bvalid = 1;
            dut->m_pcie_mst_bid    = b_q.front().id;
            dut->m_pcie_mst_bresp  = 0;
        } else {
            dut->m_pcie_mst_bvalid = 0;
            dut->m_pcie_mst_bid    = 0;
            dut->m_pcie_mst_bresp  = 0;
        }
    }

    void sample_pre(const Vnicodc_standalone_tb_wrap *dut) {
        snap.ar_hs   = dut->m_pcie_mst_arvalid && dut->m_pcie_mst_arready;
        snap.ar_addr = dut->m_pcie_mst_araddr;
        snap.ar_id   = dut->m_pcie_mst_arid;
        snap.ar_len  = dut->m_pcie_mst_arlen;
        snap.ar_size = dut->m_pcie_mst_arsize;
        snap.ar_qos  = dut->m_pcie_mst_arqos;
        snap.r_hs    = dut->m_pcie_mst_rvalid && dut->m_pcie_mst_rready;
        snap.aw_hs   = dut->m_pcie_mst_awvalid && dut->m_pcie_mst_awready;
        snap.aw_addr = dut->m_pcie_mst_awaddr;
        snap.aw_id   = dut->m_pcie_mst_awid;
        snap.aw_len  = dut->m_pcie_mst_awlen;
        snap.aw_size = dut->m_pcie_mst_awsize;
        snap.w_hs    = dut->m_pcie_mst_wvalid && dut->m_pcie_mst_wready;
        for (int w = 0; w < 4; ++w) snap.w_data[w] = dut->m_pcie_mst_wdata[w];
        snap.w_strb  = dut->m_pcie_mst_wstrb;
        snap.w_last  = dut->m_pcie_mst_wlast != 0;
        snap.b_hs    = dut->m_pcie_mst_bvalid && dut->m_pcie_mst_bready;
    }

    void post_edge() {
        if (snap.ar_hs) {
            ar_cnt++;
            if (snap.ar_qos == 0xF) urgent_ar_cnt++;
            uint32_t beats = uint32_t(snap.ar_len) + 1u;
            uint32_t bpb   = 1u << snap.ar_size;
            uint64_t lat   = (snap.ar_id & 0x8u) ? 8 : 6;
            for (uint32_t b = 0; b < beats; ++b) {
                uint64_t ba   = snap.ar_addr + uint64_t(b) * bpb;
                uint64_t line = ba & ~0xFULL;
                RdBeat rb{};
                rb.id        = snap.ar_id;
                rb.last      = (b == beats - 1);
                rb.ready_cyc = cyc + lat;
                for (int w = 0; w < 4; ++w) {
                    uint32_t word = 0;
                    for (int k = 0; k < 4; ++k)
                        word |= uint32_t(read_u8(line + w * 4 + k)) << (k * 8);
                    rb.d[w] = word;
                }
                r_q.push_back(rb);
            }
        }
        if (snap.r_hs && !r_q.empty()) r_q.pop_front();

        if (snap.aw_hs) {
            aw_cnt++;
            aw_q.push_back(WrCmd{snap.aw_id, snap.aw_addr, snap.aw_size, uint8_t(snap.aw_len + 1)});
        }
        if (snap.w_hs && !aw_q.empty()) {
            WrCmd &wc = aw_q.front();
            uint64_t line = wc.cur_addr & ~0xFULL;
            for (int bi = 0; bi < 16; ++bi) {
                if ((snap.w_strb >> bi) & 1u) {
                    uint8_t val = static_cast<uint8_t>((snap.w_data[bi / 4] >> ((bi % 4) * 8)) & 0xFFu);
                    mem[line + bi] = val;
                }
            }
            wc.cur_addr += (1ULL << wc.size);
            wc.rem--;
            if (snap.w_last) {
                b_q.push_back(BResp{wc.id, cyc + 3});
                aw_q.pop_front();
            }
        }
        if (snap.b_hs && !b_q.empty()) b_q.pop_front();
        cyc++;
    }
};

// =============================================================================
// 2. External HDMI TX Bridge DPI Receiver (clk_pix_o domain)
// =============================================================================
struct DpiRx {
    bool prev_vs = false;
    std::vector<uint32_t> cur;
    std::deque<std::vector<uint32_t>> frames;

    void clear() { prev_vs = false; cur.clear(); frames.clear(); }

    void on_pix_posedge(const Vnicodc_standalone_tb_wrap *dut) {
        if (dut->dpi_de) cur.push_back(dut->dpi_data_hi);
        if (!prev_vs && dut->dpi_vsync && !cur.empty()) {
            frames.push_back(std::move(cur));
            cur.clear();
        }
        prev_vs = (dut->dpi_vsync != 0);
    }
};

// =============================================================================
// 3. Standalone Chip Multi-Clock Harness
//    sim_pix_vco_clk  : period 4 ns  (250 MHz VCO -> /4 default POST_DIV = 62.5 MHz pix_clk)
//    sim_core_vco_clk : period 6 ns  (166.7 MHz core_clk)
//    ext_pixclk       : period 20 ns (50 MHz escape)
//    refclk           : period 36 ns (~27.8 MHz crystal)
// =============================================================================
struct StandaloneHarness {
    Vnicodc_standalone_tb_wrap *dut;
    HostSysMem host_mem;
    DpiRx      dpi_rx;

    uint64_t sim_tick     = 0;
    uint8_t  prev_core    = 0;
    uint8_t  prev_pix     = 0;
    uint64_t core_rises   = 0;
    uint64_t pix_rises    = 0;

    explicit StandaloneHarness(Vnicodc_standalone_tb_wrap *d) : dut(d) {
        dut->refclk              = 0;
        dut->ext_pixclk          = 0;
        dut->sim_core_vco_clk    = 0;
        dut->sim_pix_vco_clk     = 0;
        dut->por_n               = 0;
        dut->ext_rst_n           = 0;
        dut->ext_clk_bypass_i    = 0;
        dut->strap_pins_i        = 0; // LOCAL_VRAM, PLL enabled, RGB24_SDR
        dut->dft_scan_mode_i     = 0;
        dut->dft_scan_en_i       = 0;
        dut->dft_mbist_start_i   = 0;
        dut->dft_ema_cfg_i       = 0;
        dut->jtag_tck            = 0;
        dut->jtag_trst_n         = 0;
        dut->jtag_tms            = 1;
        dut->jtag_tdi            = 0;
        dut->s_pcie_bar2_awvalid = 0;
        dut->s_pcie_bar2_awid    = 0;
        dut->s_pcie_bar2_awaddr  = 0;
        dut->s_pcie_bar2_awlen   = 0;
        dut->s_pcie_bar2_awsize  = 2;
        dut->s_pcie_bar2_awburst = 1;
        dut->s_pcie_bar2_wvalid  = 0;
        dut->s_pcie_bar2_wdata   = 0;
        dut->s_pcie_bar2_wstrb   = 0;
        dut->s_pcie_bar2_wlast   = 0;
        dut->s_pcie_bar2_bready  = 1;
        dut->s_pcie_bar2_arvalid = 0;
        dut->s_pcie_bar2_arid    = 0;
        dut->s_pcie_bar2_araddr  = 0;
        dut->s_pcie_bar2_arlen   = 0;
        dut->s_pcie_bar2_arsize  = 2;
        dut->s_pcie_bar2_arburst = 1;
        dut->s_pcie_bar2_rready  = 1;
        dut->eval();
        prev_core = dut->clk_core_o;
        prev_pix  = dut->clk_pix_o;
    }

    void step_tick() {
        // Drive Host SysMem outputs before clock edge
        host_mem.drive_pre(dut);
        dut->eval();
        host_mem.sample_pre(dut);

        sim_tick++;
        dut->sim_pix_vco_clk  = ((sim_tick / 2)  & 1) ? 1 : 0;
        dut->sim_core_vco_clk = ((sim_tick / 3)  & 1) ? 1 : 0;
        dut->ext_pixclk       = ((sim_tick / 10) & 1) ? 1 : 0;
        dut->refclk           = ((sim_tick / 18) & 1) ? 1 : 0;
        dut->eval();

        uint8_t c_now = dut->clk_core_o;
        uint8_t p_now = dut->clk_pix_o;
        if (!prev_core && c_now) {
            host_mem.post_edge();
            core_rises++;
        }
        if (!prev_pix && p_now) {
            pix_rises++;
            dpi_rx.on_pix_posedge(dut);
        }
        prev_core = c_now;
        prev_pix  = p_now;
    }

    void advance_ticks(uint64_t n) {
        for (uint64_t i = 0; i < n; ++i) step_tick();
    }

    void wait_core_cycles(uint64_t n) {
        uint64_t tgt = core_rises + n;
        uint64_t guard = 0;
        while (core_rises < tgt) {
            step_tick();
            if (++guard > n * 100 + 200000) {
                fprintf(stderr, "FATAL: timeout waiting for %llu core cycles\n", (unsigned long long)n);
                std::exit(1);
            }
        }
    }

    // PCIe BAR2 32-bit CSR write (aligned to clk_core_o)
    void reg_wr(uint32_t addr, uint32_t data) {
        wait_core_cycles(1);
        bool hi_lane = (addr & 4u) != 0;
        dut->s_pcie_bar2_awvalid = 1;
        dut->s_pcie_bar2_awid    = 1;
        dut->s_pcie_bar2_awaddr  = addr & 0xFFFFu;
        dut->s_pcie_bar2_awlen   = 0;
        dut->s_pcie_bar2_awsize  = 2;
        dut->s_pcie_bar2_awburst = 1;
        dut->s_pcie_bar2_wvalid  = 1;
        dut->s_pcie_bar2_wdata   = hi_lane ? (uint64_t(data) << 32) : uint64_t(data);
        dut->s_pcie_bar2_wstrb   = hi_lane ? 0xF0u : 0x0Fu;
        dut->s_pcie_bar2_wlast   = 1;
        dut->s_pcie_bar2_bready  = 1;
        dut->eval();

        bool aw_done = false, w_done = false, b_done = false;
        for (int t = 0; t < 400 && !b_done; ++t) {
            uint8_t pre_awr = 0, pre_wr = 0, pre_bv = 0;
            uint64_t c0 = core_rises;
            while (core_rises == c0) {
                pre_awr = dut->s_pcie_bar2_awready;
                pre_wr  = dut->s_pcie_bar2_wready;
                pre_bv  = dut->s_pcie_bar2_bvalid;
                step_tick();
            }
            if (!aw_done && pre_awr) { aw_done = true; dut->s_pcie_bar2_awvalid = 0; }
            if (!w_done  && pre_wr)  { w_done  = true; dut->s_pcie_bar2_wvalid  = 0; dut->s_pcie_bar2_wlast = 0; }
            if (pre_bv) b_done = true;
            dut->eval();
        }
        dut->s_pcie_bar2_awvalid = 0;
        dut->s_pcie_bar2_wvalid  = 0;
        dut->s_pcie_bar2_wlast   = 0;
        dut->eval();
        if (!b_done) {
            fprintf(stderr, "FATAL: BAR2 write timeout at 0x%04x\n", addr);
            std::exit(1);
        }
    }

    // PCIe BAR2 32-bit CSR read
    uint32_t reg_rd(uint32_t addr) {
        wait_core_cycles(1);
        dut->s_pcie_bar2_arvalid = 1;
        dut->s_pcie_bar2_arid    = 2;
        dut->s_pcie_bar2_araddr  = addr & 0xFFFFu;
        dut->s_pcie_bar2_arlen   = 0;
        dut->s_pcie_bar2_arsize  = 2;
        dut->s_pcie_bar2_arburst = 1;
        dut->s_pcie_bar2_rready  = 1;
        dut->eval();

        bool ar_done = false, r_done = false;
        uint32_t val = 0;
        for (int t = 0; t < 400 && !r_done; ++t) {
            uint8_t pre_arr = 0, pre_rv = 0;
            uint64_t pre_rd = 0;
            uint64_t c0 = core_rises;
            while (core_rises == c0) {
                pre_arr = dut->s_pcie_bar2_arready;
                pre_rv  = dut->s_pcie_bar2_rvalid;
                pre_rd  = dut->s_pcie_bar2_rdata;
                step_tick();
            }
            if (!ar_done && pre_arr) { ar_done = true; dut->s_pcie_bar2_arvalid = 0; }
            if (pre_rv) { val = uint32_t(pre_rd & 0xFFFFFFFFu); r_done = true; }
            dut->eval();
        }
        dut->s_pcie_bar2_arvalid = 0;
        dut->eval();
        if (!r_done) {
            fprintf(stderr, "FATAL: BAR2 read timeout at 0x%04x\n", addr);
            std::exit(1);
        }
        return val;
    }

    // IEEE 1149.1 JTAG Bit-Bang Driver (async TCK period 27 ns)
    uint8_t jtag_clock_bit(uint8_t tms_v, uint8_t tdi_v) {
        dut->jtag_tck = 0;
        dut->jtag_tms = tms_v & 1;
        dut->jtag_tdi = tdi_v & 1;
        dut->eval();
        advance_ticks(13);
        uint8_t tdo_s = dut->jtag_tdo & 1;
        dut->jtag_tck = 1;
        dut->eval();
        advance_ticks(14);
        dut->jtag_tck = 0;
        dut->eval();
        return tdo_s;
    }

    void jtag_reset_to_rti() {
        dut->jtag_trst_n = 0;
        dut->jtag_tck    = 0;
        dut->jtag_tms    = 1;
        advance_ticks(30);
        dut->jtag_trst_n = 1;
        advance_ticks(20);
        for (int i = 0; i < 5; ++i) jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0);
    }

    void jtag_scan_ir(uint8_t ir) {
        jtag_clock_bit(1, 0); jtag_clock_bit(1, 0);
        jtag_clock_bit(0, 0); jtag_clock_bit(0, 0);
        for (int b = 0; b < 5; ++b)
            jtag_clock_bit((b == 4) ? 1 : 0, (ir >> b) & 1);
        jtag_clock_bit(1, 0); jtag_clock_bit(0, 0);
    }

    uint32_t jtag_scan_dr(uint32_t wv, int nbits = 32) {
        jtag_clock_bit(1, 0); jtag_clock_bit(0, 0); jtag_clock_bit(0, 0);
        uint32_t rv = 0;
        for (int b = 0; b < nbits; ++b) {
            uint8_t bit = jtag_clock_bit((b == nbits - 1) ? 1 : 0, (wv >> b) & 1u);
            rv |= (uint32_t(bit) << b);
        }
        jtag_clock_bit(1, 0); jtag_clock_bit(0, 0);
        return rv;
    }

    uint32_t jtag_csr_read(uint16_t addr) {
        jtag_scan_ir(IR_DEBUG_ADDR);
        jtag_scan_dr(addr, 32);
        jtag_scan_ir(IR_DEBUG_CTRL);
        jtag_scan_dr(0x1u, 32);
        for (int t = 0; t < 40; ++t) {
            jtag_clock_bit(0, 0);
            uint32_t st = jtag_scan_dr(0, 32);
            if (((st & 1u) == 0) && ((st & 2u) != 0)) {
                jtag_scan_ir(IR_DEBUG_DATA);
                return jtag_scan_dr(0, 32);
            }
        }
        fprintf(stderr, "FATAL: JTAG CSR read timeout at 0x%04x\n", addr);
        std::exit(1);
    }

    void jtag_csr_write(uint16_t addr, uint32_t data) {
        jtag_scan_ir(IR_DEBUG_ADDR);
        jtag_scan_dr(addr, 32);
        jtag_scan_ir(IR_DEBUG_DATA);
        jtag_scan_dr(data, 32);
        jtag_scan_ir(IR_DEBUG_CTRL);
        jtag_scan_dr(0x3u | (0xFu << 2), 32);
        for (int t = 0; t < 40; ++t) {
            jtag_clock_bit(0, 0);
            uint32_t st = jtag_scan_dr(0, 32);
            if (((st & 1u) == 0) && ((st & 2u) != 0)) return;
        }
        fprintf(stderr, "FATAL: JTAG CSR write timeout at 0x%04x\n", addr);
        std::exit(1);
    }

    void program_plane(uint32_t pid, const nicodc::PlaneConfig &p, uint64_t fb0_addr) {
        uint32_t base = NICODC_PLANE_BASE(pid);
        reg_wr(base + NICODC_PLANE_OFF_CTRL, p.enabled ? 1u : 0u);
        reg_wr(base + NICODC_PLANE_OFF_FORMAT, static_cast<uint32_t>(p.format));
        reg_wr(base + NICODC_PLANE_OFF_MODIFIER, static_cast<uint32_t>(p.modifier));
        reg_wr(base + NICODC_PLANE_OFF_SRC_SIZE, (p.src_h << 16) | (p.src_w & 0xFFFFu));
        reg_wr(base + NICODC_PLANE_OFF_DST_POS,
               ((uint32_t(int16_t(p.dst_y)) & 0xFFFFu) << 16) | (uint32_t(int16_t(p.dst_x)) & 0xFFFFu));
        reg_wr(base + NICODC_PLANE_OFF_DST_SIZE, (p.dst_h << 16) | (p.dst_w & 0xFFFFu));
        reg_wr(base + NICODC_PLANE_OFF_ZPOS, p.zpos);
        reg_wr(base + NICODC_PLANE_OFF_ALPHA, p.plane_alpha);
        reg_wr(base + NICODC_PLANE_OFF_BLEND_MODE, static_cast<uint32_t>(p.blend_mode));
        reg_wr(base + NICODC_PLANE_OFF_FB_ADDR0_LO, uint32_t(fb0_addr & 0xFFFFFFFFULL));
        reg_wr(base + NICODC_PLANE_OFF_FB_ADDR0_HI, uint32_t((fb0_addr >> 32) & 0xFFFFULL));
        reg_wr(base + NICODC_PLANE_OFF_FB_PITCH0, p.fb0_pitch);
    }

    bool wait_vblank_irq(int max_core_cycles = 250000) {
        for (int c = 0; c < max_core_cycles; c += 16) {
            wait_core_cycles(16);
            uint32_t ist = reg_rd(NICODC_GLOBAL_IRQ_STATUS);
            if (ist & NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK) {
                reg_wr(NICODC_GLOBAL_IRQ_STATUS, NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK);
                return true;
            }
        }
        return false;
    }
};

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vnicodc_standalone_tb_wrap;
    StandaloneHarness h(dut);

    // =========================================================================
    // PHASE 1: Cold POR -> SPI NOR Boot -> CRU Core & Pixel ECOS PLL Lock
    // =========================================================================
    printf("[PHASE 1] Cold POR -> SPI Flash Boot -> CRU Core & Pixel ECOS PLL Lock...\n");
    h.advance_ticks(200);
    dut->por_n     = 1;
    dut->ext_rst_n = 1;

    bool booted = false;
    for (int i = 0; i < 60000; ++i) {
        h.step_tick();
        if (dut->core_pll_locked_o && dut->pix_pll_locked_o && dut->boot_done_o &&
            dut->rst_sys_n_o && dut->rst_core_n_o && dut->rst_disp_n_o) {
            booted = true;
            break;
        }
    }
    if (!booted) {
        fprintf(stderr, "FAIL [P1]: Boot/PLL lock timeout (core_lock=%u pix_lock=%u boot=%u rst=%u%u%u)\n",
                dut->core_pll_locked_o, dut->pix_pll_locked_o, dut->boot_done_o,
                dut->rst_sys_n_o, dut->rst_core_n_o, dut->rst_disp_n_o);
        return 1;
    }
    h.wait_core_cycles(30);

    uint32_t pll_st  = h.reg_rd(NICODC_CRU_PLL_STATUS);
    uint32_t boot_st = h.reg_rd(NICODC_CHIP_SYS_BOOT_STATUS);
    uint32_t chip_id = h.reg_rd(NICODC_CHIP_SYS_CHIP_ID);
    uint32_t dma_id  = h.reg_rd(NICODC_SG_DMA_DMA_ID);
    uint32_t core_id = h.reg_rd(NICODC_GLOBAL_ID);
    if (pll_st != 0x33u || !(boot_st & 0x3u) || chip_id != 0x4E493535u ||
        dma_id != 0x4E444D41u || core_id != 0x4E444330u) {
        fprintf(stderr, "FAIL [P1]: Post-boot CSR mismatch pll=0x%x boot=0x%x chip=0x%x dma=0x%x core=0x%x\n",
                pll_st, boot_st, chip_id, dma_id, core_id);
        return 1;
    }
    printf("  PASS [P1]: SPI Boot OK (BOOT_STATUS=0x%x), CRU PLLs Locked (PLL_STATUS=0x%x), IDs=\"NI55\"/\"NDMA\"/\"NDC0\"!\n",
           boot_st, pll_st);

    // =========================================================================
    // PHASE 2: IEEE 1149.1 JTAG TAP IDCODE + Async JTAG-to-AXI4-Lite CSR Access
    // =========================================================================
    printf("[PHASE 2] IEEE 1149.1 JTAG TAP IDCODE & Async JTAG-to-AXI4-Lite CSR R/W...\n");
    h.jtag_reset_to_rti();
    h.jtag_scan_ir(IR_IDCODE);
    uint32_t idcode = h.jtag_scan_dr(0, 32);
    if (idcode != 0x0550DC01u) {
        fprintf(stderr, "FAIL [P2]: JTAG IDCODE got=0x%08x exp=0x0550DC01\n", idcode);
        return 1;
    }
    uint32_t j_chip = h.jtag_csr_read(NICODC_CHIP_SYS_CHIP_ID);
    uint32_t j_core = h.jtag_csr_read(NICODC_GLOBAL_ID);
    uint32_t j_dma  = h.jtag_csr_read(NICODC_SG_DMA_DMA_ID);
    if (j_chip != 0x4E493535u || j_core != 0x4E444330u || j_dma != 0x4E444D41u) {
        fprintf(stderr, "FAIL [P2]: JTAG CSR reads mismatch: chip=0x%08x core=0x%08x dma=0x%08x\n",
                j_chip, j_core, j_dma);
        return 1;
    }
    h.jtag_csr_write(NICODC_CRTC0_BG_COLOR, 0x12345678u & 0x3FFFFFFFu);
    uint32_t bg_rb = h.reg_rd(NICODC_CRTC0_BG_COLOR);
    if (bg_rb != (0x12345678u & 0x3FFFFFFFu)) {
        fprintf(stderr, "FAIL [P2]: JTAG write -> Host BAR2 readback mismatch (0x%08x)\n", bg_rb);
        return 1;
    }
    h.jtag_csr_write(NICODC_CRTC0_BG_COLOR, 0u);
    printf("  PASS [P2]: JTAG IDCODE=0x%08x, JTAG-to-AXIL CSR R/W verified across CHIP_SYS/CORE/SG_DMA!\n", idcode);

    // =========================================================================
    // PHASE 3: LOCAL_VRAM Mode (SG DMA Pull -> External 16b ADMUX VRAM -> DPI Scanout)
    // =========================================================================
    printf("[PHASE 3] LOCAL_VRAM Mode: SG DMA Pull (Host->ExtVRAM) -> 2-Plane Scanout -> Bit-Exact DPI...\n");
    std::mt19937 rng(0x5A1D5501u);
    const uint32_t W = 32, H = 16;
    {
        std::vector<uint8_t> fb_p0(W * 4 * H), fb_cur(12 * 4 * 12);
        for (auto &b : fb_p0)  b = uint8_t(rng());
        for (auto &b : fb_cur) b = uint8_t(rng());

        const uint64_t h_p0   = 0x0000000080010000ULL;
        const uint64_t h_cur  = 0x0000000080020000ULL;
        const uint64_t h_desc = 0x0000000080001000ULL;
        const uint32_t v_p0   = 0x00004000u;
        const uint32_t v_cur  = 0x00008000u;

        h.host_mem.write_bytes(h_p0,  fb_p0.data(),  fb_p0.size());
        h.host_mem.write_bytes(h_cur, fb_cur.data(), fb_cur.size());
        h.host_mem.write_sg_desc(h_desc +  0, h_p0,  v_p0,  uint32_t(fb_p0.size()));
        h.host_mem.write_sg_desc(h_desc + 16, h_cur, v_cur, uint32_t(fb_cur.size()));

        // Verify LOCAL_VRAM route (MEM_ROUTE_CFG == 0)
        h.reg_wr(NICODC_SG_DMA_MEM_ROUTE_CFG, 0u);
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE,
                 NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK | NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK);

        // Kick SG DMA Pull (Host -> Local VRAM)
        h.reg_wr(NICODC_SG_DMA_DESC_ADDR_LO, uint32_t(h_desc & 0xFFFFFFFFULL));
        h.reg_wr(NICODC_SG_DMA_DESC_ADDR_HI, uint32_t((h_desc >> 32) & 0xFFFFULL));
        h.reg_wr(NICODC_SG_DMA_DESC_COUNT,   2u);
        h.reg_wr(NICODC_SG_DMA_DMA_CTRL,     3u); // START | IRQ_EN (DIR_PUSH=0 -> Pull)

        bool dma_done = false;
        for (int g = 0; g < 80000; g += 16) {
            h.wait_core_cycles(16);
            uint32_t dst = h.reg_rd(NICODC_SG_DMA_DMA_STATUS);
            if (!(dst & 1u) && (dst & 2u)) { dma_done = true; break; }
        }
        uint32_t dma_bytes = h.reg_rd(NICODC_SG_DMA_BYTES_DONE);
        uint32_t ist_dma   = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
        if (!dma_done || dma_bytes != uint32_t(fb_p0.size() + fb_cur.size()) ||
            !(ist_dma & NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK)) {
            fprintf(stderr, "FAIL [P3]: SG DMA pull failed (done=%d bytes=%u exp=%zu ist=0x%x)\n",
                    int(dma_done), dma_bytes, fb_p0.size() + fb_cur.size(), ist_dma);
            return 1;
        }
        h.reg_wr(NICODC_SG_DMA_DMA_CTRL, 4u); // IRQ_CLR
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK);

        // Program custom timing & RGB24_SDR DPI with CRTC disabled
        h.reg_wr(NICODC_CRTC0_H_ACTIVE, W);
        h.reg_wr(NICODC_CRTC0_H_FP,     12);
        h.reg_wr(NICODC_CRTC0_H_SYNC,   8);
        h.reg_wr(NICODC_CRTC0_H_BP,     12);
        h.reg_wr(NICODC_CRTC0_V_ACTIVE, H);
        h.reg_wr(NICODC_CRTC0_V_FP,     4);
        h.reg_wr(NICODC_CRTC0_V_SYNC,   2);
        h.reg_wr(NICODC_CRTC0_V_BP,     6);
        h.reg_wr(NICODC_CRTC0_POLARITY, 7u);
        h.reg_wr(NICODC_QSFP_HDMI_PHY_DPI_CTRL, 1u); // DPI_EN=1, RGB24_SDR
        h.reg_wr(NICODC_CRTC0_CTRL, 0u);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        h.wait_core_cycles(40);

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::ARGB8888;
        p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H;
        p0.zpos = 0; p0.plane_alpha = 255; p0.blend_mode = nicodc::BlendMode::None;
        p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size(); p0.fb0_pitch = W * 4;

        nicodc::PlaneConfig p3{};
        p3.enabled = true; p3.id = 3; p3.format = nicodc::PixelFormat::ARGB8888;
        p3.src_w = 12; p3.src_h = 12; p3.dst_x = 10; p3.dst_y = 2; p3.dst_w = 12; p3.dst_h = 12;
        p3.zpos = 3; p3.plane_alpha = 200; p3.blend_mode = nicodc::BlendMode::Coverage;
        p3.fb0 = fb_cur.data(); p3.fb0_size = fb_cur.size(); p3.fb0_pitch = 12 * 4;

        h.program_plane(0, p0, v_p0);
        h.program_plane(3, p3, v_cur);
        h.reg_wr(NICODC_CRTC0_CRC_CTRL, 1u);
        h.reg_wr(NICODC_CRTC0_COMMIT_SEQ, 100);
        h.reg_wr(NICODC_CRTC0_CTRL, 1u); // CRTC enable

        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        if (!h.wait_vblank_irq()) { fprintf(stderr, "FAIL [P3]: Pre-enable VBLANK timeout\n"); return 1; }
        h.dpi_rx.clear();
        uint64_t ar_before = h.host_mem.ar_cnt;
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);

        if (!h.wait_vblank_irq()) { fprintf(stderr, "FAIL [P3]: Frame VBLANK timeout\n"); return 1; }
        uint32_t crc_r = h.reg_rd(NICODC_CRTC0_CRC_R);
        uint32_t crc_g = h.reg_rd(NICODC_CRTC0_CRC_G);
        uint32_t crc_b = h.reg_rd(NICODC_CRTC0_CRC_B);
        uint32_t uf    = h.reg_rd(NICODC_CRTC0_UNDERFLOW_CNT);
        for (int g = 0; g < 10000 && h.dpi_rx.frames.empty(); ++g) h.wait_core_cycles(4);

        if (h.host_mem.ar_cnt != ar_before) {
            fprintf(stderr, "FAIL [P3]: LOCAL_VRAM scanout unexpectedly accessed Host SysMem!\n");
            return 1;
        }
        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::XRGB8888;
        nicodc::FrameOutput gold = nicodc::render_frame(crtc, {p0, p3});

        if (uf != 0 || crc_r != gold.crc.r || crc_g != gold.crc.g || crc_b != gold.crc.b ||
            h.dpi_rx.frames.empty() || h.dpi_rx.frames.front().size() != size_t(W * H)) {
            fprintf(stderr, "FAIL [P3]: LOCAL_VRAM mismatch UF=%u CRC=%08x/%08x/%08x(exp %08x/%08x/%08x) frames=%zu\n",
                    uf, crc_r, crc_g, crc_b, gold.crc.r, gold.crc.g, gold.crc.b, h.dpi_rx.frames.size());
            return 1;
        }
        for (size_t i = 0; i < size_t(W * H); ++i) {
            uint32_t exp = gold.writeback_pixels[i] & 0x00FFFFFFu;
            uint32_t got = h.dpi_rx.frames.front()[i];
            if (got != exp) {
                fprintf(stderr, "FAIL [P3]: LOCAL_VRAM DPI pixel %zu got=0x%06x exp=0x%06x\n", i, got, exp);
                return 1;
            }
        }
        printf("  PASS [P3]: SG DMA Pull (%u B) -> Ext 16b VRAM -> DPI 32x16 100%% bit-exact! (UF=0, HostARs=0, CRC=%08x/%08x/%08x)\n",
               dma_bytes, crc_r, crc_g, crc_b);
    }

    // =========================================================================
    // PHASE 4: SYS_DIRECT Mode (48-bit Direct Host SysMem Scanout + Writeback -> DPI)
    // =========================================================================
    printf("[PHASE 4] SYS_DIRECT Mode: Runtime Route Switch -> 48-bit Host SysMem Scanout + WB -> Bit-Exact DPI...\n");
    {
        // Turn off CRTC briefly to cleanly reconfigure route to SYS_DIRECT
        h.reg_wr(NICODC_CRTC0_CTRL, 0u);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        h.wait_core_cycles(40);

        // Runtime switch to SYS_DIRECT: DC_RD_ROUTE=1 [0], DC_WB_ROUTE=1 [1], URGENT_BOOST=1 [4]
        h.reg_wr(NICODC_SG_DMA_MEM_ROUTE_CFG, 0x13u);

        std::vector<uint8_t> fb_p0(W * 4 * H), fb_p1(16 * 4 * 10);
        for (auto &b : fb_p0) b = uint8_t(rng());
        for (auto &b : fb_p1) b = uint8_t(rng());

        // Use >32-bit 48-bit Host System Memory addresses to prove full 48-bit SYS_DIRECT routing!
        const uint64_t h_p0 = 0x0000000100020000ULL;
        const uint64_t h_p1 = 0x0000000100040000ULL;
        const uint64_t h_wb = 0x0000000100080000ULL;
        h.host_mem.write_bytes(h_p0, fb_p0.data(), fb_p0.size());
        h.host_mem.write_bytes(h_p1, fb_p1.data(), fb_p1.size());

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::XRGB8888;
        p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H;
        p0.zpos = 0; p0.plane_alpha = 255; p0.blend_mode = nicodc::BlendMode::None;
        p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size(); p0.fb0_pitch = W * 4;

        nicodc::PlaneConfig p1{};
        p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::ABGR8888;
        p1.src_w = 16; p1.src_h = 10; p1.dst_x = 8; p1.dst_y = 3; p1.dst_w = 16; p1.dst_h = 10;
        p1.zpos = 1; p1.plane_alpha = 190; p1.blend_mode = nicodc::BlendMode::Premultiplied;
        p1.fb0 = fb_p1.data(); p1.fb0_size = fb_p1.size(); p1.fb0_pitch = 16 * 4;

        nicodc::PlaneConfig p3_off{};
        p3_off.enabled = false;
        h.program_plane(0, p0, h_p0);
        h.program_plane(1, p1, h_p1);
        h.program_plane(3, p3_off, 0);

        // Configure Writeback directly to 48-bit Host SysMem!
        h.reg_wr(NICODC_WRITEBACK_WB_CTRL,    3u); // ENABLE | ONESHOT
        h.reg_wr(NICODC_WRITEBACK_WB_FORMAT,  0u); // XRGB8888
        h.reg_wr(NICODC_WRITEBACK_WB_ADDR_LO, uint32_t(h_wb & 0xFFFFFFFFULL));
        h.reg_wr(NICODC_WRITEBACK_WB_ADDR_HI, uint32_t((h_wb >> 32) & 0xFFFFULL));
        h.reg_wr(NICODC_WRITEBACK_WB_PITCH,   W * 4);
        h.reg_wr(NICODC_WRITEBACK_WB_STATUS,  0x6u);
        h.reg_wr(NICODC_CRTC0_COMMIT_SEQ,     200);
        h.reg_wr(NICODC_CRTC0_CTRL,           1u | (1u << 8)); // ENABLE | WRITEBACK_EN

        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        if (!h.wait_vblank_irq()) { fprintf(stderr, "FAIL [P4]: Pre-enable VBLANK timeout\n"); return 1; }
        h.dpi_rx.clear();
        uint64_t ar_before = h.host_mem.ar_cnt;
        uint64_t aw_before = h.host_mem.aw_cnt;
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);

        if (!h.wait_vblank_irq()) { fprintf(stderr, "FAIL [P4]: Frame VBLANK timeout\n"); return 1; }
        uint32_t crc_r = h.reg_rd(NICODC_CRTC0_CRC_R);
        uint32_t crc_g = h.reg_rd(NICODC_CRTC0_CRC_G);
        uint32_t crc_b = h.reg_rd(NICODC_CRTC0_CRC_B);
        uint32_t uf    = h.reg_rd(NICODC_CRTC0_UNDERFLOW_CNT);
        uint32_t wbst  = h.reg_rd(NICODC_WRITEBACK_WB_STATUS);
        for (int g = 0; g < 10000 && h.dpi_rx.frames.empty(); ++g) h.wait_core_cycles(4);

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::XRGB8888;
        nicodc::FrameOutput gold = nicodc::render_frame(crtc, {p0, p1});

        uint64_t sys_ars = h.host_mem.ar_cnt - ar_before;
        uint64_t sys_aws = h.host_mem.aw_cnt - aw_before;
        if (sys_ars == 0 || sys_aws == 0 || uf != 0 || !(wbst & 2u) ||
            crc_r != gold.crc.r || crc_g != gold.crc.g || crc_b != gold.crc.b ||
            h.dpi_rx.frames.empty() || h.dpi_rx.frames.front().size() != size_t(W * H)) {
            fprintf(stderr, "FAIL [P4]: SYS_DIRECT mismatch ARs=%llu AWs=%llu UF=%u WB=0x%x CRC=%08x/%08x/%08x(exp %08x/%08x/%08x)\n",
                    (unsigned long long)sys_ars, (unsigned long long)sys_aws, uf, wbst,
                    crc_r, crc_g, crc_b, gold.crc.r, gold.crc.g, gold.crc.b);
            return 1;
        }
        for (size_t i = 0; i < size_t(W * H); ++i) {
            uint32_t exp_rgb = gold.writeback_pixels[i] & 0x00FFFFFFu;
            uint32_t got_dpi = h.dpi_rx.frames.front()[i];
            uint32_t got_wb  = h.host_mem.read_u32(h_wb + i * 4u);
            if (got_dpi != exp_rgb || got_wb != gold.writeback_pixels[i]) {
                fprintf(stderr, "FAIL [P4]: SYS_DIRECT mismatch px=%zu dpi=0x%06x(exp 0x%06x) wb=0x%08x(exp 0x%08x)\n",
                        i, got_dpi, exp_rgb, got_wb, gold.writeback_pixels[i]);
                return 1;
            }
        }
        printf("  PASS [P4]: 48-bit SYS_DIRECT Scanout + Host WB 100%% bit-exact! (HostARs=%llu, HostAWs=%llu, UrgentARs=%llu, UF=0, CRC=%08x/%08x/%08x)\n",
               (unsigned long long)sys_ars, (unsigned long long)sys_aws,
               (unsigned long long)h.host_mem.urgent_ar_cnt, crc_r, crc_g, crc_b);
    }

    delete dut;
    printf("\nALL STANDALONE ICS55 ASIC TOP END-TO-END TESTS (BOOT + CRU + JTAG + LOCAL_VRAM + SYS_DIRECT) PASSED BIT-EXACT! (core_cyc=%llu, pix_cyc=%llu)\n",
           (unsigned long long)h.core_rises, (unsigned long long)h.pix_rises);
    return 0;
}
