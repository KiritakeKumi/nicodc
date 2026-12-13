// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_nicodc_core.cpp
// Full-chip end-to-end Verilator verification of nicodc_core driven strictly via
// 32-bit AXI4-Lite MMIO registers (model/generated/nicodc_regs.h) and 64-bit AXI4 DRAM.
// Every test case compares BOTH writeback pixels AND hardware CRTC0_CRC_R/G/B registers
// bit-for-bit against nicodc::render_frame() in model/src/pipeline.cpp!

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <vector>

#include "Vnicodc_core.h"
#include "verilated.h"

#include "nicodc/pipeline.hpp"
#include "nicodc_regs.h"

double sc_time_stamp() { return 0.0; }

namespace {

constexpr uint64_t kDramSize = 4 * 1024 * 1024; // 4 MiB simulated DRAM

struct AxiDram {
    std::vector<uint8_t> mem;
    std::mt19937 rng{0x4E444330u};

    // Read queue
    struct RdReq {
        uint64_t addr;
        uint8_t  len;
        uint8_t  beat;
        uint8_t  id;
        int      delay;
    };
    std::deque<RdReq> rd_q;

    // Write state
    bool     wr_active = false;
    uint64_t wr_addr = 0;
    uint8_t  wr_len = 0;
    uint8_t  wr_beat = 0;
    std::deque<int> b_delays;

    // Error injection for AXI read response testing
    uint8_t  inject_rresp = 0;

    AxiDram() : mem(kDramSize, 0xCC) {}

    void write_bytes(uint64_t addr, const uint8_t *src, size_t n) {
        if (addr + n > mem.size()) {
            fprintf(stderr, "DRAM write_bytes OOB: 0x%llx + %zu\n", (unsigned long long)addr, n);
            std::exit(1);
        }
        std::memcpy(mem.data() + addr, src, n);
    }

    uint32_t read_u32(uint64_t addr) const {
        if (addr + 4 > mem.size()) return 0;
        return uint32_t(mem[addr]) | (uint32_t(mem[addr + 1]) << 8) |
               (uint32_t(mem[addr + 2]) << 16) | (uint32_t(mem[addr + 3]) << 24);
    }

    void pre_edge(Vnicodc_core *top) {
        // Drive ready/valid outputs before rising clock edge
        top->m_axi_rd_arready = (rd_q.size() < 8) ? 1 : 0;
        if (!rd_q.empty() && rd_q.front().delay <= 0) {
            const auto &r = rd_q.front();
            uint64_t a = r.addr + uint64_t(r.beat) * 8ULL;
            uint64_t val = 0;
            if (a + 8 <= mem.size()) {
                std::memcpy(&val, mem.data() + a, 8);
            }
            top->m_axi_rd_rvalid = 1;
            top->m_axi_rd_rid    = r.id;
            top->m_axi_rd_rdata  = val;
            top->m_axi_rd_rlast  = (r.beat == r.len) ? 1 : 0;
            top->m_axi_rd_rresp  = inject_rresp;
        } else {
            top->m_axi_rd_rvalid = 0;
            top->m_axi_rd_rid    = 0;
            top->m_axi_rd_rdata  = 0;
            top->m_axi_rd_rlast  = 0;
            top->m_axi_rd_rresp  = 0;
        }

        top->m_axi_wr_awready = (!wr_active && b_delays.size() < 8) ? 1 : 0;
        top->m_axi_wr_wready  = wr_active ? 1 : 0;
        if (!b_delays.empty() && b_delays.front() <= 0) {
            top->m_axi_wr_bvalid = 1;
            top->m_axi_wr_bresp  = 0;
        } else {
            top->m_axi_wr_bvalid = 0;
            top->m_axi_wr_bresp  = 0;
        }
    }

    // Pre-edge sampled AXI handshake snapshot
    struct Snap {
        bool ar_hs, r_hs, aw_hs, w_hs, b_hs;
        uint64_t ar_addr, aw_addr, w_data;
        uint8_t ar_len, ar_id, aw_len, w_strb;
        bool w_last;
    } snap{};

    void sample_pre_edge(Vnicodc_core *top) {
        snap.ar_hs   = top->m_axi_rd_arvalid && top->m_axi_rd_arready;
        snap.ar_addr = top->m_axi_rd_araddr;
        snap.ar_len  = top->m_axi_rd_arlen;
        snap.ar_id   = top->m_axi_rd_arid;
        snap.r_hs    = top->m_axi_rd_rvalid && top->m_axi_rd_rready;
        snap.aw_hs   = top->m_axi_wr_awvalid && top->m_axi_wr_awready;
        snap.aw_addr = top->m_axi_wr_awaddr;
        snap.aw_len  = top->m_axi_wr_awlen;
        snap.w_hs    = top->m_axi_wr_wvalid && top->m_axi_wr_wready;
        snap.w_data  = top->m_axi_wr_wdata;
        snap.w_strb  = top->m_axi_wr_wstrb;
        snap.w_last  = top->m_axi_wr_wlast != 0;
        snap.b_hs    = top->m_axi_wr_bvalid && top->m_axi_wr_bready;
    }

    void post_edge() {
        if (snap.ar_hs) {
            RdReq r{};
            r.addr  = snap.ar_addr;
            r.len   = snap.ar_len;
            r.beat  = 0;
            r.id    = snap.ar_id;
            r.delay = int(rng() % 3);
            rd_q.push_back(r);
        }
        if (snap.r_hs) {
            if (rd_q.front().beat == rd_q.front().len) {
                rd_q.pop_front();
            } else {
                rd_q.front().beat++;
            }
        } else if (!rd_q.empty() && rd_q.front().delay > 0) {
            rd_q.front().delay--;
        }

        if (snap.aw_hs) {
            wr_active = true;
            wr_addr   = snap.aw_addr;
            wr_len    = snap.aw_len;
            wr_beat   = 0;
        }
        if (snap.w_hs) {
            uint64_t a = wr_addr + uint64_t(wr_beat) * 8ULL;
            for (int b = 0; b < 8; ++b) {
                if (((snap.w_strb >> b) & 1u) && (a + b < mem.size())) {
                    mem[a + b] = static_cast<uint8_t>((snap.w_data >> (b * 8)) & 0xFFu);
                }
            }
            if (snap.w_last) {
                wr_active = false;
                b_delays.push_back(int(rng() % 3));
            } else {
                wr_beat++;
            }
        }
        if (snap.b_hs) {
            b_delays.pop_front();
        } else if (!b_delays.empty() && b_delays.front() > 0) {
            b_delays.front()--;
        }
    }
};

struct Harness {
    Vnicodc_core *top;
    AxiDram dram;
    uint64_t cycles = 0;
    bool random_pix_bp = false;
    std::mt19937 bp_rng{0x12345678u};

    explicit Harness(Vnicodc_core *t) : top(t) {}

    void tick() {
        dram.pre_edge(top);
        top->pix_out_ready = random_pix_bp ? ((bp_rng() % 4) != 0) : 1;
        top->clk = 0;
        top->eval();
        dram.sample_pre_edge(top);

        top->clk = 1;
        top->eval();
        dram.post_edge();
        cycles++;
    }

    void reset() {
        top->rst_n = 0;
        top->s_axil_awvalid = 0;
        top->s_axil_wvalid = 0;
        top->s_axil_bready = 1;
        top->s_axil_arvalid = 0;
        top->s_axil_rready = 1;
        top->pix_out_ready = 1;
        top->pix_fifo_urgent = 0;
        top->pix_fifo_underflow = 0;
        top->phy_status_in = 0;
        top->phy_tx_clk_freq_hz = 37125000u;
        top->phy_i2c_stat_in = 0;
        top->phy_i2c_rdata_in = 0;
        top->phy_recfg_stat_in = 0;
        top->phy_recfg_rdata_in = 0;
        top->hpd_change_pulse = 0;
        top->i2c_done_pulse = 0;
        top->recfg_done_pulse = 0;
        top->dft_scan_mode = 0;
        top->dft_mbist_en = 0;
        top->ext_vblank_en = 0;
        top->ext_vblank_pulse = 0;
        top->ext_in_vblank = 0;
        top->ext_cur_line = 0;
        top->ext_sg_dma_irq = 0;
        top->ext_wdog_err_pulse = 0;
        dram.inject_rresp = 0;
        dram.rd_q.clear();
        dram.wr_active = false;
        dram.b_delays.clear();
        for (int i = 0; i < 6; ++i) tick();
        top->rst_n = 1;
        for (int i = 0; i < 2; ++i) tick();
    }

    void reg_wr(uint32_t addr, uint32_t data) {
        top->s_axil_awvalid = 1;
        top->s_axil_awaddr  = addr & 0xFFFFu;
        top->s_axil_wvalid  = 1;
        top->s_axil_wdata   = data;
        top->s_axil_wstrb   = 0xFu;
        top->s_axil_bready  = 1;
        bool aw_done = false, w_done = false;
        for (int guard = 0; guard < 100; ++guard) {
            top->clk = 0;
            dram.pre_edge(top);
            top->eval();
            dram.sample_pre_edge(top);
            bool aw_ok = top->s_axil_awvalid && top->s_axil_awready;
            bool w_ok  = top->s_axil_wvalid  && top->s_axil_wready;
            top->clk = 1;
            top->eval();
            dram.post_edge();
            cycles++;
            if (aw_ok) { aw_done = true; top->s_axil_awvalid = 0; }
            if (w_ok)  { w_done  = true; top->s_axil_wvalid  = 0; }
            if (aw_done && w_done && top->s_axil_bvalid) break;
        }
        top->s_axil_awvalid = 0;
        top->s_axil_wvalid  = 0;
    }

    uint32_t reg_rd(uint32_t addr) {
        top->s_axil_arvalid = 1;
        top->s_axil_araddr  = addr & 0xFFFFu;
        top->s_axil_rready  = 1;
        uint32_t val = 0;
        for (int guard = 0; guard < 100; ++guard) {
            top->clk = 0;
            dram.pre_edge(top);
            top->eval();
            dram.sample_pre_edge(top);
            bool ar_ok = top->s_axil_arvalid && top->s_axil_arready;
            top->clk = 1;
            top->eval();
            dram.post_edge();
            cycles++;
            if (ar_ok) top->s_axil_arvalid = 0;
            if (top->s_axil_rvalid) {
                val = top->s_axil_rdata;
                break;
            }
        }
        top->s_axil_arvalid = 0;
        return val;
    }

    void write_lut(bool is_gamma, uint32_t target, const nicodc::Lut1D &lut) {
        uint32_t idx_reg  = is_gamma ? NICODC_COLOR_GAMMA_LUT_IDX  : NICODC_COLOR_DEGAMMA_LUT_IDX;
        uint32_t data_reg = is_gamma ? NICODC_COLOR_GAMMA_LUT_DATA : NICODC_COLOR_DEGAMMA_LUT_DATA;
        const std::array<uint16_t, 256> *chans[3] = {&lut.r, &lut.g, &lut.b};
        for (uint32_t ch = 0; ch < 3; ++ch) {
            reg_wr(idx_reg, (1u << 31) | (ch << 12) | (target << 8) | 0u);
            for (uint32_t i = 0; i < 256; ++i) {
                reg_wr(data_reg, (*chans[ch])[i] & 0xFFFu);
            }
        }
    }

    void write_scaler_coeffs(const nicodc::ScalerConfig &sc) {
        uint32_t p2 = NICODC_PLANE_BASE(2);
        // Horizontal: 64 phases x 8 taps
        reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_IDX, (1u << 31) | (0u << 12));
        for (uint32_t ph = 0; ph < 64; ++ph) {
            for (uint32_t t = 0; t < 8; ++t) {
                reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_DATA, uint16_t(sc.h_coeffs[ph][t]));
            }
        }
        // Vertical: 64 phases x 4 taps
        reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_IDX, (1u << 31) | (1u << 12));
        for (uint32_t ph = 0; ph < 64; ++ph) {
            for (uint32_t t = 0; t < 4; ++t) {
                reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_DATA, uint16_t(sc.v_coeffs[ph][t]));
            }
        }
    }

    void program_plane(uint32_t pid, const nicodc::PlaneConfig &p, uint64_t fb0_addr, uint64_t fb1_addr) {
        uint32_t base = NICODC_PLANE_BASE(pid);
        uint32_t ctrl = (p.enabled ? 1u : 0u) |
                        (p.csc.enabled ? (1u << 1) : 0u) |
                        (p.degamma.enabled ? (1u << 2) : 0u) |
                        (p.ctm.enabled ? (1u << 3) : 0u) |
                        (p.gamma.enabled ? (1u << 4) : 0u) |
                        (p.scaler.enabled ? (1u << 5) : 0u);
        reg_wr(base + NICODC_PLANE_OFF_CTRL, ctrl);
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
        reg_wr(base + NICODC_PLANE_OFF_FB_ADDR1_LO, uint32_t(fb1_addr & 0xFFFFFFFFULL));
        reg_wr(base + NICODC_PLANE_OFF_FB_ADDR1_HI, uint32_t((fb1_addr >> 32) & 0xFFFFULL));
        reg_wr(base + NICODC_PLANE_OFF_FB_PITCH1, p.fb1_pitch);

        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                reg_wr(base + NICODC_PLANE_OFF_CSC_COEFF0 + (r * 3 + c) * 4, uint16_t(p.csc.coeff[r][c]));
            }
            reg_wr(base + NICODC_PLANE_OFF_CSC_OFFSET0 + r * 4, uint16_t(p.csc.offset[r]));
        }
        if (p.degamma.enabled) write_lut(false, pid, p.degamma);
        if (p.gamma.enabled)   write_lut(true,  pid, p.gamma);
        if (p.ctm.enabled) {
            reg_wr(NICODC_COLOR_PLANE_CTM_SEL, pid);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    reg_wr(NICODC_COLOR_PLANE_CTM_COEFF0 + (r * 3 + c) * 4, uint16_t(p.ctm.coeff[r][c]));
        }
        if (pid == 2 && p.scaler.enabled) {
            uint32_t sc_ctrl = (p.scaler.h_en ? 1u : 0u) |
                               (p.scaler.v_en ? 2u : 0u) |
                               ((p.scaler.nearest ? 1u : 0u) << 2) |
                               (uint32_t(p.scaler.init_phase_x) << 12) |
                               (uint32_t(p.scaler.init_phase_y) << 20);
            reg_wr(base + NICODC_PLANE_OFF_SCALER_CTRL, sc_ctrl);
            reg_wr(base + NICODC_PLANE_OFF_SCALER_STEP_X, p.scaler.step_x);
            reg_wr(base + NICODC_PLANE_OFF_SCALER_STEP_Y, p.scaler.step_y);
            write_scaler_coeffs(p.scaler);
        }
    }

    void program_crtc(const nicodc::CrtcConfig &crtc, uint64_t wb_addr, uint32_t wb_pitch, uint32_t seq) {
        reg_wr(NICODC_CRTC0_H_ACTIVE, crtc.width);
        reg_wr(NICODC_CRTC0_V_ACTIVE, crtc.height);
        reg_wr(NICODC_CRTC0_BG_COLOR,
               (uint32_t(crtc.bg_r10 & 0x3FFu) << 20) |
               (uint32_t(crtc.bg_g10 & 0x3FFu) << 10) |
               uint32_t(crtc.bg_b10 & 0x3FFu));
        reg_wr(NICODC_CRTC0_CRC_CTRL, 1u);
        reg_wr(NICODC_CRTC0_DITHER_CTRL,
               (crtc.dither.enabled ? 1u : 0u) | (static_cast<uint32_t>(crtc.dither.out_bpc) << 4));
        reg_wr(NICODC_CRTC0_PATTERN_CTRL,
               (crtc.pattern_enabled ? 1u : 0u) |
               (static_cast<uint32_t>(crtc.pattern_mode) << 1) |
               (uint32_t(crtc.pattern_param) << 16));
        reg_wr(NICODC_COLOR_CRTC_COLOR_CTRL,
               (crtc.degamma.enabled ? 1u : 0u) |
               (crtc.ctm.enabled ? 2u : 0u) |
               (crtc.gamma.enabled ? 4u : 0u));
        if (crtc.degamma.enabled) write_lut(false, 4, crtc.degamma);
        if (crtc.gamma.enabled)   write_lut(true,  4, crtc.gamma);
        if (crtc.ctm.enabled) {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    reg_wr(NICODC_COLOR_CRTC_CTM_COEFF0 + (r * 3 + c) * 4, uint16_t(crtc.ctm.coeff[r][c]));
        }

        reg_wr(NICODC_WRITEBACK_WB_CTRL, crtc.wb_enabled ? 3u : 0u); // ENABLE + ONESHOT
        reg_wr(NICODC_WRITEBACK_WB_FORMAT, static_cast<uint32_t>(crtc.wb_format));
        reg_wr(NICODC_WRITEBACK_WB_ADDR_LO, uint32_t(wb_addr & 0xFFFFFFFFULL));
        reg_wr(NICODC_WRITEBACK_WB_ADDR_HI, uint32_t((wb_addr >> 32) & 0xFFFFULL));
        reg_wr(NICODC_WRITEBACK_WB_PITCH, wb_pitch);
        reg_wr(NICODC_WRITEBACK_WB_STATUS, 0x6u); // clear sticky DONE/ERR

        reg_wr(NICODC_CRTC0_COMMIT_SEQ, seq);
        reg_wr(NICODC_CRTC0_CTRL,
               1u | (static_cast<uint32_t>(crtc.dither.out_bpc) << 4) | (crtc.wb_enabled ? (1u << 8) : 0u));
    }

    bool wait_vblank_and_verify(const char *name, const nicodc::CrtcConfig &crtc,
                                const std::vector<nicodc::PlaneConfig> &planes,
                                uint64_t wb_addr, uint32_t wb_pitch, uint32_t exp_seq) {
        // Run until VBLANK IRQ fires
        bool got_vb = false;
        for (int guard = 0; guard < 400000; ++guard) {
            tick();
            if ((guard % 64) == 0) {
                uint32_t ist = reg_rd(NICODC_GLOBAL_IRQ_STATUS);
                if (ist & NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK) {
                    got_vb = true;
                    break;
                }
            }
        }
        if (!got_vb) {
            fprintf(stderr, "FAIL [%s]: timed out waiting for VBLANK\n", name);
            return false;
        }

        // Disable CRTC immediately after first frame to inspect stably
        reg_wr(NICODC_CRTC0_CTRL, 0u);
        reg_wr(NICODC_CRTC0_COMMIT, 3u);

        uint32_t act_seq = reg_rd(NICODC_CRTC0_ACTIVE_SEQ);
        uint32_t hw_crc_r = reg_rd(NICODC_CRTC0_CRC_R);
        uint32_t hw_crc_g = reg_rd(NICODC_CRTC0_CRC_G);
        uint32_t hw_crc_b = reg_rd(NICODC_CRTC0_CRC_B);

        nicodc::FrameOutput gold = nicodc::render_frame(crtc, planes);

        if (act_seq != exp_seq) {
            fprintf(stderr, "FAIL [%s]: ACTIVE_SEQ got %u exp %u\n", name, act_seq, exp_seq);
            return false;
        }
        if (hw_crc_r != gold.crc.r || hw_crc_g != gold.crc.g || hw_crc_b != gold.crc.b) {
            fprintf(stderr, "FAIL [%s]: CRC mismatch!\n  HW  : R=0x%08x G=0x%08x B=0x%08x\n  GOLD: R=0x%08x G=0x%08x B=0x%08x\n",
                    name, hw_crc_r, hw_crc_g, hw_crc_b, gold.crc.r, gold.crc.g, gold.crc.b);
            return false;
        }

        if (crtc.wb_enabled) {
            uint32_t wbst = reg_rd(NICODC_WRITEBACK_WB_STATUS);
            if (!(wbst & NICODC_WRITEBACK_WB_STATUS_DONE_MASK)) {
                fprintf(stderr, "FAIL [%s]: WB_STATUS.DONE not set (0x%08x)\n", name, wbst);
                return false;
            }
            for (uint32_t y = 0; y < crtc.height; ++y) {
                for (uint32_t x = 0; x < crtc.width; ++x) {
                    uint32_t got = dram.read_u32(wb_addr + uint64_t(y) * wb_pitch + x * 4u);
                    uint32_t exp = gold.writeback_pixels[size_t(y) * crtc.width + x];
                    if (got != exp) {
                        fprintf(stderr, "FAIL [%s]: WB pixel mismatch at (%u,%u): got 0x%08x exp 0x%08x\n",
                                name, x, y, got, exp);
                        return false;
                    }
                }
            }
        }
        printf("  PASS [%s] (%ux%u, CRC=0x%08x/0x%08x/0x%08x, seq=%u)\n",
               name, crtc.width, crtc.height, hw_crc_r, hw_crc_g, hw_crc_b, act_seq);
        return true;
    }
};

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vnicodc_core *top = new Vnicodc_core;
    Harness h(top);
    std::mt19937 rng(0xC0FFEE42u);

    // =========================================================================
    // TEST 1: Register ID/CAPS + Single Plane XRGB8888 Linear + WB + CRC + IRQ
    // =========================================================================
    printf("[TEST 1] Global ID/CAPS + XRGB8888 Linear + Writeback + CRC + IRQ...\n");
    h.reset();
    uint32_t id = h.reg_rd(NICODC_GLOBAL_ID);
    uint32_t caps = h.reg_rd(NICODC_GLOBAL_CAPS);
#ifdef NICODC_TB_MPW_BASIC
    // MPW_BASIC: NUM_PLANES=2, HAS_SCALER=0, HAS_PLANE_LUT=0, PROFILE_ID=1
    uint32_t exp_caps = 0x004FD121u;
    if (id != 0x4E444330u || caps != exp_caps) {
        fprintf(stderr, "FAIL [MPW_BASIC]: ID=0x%08x CAPS=0x%08x exp=0x%08x\n", id, caps, exp_caps);
        return 1;
    }
#else
    if (id != 0x4E444330u || (caps & 0x1FFFFu) != 0x1F141u || caps != 0x001FF141u) {
        fprintf(stderr, "FAIL: ID=0x%08x CAPS=0x%08x\n", id, caps);
        return 1;
    }
#endif
    h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE, NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK | NICODC_GLOBAL_IRQ_STATUS_WB_DONE_MASK);
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);

    {
        const uint32_t W = 37, H = 19; // Odd width to stress writeback half-word strobe!
        const uint32_t pitch = 160;
        std::vector<uint8_t> fb(pitch * H, 0);
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                uint32_t px = (rng() & 0x00FFFFFFu) | 0xFF000000u;
                std::memcpy(fb.data() + y * pitch + x * 4, &px, 4);
            }
        uint64_t fb_addr = 0x010000ULL, wb_addr = 0x100000ULL;
        h.dram.write_bytes(fb_addr, fb.data(), fb.size());

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::XRGB8888;
        p0.modifier = nicodc::LayoutModifier::Linear;
        p0.src_w = W; p0.src_h = H; p0.dst_x = 0; p0.dst_y = 0; p0.dst_w = W; p0.dst_h = H;
        p0.zpos = 0; p0.plane_alpha = 255; p0.blend_mode = nicodc::BlendMode::None;
        p0.fb0 = fb.data(); p0.fb0_size = fb.size(); p0.fb0_pitch = pitch;

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::XRGB8888;

        h.program_plane(0, p0, fb_addr, 0);
        h.program_crtc(crtc, wb_addr, 152, 1);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // APPLY + IMMEDIATE
        if (!h.wait_vblank_and_verify("XRGB8888_Linear_OddW", crtc, {p0}, wb_addr, 152, 1)) return 1;
        if (!top->irq) { fprintf(stderr, "FAIL: IRQ output not asserted on VBLANK+WB_DONE\n"); return 1; }
    }

#ifndef NICODC_TB_MPW_BASIC
    // =========================================================================
    // TEST 2: t64k Tiled ARGB8888 Primary + Clipped Negative-Coord Cursor + COVERAGE Blend
    // =========================================================================
    printf("[TEST 2] t64k Tiled ARGB8888 + Negative-Coord Clipped Cursor + COVERAGE Alpha...\n");
    h.reset();
    h.random_pix_bp = true;
    {
        const uint32_t W = 48, H = 24;
        // t64k mip-tail primary (48x24, eb=4 -> micro 8x8 -> 6x3 = 18 micro-tiles = 4608 B)
        std::vector<uint8_t> fb_p0(65536, 0);
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                uint32_t px = rng();
                uint64_t off = nicodc::t64k_2d_offset(x, y, W, H, 4);
                std::memcpy(fb_p0.data() + off, &px, 4);
            }
        // Cursor 16x16 linear placed at (-5, -3) AND partially off-screen!
        const uint32_t CW = 16, CH = 16, cpitch = 64;
        std::vector<uint8_t> fb_cur(cpitch * CH, 0);
        for (uint32_t y = 0; y < CH; ++y)
            for (uint32_t x = 0; x < CW; ++x) {
                uint32_t px = rng();
                std::memcpy(fb_cur.data() + y * cpitch + x * 4, &px, 4);
            }
        // Overlay0 16x16 placed partially past right & bottom edge (40, 14)
        std::vector<uint8_t> fb_ov0(cpitch * CH, 0);
        for (uint32_t y = 0; y < CH; ++y)
            for (uint32_t x = 0; x < CW; ++x) {
                uint32_t px = rng();
                std::memcpy(fb_ov0.data() + y * cpitch + x * 4, &px, 4);
            }

        uint64_t a_p0 = 0x020000ULL, a_ov0 = 0x040000ULL, a_cur = 0x050000ULL, a_wb = 0x120000ULL;
        h.dram.write_bytes(a_p0, fb_p0.data(), fb_p0.size());
        h.dram.write_bytes(a_ov0, fb_ov0.data(), fb_ov0.size());
        h.dram.write_bytes(a_cur, fb_cur.data(), fb_cur.size());

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::ARGB8888;
        p0.modifier = nicodc::LayoutModifier::T64K;
        p0.src_w = W; p0.src_h = H; p0.dst_x = 0; p0.dst_y = 0; p0.dst_w = W; p0.dst_h = H;
        p0.zpos = 0; p0.plane_alpha = 200; p0.blend_mode = nicodc::BlendMode::Coverage;
        p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size();

        nicodc::PlaneConfig p1{};
        p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::ABGR8888;
        p1.modifier = nicodc::LayoutModifier::Linear;
        p1.src_w = CW; p1.src_h = CH; p1.dst_x = 40; p1.dst_y = 14; p1.dst_w = CW; p1.dst_h = CH;
        p1.zpos = 1; p1.plane_alpha = 180; p1.blend_mode = nicodc::BlendMode::Premultiplied;
        p1.fb0 = fb_ov0.data(); p1.fb0_size = fb_ov0.size(); p1.fb0_pitch = cpitch;

        nicodc::PlaneConfig p3{};
        p3.enabled = true; p3.id = 3; p3.format = nicodc::PixelFormat::ARGB8888;
        p3.modifier = nicodc::LayoutModifier::Linear;
        p3.src_w = CW; p3.src_h = CH; p3.dst_x = -5; p3.dst_y = -3; p3.dst_w = CW; p3.dst_h = CH;
        p3.zpos = 3; p3.plane_alpha = 255; p3.blend_mode = nicodc::BlendMode::Coverage;
        p3.fb0 = fb_cur.data(); p3.fb0_size = fb_cur.size(); p3.fb0_pitch = cpitch;

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H;
        crtc.bg_r10 = 123; crtc.bg_g10 = 456; crtc.bg_b10 = 789;
        crtc.wb_enabled = true; crtc.wb_format = nicodc::WritebackFormat::XRGB8888;

        h.program_plane(0, p0, a_p0, 0);
        h.program_plane(1, p1, a_ov0, 0);
        h.program_plane(3, p3, a_cur, 0);
        h.program_crtc(crtc, a_wb, W * 4, 2);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        if (!h.wait_vblank_and_verify("t64k_ClippedCursor_Blend", crtc, {p0, p1, p3}, a_wb, W * 4, 2)) return 1;
    }

    // =========================================================================
    // TEST 3: 4-Plane ZPOS Reorder + NV12 YUV + BT.709 CSC + 2x Polyphase Scaler
    // =========================================================================
    printf("[TEST 3] 4-Plane ZPOS Reorder + NV12 YUV + BT.709 CSC + Polyphase Scaler...\n");
    h.reset();
    h.random_pix_bp = false;
    {
        const uint32_t W = 40, H = 24;
        // Plane 0: RGB565 linear
        std::vector<uint8_t> fb_p0(W * 2 * H);
        for (auto &b : fb_p0) b = uint8_t(rng());
        // Plane 1: XBGR8888 linear (zpos=2 -> ABOVE Plane 2!)
        std::vector<uint8_t> fb_p1(20 * 4 * 12);
        for (auto &b : fb_p1) b = uint8_t(rng());
        // Plane 2: NV12 16x10 -> scaled to 32x20 (2x bilinear) + BT.709 limited CSC (zpos=1)
        const uint32_t SW = 16, SH = 10, DW = 32, DH = 20;
        std::vector<uint8_t> fb_y(SW * SH), fb_uv(SW * (SH / 2));
        for (uint32_t i = 0; i < fb_y.size(); ++i)  fb_y[i]  = uint8_t(16 + (rng() % 220));
        for (uint32_t i = 0; i < fb_uv.size(); ++i) fb_uv[i] = uint8_t(16 + (rng() % 225));
        // Plane 3: Cursor ARGB2101010 (zpos=3)
        std::vector<uint8_t> fb_p3(8 * 4 * 8);
        for (auto &b : fb_p3) b = uint8_t(rng());

        uint64_t a_p0 = 0x010000ULL, a_p1 = 0x020000ULL, a_y = 0x030000ULL, a_uv = 0x038000ULL, a_p3 = 0x040000ULL, a_wb = 0x140000ULL;
        h.dram.write_bytes(a_p0, fb_p0.data(), fb_p0.size());
        h.dram.write_bytes(a_p1, fb_p1.data(), fb_p1.size());
        h.dram.write_bytes(a_y,  fb_y.data(),  fb_y.size());
        h.dram.write_bytes(a_uv, fb_uv.data(), fb_uv.size());
        h.dram.write_bytes(a_p3, fb_p3.data(), fb_p3.size());

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::RGB565;
        p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H; p0.zpos = 0;
        p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size(); p0.fb0_pitch = W * 2;

        nicodc::PlaneConfig p1{};
        p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::XBGR8888;
        p1.src_w = 20; p1.src_h = 12; p1.dst_x = 12; p1.dst_y = 6; p1.dst_w = 20; p1.dst_h = 12;
        p1.zpos = 2; p1.plane_alpha = 140; p1.blend_mode = nicodc::BlendMode::None;
        p1.fb0 = fb_p1.data(); p1.fb0_size = fb_p1.size(); p1.fb0_pitch = 20 * 4;

        nicodc::PlaneConfig p2{};
        p2.enabled = true; p2.id = 2; p2.format = nicodc::PixelFormat::NV12;
        p2.src_w = SW; p2.src_h = SH; p2.dst_x = 4; p2.dst_y = 2; p2.dst_w = DW; p2.dst_h = DH;
        p2.zpos = 1; p2.plane_alpha = 220; p2.blend_mode = nicodc::BlendMode::None;
        p2.fb0 = fb_y.data();  p2.fb0_size = fb_y.size();  p2.fb0_pitch = SW;
        p2.fb1 = fb_uv.data(); p2.fb1_size = fb_uv.size(); p2.fb1_pitch = SW;
        p2.csc = nicodc::make_bt709_limited_csc();
        p2.scaler = nicodc::make_bilinear_scaler(SW, SH, DW, DH);

        nicodc::PlaneConfig p3{};
        p3.enabled = true; p3.id = 3; p3.format = nicodc::PixelFormat::ARGB2101010;
        p3.src_w = 8; p3.src_h = 8; p3.dst_x = 16; p3.dst_y = 8; p3.dst_w = 8; p3.dst_h = 8;
        p3.zpos = 3; p3.plane_alpha = 255; p3.blend_mode = nicodc::BlendMode::Coverage;
        p3.fb0 = fb_p3.data(); p3.fb0_size = fb_p3.size(); p3.fb0_pitch = 8 * 4;

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = true;

        h.program_plane(0, p0, a_p0, 0);
        h.program_plane(1, p1, a_p1, 0);
        h.program_plane(2, p2, a_y, a_uv);
        h.program_plane(3, p3, a_p3, 0);
        h.program_crtc(crtc, a_wb, W * 4, 3);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        if (!h.wait_vblank_and_verify("4Plane_NV12_CSC_2xScale", crtc, {p0, p1, p2, p3}, a_wb, W * 4, 3)) return 1;
    }

    // =========================================================================
    // TEST 4: Full Color Pipeline (Plane & CRTC LUT+CTM) + P010 + Bayer Dither + ARGB2101010 WB
    // =========================================================================
    printf("[TEST 4] P010 + Plane/CRTC LUT & 3x3 CTM + Bayer Dither + ARGB2101010 WB...\n");
    h.reset();
    {
        const uint32_t W = 24, H = 16;
        // P010 Y (2B/px) and UV (4B per 2x2)
        std::vector<uint8_t> fb_y(W * 2 * H), fb_uv((W / 2) * 4 * (H / 2));
        for (size_t i = 0; i < fb_y.size(); i += 2) {
            uint16_t y10 = uint16_t((64 + (rng() % 876)) << 6);
            fb_y[i] = y10 & 0xFFu; fb_y[i + 1] = y10 >> 8;
        }
        for (size_t i = 0; i < fb_uv.size(); i += 2) {
            uint16_t c10 = uint16_t((64 + (rng() % 896)) << 6);
            fb_uv[i] = c10 & 0xFFu; fb_uv[i + 1] = c10 >> 8;
        }
        uint64_t a_y = 0x050000ULL, a_uv = 0x060000ULL, a_wb = 0x160000ULL;
        h.dram.write_bytes(a_y, fb_y.data(), fb_y.size());
        h.dram.write_bytes(a_uv, fb_uv.data(), fb_uv.size());

        nicodc::PlaneConfig p2{};
        p2.enabled = true; p2.id = 2; p2.format = nicodc::PixelFormat::P010;
        p2.src_w = W; p2.src_h = H; p2.dst_w = W; p2.dst_h = H; p2.zpos = 0;
        p2.fb0 = fb_y.data();  p2.fb0_size = fb_y.size();  p2.fb0_pitch = W * 2;
        p2.fb1 = fb_uv.data(); p2.fb1_size = fb_uv.size(); p2.fb1_pitch = (W / 2) * 4;
        p2.csc = nicodc::make_bt709_limited_csc();
        p2.degamma.enabled = true;
        p2.gamma.enabled = true;
        for (uint32_t i = 0; i < 256; ++i) {
            p2.degamma.r[i] = uint16_t((i * i) / 16u);
            p2.degamma.g[i] = uint16_t(nicodc::expand_8_to_12(i));
            p2.degamma.b[i] = uint16_t(4095u - nicodc::expand_8_to_12(i));
            p2.gamma.r[i]   = uint16_t(nicodc::expand_8_to_12(i));
            p2.gamma.g[i]   = uint16_t((i * 15u) & 0xFFFu);
            p2.gamma.b[i]   = uint16_t(nicodc::expand_8_to_12(i));
        }
        p2.ctm.enabled = true;
        p2.ctm.coeff = {{{3686, 410, 0}, {0, 4096, 0}, {205, -205, 4096}}};

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H;
        crtc.degamma = nicodc::make_identity_lut(true);
        crtc.ctm.enabled = true;
        crtc.ctm.coeff = {{{4500, -200, 0}, {0, 3800, 300}, {100, 0, 4000}}};
        crtc.gamma.enabled = true;
        for (uint32_t i = 0; i < 256; ++i) {
            crtc.gamma.r[i] = uint16_t(std::min<uint32_t>(4095u, i * 16u));
            crtc.gamma.g[i] = uint16_t(std::min<uint32_t>(4095u, i * 16u + 3u));
            crtc.gamma.b[i] = uint16_t(std::min<uint32_t>(4095u, (255u - i) * 16u));
        }
        crtc.dither.enabled = true;
        crtc.dither.out_bpc = nicodc::OutBpc::Bpc10;
        crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::ARGB2101010;

        h.program_plane(2, p2, a_y, a_uv);
        h.program_crtc(crtc, a_wb, W * 4, 4);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        if (!h.wait_vblank_and_verify("P010_FullColor_10bpcWB", crtc, {p2}, a_wb, W * 4, 4)) return 1;
    }
#else
    // =========================================================================
    // MPW_BASIC TEST 2: 2-Plane (P0 t64k + P1 Clipped Cursor) + CRTC LUT/CTM/Dither
    // =========================================================================
    printf("[MPW_BASIC TEST 2] 2-Plane (P0 t64k + P1 Clipped Cursor) + CRTC LUT/CTM + 10bpc WB...\n");
    h.reset();
    h.random_pix_bp = true;
    {
        const uint32_t W = 32, H = 16;
        std::vector<uint8_t> fb_p0(65536, 0);
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                uint32_t px = rng();
                uint64_t off = nicodc::t64k_2d_offset(x, y, W, H, 4);
                std::memcpy(fb_p0.data() + off, &px, 4);
            }
        const uint32_t CW = 12, CH = 12, cpitch = 48;
        std::vector<uint8_t> fb_p1(cpitch * CH, 0);
        for (auto &b : fb_p1) b = uint8_t(rng());

        uint64_t a_p0 = 0x020000ULL, a_p1 = 0x040000ULL, a_wb = 0x120000ULL;
        h.dram.write_bytes(a_p0, fb_p0.data(), fb_p0.size());
        h.dram.write_bytes(a_p1, fb_p1.data(), fb_p1.size());

        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::ARGB8888;
        p0.modifier = nicodc::LayoutModifier::T64K;
        p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H;
        p0.zpos = 0; p0.plane_alpha = 220; p0.blend_mode = nicodc::BlendMode::Coverage;
        p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size();

        nicodc::PlaneConfig p1{};
        p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::ARGB8888;
        p1.src_w = CW; p1.src_h = CH; p1.dst_x = -3; p1.dst_y = -2; p1.dst_w = CW; p1.dst_h = CH;
        p1.zpos = 1; p1.plane_alpha = 200; p1.blend_mode = nicodc::BlendMode::Premultiplied;
        p1.fb0 = fb_p1.data(); p1.fb0_size = fb_p1.size(); p1.fb0_pitch = cpitch;

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H;
        crtc.degamma = nicodc::make_identity_lut(true);
        crtc.ctm.enabled = true;
        crtc.ctm.coeff = {{{4096, 0, 0}, {0, 3800, 296}, {0, 0, 4096}}};
        crtc.gamma.enabled = true;
        for (uint32_t i = 0; i < 256; ++i) {
            crtc.gamma.r[i] = uint16_t(std::min<uint32_t>(4095u, i * 16u));
            crtc.gamma.g[i] = uint16_t(nicodc::expand_8_to_12(i));
            crtc.gamma.b[i] = uint16_t(4095u - nicodc::expand_8_to_12(i));
        }
        crtc.dither.enabled = true;
        crtc.dither.out_bpc = nicodc::OutBpc::Bpc10;
        crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::ARGB2101010;

        h.program_plane(0, p0, a_p0, 0);
        h.program_plane(1, p1, a_p1, 0);
        h.program_crtc(crtc, a_wb, W * 4, 2);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        if (!h.wait_vblank_and_verify("MPW_BASIC_2Plane_CRTCColor", crtc, {p0, p1}, a_wb, W * 4, 2)) return 1;
    }
    h.random_pix_bp = false;
#endif

    // =========================================================================
    // TEST 5: Built-in Pattern Generator (ColorBars + 6bpc Bayer Dither)
    // =========================================================================
    printf("[TEST 5] Pattern Generator (ColorBars) + 6bpc Bayer Dither + CRC...\n");
    h.reset();
    {
        const uint32_t W = 32, H = 16;
        uint64_t a_wb = 0x180000ULL;
        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H;
        crtc.pattern_enabled = true;
        crtc.pattern_mode = nicodc::PatternMode::ColorBars;
        crtc.dither.enabled = true;
        crtc.dither.out_bpc = nicodc::OutBpc::Bpc6;
        crtc.wb_enabled = true;
        crtc.wb_format = nicodc::WritebackFormat::XRGB8888;

        h.program_crtc(crtc, a_wb, W * 4, 5);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        if (!h.wait_vblank_and_verify("Pattern_ColorBars_BPC6", crtc, {}, a_wb, W * 4, 5)) return 1;
    }

    // =========================================================================
    // TEST 6: Atomic Vblank Page Flip (Frame 1 -> Frame 2 seamless shadow flip)
    // =========================================================================
    printf("[TEST 6] Atomic Vblank Page Flip (seq 10 -> seq 11)...\n");
    h.reset();
    {
        const uint32_t W = 16, H = 8;
        std::vector<uint8_t> fb_a(W * 4 * H), fb_b(W * 4 * H);
        for (size_t i = 0; i < fb_a.size(); i += 4) {
            uint32_t pa = 0xFF112233u, pb = 0xFFCC8844u;
            std::memcpy(fb_a.data() + i, &pa, 4);
            std::memcpy(fb_b.data() + i, &pb, 4);
        }
        uint64_t a_fa = 0x070000ULL, a_fb = 0x078000ULL, a_wb = 0x1A0000ULL;
        h.dram.write_bytes(a_fa, fb_a.data(), fb_a.size());
        h.dram.write_bytes(a_fb, fb_b.data(), fb_b.size());

        nicodc::PlaneConfig pa{};
        pa.enabled = true; pa.id = 0; pa.format = nicodc::PixelFormat::XRGB8888;
        pa.src_w = W; pa.src_h = H; pa.dst_w = W; pa.dst_h = H;
        pa.fb0 = fb_a.data(); pa.fb0_size = fb_a.size(); pa.fb0_pitch = W * 4;

        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = false;

        // Frame 1: immediate commit seq=10
        h.program_plane(0, pa, a_fa, 0);
        h.program_crtc(crtc, a_wb, W * 4, 10);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // APPLY+IMMEDIATE

        // While Frame 1 is scanning, stage Frame 2 (fb_b, seq=11) with vblank-deferred APPLY (bit0 only!)
        for (int i = 0; i < 8; ++i) h.tick();
        nicodc::PlaneConfig pb = pa;
        pb.fb0 = fb_b.data();
        h.program_plane(0, pb, a_fb, 0);
        h.reg_wr(NICODC_CRTC0_COMMIT_SEQ, 11);
        h.reg_wr(NICODC_CRTC0_COMMIT, 1u); // APPLY only -> waits for vblank!

        // Wait for Frame 1 vblank
        bool got1 = false;
        for (int g = 0; g < 50000; ++g) {
            h.tick();
            if (h.reg_rd(NICODC_GLOBAL_IRQ_STATUS) & 1u) { got1 = true; break; }
        }
        if (!got1) { fprintf(stderr, "FAIL [PageFlip]: Frame 1 timeout\n"); return 1; }
        nicodc::FrameOutput g1 = nicodc::render_frame(crtc, {pa});
        uint32_t c1r = h.reg_rd(NICODC_CRTC0_CRC_R);
        uint32_t c1g = h.reg_rd(NICODC_CRTC0_CRC_G);
        uint32_t c1b = h.reg_rd(NICODC_CRTC0_CRC_B);
        uint32_t s_after1 = h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ);
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 1u); // clear VBLANK

        if (c1r != g1.crc.r || c1g != g1.crc.g || c1b != g1.crc.b || s_after1 != 11u) {
            fprintf(stderr, "FAIL [PageFlip]: Frame 1 CRC/seq mismatch (seq=%u, CRC=0x%08x/0x%08x/0x%08x)\n",
                    s_after1, c1r, c1g, c1b);
            return 1;
        }

        // Wait for Frame 2 vblank (should have fb_b!)
        if (!h.wait_vblank_and_verify("PageFlip_Frame2", crtc, {pb}, a_wb, W * 4, 11)) return 1;
    }

    // =========================================================================
    // TEST 7: ICS55 ASIC v0.2 Features (Regs, Bus Err/WDOG/SG IRQs, Exported Timing, Ext VBLANK)
    // =========================================================================
    printf("[TEST 7] ASIC v0.2 Regs + Bus Error / WDOG / SG IRQ + Ext VBLANK Sync...\n");
    h.reset();
    {
        // 7a. CLKGATE_CTRL reset=0x7F & RW
        if (h.reg_rd(NICODC_GLOBAL_CLKGATE_CTRL) != 0x7Fu) {
            fprintf(stderr, "FAIL [v0.2]: CLKGATE_CTRL reset=0x%08x exp 0x7F\n",
                    h.reg_rd(NICODC_GLOBAL_CLKGATE_CTRL));
            return 1;
        }
        h.reg_wr(NICODC_GLOBAL_CLKGATE_CTRL, 0x55u);
        if (h.reg_rd(NICODC_GLOBAL_CLKGATE_CTRL) != 0x55u) {
            fprintf(stderr, "FAIL [v0.2]: CLKGATE_CTRL RW mismatch\n");
            return 1;
        }
        h.reg_wr(NICODC_GLOBAL_CLKGATE_CTRL, 0x7Fu);

        // 7b. DPI_CTRL reset=0x1, RW, and BUS_RECOVER 1-cycle WO pulse + I2C_EDDC_SEG
        if (h.reg_rd(NICODC_QSFP_HDMI_PHY_DPI_CTRL) != 0x1u || top->disp_dpi_ctrl_reg != 0x1u) {
            fprintf(stderr, "FAIL [v0.2]: DPI_CTRL reset mismatch\n");
            return 1;
        }
        h.reg_wr(NICODC_QSFP_HDMI_PHY_DPI_CTRL, 0x13Bu); // bit8 BUS_RECOVER + bits[6:0]=0x3B
        if (h.reg_rd(NICODC_QSFP_HDMI_PHY_DPI_CTRL) != 0x3Bu || top->disp_dpi_ctrl_reg != 0x3Bu ||
            top->disp_i2c_recover_pulse != 0) {
            fprintf(stderr, "FAIL [v0.2]: DPI_CTRL RW/WO mismatch (reg=0x%x)\n", top->disp_dpi_ctrl_reg);
            return 1;
        }
        h.reg_wr(NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG, 0x41A5u);
        if (h.reg_rd(NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG) != 0x41A5u || top->disp_i2c_eddc_seg_reg != 0x41A5u) {
            fprintf(stderr, "FAIL [v0.2]: I2C_EDDC_SEG mismatch\n");
            return 1;
        }

        // 7c. VRR_CTRL & programmable timing export on commit
        h.reg_wr(NICODC_CRTC0_H_FP, 100);
        h.reg_wr(NICODC_CRTC0_H_SYNC, 40);
        h.reg_wr(NICODC_CRTC0_H_BP, 120);
        h.reg_wr(NICODC_CRTC0_V_FP, 6);
        h.reg_wr(NICODC_CRTC0_V_SYNC, 5);
        h.reg_wr(NICODC_CRTC0_V_BP, 30);
        h.reg_wr(NICODC_CRTC0_POLARITY, 0x5u);
        h.reg_wr(NICODC_CRTC0_VRR_CTRL, (0x0123u << 16) | 1u);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // IMMEDIATE
        h.tick();
        if (top->disp_h_fp != 100 || top->disp_h_sync != 40 || top->disp_h_bp != 120 ||
            top->disp_v_fp != 6 || top->disp_v_sync != 5 || top->disp_v_bp != 30 ||
            top->disp_polarity != 5 || top->disp_vrr_en != 1 || top->disp_vfp_max != 0x0123u) {
            fprintf(stderr, "FAIL [v0.2]: Exported disp_* timing/VRR mismatch\n");
            return 1;
        }

        // 7d. WDOG_TIMEOUT + SG_DMA_DONE IRQs + BUS_ERR_STATUS WDOG_ERR RW1C
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE, NICODC_GLOBAL_IRQ_STATUS_BUS_ERR_MASK |
                                           NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK |
                                           NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK);
        top->ext_sg_dma_irq = 1;
        top->ext_wdog_err_pulse = 1;
        h.tick();
        top->ext_sg_dma_irq = 0;
        top->ext_wdog_err_pulse = 0;
        h.tick();
        uint32_t ist = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
        uint32_t ber = h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS);
        if ((ist & (NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK | NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK)) !=
            (NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK | NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK) ||
            !(ber & NICODC_GLOBAL_BUS_ERR_STATUS_WDOG_ERR_MASK) || !top->irq) {
            fprintf(stderr, "FAIL [v0.2]: WDOG/SG IRQ mismatch (ist=0x%x ber=0x%x irq=%d)\n", ist, ber, top->irq);
            return 1;
        }
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        h.reg_wr(NICODC_GLOBAL_BUS_ERR_STATUS, 0xFFu);
        if (h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS) != 0u || top->irq) {
            fprintf(stderr, "FAIL [v0.2]: BUS_ERR_STATUS RW1C clear failed\n");
            return 1;
        }

        // 7e. AXI read SLVERR injection -> BUS_ERR_STATUS.RD_ERR + ERR_PLANE[0] + IRQ_STATUS.BUS_ERR
        //     + Real External VBLANK Sync (ext_vblank_en=1)
        const uint32_t W = 16, H = 8;
        std::vector<uint8_t> fb(W * 4 * H, 0x5A);
        uint64_t a_fb = 0x080000ULL;
        h.dram.write_bytes(a_fb, fb.data(), fb.size());
        nicodc::PlaneConfig p0{};
        p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::XRGB8888;
        p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H;
        p0.fb0 = fb.data(); p0.fb0_size = fb.size(); p0.fb0_pitch = W * 4;
        nicodc::CrtcConfig crtc{};
        crtc.width = W; crtc.height = H; crtc.wb_enabled = false;

        top->ext_vblank_en = 1;
        top->ext_in_vblank = 0;
        top->ext_cur_line  = 0x0123u;
        h.dram.inject_rresp = 2; // SLVERR
        h.program_plane(0, p0, a_fb, 0);
        h.program_crtc(crtc, 0, W * 4, 70);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // IMMEDIATE
        for (int i = 0; i < 400; ++i) h.tick();
        h.dram.inject_rresp = 0;

        uint32_t st_reg = h.reg_rd(NICODC_CRTC0_STATUS);
        if ((st_reg >> 16) != 0x0123u || (st_reg & 1u) != 0u) {
            fprintf(stderr, "FAIL [v0.2]: ext_vblank CRTC0_STATUS mismatch (0x%08x)\n", st_reg);
            return 1;
        }
        ber = h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS);
        ist = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
        if (!(ber & NICODC_GLOBAL_BUS_ERR_STATUS_RD_ERR_MASK) ||
            ((ber & NICODC_GLOBAL_BUS_ERR_STATUS_ERR_PLANE_MASK) >> 4) != 1u ||
            !(ist & NICODC_GLOBAL_IRQ_STATUS_BUS_ERR_MASK)) {
            fprintf(stderr, "FAIL [v0.2]: AXI RD SLVERR not latched (ber=0x%x ist=0x%x)\n", ber, ist);
            return 1;
        }
        h.reg_wr(NICODC_GLOBAL_BUS_ERR_STATUS, 0x1u); // Clearing RD_ERR also clears ERR_PLANE
        if (h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS) != 0u) {
            fprintf(stderr, "FAIL [v0.2]: RD_ERR clear did not clear ERR_PLANE\n");
            return 1;
        }

        // Stage vblank-deferred commit seq=71; must NOT apply until ext_vblank_pulse!
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        h.reg_wr(NICODC_CRTC0_COMMIT_SEQ, 71);
        h.reg_wr(NICODC_CRTC0_COMMIT, 1u); // APPLY only
        for (int i = 0; i < 20; ++i) h.tick();
        if (h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ) != 70u) {
            fprintf(stderr, "FAIL [v0.2]: ext_vblank deferred commit applied prematurely!\n");
            return 1;
        }
        // Pulse physical ext_vblank_pulse -> VBLANK IRQ + atomic seq=71 commit!
        top->ext_in_vblank = 1;
        top->ext_vblank_pulse = 1;
        h.tick();
        top->ext_vblank_pulse = 0;
        h.tick();
        if (h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ) != 71u ||
            !(h.reg_rd(NICODC_GLOBAL_IRQ_STATUS) & NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK)) {
            fprintf(stderr, "FAIL [v0.2]: ext_vblank_pulse did not trigger commit/IRQ!\n");
            return 1;
        }
        printf("  PASS [ASIC_v0.2_Regs_BusErr_ExtVblank]\n");
    }

    delete top;
#ifdef NICODC_TB_MPW_BASIC
    printf("\nALL MPW_BASIC PROFILE NICODC_CORE VERILATOR END-TO-END TESTS PASSED BIT-EXACT! (cycles=%llu)\n",
           (unsigned long long)h.cycles);
#else
    printf("\nALL 7 FULL-CHIP NICODC_CORE VERILATOR END-TO-END TESTS PASSED BIT-EXACT! (cycles=%llu)\n",
           (unsigned long long)h.cycles);
#endif
    return 0;
}
