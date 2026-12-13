// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_soc_intf.cpp
// Comprehensive Verilator testbench for ICS55 MPW SoC integration interfaces:
//   1. nicodc_apb_to_axil: zero-wait APB3 writes/reads, back-to-back, pstrb, staggered AW/W, SLVERR
//   2. nicodc_soc_csr_mux: 0x0000..0x1FFF core split, 0x2000..0x22FF CRU/MEM_ROUTE/CHIP_SYS,
//      CHIP_ID="NI55", WDOG_CTRL, DFT_STATUS, staggered AW/W, unmapped SLVERR
//   3. nicodc_axi_bus_guard: Read & Write burst-length capping (64->16, 37->16+16+5, dynamic cap),
//      QoS / urgent_boost mapping (4'h8 normal vs 4'hF urgent/boost), and Hardware AXI Watchdog
//      timeout + SLVERR synthesis + zombie beat draining + full recovery across AR/R/AW/W/B hangs!

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "Vnicodc_soc_intf_tb_wrap.h"
#include "verilated.h"

static Vnicodc_soc_intf_tb_wrap *dut = nullptr;
static uint64_t g_cyc = 0;
static int g_failures = 0;

double sc_time_stamp() { return static_cast<double>(g_cyc); }

#define CHECK(cond, fmt, ...)                                                      \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::fprintf(stderr, "[FAIL @cyc=%llu] " fmt "\n",                     \
                         (unsigned long long)g_cyc, ##__VA_ARGS__);                \
            g_failures++;                                                          \
        }                                                                          \
    } while (0)

// Mock AXI4-Lite slave for DUT 1 (configurable delays and error injection)
struct MockAxilSlave {
    std::map<uint16_t, uint32_t> regs;
    int aw_delay = 0;
    int w_delay = 0;
    int b_delay = 0;
    int ar_delay = 0;
    int r_delay = 0;
    uint8_t next_bresp = 0;
    uint8_t next_rresp = 0;

    int aw_cnt = 0;
    int w_cnt = 0;
    int b_cnt = 0;
    int ar_cnt = 0;
    int r_cnt = 0;

    bool got_aw = false;
    bool got_w = false;
    uint16_t aw_addr = 0;
    uint32_t w_data = 0;
    uint8_t w_strb = 0;
    bool b_pending = false;
    bool bvalid = false;
    uint8_t bresp = 0;

    bool ar_pending = false;
    uint16_t ar_addr = 0;
    bool rvalid = false;
    uint32_t rdata = 0;
    uint8_t rresp = 0;

    void reset() {
        aw_cnt = w_cnt = b_cnt = ar_cnt = r_cnt = 0;
        got_aw = got_w = b_pending = bvalid = ar_pending = rvalid = false;
    }

    void drive_outputs(uint8_t &awready, uint8_t &wready, uint8_t &bvalid_o, uint8_t &bresp_o,
                       uint8_t &arready, uint8_t &rvalid_o, uint32_t &rdata_o, uint8_t &rresp_o) {
        awready = (!got_aw && !b_pending && !bvalid && (aw_cnt >= aw_delay)) ? 1 : 0;
        wready  = (!got_w  && !b_pending && !bvalid && (w_cnt  >= w_delay))  ? 1 : 0;
        bvalid_o = bvalid ? 1 : 0;
        bresp_o  = bresp;

        arready = (!ar_pending && !rvalid && (ar_cnt >= ar_delay)) ? 1 : 0;
        rvalid_o = rvalid ? 1 : 0;
        rdata_o  = rdata;
        rresp_o  = rresp;
    }

    void step_posedge(uint8_t awvalid, uint16_t awaddr_i, uint8_t wvalid, uint32_t wdata_i,
                      uint8_t wstrb_i, uint8_t bready, uint8_t arvalid, uint16_t araddr_i,
                      uint8_t rready) {
        // Compute ready signals matching pre-edge state
        bool awready = (!got_aw && !b_pending && !bvalid && (aw_cnt >= aw_delay));
        bool wready  = (!got_w  && !b_pending && !bvalid && (w_cnt  >= w_delay));
        bool arready = (!ar_pending && !rvalid && (ar_cnt >= ar_delay));

        // Write channels
        if (bvalid && bready) {
            bvalid = false;
        }
        if (awvalid && awready) {
            got_aw = true;
            aw_addr = awaddr_i;
            aw_cnt = 0;
        } else if (awvalid && !got_aw && !b_pending && !bvalid) {
            aw_cnt++;
        } else if (!awvalid) {
            aw_cnt = 0;
        }

        if (wvalid && wready) {
            got_w = true;
            w_data = wdata_i;
            w_strb = wstrb_i;
            w_cnt = 0;
        } else if (wvalid && !got_w && !b_pending && !bvalid) {
            w_cnt++;
        } else if (!wvalid) {
            w_cnt = 0;
        }

        if (got_aw && got_w) {
            uint32_t cur = regs[aw_addr];
            uint32_t nxt = cur;
            for (int b = 0; b < 4; b++) {
                if (w_strb & (1u << b)) {
                    nxt = (nxt & ~(0xFFu << (8 * b))) | (w_data & (0xFFu << (8 * b)));
                }
            }
            if (next_bresp == 0) {
                regs[aw_addr] = nxt;
            }
            got_aw = false;
            got_w = false;
            if (b_delay == 0) {
                bvalid = true;
                bresp = next_bresp;
            } else {
                b_pending = true;
                b_cnt = b_delay;
            }
        } else if (b_pending) {
            b_cnt--;
            if (b_cnt <= 0) {
                b_pending = false;
                bvalid = true;
                bresp = next_bresp;
            }
        }

        // Read channels
        if (rvalid && rready) {
            rvalid = false;
        }
        if (arvalid && arready) {
            ar_addr = araddr_i;
            ar_cnt = 0;
            if (r_delay == 0) {
                rvalid = true;
                rdata = regs.count(ar_addr) ? regs[ar_addr] : (0xA5000000u | ar_addr);
                rresp = next_rresp;
            } else {
                ar_pending = true;
                r_cnt = r_delay;
            }
        } else if (arvalid && !ar_pending && !rvalid) {
            ar_cnt++;
        } else if (!arvalid) {
            ar_cnt = 0;
        }

        if (ar_pending) {
            r_cnt--;
            if (r_cnt <= 0) {
                ar_pending = false;
                rvalid = true;
                rdata = regs.count(ar_addr) ? regs[ar_addr] : (0xA5000000u | ar_addr);
                rresp = next_rresp;
            }
        }
    }
};

static MockAxilSlave u1_slave;
static MockAxilSlave core_slave;

// Record of downstream AXI4 bursts seen by mock SoC memory
struct AxiSubBurst {
    uint64_t addr;
    uint8_t  len;
    uint8_t  size;
    uint8_t  burst;
    uint8_t  qos;
    uint8_t  id;
    std::vector<uint64_t> data;
    std::vector<uint8_t>  strb;
};

struct MockSocAxiMem {
    std::map<uint64_t, uint64_t> mem;
    std::vector<AxiSubBurst> rd_log;
    std::vector<AxiSubBurst> wr_log;

    // Fault injection controls
    bool hang_ar = false;
    bool hang_r_after = false;
    int  hang_r_beats = 0;
    bool inject_zombie_r = false;

    bool hang_aw = false;
    bool hang_w_after = false;
    int  hang_w_beats = 0;
    bool hang_b = false;
    uint8_t force_wr_bresp_on_sub = 0;
    int     force_wr_bresp_sub_idx = -1;

    // Active read state
    bool     rd_active = false;
    uint64_t rd_addr = 0;
    uint8_t  rd_id = 0;
    int      rd_rem = 0;
    int      rd_sent = 0;

    // Active write state
    bool     wr_active = false;
    bool     wr_bvalid = false;
    uint8_t  wr_bresp = 0;
    uint64_t wr_addr = 0;
    int      wr_rem = 0;
    int      wr_recv = 0;
    int      wr_sub_idx = 0;

    void clear_faults() {
        hang_ar = false;
        hang_r_after = false;
        hang_r_beats = 0;
        inject_zombie_r = false;
        hang_aw = false;
        hang_w_after = false;
        hang_w_beats = 0;
        hang_b = false;
        force_wr_bresp_on_sub = 0;
        force_wr_bresp_sub_idx = -1;
        rd_active = false;
        wr_active = false;
        wr_bvalid = false;
        wr_sub_idx = 0;
    }

    uint64_t pattern_word(uint64_t addr) const {
        auto it = mem.find(addr);
        if (it != mem.end()) return it->second;
        return 0x5A00000000000000ULL ^ (addr * 0x10001ULL) ^ (addr >> 3);
    }

    void drive_outputs() {
        dut->g_m_rd_arready = (!hang_ar && !rd_active) ? 1 : 0;
        if (inject_zombie_r) {
            dut->g_m_rd_rvalid = 1;
            dut->g_m_rd_rid    = 3;
            dut->g_m_rd_rdata  = 0xDEADBEEFCAFECAFEULL;
            dut->g_m_rd_rlast  = 1;
            dut->g_m_rd_rresp  = 0;
        } else if (rd_active && !(hang_r_after && rd_sent >= hang_r_beats)) {
            dut->g_m_rd_rvalid = 1;
            dut->g_m_rd_rid    = rd_id;
            dut->g_m_rd_rdata  = pattern_word(rd_addr);
            dut->g_m_rd_rlast  = (rd_rem == 1) ? 1 : 0;
            dut->g_m_rd_rresp  = 0;
        } else {
            dut->g_m_rd_rvalid = 0;
            dut->g_m_rd_rid    = 0;
            dut->g_m_rd_rdata  = 0;
            dut->g_m_rd_rlast  = 0;
            dut->g_m_rd_rresp  = 0;
        }

        dut->g_m_wr_awready = (!hang_aw && !wr_active && !wr_bvalid) ? 1 : 0;
        dut->g_m_wr_wready  = (wr_active && !(hang_w_after && wr_recv >= hang_w_beats)) ? 1 : 0;
        dut->g_m_wr_bvalid  = (wr_bvalid && !hang_b) ? 1 : 0;
        dut->g_m_wr_bresp   = wr_bresp;
    }

    struct SampledInputs {
        uint8_t  rd_arvalid, rd_arready, rd_arlen, rd_arsize, rd_arburst, rd_arqos, rd_arid;
        uint64_t rd_araddr;
        uint8_t  rd_rvalid, rd_rready;
        uint8_t  wr_awvalid, wr_awready, wr_awlen, wr_awsize, wr_awburst;
        uint64_t wr_awaddr;
        uint8_t  wr_wvalid, wr_wready, wr_wstrb, wr_wlast;
        uint64_t wr_wdata;
        uint8_t  wr_bready;
    };

    SampledInputs sample_pre_edge() const {
        SampledInputs s;
        s.rd_arvalid = dut->g_m_rd_arvalid;
        s.rd_arready = dut->g_m_rd_arready;
        s.rd_araddr  = dut->g_m_rd_araddr;
        s.rd_arlen   = dut->g_m_rd_arlen;
        s.rd_arsize  = dut->g_m_rd_arsize;
        s.rd_arburst = dut->g_m_rd_arburst;
        s.rd_arqos   = dut->g_m_rd_arqos;
        s.rd_arid    = dut->g_m_rd_arid;
        s.rd_rvalid  = dut->g_m_rd_rvalid;
        s.rd_rready  = dut->g_m_rd_rready;
        s.wr_awvalid = dut->g_m_wr_awvalid;
        s.wr_awready = dut->g_m_wr_awready;
        s.wr_awaddr  = dut->g_m_wr_awaddr;
        s.wr_awlen   = dut->g_m_wr_awlen;
        s.wr_awsize  = dut->g_m_wr_awsize;
        s.wr_awburst = dut->g_m_wr_awburst;
        s.wr_wvalid  = dut->g_m_wr_wvalid;
        s.wr_wready  = dut->g_m_wr_wready;
        s.wr_wdata   = dut->g_m_wr_wdata;
        s.wr_wstrb   = dut->g_m_wr_wstrb;
        s.wr_wlast   = dut->g_m_wr_wlast;
        s.wr_bready  = dut->g_m_wr_bready;
        return s;
    }

    void step_posedge(const SampledInputs &s) {
        // Read AR accept
        if (s.rd_arvalid && s.rd_arready) {
            AxiSubBurst sb;
            sb.addr  = s.rd_araddr;
            sb.len   = s.rd_arlen;
            sb.size  = s.rd_arsize;
            sb.burst = s.rd_arburst;
            sb.qos   = s.rd_arqos;
            sb.id    = s.rd_arid;
            rd_log.push_back(sb);

            rd_active = true;
            rd_addr   = s.rd_araddr;
            rd_id     = s.rd_arid;
            rd_rem    = static_cast<int>(s.rd_arlen) + 1;
            rd_sent   = 0;
        } else if (rd_active && s.rd_rvalid && s.rd_rready) {
            rd_addr += 8;
            rd_rem--;
            rd_sent++;
            if (rd_rem == 0) {
                rd_active = false;
            }
        }
        if (inject_zombie_r && s.rd_rready) {
            inject_zombie_r = false;
        }

        // Write B accept
        if (wr_bvalid && !hang_b && s.wr_bready) {
            wr_bvalid = false;
        }
        // Write AW accept
        if (s.wr_awvalid && s.wr_awready) {
            AxiSubBurst sb;
            sb.addr  = s.wr_awaddr;
            sb.len   = s.wr_awlen;
            sb.size  = s.wr_awsize;
            sb.burst = s.wr_awburst;
            sb.qos   = 0;
            sb.id    = 0;
            wr_log.push_back(sb);

            wr_active = true;
            wr_addr   = s.wr_awaddr;
            wr_rem    = static_cast<int>(s.wr_awlen) + 1;
            wr_recv   = 0;
        } else if (wr_active && s.wr_wvalid && s.wr_wready) {
            uint64_t cur = pattern_word(wr_addr);
            uint64_t wdata = s.wr_wdata;
            uint8_t wstrb = s.wr_wstrb;
            uint64_t nxt = cur;
            for (int b = 0; b < 8; b++) {
                if (wstrb & (1u << b)) {
                    nxt = (nxt & ~(0xFFULL << (8 * b))) | (wdata & (0xFFULL << (8 * b)));
                }
            }
            mem[wr_addr] = nxt;
            wr_log.back().data.push_back(wdata);
            wr_log.back().strb.push_back(wstrb);

            CHECK(s.wr_wlast == ((wr_rem == 1) ? 1 : 0),
                  "m_wr_wlast mismatch: rem=%d wlast=%d", wr_rem, s.wr_wlast);
            wr_addr += 8;
            wr_rem--;
            wr_recv++;
            if (wr_rem == 0) {
                wr_active = false;
                wr_bvalid = true;
                wr_bresp  = (wr_sub_idx == force_wr_bresp_sub_idx) ? force_wr_bresp_on_sub : 0;
                wr_sub_idx++;
            }
        }
    }
};

static MockSocAxiMem soc_mem;

static void eval_mocks() {
    u1_slave.drive_outputs(dut->u1_awready, dut->u1_wready, dut->u1_bvalid, dut->u1_bresp,
                           dut->u1_arready, dut->u1_rvalid, dut->u1_rdata, dut->u1_rresp);
    core_slave.drive_outputs(dut->core_awready, dut->core_wready, dut->core_bvalid, dut->core_bresp,
                             dut->core_arready, dut->core_rvalid, dut->core_rdata, dut->core_rresp);
    soc_mem.drive_outputs();
    dut->eval();
}

static void tick() {
    eval_mocks();
    // Sample inputs right before rising edge for mock slaves
    uint8_t  u1_awv = dut->u1_awvalid; uint16_t u1_awa = dut->u1_awaddr;
    uint8_t  u1_wv  = dut->u1_wvalid;  uint32_t u1_wd  = dut->u1_wdata; uint8_t u1_ws = dut->u1_wstrb;
    uint8_t  u1_br  = dut->u1_bready;
    uint8_t  u1_arv = dut->u1_arvalid; uint16_t u1_ara = dut->u1_araddr;
    uint8_t  u1_rr  = dut->u1_rready;

    uint8_t  c_awv = dut->core_awvalid; uint16_t c_awa = dut->core_awaddr;
    uint8_t  c_wv  = dut->core_wvalid;  uint32_t c_wd  = dut->core_wdata; uint8_t c_ws = dut->core_wstrb;
    uint8_t  c_br  = dut->core_bready;
    uint8_t  c_arv = dut->core_arvalid; uint16_t c_ara = dut->core_araddr;
    uint8_t  c_rr  = dut->core_rready;

    auto soc_s = soc_mem.sample_pre_edge();

    dut->clk = 1;
    dut->eval();
    u1_slave.step_posedge(u1_awv, u1_awa, u1_wv, u1_wd, u1_ws, u1_br, u1_arv, u1_ara, u1_rr);
    core_slave.step_posedge(c_awv, c_awa, c_wv, c_wd, c_ws, c_br, c_arv, c_ara, c_rr);
    soc_mem.step_posedge(soc_s);

    dut->clk = 0;
    g_cyc++;
    eval_mocks();
}

static void reset_dut() {
    dut->rst_n = 0;
    dut->clk = 0;
    dut->u1_psel = 0; dut->u1_penable = 0; dut->u1_pwrite = 0; dut->u1_paddr = 0; dut->u1_pwdata = 0; dut->u1_pstrb = 0xF;
    dut->sys_psel = 0; dut->sys_penable = 0; dut->sys_pwrite = 0; dut->sys_paddr = 0; dut->sys_pwdata = 0; dut->sys_pstrb = 0xF;
    dut->sys_disp_urgent = 0; dut->sys_dft_scan_mode = 0; dut->sys_mbist_done = 0; dut->sys_mbist_pass = 0;

    dut->g_s_rd_arvalid = 0; dut->g_s_rd_arid = 0; dut->g_s_rd_araddr = 0;
    dut->g_s_rd_arlen = 0; dut->g_s_rd_arsize = 3; dut->g_s_rd_arburst = 1; dut->g_s_rd_arqos = 0;
    dut->g_s_rd_rready = 1;

    dut->g_s_wr_awvalid = 0; dut->g_s_wr_awaddr = 0; dut->g_s_wr_awlen = 0;
    dut->g_s_wr_awsize = 3; dut->g_s_wr_awburst = 1;
    dut->g_s_wr_wvalid = 0; dut->g_s_wr_wdata = 0; dut->g_s_wr_wstrb = 0xFF; dut->g_s_wr_wlast = 0;
    dut->g_s_wr_bready = 1;

    dut->u3_awvalid = 0; dut->u3_awaddr = 0; dut->u3_wvalid = 0; dut->u3_wdata = 0; dut->u3_wstrb = 0xF;
    dut->u3_bready = 1; dut->u3_arvalid = 0; dut->u3_araddr = 0; dut->u3_rready = 1;

    u1_slave.reset();
    core_slave.reset();
    soc_mem.clear_faults();
    for (int i = 0; i < 4; i++) tick();
    dut->rst_n = 1;
    tick();
}

// APB3 helpers for DUT 1 (returns access cycles and slverr)
struct ApbRes {
    uint32_t data = 0;
    bool     slverr = false;
    int      wait_cycles = 0;
};

static ApbRes u1_apb_xfer(bool is_write, uint16_t addr, uint32_t wdata, uint8_t strb, bool back_to_back = false) {
    ApbRes res;
    // Setup phase
    dut->u1_psel    = 1;
    dut->u1_penable = 0;
    dut->u1_pwrite  = is_write ? 1 : 0;
    dut->u1_paddr   = addr;
    dut->u1_pwdata  = wdata;
    dut->u1_pstrb   = strb;
    tick();

    // Access phase
    dut->u1_penable = 1;
    eval_mocks();
    int waits = 0;
    while (!dut->u1_pready) {
        waits++;
        CHECK(waits < 50, "u1 APB timeout @addr=0x%04x", addr);
        if (waits >= 50) break;
        tick();
    }
    res.wait_cycles = waits;
    res.data        = dut->u1_prdata;
    res.slverr      = (dut->u1_pslverr != 0);
    tick();

    if (!back_to_back) {
        dut->u1_psel    = 0;
        dut->u1_penable = 0;
    }
    return res;
}

static ApbRes sys_apb_write(uint16_t addr, uint32_t data, uint8_t strb = 0xF) {
    ApbRes res;
    dut->sys_psel    = 1;
    dut->sys_penable = 0;
    dut->sys_pwrite  = 1;
    dut->sys_paddr   = addr;
    dut->sys_pwdata  = data;
    dut->sys_pstrb   = strb;
    tick();

    dut->sys_penable = 1;
    eval_mocks();
    int waits = 0;
    while (!dut->sys_pready) {
        waits++;
        CHECK(waits < 50, "sys APB write timeout @0x%04x", addr);
        if (waits >= 50) break;
        tick();
    }
    res.wait_cycles = waits;
    res.slverr      = (dut->sys_pslverr != 0);
    tick();
    dut->sys_psel    = 0;
    dut->sys_penable = 0;
    return res;
}

static ApbRes sys_apb_read(uint16_t addr) {
    ApbRes res;
    dut->sys_psel    = 1;
    dut->sys_penable = 0;
    dut->sys_pwrite  = 0;
    dut->sys_paddr   = addr;
    dut->sys_pwdata  = 0;
    dut->sys_pstrb   = 0;
    tick();

    dut->sys_penable = 1;
    eval_mocks();
    int waits = 0;
    while (!dut->sys_pready) {
        waits++;
        CHECK(waits < 50, "sys APB read timeout @0x%04x", addr);
        if (waits >= 50) break;
        tick();
    }
    res.wait_cycles = waits;
    res.data        = dut->sys_prdata;
    res.slverr      = (dut->sys_pslverr != 0);
    tick();
    dut->sys_psel    = 0;
    dut->sys_penable = 0;
    return res;
}

// =========================================================================
// Test 1: nicodc_apb_to_axil
// =========================================================================
static void test_apb_to_axil() {
    std::printf("[TEST 1] nicodc_apb_to_axil (zero-wait, back-to-back, pstrb, staggered, SLVERR)...\n");
    u1_slave.aw_delay = u1_slave.w_delay = u1_slave.b_delay = u1_slave.ar_delay = u1_slave.r_delay = 0;
    u1_slave.next_bresp = 0;
    u1_slave.next_rresp = 0;

    // 1a. Zero-wait write + read back-to-back
    auto w1 = u1_apb_xfer(true,  0x0100, 0x12345678u, 0xF, true);
    auto r1 = u1_apb_xfer(false, 0x0100, 0,           0x0, true);
    auto w2 = u1_apb_xfer(true,  0x0104, 0xCAFEBABEu, 0xF, true);
    auto r2 = u1_apb_xfer(false, 0x0104, 0,           0x0, false);

    CHECK(w1.wait_cycles == 0 && !w1.slverr, "Zero-wait APB write failed: waits=%d err=%d", w1.wait_cycles, w1.slverr);
    CHECK(r1.wait_cycles == 0 && !r1.slverr && r1.data == 0x12345678u,
          "Zero-wait APB read1 failed: waits=%d data=0x%08x", r1.wait_cycles, r1.data);
    CHECK(w2.wait_cycles == 0 && !w2.slverr, "Back-to-back write2 failed: waits=%d", w2.wait_cycles);
    CHECK(r2.wait_cycles == 0 && !r2.slverr && r2.data == 0xCAFEBABEu,
          "Back-to-back read2 failed: waits=%d data=0x%08x", r2.wait_cycles, r2.data);

    // 1b. Byte strobes
    u1_apb_xfer(true, 0x0100, 0xAA0000BBu, 0x9, false); // bytes 0 and 3
    auto r_strb = u1_apb_xfer(false, 0x0100, 0, 0, false);
    CHECK(r_strb.data == 0xAA3456BBu, "pstrb byte-enable failed: got 0x%08x", r_strb.data);

    // 1c. Staggered AWREADY vs WREADY + multi-cycle B/R latency
    u1_slave.aw_delay = 3;
    u1_slave.w_delay  = 0;
    u1_slave.b_delay  = 2;
    auto ws1 = u1_apb_xfer(true, 0x0200, 0x55AA33CCu, 0xF, false);
    CHECK(!ws1.slverr && ws1.wait_cycles >= 3, "Staggered AW>W write failed: waits=%d", ws1.wait_cycles);

    u1_slave.aw_delay = 0;
    u1_slave.w_delay  = 4;
    u1_slave.b_delay  = 1;
    auto ws2 = u1_apb_xfer(true, 0x0204, 0x99887766u, 0xF, false);
    CHECK(!ws2.slverr && ws2.wait_cycles >= 4, "Staggered W>AW write failed: waits=%d", ws2.wait_cycles);

    u1_slave.ar_delay = 2;
    u1_slave.r_delay  = 3;
    auto rs1 = u1_apb_xfer(false, 0x0200, 0, 0, false);
    auto rs2 = u1_apb_xfer(false, 0x0204, 0, 0, false);
    CHECK(rs1.data == 0x55AA33CCu && rs2.data == 0x99887766u,
          "Staggered slow readback mismatch: 0x%08x 0x%08x", rs1.data, rs2.data);

    // 1d. SLVERR / DECERR propagation + clean recovery
    u1_slave.aw_delay = u1_slave.w_delay = u1_slave.b_delay = u1_slave.ar_delay = u1_slave.r_delay = 0;
    u1_slave.next_bresp = 2; // SLVERR
    auto we = u1_apb_xfer(true, 0x0300, 0x11111111u, 0xF, false);
    CHECK(we.slverr, "Expected pslverr=1 on AXI BRESP=SLVERR");

    u1_slave.next_rresp = 3; // DECERR
    auto re = u1_apb_xfer(false, 0x0300, 0, 0, false);
    CHECK(re.slverr, "Expected pslverr=1 on AXI RRESP=DECERR");

    u1_slave.next_bresp = 0;
    u1_slave.next_rresp = 0;
    auto r_ok = u1_apb_xfer(false, 0x0200, 0, 0, false);
    CHECK(!r_ok.slverr && r_ok.data == 0x55AA33CCu, "Post-SLVERR recovery failed");
    std::printf("  PASS\n");
}

// =========================================================================
// Test 2: nicodc_soc_csr_mux (Integrated behind APB3 + Direct Staggered AXI4-Lite)
// =========================================================================
static void test_soc_csr_mux() {
    std::printf("[TEST 2] nicodc_soc_csr_mux (core routing, CHIP_ID=NI55, WDOG_CTRL, DFT, staggered AW/W)...\n");

    // 2a. Route 0x0000..0x1FFF to m_core
    core_slave.regs[0x0000] = 0x4E444330u; // "NDC0"
    auto rc0 = sys_apb_read(0x0000);
    CHECK(!rc0.slverr && rc0.data == 0x4E444330u, "Core read 0x0000 mismatch: 0x%08x", rc0.data);

    sys_apb_write(0x0104, 0x00000003u);
    sys_apb_write(0x1028, 0x0000000Du);
    CHECK(sys_apb_read(0x0104).data == 0x00000003u, "Core RW 0x0104 mismatch");
    CHECK(sys_apb_read(0x1028).data == 0x0000000Du, "Core RW 0x1028 mismatch");

    // 2b. SoC-side CHIP_SYS & CRU & minimal SG_DMA registers (0x2000..0x22FF)
    auto r_id = sys_apb_read(0x2200);
    CHECK(r_id.wait_cycles == 0 && !r_id.slverr && r_id.data == 0x4E493535u,
          "CHIP_SYS.CHIP_ID mismatch: waits=%d data=0x%08x", r_id.wait_cycles, r_id.data);

    auto r_boot = sys_apb_read(0x2204);
    CHECK(r_boot.data == 0x00000001u, "CHIP_SYS.BOOT_STATUS mismatch: 0x%08x", r_boot.data);

    auto r_wdog = sys_apb_read(0x2214);
    CHECK(r_wdog.data == 0x000F0001u, "CHIP_SYS.WDOG_CTRL reset mismatch: 0x%08x", r_wdog.data);

    // Partial byte-strobe write to WDOG_CTRL (change timeout shift to 4 without touching enable)
    sys_apb_write(0x2214, 0x00040000u, 0x4);
    CHECK(sys_apb_read(0x2214).data == 0x00040001u, "WDOG_CTRL partial wstrb failed: 0x%08x",
          sys_apb_read(0x2214).data);

    // DFT status reflection
    dut->sys_dft_scan_mode = 1;
    dut->sys_mbist_done = 1;
    dut->sys_mbist_pass = 1;
    tick();
    CHECK(sys_apb_read(0x2218).data == 0x00000013u, "CHIP_SYS.DFT_STATUS mismatch: 0x%08x",
          sys_apb_read(0x2218).data);
    dut->sys_dft_scan_mode = 0;

    // CRU status & reset control
    CHECK(sys_apb_read(0x2004).data == 0x00000033u, "CRU.PLL_STATUS mismatch");
    CHECK(sys_apb_read(0x2018).data == 0x00000001u, "CRU.RST_STATUS mismatch");
    sys_apb_write(0x2014, 0x00000003u);
    CHECK(dut->sys_dc_core_rst == 1 && dut->sys_disp_out_rst == 1, "CRU.RST_CTRL outputs not asserted");
    sys_apb_write(0x2014, 0x00000000u);
    CHECK(dut->sys_dc_core_rst == 0 && dut->sys_disp_out_rst == 0, "CRU.RST_CTRL outputs not cleared");

    // SG_DMA absent ID + MEM_ROUTE_CFG
    CHECK(sys_apb_read(0x2100).data == 0x00000000u, "Minimal SoC SG_DMA.DMA_ID should read 0");
    CHECK(sys_apb_read(0x2120).data == 0x00000003u, "MEM_ROUTE_CFG default mismatch");

    // Unmapped 0x4000 (safe OKAY+0 on sys mux)
    auto r_unm = sys_apb_read(0x4000);
    CHECK(!r_unm.slverr && r_unm.data == 0u, "Unmapped safe read failed");

    // 2c. Direct AXI4-Lite staggered W-before-AW + concurrent Read + UNMAPPED_SLVERR=1 on DUT 3
    // Send W first without AW, plus simultaneous AR to CHIP_ID
    dut->u3_wvalid  = 1;
    dut->u3_wdata   = 0x00060001u;
    dut->u3_wstrb   = 0xF;
    dut->u3_arvalid = 1;
    dut->u3_araddr  = 0x2200;
    tick();
    dut->u3_wvalid  = 0;
    dut->u3_arvalid = 0;
    // Read completes concurrently even while Write is still waiting for AW!
    CHECK(dut->u3_rvalid == 1 && dut->u3_rdata == 0x4E493535u && dut->u3_rresp == 0,
          "Concurrent AR while W pending failed: rv=%d rd=0x%08x", dut->u3_rvalid, dut->u3_rdata);
    tick();
    // Now supply AW for WDOG_CTRL (0x2214)
    dut->u3_awvalid = 1;
    dut->u3_awaddr  = 0x2214;
    tick();
    dut->u3_awvalid = 0;
    CHECK(dut->u3_bvalid == 1 && dut->u3_bresp == 0, "Staggered W-before-AW BRESP failed");
    tick();

    // Verify write took effect & verify UNMAPPED_SLVERR=1 on 0x3000
    dut->u3_arvalid = 1;
    dut->u3_araddr  = 0x2214;
    tick();
    dut->u3_arvalid = 0;
    CHECK(dut->u3_rvalid == 1 && dut->u3_rdata == 0x00060001u, "Staggered write value mismatch: 0x%08x", dut->u3_rdata);
    tick();

    dut->u3_arvalid = 1;
    dut->u3_araddr  = 0x3000;
    tick();
    dut->u3_arvalid = 0;
    CHECK(dut->u3_rvalid == 1 && dut->u3_rresp == 2, "UNMAPPED_SLVERR=1 read failed: rresp=%d", dut->u3_rresp);
    tick();

    std::printf("  PASS\n");
}

// Helper: execute one upstream AXI4 Read Burst through nicodc_axi_bus_guard
struct RdBurstResult {
    std::vector<uint64_t> data;
    std::vector<uint8_t>  resp;
    int                   wdog_pulses = 0;
    bool                  ok = true;
};

static RdBurstResult run_guard_read(uint64_t addr, uint8_t len, uint8_t id, uint8_t qos) {
    RdBurstResult res;
    int expected = static_cast<int>(len) + 1;

    dut->g_s_rd_arvalid = 1;
    dut->g_s_rd_arid    = id;
    dut->g_s_rd_araddr  = addr;
    dut->g_s_rd_arlen   = len;
    dut->g_s_rd_arsize  = 3; // 8 bytes
    dut->g_s_rd_arburst = 1; // INCR
    dut->g_s_rd_arqos   = qos;
    dut->g_s_rd_rready  = 1;

    int guard_cyc = 0;
    while (!dut->g_s_rd_arready) {
        if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
        tick();
        if (++guard_cyc > 200) { res.ok = false; return res; }
    }
    if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
    tick();
    dut->g_s_rd_arvalid = 0;

    int beats = 0;
    guard_cyc = 0;
    while (beats < expected) {
        eval_mocks();
        if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
        if (dut->g_s_rd_rvalid && dut->g_s_rd_rready) {
            CHECK(dut->g_s_rd_rid == id, "RID mismatch: exp=%d got=%d", id, dut->g_s_rd_rid);
            bool exp_last = (beats == expected - 1);
            CHECK((dut->g_s_rd_rlast != 0) == exp_last,
                  "RLAST mismatch at beat %d/%d: rlast=%d", beats, expected, dut->g_s_rd_rlast);
            res.data.push_back(dut->g_s_rd_rdata);
            res.resp.push_back(dut->g_s_rd_rresp);
            beats++;
        }
        tick();
        if (++guard_cyc > 500) {
            CHECK(false, "Upstream read timed out waiting for beats (%d/%d)", beats, expected);
            res.ok = false;
            return res;
        }
    }
    return res;
}

// Helper: execute one upstream AXI4 Write Burst through nicodc_axi_bus_guard
struct WrBurstResult {
    uint8_t bresp = 0;
    int     wdog_pulses = 0;
    bool    ok = true;
};

static WrBurstResult run_guard_write(uint64_t addr, const std::vector<uint64_t> &beats, uint8_t wstrb = 0xFF) {
    WrBurstResult res;
    int total = static_cast<int>(beats.size());

    dut->g_s_wr_awvalid = 1;
    dut->g_s_wr_awaddr  = addr;
    dut->g_s_wr_awlen   = static_cast<uint8_t>(total - 1);
    dut->g_s_wr_awsize  = 3;
    dut->g_s_wr_awburst = 1;
    dut->g_s_wr_bready  = 1;

    int guard_cyc = 0;
    while (!dut->g_s_wr_awready) {
        if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
        tick();
        if (++guard_cyc > 200) { res.ok = false; return res; }
    }
    if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
    tick();
    dut->g_s_wr_awvalid = 0;

    // Stream W beats while also monitoring BVALID (should only assert after last W)
    int idx = 0;
    guard_cyc = 0;
    while (idx < total) {
        dut->g_s_wr_wvalid = 1;
        dut->g_s_wr_wdata  = beats[idx];
        dut->g_s_wr_wstrb  = wstrb;
        dut->g_s_wr_wlast  = (idx == total - 1) ? 1 : 0;
        eval_mocks();
        if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
        bool accepted = (dut->g_s_wr_wready != 0);
        tick();
        if (accepted) idx++;
        if (++guard_cyc > 500) {
            CHECK(false, "Upstream write timed out on W (%d/%d)", idx, total);
            res.ok = false;
            dut->g_s_wr_wvalid = 0;
            return res;
        }
    }
    dut->g_s_wr_wvalid = 0;
    dut->g_s_wr_wlast  = 0;

    guard_cyc = 0;
    while (!dut->g_s_wr_bvalid) {
        if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
        tick();
        if (++guard_cyc > 500) {
            CHECK(false, "Upstream write timed out waiting for BVALID");
            res.ok = false;
            return res;
        }
    }
    if (dut->sys_wdog_err_pulse) res.wdog_pulses++;
    res.bresp = dut->g_s_wr_bresp;
    tick();
    return res;
}

// =========================================================================
// Test 3: nicodc_axi_bus_guard (Burst Capping + QoS Boost)
// =========================================================================
static void test_axi_bus_guard_burst_and_qos() {
    std::printf("[TEST 3] nicodc_axi_bus_guard (Read/Write burst capping & QoS boost mapping)...\n");
    soc_mem.clear_faults();
    soc_mem.rd_log.clear();
    soc_mem.wr_log.clear();

    // Ensure MAX_BURST_LEN=15 (16 beats = 128B) and URGENT_BOOST=0
    sys_apb_write(0x221C, 0x0000010Fu); // set cap=15, clear wdog count
    sys_apb_write(0x2120, 0x00000003u); // URGENT_BOOST=0
    dut->sys_disp_urgent = 0;

    // 3a. 64-beat read burst -> 4 x 16-beat sub-bursts, normal QoS = 4'h8
    auto r64 = run_guard_read(0x10000000ULL, 63, 2, 0x0);
    CHECK(r64.ok && r64.data.size() == 64 && r64.wdog_pulses == 0, "64-beat read failed");
    CHECK(soc_mem.rd_log.size() == 4, "Expected 4 sub-bursts for 64-beat read, got %zu", soc_mem.rd_log.size());
    for (int i = 0; i < 4 && i < (int)soc_mem.rd_log.size(); i++) {
        CHECK(soc_mem.rd_log[i].len == 15, "Sub-burst %d len=%d (exp 15)", i, soc_mem.rd_log[i].len);
        CHECK(soc_mem.rd_log[i].addr == 0x10000000ULL + (uint64_t)i * 128ULL,
              "Sub-burst %d addr=0x%llx", i, (unsigned long long)soc_mem.rd_log[i].addr);
        CHECK(soc_mem.rd_log[i].qos == 0x8, "Normal QoS exp 0x8 got 0x%x", soc_mem.rd_log[i].qos);
    }
    for (int i = 0; i < 64; i++) {
        uint64_t exp = soc_mem.pattern_word(0x10000000ULL + (uint64_t)i * 8ULL);
        CHECK(r64.data[i] == exp && r64.resp[i] == 0, "64-beat data[%d] mismatch", i);
    }

    // 3b. Non-multiple 37-beat read burst with urgent_boost=1 -> 16 + 16 + 5 beats, QoS = 4'hF
    soc_mem.rd_log.clear();
    sys_apb_write(0x2120, 0x00000013u); // URGENT_BOOST=1
    auto r37 = run_guard_read(0x20000040ULL, 36, 1, 0x2);
    CHECK(r37.ok && r37.data.size() == 37, "37-beat read failed");
    CHECK(soc_mem.rd_log.size() == 3, "Expected 3 sub-bursts for 37-beat read, got %zu", soc_mem.rd_log.size());
    if (soc_mem.rd_log.size() == 3) {
        CHECK(soc_mem.rd_log[0].len == 15 && soc_mem.rd_log[1].len == 15 && soc_mem.rd_log[2].len == 4,
              "37-beat sub-lens mismatch: %d, %d, %d",
              soc_mem.rd_log[0].len, soc_mem.rd_log[1].len, soc_mem.rd_log[2].len);
        CHECK(soc_mem.rd_log[0].qos == 0xF && soc_mem.rd_log[2].qos == 0xF,
              "URGENT_BOOST QoS exp 0xF got 0x%x", soc_mem.rd_log[0].qos);
    }

    // 3c. disp_urgent=1 & upstream arqos[3]=1 -> QoS = 4'hF; dynamic cap=7 (8 beats)
    sys_apb_write(0x2120, 0x00000003u); // URGENT_BOOST=0
    sys_apb_write(0x221C, 0x00000007u); // MAX_BURST_LEN=7 (8 beats)
    soc_mem.rd_log.clear();
    dut->sys_disp_urgent = 1;
    auto r_du = run_guard_read(0x30000000ULL, 15, 3, 0x0);
    CHECK(r_du.ok && soc_mem.rd_log.size() == 2 && soc_mem.rd_log[0].len == 7 && soc_mem.rd_log[0].qos == 0xF,
          "disp_urgent + cap=7 failed");
    dut->sys_disp_urgent = 0;

    soc_mem.rd_log.clear();
    auto r_uq = run_guard_read(0x30000100ULL, 7, 0, 0x9); // upstream arqos[3]==1
    CHECK(r_uq.ok && soc_mem.rd_log.size() == 1 && soc_mem.rd_log[0].qos == 0xF,
          "upstream arqos[3] -> 4'hF mapping failed");

    // 3d. 37-beat Write burst with cap=15 -> 16 + 16 + 5 beats, data integrity + sticky SLVERR
    sys_apb_write(0x221C, 0x0000000Fu); // restore cap=15
    soc_mem.wr_log.clear();
    soc_mem.wr_sub_idx = 0;
    std::vector<uint64_t> wbeats(37);
    for (int i = 0; i < 37; i++) wbeats[i] = 0x1122334400000000ULL + (uint64_t)i * 0x101ULL;
    auto w37 = run_guard_write(0x40000000ULL, wbeats);
    CHECK(w37.ok && w37.bresp == 0 && w37.wdog_pulses == 0, "37-beat write failed: bresp=%d", w37.bresp);
    CHECK(soc_mem.wr_log.size() == 3, "Expected 3 write sub-bursts, got %zu", soc_mem.wr_log.size());
    if (soc_mem.wr_log.size() == 3) {
        CHECK(soc_mem.wr_log[0].len == 15 && soc_mem.wr_log[1].len == 15 && soc_mem.wr_log[2].len == 4,
              "Write sub-burst lens mismatch");
        CHECK(soc_mem.wr_log[1].addr == 0x40000080ULL && soc_mem.wr_log[2].addr == 0x40000100ULL,
              "Write sub-burst addresses mismatch");
    }
    for (int i = 0; i < 37; i++) {
        CHECK(soc_mem.mem[0x40000000ULL + (uint64_t)i * 8ULL] == wbeats[i], "Written mem[%d] mismatch", i);
    }

    // Sticky write BRESP test: sub-burst #0 gets SLVERR, sub-burst #1 gets OKAY -> consolidated SLVERR
    soc_mem.wr_log.clear();
    soc_mem.wr_sub_idx = 0;
    soc_mem.force_wr_bresp_sub_idx = 0;
    soc_mem.force_wr_bresp_on_sub = 2; // SLVERR
    std::vector<uint64_t> w20(20, 0xABCDEF0123456789ULL);
    auto w_err = run_guard_write(0x40001000ULL, w20);
    CHECK(w_err.ok && w_err.bresp == 2, "Sticky write BRESP failed: got %d (exp 2)", w_err.bresp);
    soc_mem.clear_faults();

    std::printf("  PASS\n");
}

// =========================================================================
// Test 4: Hardware AXI Watchdog (AR/R/AW/W/B hangs + Zombie Drain + Recovery)
// =========================================================================
static void test_axi_bus_guard_watchdog() {
    std::printf("[TEST 4] nicodc_axi_bus_guard (AR/R/AW/W/B hang watchdog, SLVERR, zombie drain, recovery)...\n");

    // Program short watchdog timeout via APB3: WDOG_CTRL = (4 << 16) | 1 => 2^4 = 16 cycles
    sys_apb_write(0x2214, 0x00040001u);
    sys_apb_write(0x221C, 0x0000010Fu); // Clear WDOG counter & sticky flag, cap=15

    // 4a. Read AR hang (m_rd_arready stuck at 0)
    soc_mem.clear_faults();
    soc_mem.hang_ar = true;
    auto r_ar_hang = run_guard_read(0xBAD00000ULL, 7, 1, 0x0); // 8 beats
    CHECK(r_ar_hang.ok && r_ar_hang.data.size() == 8, "AR-hang did not synthesize 8 beats");
    CHECK(r_ar_hang.wdog_pulses == 1, "AR-hang expected 1 wdog pulse, got %d", r_ar_hang.wdog_pulses);
    for (int i = 0; i < 8; i++) {
        CHECK(r_ar_hang.resp[i] == 2 && r_ar_hang.data[i] == 0, "AR-hang beat %d not SLVERR/0", i);
    }

    // 4b. Read R mid-burst hang (returns 3 good beats, then hangs forever)
    soc_mem.clear_faults();
    soc_mem.hang_r_after = true;
    soc_mem.hang_r_beats = 3;
    auto r_mid_hang = run_guard_read(0x50000000ULL, 7, 2, 0x0);
    CHECK(r_mid_hang.ok && r_mid_hang.data.size() == 8 && r_mid_hang.wdog_pulses == 1,
          "Mid-R hang failed: beats=%zu pulses=%d", r_mid_hang.data.size(), r_mid_hang.wdog_pulses);
    for (int i = 0; i < 3; i++) {
        CHECK(r_mid_hang.resp[i] == 0, "Pre-hang beat %d should be OKAY", i);
    }
    for (int i = 3; i < 8; i++) {
        CHECK(r_mid_hang.resp[i] == 2, "Post-hang beat %d should be SLVERR", i);
    }

    // 4c. Zombie late R beat drain + healthy read recovery
    soc_mem.clear_faults();
    soc_mem.inject_zombie_r = true;
    tick(); // Guard in RD_IDLE drains zombie R beat cleanly
    CHECK(!soc_mem.inject_zombie_r, "Zombie R beat was not drained in RD_IDLE");
    auto r_rec = run_guard_read(0x50001000ULL, 15, 3, 0x0);
    CHECK(r_rec.ok && r_rec.wdog_pulses == 0 && r_rec.data.size() == 16 && r_rec.resp[15] == 0,
          "Post-timeout read recovery failed");
    CHECK(r_rec.data[0] == soc_mem.pattern_word(0x50001000ULL), "Recovered read data mismatch");

    // 4d. Write AW hang -> drains W beats and returns SLVERR on B
    soc_mem.clear_faults();
    soc_mem.hang_aw = true;
    std::vector<uint64_t> w8(8, 0x123456789ABCDEF0ULL);
    auto w_aw_hang = run_guard_write(0xBAD10000ULL, w8);
    CHECK(w_aw_hang.ok && w_aw_hang.bresp == 2 && w_aw_hang.wdog_pulses == 1,
          "AW-hang failed: bresp=%d pulses=%d", w_aw_hang.bresp, w_aw_hang.wdog_pulses);

    // 4e. Write W mid-burst hang -> drains remaining W beats and returns SLVERR
    soc_mem.clear_faults();
    soc_mem.hang_w_after = true;
    soc_mem.hang_w_beats = 2;
    auto w_w_hang = run_guard_write(0xBAD20000ULL, w8);
    CHECK(w_w_hang.ok && w_w_hang.bresp == 2 && w_w_hang.wdog_pulses == 1,
          "W-hang failed: bresp=%d pulses=%d", w_w_hang.bresp, w_w_hang.wdog_pulses);

    // 4f. Write B hang -> returns SLVERR after timeout
    soc_mem.clear_faults();
    soc_mem.hang_b = true;
    auto w_b_hang = run_guard_write(0xBAD30000ULL, w8);
    CHECK(w_b_hang.ok && w_b_hang.bresp == 2 && w_b_hang.wdog_pulses == 1,
          "B-hang failed: bresp=%d pulses=%d", w_b_hang.bresp, w_b_hang.wdog_pulses);

    // Healthy write recovery after all write hangs
    soc_mem.clear_faults();
    auto w_rec = run_guard_write(0x60000000ULL, w8);
    CHECK(w_rec.ok && w_rec.bresp == 0 && w_rec.wdog_pulses == 0, "Post-hang write recovery failed");
    CHECK(soc_mem.mem[0x60000000ULL] == 0x123456789ABCDEF0ULL, "Recovered write mem mismatch");

    // 4g. Verify CSR telemetry captured all 5 watchdog events & sticky CRU.RST_STATUS.WDOG_CAUSE
    auto r_guard_stat = sys_apb_read(0x221C);
    uint16_t wdog_cnt = static_cast<uint16_t>(r_guard_stat.data >> 16);
    CHECK(wdog_cnt == 5, "SOC_BUS_GUARD_CTRL wdog_err_cnt exp 5 got %u", wdog_cnt);
    auto r_rst_stat = sys_apb_read(0x2018);
    CHECK((r_rst_stat.data & 0x9u) == 0x9u, "CRU.RST_STATUS WDOG_CAUSE sticky bit not set: 0x%08x", r_rst_stat.data);

    // Clear counter via W1C bit 8
    sys_apb_write(0x221C, 0x0000010Fu);
    CHECK((sys_apb_read(0x221C).data >> 16) == 0, "W1C clear of wdog_err_cnt failed");

    // 4h. Watchdog disabled (wdog_en=0): 40-cycle stall must NOT trigger timeout
    sys_apb_write(0x2214, 0x00040000u); // EN=0, SHIFT=4
    soc_mem.clear_faults();
    soc_mem.hang_ar = true;

    dut->g_s_rd_arvalid = 1;
    dut->g_s_rd_arid    = 0;
    dut->g_s_rd_araddr  = 0x70000000ULL;
    dut->g_s_rd_arlen   = 3;
    dut->g_s_rd_arsize  = 3;
    dut->g_s_rd_arburst = 1;
    dut->g_s_rd_arqos   = 0;
    tick();
    dut->g_s_rd_arvalid = 0;

    for (int i = 0; i < 40; i++) {
        CHECK(dut->sys_wdog_err_pulse == 0 && dut->g_s_rd_rvalid == 0,
              "Watchdog fired while disabled at stall cycle %d", i);
        tick();
    }
    // Now release bus and verify normal OKAY completion
    soc_mem.hang_ar = false;
    int got = 0;
    for (int i = 0; i < 50 && got < 4; i++) {
        eval_mocks();
        if (dut->g_s_rd_rvalid && dut->g_s_rd_rready) {
            CHECK(dut->g_s_rd_rresp == 0, "Disabled-wdog delayed beat not OKAY");
            got++;
        }
        tick();
    }
    CHECK(got == 4, "Disabled-wdog read did not finish after release (got %d/4)", got);

    std::printf("  PASS\n");
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vnicodc_soc_intf_tb_wrap;

    reset_dut();
    test_apb_to_axil();
    test_soc_csr_mux();
    test_axi_bus_guard_burst_and_qos();
    test_axi_bus_guard_watchdog();

    delete dut;

    if (g_failures == 0) {
        std::printf("\n========================================\n");
        std::printf("ALL SOC INTERFACE TESTS PASSED! (0 errors)\n");
        std::printf("========================================\n");
        return 0;
    } else {
        std::fprintf(stderr, "\nSOC INTERFACE TESTS FAILED (%d errors)\n", g_failures);
        return 1;
    }
}
