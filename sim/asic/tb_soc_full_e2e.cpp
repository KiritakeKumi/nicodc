// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_soc_full_e2e.cpp
// ASIC sign-off end-to-end verification of nicodc_soc_macro (MPW_BASIC & FULL profiles)
// running inside a simulated shared-die RISC-V SoC environment:
//   - Contended shared System Memory (10-120 cycle variable latencies, multi-ID OOO /
//     beat-interleaved AXI R responses, periodic CPU contention stalls, hung-bus region)
//   - True asynchronous dual-clock scheduler: clk_core (160 MHz) <-> clk_pix (74.25 / 148.5 MHz)
//   - Simulated external HDMI TX bridge capturing DPI output (RGB24_SDR / RGB12_DDR / YUV422_16_DDR)
//   - Simulated DDC/E-DDC 512B EDID slave (0x30 / 0x50) + HPD hotplug + stuck-SDA fault injection
//   - 100% bit-exact pixel + CRC32 + writeback verification against nicodc::render_frame()
//
// Compile with -DNICODC_TB_MPW_BASIC for MPW_BASIC profile (PROFILE_ID=1),
// or without it for FULL profile (PROFILE_ID=0).

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <utility>
#include <vector>

#include "Vnicodc_soc_macro.h"
#include "verilated.h"

#include "nicodc/pipeline.hpp"
#include "nicodc_regs.h"

double sc_time_stamp() { return 0.0; }

namespace {

constexpr uint64_t kDramSize           = 4 * 1024 * 1024; // 4 MiB shared SoC RAM
constexpr uint64_t kHungAddrBase       = 0xF0000000ULL;   // Hung bus region for watchdog test
constexpr uint32_t kSocBusGuardCtrlReg = 0x221Cu;         // nicodc_soc_csr_mux local guard reg

// Reference BT.709 limited-range RGB -> YCbCr (bit-exact match with nicodc_dpi_out.sv)
void rgb_to_bt709(uint8_t r, uint8_t g, uint8_t b, uint8_t &y, uint8_t &cb, uint8_t &cr) {
    int y_acc  =  47 * int(r) + 157 * int(g) +  16 * int(b) + 128;
    int cb_acc = -26 * int(r) -  86 * int(g) + 112 * int(b) + 128;
    int cr_acc = 112 * int(r) - 102 * int(g) -  10 * int(b) + 128;
    int yv  = (y_acc  >> 8) + 16;
    int cbv = (cb_acc >> 8) + 128;
    int crv = (cr_acc >> 8) + 128;
    y  = static_cast<uint8_t>(std::clamp(yv,  16, 235));
    cb = static_cast<uint8_t>(std::clamp(cbv, 16, 240));
    cr = static_cast<uint8_t>(std::clamp(crv, 16, 240));
}

// =============================================================================
// 1. Simulated Shared Contended SoC System Memory (10-120 cyc lat + OOO + CPU stalls)
// =============================================================================
struct ContendedSocMemory {
    std::vector<uint8_t> mem;
    std::mt19937 rng{0x50C55AA1u};

    struct RdTxn {
        uint64_t addr;
        uint8_t  len;
        uint8_t  beat;
        uint8_t  id;
        int      lat_rem;
        bool     hung;
    };
    // Per-ID FIFO preserves AXI4 same-ID ordering while allowing OOO & interleaving across IDs
    std::array<std::deque<RdTxn>, 4> id_queues;
    int active_r_id = -1; // Currently driven RID on R channel (sticky while valid && !ready)

    // Write channel state
    bool     wr_active = false;
    uint64_t wr_addr   = 0;
    uint8_t  wr_len    = 0;
    uint8_t  wr_beat   = 0;
    bool     wr_hung   = false;
    std::deque<int> b_delays;

    // Contention & fault knobs
    bool enable_contention = true;
    int  cpu_stall_rem     = 0;
    int  burst_counter     = 0;
    uint64_t hung_cycles   = 0;

    // Telemetry
    uint32_t rd_bursts        = 0;
    uint32_t wr_bursts        = 0;
    uint32_t hung_ar_cnt      = 0;
    uint32_t max_arlen_seen   = 0;
    uint32_t min_rd_lat_seen  = 999999;
    uint32_t max_rd_lat_seen  = 0;
    uint64_t sum_rd_lat       = 0;
    uint32_t urgent_qos_cnt   = 0;
    uint32_t normal_qos_cnt   = 0;
    uint32_t cpu_stall_cycles = 0;

    ContendedSocMemory() : mem(kDramSize, 0xA5) {}

    void reset_state() {
        for (auto &q : id_queues) q.clear();
        active_r_id = -1;
        wr_active = false;
        wr_hung = false;
        b_delays.clear();
        cpu_stall_rem = 0;
        burst_counter = 0;
    }

    void reset_stats() {
        rd_bursts = 0;
        wr_bursts = 0;
        hung_ar_cnt = 0;
        max_arlen_seen = 0;
        min_rd_lat_seen = 999999;
        max_rd_lat_seen = 0;
        sum_rd_lat = 0;
        urgent_qos_cnt = 0;
        normal_qos_cnt = 0;
        cpu_stall_cycles = 0;
    }

    void write_bytes(uint64_t addr, const uint8_t *src, size_t n) {
        if (addr + n > mem.size()) {
            fprintf(stderr, "SoC RAM write_bytes OOB: 0x%llx + %zu\n", (unsigned long long)addr, n);
            std::exit(1);
        }
        std::memcpy(mem.data() + addr, src, n);
    }

    uint32_t read_u32(uint64_t addr) const {
        if (addr + 4 > mem.size()) return 0;
        return uint32_t(mem[addr]) | (uint32_t(mem[addr + 1]) << 8) |
               (uint32_t(mem[addr + 2]) << 16) | (uint32_t(mem[addr + 3]) << 24);
    }

    size_t total_outstanding() const {
        size_t n = 0;
        for (const auto &q : id_queues) n += q.size();
        return n;
    }

    int sample_read_latency(uint8_t arqos) {
        if (!enable_contention) return 10;
        burst_counter++;
        int lat;
        // Exercise full 10-120 cycle shared-die latency envelope!
        // Periodic high-latency spikes model SDRAM row miss / RISC-V L2 cache contention.
        if ((burst_counter % 9) == 0) {
            lat = 80 + int(rng() % 41); // 80..120 cycles spike
        } else if ((burst_counter % 4) == 0) {
            lat = 35 + int(rng() % 30); // 35..64 cycles moderate contention
        } else {
            lat = 10 + int(rng() % 18); // 10..27 cycles normal DRAM hit
        }
        // Urgent QoS (4'hF) gets slightly prioritized by the simulated SoC memory controller
        // unless it's a forced worst-case spike
        if (arqos >= 0xCu && (burst_counter % 9) != 0 && lat > 14) {
            lat -= 4;
        }
        return lat;
    }

    struct Snap {
        bool ar_hs, r_hs, aw_hs, w_hs, b_hs;
        uint64_t ar_addr, aw_addr, w_data;
        uint8_t ar_len, ar_id, ar_qos, aw_len, w_strb;
        bool w_last;
    } snap{};

    void pre_edge(Vnicodc_soc_macro *top) {
        bool cpu_busy = (cpu_stall_rem > 0);
        if (cpu_busy) cpu_stall_cycles++;

        // ARREADY: backpressure occasionally during CPU contention or queue full
        top->m_axi_rd_arready = (!cpu_busy && total_outstanding() < 12) ? 1 : 0;

        // Select an eligible R beat across IDs (supports OOO & beat-interleaving across IDs!)
        if (active_r_id < 0 && !cpu_busy) {
            std::vector<int> ready_ids;
            for (int id = 0; id < 4; ++id) {
                if (!id_queues[id].empty() && !id_queues[id].front().hung &&
                    id_queues[id].front().lat_rem <= 0) {
                    ready_ids.push_back(id);
                }
            }
            if (!ready_ids.empty()) {
                active_r_id = ready_ids[rng() % ready_ids.size()];
            }
        }

        if (active_r_id >= 0) {
            const auto &t = id_queues[active_r_id].front();
            uint64_t a = t.addr + uint64_t(t.beat) * 8ULL;
            uint64_t val = 0;
            if (a + 8 <= mem.size()) {
                std::memcpy(&val, mem.data() + a, 8);
            }
            top->m_axi_rd_rvalid = 1;
            top->m_axi_rd_rid    = t.id;
            top->m_axi_rd_rdata  = val;
            top->m_axi_rd_rlast  = (t.beat == t.len) ? 1 : 0;
            top->m_axi_rd_rresp  = 0;
        } else {
            top->m_axi_rd_rvalid = 0;
            top->m_axi_rd_rid    = 0;
            top->m_axi_rd_rdata  = 0;
            top->m_axi_rd_rlast  = 0;
            top->m_axi_rd_rresp  = 0;
        }

        // Write channel (with CPU contention stalls)
        top->m_axi_wr_awready = (!wr_active && !cpu_busy && b_delays.size() < 8) ? 1 : 0;
        top->m_axi_wr_wready  = (wr_active && !cpu_busy) ? 1 : 0;
        if (!b_delays.empty() && b_delays.front() <= 0) {
            top->m_axi_wr_bvalid = 1;
            top->m_axi_wr_bresp  = 0;
        } else {
            top->m_axi_wr_bvalid = 0;
            top->m_axi_wr_bresp  = 0;
        }
    }

    void sample_pre_edge(Vnicodc_soc_macro *top) {
        snap.ar_hs   = top->m_axi_rd_arvalid && top->m_axi_rd_arready;
        snap.ar_addr = top->m_axi_rd_araddr;
        snap.ar_len  = top->m_axi_rd_arlen;
        snap.ar_id   = top->m_axi_rd_arid & 0x3u;
        snap.ar_qos  = top->m_axi_rd_arqos & 0xFu;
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
        // Update CPU contention stall generator
        if (cpu_stall_rem > 0) {
            cpu_stall_rem--;
        } else if (enable_contention && (rng() % 128) == 0) {
            // Occasional 2..6 cycle RISC-V CPU L2 cache fill contention burst
            cpu_stall_rem = 2 + int(rng() % 5);
        }

        // Advance read latency timers across all in-flight transactions
        for (int id = 0; id < 4; ++id) {
            for (auto &t : id_queues[id]) {
                if (!t.hung && t.lat_rem > 0) t.lat_rem--;
            }
        }

        if (snap.ar_hs) {
            RdTxn t{};
            t.addr = snap.ar_addr;
            t.len  = snap.ar_len;
            t.beat = 0;
            t.id   = snap.ar_id;
            t.hung = (snap.ar_addr >= kHungAddrBase);
            if (t.hung) {
                t.lat_rem = 9999999;
                hung_ar_cnt++;
            } else {
                t.lat_rem = sample_read_latency(snap.ar_qos);
                rd_bursts++;
                if (snap.ar_len > max_arlen_seen) max_arlen_seen = snap.ar_len;
                if (uint32_t(t.lat_rem) < min_rd_lat_seen) min_rd_lat_seen = uint32_t(t.lat_rem);
                if (uint32_t(t.lat_rem) > max_rd_lat_seen) max_rd_lat_seen = uint32_t(t.lat_rem);
                sum_rd_lat += uint64_t(t.lat_rem);
                if (snap.ar_qos == 0xFu) urgent_qos_cnt++;
                else normal_qos_cnt++;
            }
            // Note: If a previous hung txn was stuck at front of this ID queue, drop it when
            // a new non-hung txn arrives so post-watchdog recovery proceeds cleanly!
            if (!t.hung) {
                while (!id_queues[t.id].empty() && id_queues[t.id].front().hung) {
                    id_queues[t.id].pop_front();
                }
            }
            id_queues[t.id].push_back(t);
        }

        if (snap.r_hs && active_r_id >= 0) {
            auto &q = id_queues[active_r_id];
            if (q.front().beat == q.front().len) {
                q.pop_front();
            } else {
                q.front().beat++;
            }
            // Allow beat-interleaving across IDs on next cycle
            active_r_id = -1;
        }

        // Write channel updates
        if (snap.aw_hs) {
            wr_active = true;
            wr_addr   = snap.aw_addr;
            wr_len    = snap.aw_len;
            wr_beat   = 0;
            wr_hung   = (snap.aw_addr >= kHungAddrBase);
            if (!wr_hung) wr_bursts++;
        }
        if (snap.w_hs) {
            if (!wr_hung) {
                uint64_t a = wr_addr + uint64_t(wr_beat) * 8ULL;
                for (int b = 0; b < 8; ++b) {
                    if (((snap.w_strb >> b) & 1u) && (a + b < mem.size())) {
                        mem[a + b] = static_cast<uint8_t>((snap.w_data >> (b * 8)) & 0xFFu);
                    }
                }
            }
            if (snap.w_last) {
                wr_active = false;
                if (!wr_hung) {
                    b_delays.push_back(enable_contention ? (4 + int(rng() % 12)) : 1);
                }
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

// =============================================================================
// 2. Simulated E-DDC 512B EDID Slave (0x30 segment + 0x50 EEPROM + Stuck-SDA)
// =============================================================================
struct SimEddcSlave {
    uint8_t mem[512];
    bool support_seg_addr = true;
    uint8_t seg_ptr = 0;
    uint8_t cur_offset = 0;
    std::vector<uint8_t> seg_writes;

    // Stuck-SDA fault injection
    bool stuck_sda_low = false;
    int  recover_scl_pulses = 0;
    bool recover_saw_stop = false;
    bool recover_sda_oe_violation = false;

    bool prev_scl = true;
    bool prev_sda = true;
    enum State { IDLE, ADDR, SEG_DATA, EDID_OFF, EDID_RD } st = IDLE;
    int bit_idx = 0;
    uint8_t shift = 0;
    bool in_ack = false;
    bool ack_drive_low = false;
    bool rdata_drive_low = false;
    uint8_t tx_byte = 0xFF;

    SimEddcSlave() {
        for (int i = 0; i < 512; ++i) {
            mem[i] = static_cast<uint8_t>((i * 53 + (i >> 8) * 0xA5 + 0x1D) & 0xFF);
        }
        // Standard VESA EDID 1.4 8-byte header at Segment 0 offset 0
        const uint8_t hdr[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
        for (int i = 0; i < 8; ++i) mem[i] = hdr[i];
        // CEA-861 extension tag at Segment 0 offset 128 and Segment 1 offset 0
        mem[128] = 0x02; mem[129] = 0x03;
        mem[256] = 0x02; mem[257] = 0x03;
    }

    void step(bool m_scl_oe, bool m_sda_oe, bool &scl_line, bool &sda_line) {
        bool scl = !m_scl_oe;

        if (stuck_sda_low) {
            if (!prev_scl && scl) {
                if (m_sda_oe) recover_sda_oe_violation = true;
                recover_scl_pulses++;
                if (recover_scl_pulses >= 9) {
                    stuck_sda_low = false;
                }
            }
            bool sda = false;
            prev_scl = scl;
            prev_sda = sda;
            scl_line = scl;
            sda_line = sda;
            return;
        }

        bool slave_sda_low = ack_drive_low || rdata_drive_low;
        bool sda = (!m_sda_oe) && (!slave_sda_low);

        // START / STOP detection
        if (prev_scl && scl) {
            if (prev_sda && !sda) {
                st = ADDR;
                bit_idx = 0;
                shift = 0;
                in_ack = false;
                ack_drive_low = false;
                rdata_drive_low = false;
            } else if (!prev_sda && sda) {
                st = IDLE;
                in_ack = false;
                ack_drive_low = false;
                rdata_drive_low = false;
                seg_ptr = 0; // E-DDC spec: segment resets to 0 on STOP
                recover_saw_stop = true;
            }
        }

        // Rising edge of SCL: sample SDA
        if (!prev_scl && scl && st != IDLE) {
            if (st == ADDR || st == SEG_DATA || st == EDID_OFF) {
                if (bit_idx < 8) {
                    shift = static_cast<uint8_t>((shift << 1) | (sda ? 1 : 0));
                    bit_idx++;
                } else if (in_ack) {
                    bit_idx = 0;
                }
            } else if (st == EDID_RD) {
                if (bit_idx < 8) {
                    bit_idx++;
                } else if (in_ack) {
                    bool master_ack = !sda;
                    bit_idx = 0;
                    if (master_ack) {
                        cur_offset = static_cast<uint8_t>(cur_offset + 1);
                        int full_idx = (int(seg_ptr) * 256 + int(cur_offset)) & 511;
                        tx_byte = mem[full_idx];
                    } else {
                        st = IDLE;
                        in_ack = false;
                    }
                }
            }
        }

        // Falling edge of SCL: drive ACK or data
        if (prev_scl && !scl && st != IDLE) {
            ack_drive_low = false;
            rdata_drive_low = false;
            if (st == ADDR) {
                if (bit_idx == 8) {
                    uint8_t addr7 = shift >> 1;
                    bool is_rd = (shift & 1u) != 0;
                    if (addr7 == 0x30 && !is_rd && support_seg_addr) {
                        ack_drive_low = true;
                        in_ack = true;
                    } else if (addr7 == 0x50) {
                        ack_drive_low = true;
                        in_ack = true;
                        if (is_rd) {
                            int full_idx = (int(seg_ptr) * 256 + int(cur_offset)) & 511;
                            tx_byte = mem[full_idx];
                        }
                    } else {
                        st = IDLE;
                    }
                } else if (in_ack) {
                    in_ack = false;
                    uint8_t addr7 = shift >> 1;
                    bool is_rd = (shift & 1u) != 0;
                    if (addr7 == 0x30) {
                        st = SEG_DATA;
                    } else if (addr7 == 0x50 && is_rd) {
                        st = EDID_RD;
                        rdata_drive_low = ((tx_byte & 0x80u) == 0);
                    } else {
                        st = EDID_OFF;
                    }
                }
            } else if (st == SEG_DATA) {
                if (bit_idx == 8) {
                    seg_ptr = shift;
                    seg_writes.push_back(shift);
                    ack_drive_low = true;
                    in_ack = true;
                } else if (in_ack) {
                    in_ack = false;
                }
            } else if (st == EDID_OFF) {
                if (bit_idx == 8) {
                    cur_offset = shift;
                    ack_drive_low = true;
                    in_ack = true;
                } else if (in_ack) {
                    in_ack = false;
                }
            } else if (st == EDID_RD) {
                if (bit_idx < 8) {
                    in_ack = false;
                    rdata_drive_low = (((tx_byte >> (7 - bit_idx)) & 1u) == 0);
                } else {
                    in_ack = true;
                    rdata_drive_low = false;
                }
            }
        }

        slave_sda_low = ack_drive_low || rdata_drive_low;
        sda = (!m_sda_oe) && (!slave_sda_low);
        prev_scl = scl;
        prev_sda = sda;
        scl_line = scl;
        sda_line = sda;
    }
};

// =============================================================================
// 3. Simulated External HDMI TX Bridge DPI Receiver (clk_pix domain)
// =============================================================================
struct CapturedFrame {
    std::vector<std::pair<uint32_t, uint32_t>> data; // (dpi_data_hi, dpi_data_lo)
    uint32_t hs_cycles   = 0;
    uint32_t vs_cycles   = 0;
    uint32_t ddr_ones    = 0;
    uint32_t pclk_inv_1s = 0;
};

struct DpiHdmiRx {
    uint8_t de_pol = 1;
    uint8_t hs_pol = 1;
    uint8_t vs_pol = 1;
    bool    prev_vs_act = false;
    CapturedFrame cur;
    std::deque<CapturedFrame> frames;

    void clear(uint8_t de_p = 1, uint8_t hs_p = 1, uint8_t vs_p = 1) {
        de_pol = de_p;
        hs_pol = hs_p;
        vs_pol = vs_p;
        prev_vs_act = false;
        cur = CapturedFrame{};
        frames.clear();
    }

    void on_pix_posedge(const Vnicodc_soc_macro *top) {
        bool de_act = (top->dpi_de    == de_pol);
        bool hs_act = (top->dpi_hsync == hs_pol);
        bool vs_act = (top->dpi_vsync == vs_pol);

        if (de_act) {
            cur.data.push_back({top->dpi_data_hi, top->dpi_data_lo});
            if (top->dpi_ddr_mode) cur.ddr_ones++;
            if (top->dpi_pclk_inv) cur.pclk_inv_1s++;
        }
        if (hs_act) cur.hs_cycles++;
        if (vs_act) cur.vs_cycles++;

        // Commit completed frame on VSYNC rising edge (when active pixels were seen)
        if (!prev_vs_act && vs_act && !cur.data.empty()) {
            frames.push_back(std::move(cur));
            cur = CapturedFrame{};
        }
        prev_vs_act = vs_act;
    }
};

// =============================================================================
// 4. Dual-Clock Asynchronous SoC Harness (160 MHz core <-> 74.25/148.5 MHz pix)
// =============================================================================
struct TimingParams {
    uint16_t h_act, h_fp, h_sync, h_bp;
    uint16_t v_act, v_fp, v_sync, v_bp;
    uint8_t  hs_pol = 1, vs_pol = 1, de_pol = 1;
};

struct SocHarness {
    Vnicodc_soc_macro *top;
    ContendedSocMemory mem;
    SimEddcSlave       eddc;
    DpiHdmiRx          hdmi_rx;

    // Async clock scheduler in picoseconds
    uint64_t core_half_ps = 3125; // 160 MHz (6250 ps period)
    uint64_t pix_half_ps  = 6734; // 74.25 MHz (13468 ps period)
    uint64_t t_core       = 3125;
    uint64_t t_pix        = 6734;
    bool     core_lvl     = false;
    bool     pix_lvl      = false;
    uint64_t core_cycles  = 0;
    uint64_t pix_cycles   = 0;

    explicit SocHarness(Vnicodc_soc_macro *t) : top(t) {}

    void set_pix_clock_mhz(double mhz) {
        pix_half_ps = static_cast<uint64_t>(500000.0 / mhz);
    }

    // Advance one full clk_core cycle (falling + rising edge) while advancing
    // any interleaved clk_pix edges in true picosecond order!
    void tick_core() {
        bool did_core_rise = false;
        while (!did_core_rise) {
            if (t_core <= t_pix) {
                core_lvl = !core_lvl;
                if (!core_lvl) {
                    // Falling edge of clk_core: drive AXI slave outputs & evaluate
                    mem.pre_edge(top);
                    top->clk_core = 0;
                    top->eval();
                    bool scl = true, sda = true;
                    eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                    top->i2c_scl_in = scl;
                    top->i2c_sda_in = sda;
                    top->eval();
                    mem.sample_pre_edge(top);
                } else {
                    // Rising edge of clk_core
                    top->clk_core = 1;
                    top->eval();
                    mem.post_edge();
                    bool scl = true, sda = true;
                    eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                    top->i2c_scl_in = scl;
                    top->i2c_sda_in = sda;
                    top->eval();
                    core_cycles++;
                    did_core_rise = true;
                }
                t_core += core_half_ps;
            } else {
                pix_lvl = !pix_lvl;
                top->clk_pix = pix_lvl ? 1 : 0;
                top->eval();
                if (pix_lvl) {
                    pix_cycles++;
                    hdmi_rx.on_pix_posedge(top);
                }
                t_pix += pix_half_ps;
            }
        }
    }

    void reset() {
        top->clk_core       = 0;
        top->clk_pix        = 0;
        top->arst_n         = 0;
        top->dft_scan_mode  = 0;
        top->dft_mbist_en   = 0;
        top->s_axil_awvalid = 0;
        top->s_axil_awaddr  = 0;
        top->s_axil_wvalid  = 0;
        top->s_axil_wdata   = 0;
        top->s_axil_wstrb   = 0xFu;
        top->s_axil_bready  = 1;
        top->s_axil_arvalid = 0;
        top->s_axil_araddr  = 0;
        top->s_axil_rready  = 1;
        top->i2c_scl_in     = 1;
        top->i2c_sda_in     = 1;
        top->hpd_in         = 0;
        top->eval();

        mem.reset_state();
        hdmi_rx.clear();
        core_lvl = false;
        pix_lvl  = false;
        t_core   = core_half_ps;
        t_pix    = pix_half_ps;

        for (int i = 0; i < 12; ++i) tick_core();
        top->arst_n = 1;
        for (int i = 0; i < 16; ++i) tick_core();
        hdmi_rx.clear();
    }

    void reg_wr(uint32_t addr, uint32_t data, uint8_t strb = 0xFu) {
        top->s_axil_awvalid = 1;
        top->s_axil_awaddr  = addr & 0xFFFFu;
        top->s_axil_wvalid  = 1;
        top->s_axil_wdata   = data;
        top->s_axil_wstrb   = strb;
        top->s_axil_bready  = 1;
        bool aw_done = false, w_done = false;
        for (int g = 0; g < 100; ++g) {
            bool aw_will = top->s_axil_awvalid && top->s_axil_awready;
            bool w_will  = top->s_axil_wvalid  && top->s_axil_wready;
            // Drive setup before posedge inside tick_core
            bool did_rise = false;
            while (!did_rise) {
                if (t_core <= t_pix) {
                    core_lvl = !core_lvl;
                    if (!core_lvl) {
                        mem.pre_edge(top);
                        top->clk_core = 0;
                        top->eval();
                        bool scl = true, sda = true;
                        eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                        top->i2c_scl_in = scl; top->i2c_sda_in = sda;
                        top->eval();
                        mem.sample_pre_edge(top);
                        aw_will = top->s_axil_awvalid && top->s_axil_awready;
                        w_will  = top->s_axil_wvalid  && top->s_axil_wready;
                    } else {
                        top->clk_core = 1;
                        top->eval();
                        mem.post_edge();
                        bool scl = true, sda = true;
                        eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                        top->i2c_scl_in = scl; top->i2c_sda_in = sda;
                        top->eval();
                        core_cycles++;
                        did_rise = true;
                    }
                    t_core += core_half_ps;
                } else {
                    pix_lvl = !pix_lvl;
                    top->clk_pix = pix_lvl ? 1 : 0;
                    top->eval();
                    if (pix_lvl) {
                        pix_cycles++;
                        hdmi_rx.on_pix_posedge(top);
                    }
                    t_pix += pix_half_ps;
                }
            }
            if (aw_will) { aw_done = true; top->s_axil_awvalid = 0; }
            if (w_will)  { w_done  = true; top->s_axil_wvalid  = 0; }
            if (aw_done && w_done && top->s_axil_bvalid) {
                // Consume B response on next edge
                tick_core();
                break;
            }
        }
        top->s_axil_awvalid = 0;
        top->s_axil_wvalid  = 0;
    }

    uint32_t reg_rd(uint32_t addr) {
        top->s_axil_arvalid = 1;
        top->s_axil_araddr  = addr & 0xFFFFu;
        top->s_axil_rready  = 1;
        uint32_t val = 0;
        bool ar_done = false;
        for (int g = 0; g < 100; ++g) {
            bool ar_will = false;
            bool did_rise = false;
            while (!did_rise) {
                if (t_core <= t_pix) {
                    core_lvl = !core_lvl;
                    if (!core_lvl) {
                        mem.pre_edge(top);
                        top->clk_core = 0;
                        top->eval();
                        bool scl = true, sda = true;
                        eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                        top->i2c_scl_in = scl; top->i2c_sda_in = sda;
                        top->eval();
                        mem.sample_pre_edge(top);
                        ar_will = top->s_axil_arvalid && top->s_axil_arready;
                    } else {
                        top->clk_core = 1;
                        top->eval();
                        mem.post_edge();
                        bool scl = true, sda = true;
                        eddc.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
                        top->i2c_scl_in = scl; top->i2c_sda_in = sda;
                        top->eval();
                        core_cycles++;
                        did_rise = true;
                    }
                    t_core += core_half_ps;
                } else {
                    pix_lvl = !pix_lvl;
                    top->clk_pix = pix_lvl ? 1 : 0;
                    top->eval();
                    if (pix_lvl) {
                        pix_cycles++;
                        hdmi_rx.on_pix_posedge(top);
                    }
                    t_pix += pix_half_ps;
                }
            }
            if (ar_will) { ar_done = true; top->s_axil_arvalid = 0; }
            if (ar_done && top->s_axil_rvalid) {
                val = top->s_axil_rdata;
                tick_core(); // handshake R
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
        reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_IDX, (1u << 31) | (0u << 12));
        for (uint32_t ph = 0; ph < 64; ++ph)
            for (uint32_t t = 0; t < 8; ++t)
                reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_DATA, uint16_t(sc.h_coeffs[ph][t]));
        reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_IDX, (1u << 31) | (1u << 12));
        for (uint32_t ph = 0; ph < 64; ++ph)
            for (uint32_t t = 0; t < 4; ++t)
                reg_wr(p2 + NICODC_PLANE_OFF_SCALER_COEFF_DATA, uint16_t(sc.v_coeffs[ph][t]));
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
            for (int c = 0; c < 3; ++c)
                reg_wr(base + NICODC_PLANE_OFF_CSC_COEFF0 + (r * 3 + c) * 4, uint16_t(p.csc.coeff[r][c]));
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

    void program_timing_and_dpi(const TimingParams &tm, uint32_t dpi_mode, bool pclk_inv = false) {
        reg_wr(NICODC_CRTC0_H_ACTIVE, tm.h_act);
        reg_wr(NICODC_CRTC0_H_FP,     tm.h_fp);
        reg_wr(NICODC_CRTC0_H_SYNC,   tm.h_sync);
        reg_wr(NICODC_CRTC0_H_BP,     tm.h_bp);
        reg_wr(NICODC_CRTC0_V_ACTIVE, tm.v_act);
        reg_wr(NICODC_CRTC0_V_FP,     tm.v_fp);
        reg_wr(NICODC_CRTC0_V_SYNC,   tm.v_sync);
        reg_wr(NICODC_CRTC0_V_BP,     tm.v_bp);
        reg_wr(NICODC_CRTC0_POLARITY,
               (uint32_t(tm.de_pol) << 2) | (uint32_t(tm.vs_pol) << 1) | uint32_t(tm.hs_pol));
        uint32_t dpi_ctrl = 1u | ((dpi_mode & 3u) << 1) | (pclk_inv ? (1u << 3) : 0u);
        reg_wr(NICODC_QSFP_HDMI_PHY_DPI_CTRL, dpi_ctrl);
    }

    void program_crtc(const nicodc::CrtcConfig &crtc, const TimingParams &tm,
                      uint64_t wb_addr, uint32_t wb_pitch, uint32_t seq, bool enable_crtc = true) {
        reg_wr(NICODC_CRTC0_H_ACTIVE, tm.h_act);
        reg_wr(NICODC_CRTC0_H_FP,     tm.h_fp);
        reg_wr(NICODC_CRTC0_H_SYNC,   tm.h_sync);
        reg_wr(NICODC_CRTC0_H_BP,     tm.h_bp);
        reg_wr(NICODC_CRTC0_V_ACTIVE, tm.v_act);
        reg_wr(NICODC_CRTC0_V_FP,     tm.v_fp);
        reg_wr(NICODC_CRTC0_V_SYNC,   tm.v_sync);
        reg_wr(NICODC_CRTC0_V_BP,     tm.v_bp);
        reg_wr(NICODC_CRTC0_POLARITY,
               (uint32_t(tm.de_pol) << 2) | (uint32_t(tm.vs_pol) << 1) | uint32_t(tm.hs_pol));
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

        reg_wr(NICODC_WRITEBACK_WB_CTRL, crtc.wb_enabled ? 3u : 0u);
        reg_wr(NICODC_WRITEBACK_WB_FORMAT, static_cast<uint32_t>(crtc.wb_format));
        reg_wr(NICODC_WRITEBACK_WB_ADDR_LO, uint32_t(wb_addr & 0xFFFFFFFFULL));
        reg_wr(NICODC_WRITEBACK_WB_ADDR_HI, uint32_t((wb_addr >> 32) & 0xFFFFULL));
        reg_wr(NICODC_WRITEBACK_WB_PITCH, wb_pitch);
        reg_wr(NICODC_WRITEBACK_WB_STATUS, 0x6u);

        reg_wr(NICODC_CRTC0_COMMIT_SEQ, seq);
        reg_wr(NICODC_CRTC0_CTRL,
               (enable_crtc ? 1u : 0u) |
               (static_cast<uint32_t>(crtc.dither.out_bpc) << 4) |
               (crtc.wb_enabled ? (1u << 8) : 0u));
    }

    // Wait for a real physical VBLANK IRQ pulse (clears sticky VBLANK bit)
    bool wait_vblank_irq(int max_core_cycles = 400000) {
        for (int c = 0; c < max_core_cycles; ++c) {
            tick_core();
            if ((c % 16) == 0) {
                uint32_t ist = reg_rd(NICODC_GLOBAL_IRQ_STATUS);
                if (ist & NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK) {
                    reg_wr(NICODC_GLOBAL_IRQ_STATUS, NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK);
                    return true;
                }
            }
        }
        return false;
    }

    // Verify a captured DPI frame bit-for-bit against nicodc::render_frame()
    static bool verify_dpi_frame(const char *tag,
                                 const CapturedFrame &cap,
                                 const nicodc::FrameOutput &gold,
                                 const TimingParams &tm,
                                 uint32_t dpi_mode,
                                 bool exp_pclk_inv) {
        const size_t exp_px = size_t(tm.h_act) * size_t(tm.v_act);
        if (cap.data.size() != exp_px) {
            fprintf(stderr, "FAIL [%s]: DPI captured %zu active pixels, expected %zu (%ux%u)\n",
                    tag, cap.data.size(), exp_px, tm.h_act, tm.v_act);
            return false;
        }
        const uint32_t exp_ddr = (dpi_mode != 0) ? uint32_t(exp_px) : 0u;
        if (cap.ddr_ones != exp_ddr) {
            fprintf(stderr, "FAIL [%s]: dpi_ddr_mode active count=%u exp=%u\n", tag, cap.ddr_ones, exp_ddr);
            return false;
        }
        const uint32_t exp_inv = exp_pclk_inv ? uint32_t(exp_px) : 0u;
        if (cap.pclk_inv_1s != exp_inv) {
            fprintf(stderr, "FAIL [%s]: dpi_pclk_inv active count=%u exp=%u\n", tag, cap.pclk_inv_1s, exp_inv);
            return false;
        }

        for (uint32_t y = 0; y < tm.v_act; ++y) {
            for (uint32_t x = 0; x < tm.h_act; ++x) {
                size_t idx = size_t(y) * tm.h_act + x;
                uint32_t gpx = gold.writeback_pixels[idx];
                uint8_t r = (gpx >> 16) & 0xFFu;
                uint8_t g = (gpx >> 8)  & 0xFFu;
                uint8_t b =  gpx        & 0xFFu;
                uint32_t hi = cap.data[idx].first;
                uint32_t lo = cap.data[idx].second;

                if (dpi_mode == NICODC_DPI_MODE_RGB24_SDR) {
                    uint32_t exp = (uint32_t(r) << 16) | (uint32_t(g) << 8) | uint32_t(b);
                    if (hi != exp || lo != exp) {
                        fprintf(stderr, "FAIL [%s] RGB24_SDR (%u,%u): got hi=0x%06x lo=0x%06x exp=0x%06x\n",
                                tag, x, y, hi, lo, exp);
                        return false;
                    }
                } else if (dpi_mode == NICODC_DPI_MODE_RGB12_DDR) {
                    uint32_t exp_hi = (uint32_t(r) << 4) | (uint32_t(g) >> 4);
                    uint32_t exp_lo = (uint32_t(g & 0x0Fu) << 8) | uint32_t(b);
                    if (hi != exp_hi || lo != exp_lo) {
                        fprintf(stderr, "FAIL [%s] RGB12_DDR (%u,%u): got hi=0x%03x lo=0x%03x exp=0x%03x/0x%03x\n",
                                tag, x, y, hi, lo, exp_hi, exp_lo);
                        return false;
                    }
                } else if (dpi_mode == NICODC_DPI_MODE_YUV422_16_DDR) {
                    uint8_t y0, cb0, cr0;
                    rgb_to_bt709(r, g, b, y0, cb0, cr0);
                    if ((x & 1u) == 0) {
                        uint8_t y1 = y0, cb1 = cb0, cr1 = cr0;
                        uint8_t cba = cb0, cra = cr0;
                        if (x + 1 < tm.h_act) {
                            uint32_t gpx1 = gold.writeback_pixels[idx + 1];
                            rgb_to_bt709((gpx1 >> 16) & 0xFFu, (gpx1 >> 8) & 0xFFu, gpx1 & 0xFFu, y1, cb1, cr1);
                            cba = static_cast<uint8_t>((int(cb0) + int(cb1) + 1) >> 1);
                            cra = static_cast<uint8_t>((int(cr0) + int(cr1) + 1) >> 1);
                        }
                        uint32_t exp_hi = (uint32_t(y0) << 8) | cba;
                        uint32_t exp_lo = (uint32_t(y1) << 8) | cra;
                        if (hi != exp_hi || lo != exp_lo) {
                            fprintf(stderr, "FAIL [%s] YUV422 even (%u,%u): got hi=0x%04x lo=0x%04x exp=0x%04x/0x%04x\n",
                                    tag, x, y, hi, lo, exp_hi, exp_lo);
                            return false;
                        }
                    } else {
                        uint32_t gpxp = gold.writeback_pixels[idx - 1];
                        uint8_t yp, cbp, crp;
                        rgb_to_bt709((gpxp >> 16) & 0xFFu, (gpxp >> 8) & 0xFFu, gpxp & 0xFFu, yp, cbp, crp);
                        uint8_t cra = static_cast<uint8_t>((int(crp) + int(cr0) + 1) >> 1);
                        uint32_t exp_w = (uint32_t(y0) << 8) | cra;
                        if (hi != exp_w || lo != exp_w) {
                            fprintf(stderr, "FAIL [%s] YUV422 odd (%u,%u): got hi=0x%04x lo=0x%04x exp=0x%04x\n",
                                    tag, x, y, hi, lo, exp_w);
                            return false;
                        }
                    }
                }
            }
        }
        return true;
    }
};

// =============================================================================
// Shared Scenario 3: DDC/E-DDC 256B + 9-Clock Bus Recovery + HPD IRQ
// =============================================================================
bool run_scenario3_ddc_hpd(SocHarness &h) {
    printf("[SCENARIO 3] DDC/E-DDC 256B EDID + Segment 1 + 9-Clock Bus Recovery + HPD IRQ...\n");
    h.reset();

    // 3a. HPD Hotplug debounce & IRQ verification
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE,
             NICODC_GLOBAL_IRQ_STATUS_HPD_CHANGE_MASK | NICODC_GLOBAL_IRQ_STATUS_I2C_DONE_MASK);

    uint32_t pst0 = h.reg_rd(NICODC_QSFP_HDMI_PHY_PHY_STATUS);
    if (pst0 & NICODC_QSFP_HDMI_PHY_PHY_STATUS_HPD_DEBOUNCED_MASK) {
        fprintf(stderr, "FAIL [S3]: HPD_DEBOUNCED should be 0 before hotplug (0x%08x)\n", pst0);
        return false;
    }

    // Assert HPD high; wait > HPD_DEBOUNCE_CYC (8 in sim)
    h.top->hpd_in = 1;
    for (int i = 0; i < 30; ++i) h.tick_core();

    uint32_t pst1 = h.reg_rd(NICODC_QSFP_HDMI_PHY_PHY_STATUS);
    uint32_t ist1 = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
    if (!(pst1 & NICODC_QSFP_HDMI_PHY_PHY_STATUS_HPD_DEBOUNCED_MASK) ||
        !(pst1 & NICODC_QSFP_HDMI_PHY_PHY_STATUS_LINK_UP_MASK) ||
        !(ist1 & NICODC_GLOBAL_IRQ_STATUS_HPD_CHANGE_MASK) || !h.top->irq) {
        fprintf(stderr, "FAIL [S3]: HPD hotplug failed (phy_stat=0x%08x ist=0x%08x irq=%d)\n",
                pst1, ist1, h.top->irq);
        return false;
    }
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, NICODC_GLOBAL_IRQ_STATUS_HPD_CHANGE_MASK);

    // Helper: perform 4-byte E-DDC read via nicodc_soc_macro CSRs
    auto eddc_read4 = [&](uint8_t seg, uint8_t off, uint32_t &out_word) -> bool {
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, NICODC_GLOBAL_IRQ_STATUS_I2C_DONE_MASK);
        // NBYTES=4 [14:12], SEG_EN=1 [8], SEG_PTR=seg [7:0]
        h.reg_wr(NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG, (4u << 12) | (1u << 8) | uint32_t(seg));
        // REG_ADDR_BYTES=1 [9:8] -> OP_RD_REG, SLAVE_ADDR=0x50 [6:0]
        h.reg_wr(NICODC_QSFP_HDMI_PHY_I2C_ADDR, (1u << 8) | 0x50u);
        h.reg_wr(NICODC_QSFP_HDMI_PHY_I2C_REG, off);
        // START=1 [0], RW_DIR=1 (read) [1], STOP_EN=1 [2]
        h.reg_wr(NICODC_QSFP_HDMI_PHY_I2C_CTRL, 0x07u);

        bool done = false;
        for (int g = 0; g < 8000; ++g) {
            h.tick_core();
            if ((g % 16) == 0) {
                uint32_t st = h.reg_rd(NICODC_QSFP_HDMI_PHY_I2C_STAT);
                if (!(st & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK) &&
                    (st & NICODC_QSFP_HDMI_PHY_I2C_STAT_DONE_MASK)) {
                    if ((st & NICODC_QSFP_HDMI_PHY_I2C_STAT_NACK_MASK) ||
                        !(st & NICODC_QSFP_HDMI_PHY_I2C_STAT_RX_VALID_MASK)) {
                        fprintf(stderr, "FAIL [S3]: I2C read error seg=%u off=%u stat=0x%08x\n", seg, off, st);
                        return false;
                    }
                    done = true;
                    break;
                }
            }
        }
        if (!done) {
            fprintf(stderr, "FAIL [S3]: I2C read timeout seg=%u off=%u\n", seg, off);
            return false;
        }
        uint32_t ist = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
        if (!(ist & NICODC_GLOBAL_IRQ_STATUS_I2C_DONE_MASK)) {
            fprintf(stderr, "FAIL [S3]: I2C_DONE IRQ bit not set\n");
            return false;
        }
        out_word = h.reg_rd(NICODC_QSFP_HDMI_PHY_I2C_RDATA);
        return true;
    };

    // 3b. Read entire 256B EDID (Segment 0: 0..255) + verify Segment 1 (E-DDC 0x30 segment pointer)
    h.eddc.seg_writes.clear();
    for (int off = 0; off < 256; off += 4) {
        uint32_t w = 0;
        if (!eddc_read4(0, static_cast<uint8_t>(off), w)) return false;
        for (int b = 0; b < 4; ++b) {
            uint8_t got = static_cast<uint8_t>((w >> (b * 8)) & 0xFFu);
            uint8_t exp = h.eddc.mem[off + b];
            if (got != exp) {
                fprintf(stderr, "FAIL [S3]: EDID seg0 off=%d got=0x%02x exp=0x%02x\n", off + b, got, exp);
                return false;
            }
        }
    }
    // Also read 16 bytes from Segment 1 to prove E-DDC 0x30 segment switching works end-to-end
    for (int off = 0; off < 16; off += 4) {
        uint32_t w = 0;
        if (!eddc_read4(1, static_cast<uint8_t>(off), w)) return false;
        for (int b = 0; b < 4; ++b) {
            uint8_t got = static_cast<uint8_t>((w >> (b * 8)) & 0xFFu);
            uint8_t exp = h.eddc.mem[256 + off + b];
            if (got != exp) {
                fprintf(stderr, "FAIL [S3]: EDID seg1 off=%d got=0x%02x exp=0x%02x\n", off + b, got, exp);
                return false;
            }
        }
    }
    if (h.eddc.seg_writes.size() != 68 || h.eddc.seg_writes[0] != 0 || h.eddc.seg_writes[64] != 1) {
        fprintf(stderr, "FAIL [S3]: E-DDC 0x30 segment write count unexpected (%zu)\n", h.eddc.seg_writes.size());
        return false;
    }

    // 3c. Inject stuck-SDA fault -> trigger DPI_CTRL.BUS_RECOVER -> confirm 9-clk recovery & clean EDID read
    h.eddc.stuck_sda_low = true;
    h.eddc.recover_scl_pulses = 0;
    h.eddc.recover_saw_stop = false;
    h.eddc.recover_sda_oe_violation = false;
    for (int i = 0; i < 10; ++i) h.tick_core();

    // Trigger DPI_CTRL.BUS_RECOVER (bit 8) while preserving DPI_EN=1
    h.reg_wr(NICODC_QSFP_HDMI_PHY_DPI_CTRL, NICODC_QSFP_HDMI_PHY_DPI_CTRL_BUS_RECOVER_MASK | 1u);

    // Wait for recovery transaction to finish (I2C_STAT.BUSY == 0)
    bool rec_done = false;
    for (int g = 0; g < 4000; ++g) {
        h.tick_core();
        if ((g % 16) == 0) {
            uint32_t st = h.reg_rd(NICODC_QSFP_HDMI_PHY_I2C_STAT);
            if (!(st & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK) && !h.eddc.stuck_sda_low) {
                rec_done = true;
                break;
            }
        }
    }
    if (!rec_done || h.eddc.stuck_sda_low || h.eddc.recover_scl_pulses != 9 ||
        !h.eddc.recover_saw_stop || h.eddc.recover_sda_oe_violation) {
        fprintf(stderr, "FAIL [S3]: 9-clock bus recovery failed (done=%d stuck=%d pulses=%d stop=%d sda_viol=%d)\n",
                int(rec_done), int(h.eddc.stuck_sda_low), h.eddc.recover_scl_pulses,
                int(h.eddc.recover_saw_stop), int(h.eddc.recover_sda_oe_violation));
        return false;
    }

    // Read EDID header (first 8 bytes) cleanly after recovery!
    uint32_t w0 = 0, w1 = 0;
    if (!eddc_read4(0, 0, w0) || !eddc_read4(0, 4, w1)) return false;
    if (w0 != 0xFFFFFF00u || w1 != 0x00FFFFFFu) {
        fprintf(stderr, "FAIL [S3]: post-recovery EDID header mismatch (0x%08x 0x%08x)\n", w0, w1);
        return false;
    }

    printf("  PASS [S3]: HPD IRQ + 256B EDID seg0 + seg1 E-DDC (68 seg0x30 writes) + 9-clk SDA recovery + post-recovery EDID PASS!\n");
    return true;
}

// =============================================================================
// Shared Scenario 4: Bus Watchdog + AXI SLVERR Recovery (No Deadlock!)
// =============================================================================
bool run_scenario4_wdog_recovery(SocHarness &h) {
    printf("[SCENARIO 4] Bus Watchdog Timeout + AXI SLVERR + Clean Next-Frame Recovery...\n");
    h.reset();
    h.set_pix_clock_mhz(74.25);
    h.mem.enable_contention = true;
    h.mem.reset_stats();

    const uint32_t W = 24, H = 12;
    const TimingParams tm{W, 6, 4, 6, H, 4, 2, 6, 1, 1, 1};

    // Prepare valid recovery framebuffer in shared SoC RAM
    std::vector<uint8_t> fb_good(W * 4 * H, 0);
    std::mt19937 rng(0x543210ABu);
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) {
            uint32_t px = (rng() & 0x00FFFFFFu) | 0xFF000000u;
            std::memcpy(fb_good.data() + (y * W + x) * 4, &px, 4);
        }
    const uint64_t a_good = 0x010000ULL;
    h.mem.write_bytes(a_good, fb_good.data(), fb_good.size());

    // Configure short watchdog timeout: 2^8 = 256 core cycles (> 120 max normal DRAM latency!), enabled
    h.reg_wr(NICODC_CHIP_SYS_WDOG_CTRL, (8u << 16) | 1u);
    h.reg_wr(kSocBusGuardCtrlReg, (1u << 8) | 15u); // clear WDOG_CNT, burst cap=15
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    h.reg_wr(NICODC_GLOBAL_BUS_ERR_STATUS, 0xFFu);
    h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE,
             NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK |
             NICODC_GLOBAL_IRQ_STATUS_BUS_ERR_MASK |
             NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK);

    // Program timing first with CRTC disabled so pixel domain locks onto custom timing
    h.program_timing_and_dpi(tm, NICODC_DPI_MODE_RGB24_SDR, false);
    h.reg_wr(NICODC_CRTC0_CTRL, 0u);
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
    for (int i = 0; i < 40; ++i) h.tick_core();

    // Point Plane 0 at HUNG address region (0xF000_0000) -> bus never returns RVALID!
    nicodc::PlaneConfig p_hung{};
    p_hung.enabled = true; p_hung.id = 0; p_hung.format = nicodc::PixelFormat::XRGB8888;
    p_hung.src_w = W; p_hung.src_h = H; p_hung.dst_w = W; p_hung.dst_h = H;
    p_hung.zpos = 0; p_hung.plane_alpha = 255; p_hung.blend_mode = nicodc::BlendMode::None;
    p_hung.fb0_pitch = W * 4;

    nicodc::CrtcConfig crtc{};
    crtc.width = W; crtc.height = H; crtc.wb_enabled = false;

    h.program_plane(0, p_hung, kHungAddrBase, 0);
    h.program_crtc(crtc, tm, 0, W * 4, 40, true);
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // APPLY + IMMEDIATE

    // Wait until BOTH WDOG_TIMEOUT and BUS_ERR fire!
    bool got_wdog = false;
    uint32_t ist = 0, ber = 0;
    for (int g = 0; g < 60000; ++g) {
        h.tick_core();
        if ((g % 32) == 0) {
            ist = h.reg_rd(NICODC_GLOBAL_IRQ_STATUS);
            ber = h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS);
            if ((ist & NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK) &&
                (ist & NICODC_GLOBAL_IRQ_STATUS_BUS_ERR_MASK)) {
                got_wdog = true;
                break;
            }
        }
    }
    if (!got_wdog || !(ber & NICODC_GLOBAL_BUS_ERR_STATUS_WDOG_ERR_MASK) ||
        !(ber & NICODC_GLOBAL_BUS_ERR_STATUS_RD_ERR_MASK) ||
        ((ber & NICODC_GLOBAL_BUS_ERR_STATUS_ERR_PLANE_MASK) >> 4) != 1u || !h.top->irq) {
        fprintf(stderr, "FAIL [S4]: Watchdog/BUS_ERR not latched (got=%d ist=0x%08x ber=0x%08x irq=%d)\n",
                int(got_wdog), ist, ber, h.top->irq);
        return false;
    }

    uint32_t rst_stat = h.reg_rd(NICODC_CRU_RST_STATUS);
    uint32_t guard_st = h.reg_rd(kSocBusGuardCtrlReg);
    uint32_t wdog_cnt = (guard_st >> 16) & 0xFFFFu;
    if (!(rst_stat & NICODC_CRU_RST_STATUS_WDOG_CAUSE_MASK) || wdog_cnt == 0) {
        fprintf(stderr, "FAIL [S4]: SoC CSR watchdog telemetry missing (rst_stat=0x%08x wdog_cnt=%u)\n",
                rst_stat, wdog_cnt);
        return false;
    }

    // Reprogram Plane 0 to valid framebuffer & stage deferred commit on next VBLANK (proving core NOT deadlocked!)
    // Keep watchdog at 256 cycles so any in-flight hung burst finishes quickly while healthy bursts (<=120 cyc) pass!
    nicodc::PlaneConfig p_good = p_hung;
    p_good.fb0 = fb_good.data();
    p_good.fb0_size = fb_good.size();
    h.program_plane(0, p_good, a_good, 0);
    h.reg_wr(NICODC_CRTC0_COMMIT_SEQ, 41);
    h.reg_wr(NICODC_CRTC0_COMMIT, 1u); // VBLANK-deferred APPLY!

    // Wait for atomic switch to seq=41 on real physical VBLANK!
    bool flipped = false;
    for (int g = 0; g < 150000; ++g) {
        h.tick_core();
        if ((g % 64) == 0) {
            if (h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ) == 41u) {
                flipped = true;
                break;
            }
        }
    }
    if (!flipped) {
        fprintf(stderr, "FAIL [S4]: Core deadlocked or failed to reach VBLANK flip to seq=41 (act_seq=%u)\n",
                h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ));
        return false;
    }

    // Wait for the aborted hung frame to finish draining through core & DPI FIFO (2 VBLANKs)
    if (!h.wait_vblank_irq(200000) || !h.wait_vblank_irq(200000)) {
        fprintf(stderr, "FAIL [S4]: Timed out draining aborted frame after watchdog recovery\n");
        return false;
    }
    // Restore default watchdog timeout (2^15) and clear sticky errors/IRQs for the clean frame
    h.reg_wr(NICODC_CHIP_SYS_WDOG_CTRL, (15u << 16) | 1u);
    h.reg_wr(NICODC_GLOBAL_BUS_ERR_STATUS, 0xFFu);
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    h.hdmi_rx.clear(tm.de_pol, tm.hs_pol, tm.vs_pol);

    // Wait for next clean frame to scan out completely on DPI!
    if (!h.wait_vblank_irq(200000)) {
        fprintf(stderr, "FAIL [S4]: Timed out waiting for clean recovered frame VBLANK\n");
        return false;
    }
    uint32_t crc_r = h.reg_rd(NICODC_CRTC0_CRC_R);
    uint32_t crc_g = h.reg_rd(NICODC_CRTC0_CRC_G);
    uint32_t crc_b = h.reg_rd(NICODC_CRTC0_CRC_B);
    uint32_t ber_after = h.reg_rd(NICODC_GLOBAL_BUS_ERR_STATUS);
    // Wait until HDMI TX bridge sees VSYNC end of frame
    for (int g = 0; g < 20000 && h.hdmi_rx.frames.empty(); ++g) h.tick_core();
    if (h.hdmi_rx.frames.empty()) {
        fprintf(stderr, "FAIL [S4]: No DPI frame captured after watchdog recovery\n");
        return false;
    }

    nicodc::CrtcConfig crtc_gold = crtc;
    crtc_gold.wb_enabled = true;
    crtc_gold.wb_format = nicodc::WritebackFormat::XRGB8888;
    nicodc::FrameOutput gold = nicodc::render_frame(crtc_gold, {p_good});

    if (ber_after != 0u) {
        fprintf(stderr, "FAIL [S4]: Spurious bus error during recovered frame (ber=0x%08x)\n", ber_after);
        return false;
    }
    if (crc_r != gold.crc.r || crc_g != gold.crc.g || crc_b != gold.crc.b) {
        fprintf(stderr, "FAIL [S4]: Recovered frame CRC mismatch! HW=%08x/%08x/%08x GOLD=%08x/%08x/%08x\n",
                crc_r, crc_g, crc_b, gold.crc.r, gold.crc.g, gold.crc.b);
        return false;
    }
    if (!SocHarness::verify_dpi_frame("S4_Recovered", h.hdmi_rx.frames.back(), gold, tm,
                                      NICODC_DPI_MODE_RGB24_SDR, false)) {
        return false;
    }

    printf("  PASS [S4]: Watchdog fired (wdog_cnt=%u, BUS_ERR+WDOG_TIMEOUT), zero deadlock, recovered frame 100%% bit-exact (CRC=%08x/%08x/%08x)!\n",
           wdog_cnt, crc_r, crc_g, crc_b);
    return true;
}

// =============================================================================
// Shared Scenario 5: DFT Scan Mode & MBIST Smoke + Clean Recovery
// =============================================================================
bool run_scenario5_dft_smoke(SocHarness &h) {
    printf("[SCENARIO 5] DFT Scan Mode & MBIST Smoke + Reset Propagation & Clean Recovery...\n");
    h.reset();
    h.set_pix_clock_mhz(74.25);

    // 5a. Assert dft_scan_mode=1 and dft_mbist_en=1 with arst_n=1 -> check DFT_STATUS.SCAN_ACTIVE
    h.top->dft_scan_mode = 1;
    h.top->dft_mbist_en  = 1;
    for (int i = 0; i < 6; ++i) h.tick_core();

    uint32_t dft_st = h.reg_rd(NICODC_CHIP_SYS_DFT_STATUS);
    if (!(dft_st & NICODC_CHIP_SYS_DFT_STATUS_SCAN_ACTIVE_MASK)) {
        fprintf(stderr, "FAIL [S5]: CHIP_SYS.DFT_STATUS.SCAN_ACTIVE not set (0x%08x)\n", dft_st);
        return false;
    }

    // 5b. Assert arst_n=0 while dft_scan_mode=1 -> reset synchronizer bypass must assert immediately!
    h.top->arst_n = 0;
    h.top->eval();
    for (int i = 0; i < 4; ++i) h.tick_core();
    if (h.top->irq != 0 || h.top->dpi_de != 0 || h.top->s_axil_bvalid != 0 || h.top->s_axil_rvalid != 0) {
        fprintf(stderr, "FAIL [S5]: Reset failed to propagate cleanly in dft_scan_mode\n");
        return false;
    }

    // 5c. Exit DFT scan & MBIST, release arst_n cleanly
    h.top->dft_scan_mode = 0;
    h.top->dft_mbist_en  = 0;
    for (int i = 0; i < 6; ++i) h.tick_core();
    h.top->arst_n = 1;
    for (int i = 0; i < 16; ++i) h.tick_core();

    uint32_t dft_st_post = h.reg_rd(NICODC_CHIP_SYS_DFT_STATUS);
    uint32_t chip_id     = h.reg_rd(NICODC_CHIP_SYS_CHIP_ID);
    uint32_t core_id     = h.reg_rd(NICODC_GLOBAL_ID);
    if ((dft_st_post & NICODC_CHIP_SYS_DFT_STATUS_SCAN_ACTIVE_MASK) ||
        chip_id != 0x4E493535u || core_id != 0x4E444330u) {
        fprintf(stderr, "FAIL [S5]: Post-DFT identity/status mismatch (dft=0x%08x chip=0x%08x core=0x%08x)\n",
                dft_st_post, chip_id, core_id);
        return false;
    }

    // 5d. Run a clean post-DFT scanout frame (ColorBars pattern + DPI capture) to verify full recovery
    const uint32_t W = 20, H = 10;
    const TimingParams tm{W, 4, 4, 4, H, 3, 2, 4, 1, 1, 1};
    nicodc::CrtcConfig crtc{};
    crtc.width = W; crtc.height = H;
    crtc.pattern_enabled = true;
    crtc.pattern_mode = nicodc::PatternMode::ColorBars;

    h.program_timing_and_dpi(tm, NICODC_DPI_MODE_RGB24_SDR, false);
    h.reg_wr(NICODC_CRTC0_CTRL, 0u);
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
    for (int i = 0; i < 40; ++i) h.tick_core();

    // Stage shadow regs BEFORE waiting for VBLANK so LUT/CSR writes never consume VBLANK time
    h.program_crtc(crtc, tm, 0, W * 4, 50, true);
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    if (!h.wait_vblank_irq(100000)) {
        fprintf(stderr, "FAIL [S5]: Pre-enable VBLANK timeout\n");
        return false;
    }
    h.hdmi_rx.clear(tm.de_pol, tm.hs_pol, tm.vs_pol);
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u);

    if (!h.wait_vblank_irq(150000)) {
        fprintf(stderr, "FAIL [S5]: Post-DFT frame VBLANK timeout\n");
        return false;
    }
    for (int g = 0; g < 20000 && h.hdmi_rx.frames.empty(); ++g) h.tick_core();
    if (h.hdmi_rx.frames.empty()) {
        fprintf(stderr, "FAIL [S5]: No DPI frame captured post-DFT\n");
        return false;
    }

    nicodc::CrtcConfig crtc_gold = crtc;
    crtc_gold.wb_enabled = true;
    crtc_gold.wb_format = nicodc::WritebackFormat::XRGB8888;
    nicodc::FrameOutput gold = nicodc::render_frame(crtc_gold, {});
    if (!SocHarness::verify_dpi_frame("S5_PostDFT", h.hdmi_rx.frames.back(), gold, tm,
                                      NICODC_DPI_MODE_RGB24_SDR, false)) {
        return false;
    }

    printf("  PASS [S5]: DFT scan_mode/mbist_en reset bypass & post-DFT scanout 100%% bit-exact PASS!\n");
    return true;
}

#ifdef NICODC_TB_MPW_BASIC
// =============================================================================
// Scenario 1: MPW_BASIC Direct System Memory Scanout (All 3 DPI Modes!)
// =============================================================================
bool run_scenario1_mpw_basic(SocHarness &h) {
    printf("[SCENARIO 1] MPW_BASIC Direct SysMem Scanout (P0+Cursor + CRTC LUT/CTM + Non-Mult4 + 3 DPI Modes)...\n");
    h.reset();

    // Verify MPW_BASIC SoC macro identity & capabilities
    uint32_t id      = h.reg_rd(NICODC_GLOBAL_ID);
    uint32_t caps    = h.reg_rd(NICODC_GLOBAL_CAPS);
    uint32_t chip_id = h.reg_rd(NICODC_CHIP_SYS_CHIP_ID);
    uint32_t pll_st  = h.reg_rd(NICODC_CRU_PLL_STATUS);
    uint32_t dma_id  = h.reg_rd(NICODC_SG_DMA_DMA_ID);

    // MPW_BASIC in nicodc_soc_macro:
    // NUM_CRTCS=1, NUM_PLANES=2, PPC=1, HAS_T64K=1, HAS_SCALER=0, HAS_WB=1, HAS_CRC=1,
    // HAS_QSFP=0, HAS_DPI=1, HAS_LOCAL_VRAM=0, HAS_SYS_DIRECT=1, HAS_PLANE_LUT=0, HAS_T64K_LB=0, PROFILE_ID=1
    const uint32_t exp_caps =
        (1u << 0) | (2u << 4) | (1u << 8) | (1u << 12) | (1u << 14) | (1u << 15) |
        (1u << 17) | (1u << 19) | (1u << 22);
    if (id != 0x4E444330u || caps != exp_caps || chip_id != 0x4E493535u ||
        pll_st != 0x33u || dma_id != 0u) {
        fprintf(stderr, "FAIL [S1]: ID/CAPS mismatch id=0x%08x caps=0x%08x(exp 0x%08x) chip=0x%08x pll=0x%x dma=0x%x\n",
                id, caps, exp_caps, chip_id, pll_st, dma_id);
        return false;
    }

    // Custom non-multiple-of-4 timing: 53x23 active (odd width & odd height!)
    // Horizontal blanking sized so 148.5 MHz pix_clk vs 160 MHz core_clk sustains 10-120 cyc DRAM spikes
    const uint32_t W = 53, H = 23;
    const TimingParams tm{W, 24, 16, 28, H, 4, 2, 8, 1, 1, 1}; // h_tot=121, v_tot=37, vblank=14 lines

    std::mt19937 rng(0x55AA1234u);
    const uint32_t p0_pitch = 224; // non-trivial stride > 53*4
    std::vector<uint8_t> fb_p0(p0_pitch * H, 0);
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) {
            uint32_t px = rng();
            std::memcpy(fb_p0.data() + y * p0_pitch + x * 4, &px, 4);
        }

    const uint32_t CW = 13, CH = 11, cpitch = 56;
    std::vector<uint8_t> fb_cur(cpitch * CH, 0);
    for (auto &b : fb_cur) b = uint8_t(rng());

    const uint64_t a_p0 = 0x020000ULL, a_cur = 0x040000ULL;
    h.mem.write_bytes(a_p0,  fb_p0.data(),  fb_p0.size());
    h.mem.write_bytes(a_cur, fb_cur.data(), fb_cur.size());

    nicodc::PlaneConfig p0{};
    p0.enabled = true; p0.id = 0; p0.format = nicodc::PixelFormat::ARGB8888;
    p0.modifier = nicodc::LayoutModifier::Linear;
    p0.src_w = W; p0.src_h = H; p0.dst_w = W; p0.dst_h = H;
    p0.zpos = 0; p0.plane_alpha = 230; p0.blend_mode = nicodc::BlendMode::Coverage;
    p0.fb0 = fb_p0.data(); p0.fb0_size = fb_p0.size(); p0.fb0_pitch = p0_pitch;

    nicodc::PlaneConfig p1{};
    p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::ARGB8888;
    p1.modifier = nicodc::LayoutModifier::Linear;
    p1.src_w = CW; p1.src_h = CH; p1.dst_x = -3; p1.dst_y = 5; p1.dst_w = CW; p1.dst_h = CH;
    p1.zpos = 1; p1.plane_alpha = 210; p1.blend_mode = nicodc::BlendMode::Premultiplied;
    p1.fb0 = fb_cur.data(); p1.fb0_size = fb_cur.size(); p1.fb0_pitch = cpitch;

    nicodc::CrtcConfig crtc{};
    crtc.width = W; crtc.height = H;
    crtc.bg_r10 = 100; crtc.bg_g10 = 250; crtc.bg_b10 = 600;
    crtc.degamma = nicodc::make_identity_lut(true);
    crtc.ctm.enabled = true;
    crtc.ctm.coeff = {{{3900, 200, 0}, {0, 4096, -120}, {150, 0, 3950}}};
    crtc.gamma.enabled = true;
    for (uint32_t i = 0; i < 256; ++i) {
        crtc.gamma.r[i] = uint16_t(std::min<uint32_t>(4095u, i * 16u + 5u));
        crtc.gamma.g[i] = uint16_t(nicodc::expand_8_to_12(i));
        crtc.gamma.b[i] = uint16_t(std::min<uint32_t>(4095u, (255u - i) * 16u));
    }
    crtc.dither.enabled = true;
    crtc.dither.out_bpc = nicodc::OutBpc::Bpc8;
    crtc.wb_enabled = false;

    // Golden reference (with virtual XRGB8888 writeback enabled to extract exact post-dither 8b RGB!)
    nicodc::CrtcConfig crtc_gold = crtc;
    crtc_gold.wb_enabled = true;
    crtc_gold.wb_format = nicodc::WritebackFormat::XRGB8888;
    nicodc::FrameOutput gold = nicodc::render_frame(crtc_gold, {p0, p1});

    struct ModeCase {
        const char *name;
        uint32_t    dpi_mode;
        double      pix_mhz;
        bool        pclk_inv;
    };
    const ModeCase cases[] = {
        {"MPW_RGB24_SDR@74.25MHz",     NICODC_DPI_MODE_RGB24_SDR,     74.25, false},
        {"MPW_RGB12_DDR@148.5MHz",     NICODC_DPI_MODE_RGB12_DDR,    148.50, true },
        {"MPW_YUV422_16_DDR@74.25MHz", NICODC_DPI_MODE_YUV422_16_DDR, 74.25, false},
    };

    for (int ci = 0; ci < 3; ++ci) {
        const auto &mc = cases[ci];
        h.reset();
        h.set_pix_clock_mhz(mc.pix_mhz);
        h.mem.enable_contention = true;
        h.mem.reset_stats();

        // Enable urgent boost on shared SoC bus & enable VBLANK + UNDERFLOW IRQs
        h.reg_wr(NICODC_SG_DMA_MEM_ROUTE_CFG, 0x13u);
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE, NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK);

        // Step 1: Program custom timing & DPI mode with CRTC disabled so pixel timing gen locks
        h.program_timing_and_dpi(tm, mc.dpi_mode, mc.pclk_inv);
        h.reg_wr(NICODC_CRTC0_CTRL, 0u);
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
        for (int i = 0; i < 40; ++i) h.tick_core();

        // Step 2: Program all plane/CRTC shadow registers & 256-entry LUTs FIRST while CRTC is off
        h.program_plane(0, p0, a_p0, 0);
        h.program_plane(1, p1, a_cur, 0);
        h.program_crtc(crtc, tm, 0, W * 4, uint32_t(10 + ci), true);

        // Step 3: Wait for real physical VBLANK start, then issue single COMMIT so VBLANK
        // prefills the async DPI FIFO under 10-120 cycle shared-memory contention -> ZERO underrun!
        h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
        if (!h.wait_vblank_irq(150000)) {
            fprintf(stderr, "FAIL [%s]: Pre-enable VBLANK timeout\n", mc.name);
            return false;
        }
        h.hdmi_rx.clear(tm.de_pol, tm.hs_pol, tm.vs_pol);
        h.mem.reset_stats();
        h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // APPLY + IMMEDIATE right at VBLANK start

        // Step 4: Wait for real physical VBLANK IRQ at end of active frame!
        if (!h.wait_vblank_irq(300000)) {
            fprintf(stderr, "FAIL [%s]: Timed out waiting for physical VBLANK IRQ\n", mc.name);
            return false;
        }
        uint32_t uf_cnt = h.reg_rd(NICODC_CRTC0_UNDERFLOW_CNT);
        uint32_t crc_r  = h.reg_rd(NICODC_CRTC0_CRC_R);
        uint32_t crc_g  = h.reg_rd(NICODC_CRTC0_CRC_G);
        uint32_t crc_b  = h.reg_rd(NICODC_CRTC0_CRC_B);
        uint32_t act_sq = h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ);
        // Wait until VSYNC closes the captured frame in external HDMI TX receiver
        for (int g = 0; g < 30000 && h.hdmi_rx.frames.empty(); ++g) h.tick_core();
        if (h.hdmi_rx.frames.empty()) {
            fprintf(stderr, "FAIL [%s]: HDMI TX bridge did not capture a complete frame\n", mc.name);
            return false;
        }

        if (uf_cnt != 0u) {
            fprintf(stderr, "FAIL [%s]: Underrun detected under contention! UNDERFLOW_CNT=%u\n", mc.name, uf_cnt);
            return false;
        }
        if (h.mem.max_arlen_seen > 15u) {
            fprintf(stderr, "FAIL [%s]: AXI burst guard cap violated! max_arlen=%u > 15\n", mc.name, h.mem.max_arlen_seen);
            return false;
        }
        if (act_sq != uint32_t(10 + ci) ||
            crc_r != gold.crc.r || crc_g != gold.crc.g || crc_b != gold.crc.b) {
            fprintf(stderr, "FAIL [%s]: CRC/seq mismatch (seq=%u, HW=%08x/%08x/%08x, GOLD=%08x/%08x/%08x)\n",
                    mc.name, act_sq, crc_r, crc_g, crc_b, gold.crc.r, gold.crc.g, gold.crc.b);
            return false;
        }
        if (!SocHarness::verify_dpi_frame(mc.name, h.hdmi_rx.frames.front(), gold, tm,
                                          mc.dpi_mode, mc.pclk_inv)) {
            return false;
        }

        double avg_lat = h.mem.rd_bursts ? (double(h.mem.sum_rd_lat) / double(h.mem.rd_bursts)) : 0.0;
        printf("  PASS [%s]: %ux%u bit-exact vs golden, UF=0, bursts=%u, max_arlen=%u, lat=%u..%u(avg %.1f), cpu_stalls=%u, CRC=%08x/%08x/%08x\n",
               mc.name, W, H, h.mem.rd_bursts, h.mem.max_arlen_seen,
               h.mem.min_rd_lat_seen, h.mem.max_rd_lat_seen, avg_lat,
               h.mem.cpu_stall_cycles, crc_r, crc_g, crc_b);
    }
    return true;
}

#else
// =============================================================================
// Scenario 2: FULL SoC Macro Direct Scanout (4 Planes + WB + CRC32 + VBLANK Page Flip)
// =============================================================================
bool run_scenario2_full_profile(SocHarness &h) {
    printf("[SCENARIO 2] FULL SoC Macro Direct Scanout (4 Planes: t64k+Overlay+NV12 Scaled+Cursor + WB + CRC32 + Physical VBLANK Page-Flip)...\n");
    h.reset();
    h.set_pix_clock_mhz(74.25);
    h.mem.enable_contention = true;
    h.mem.reset_stats();

    // Verify FULL profile CAPS
    uint32_t id   = h.reg_rd(NICODC_GLOBAL_ID);
    uint32_t caps = h.reg_rd(NICODC_GLOBAL_CAPS);
    const uint32_t exp_caps =
        (1u << 0) | (4u << 4) | (1u << 8) | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15) |
        (1u << 17) | (1u << 19) | (1u << 20) | (1u << 21) | (0u << 22);
    if (id != 0x4E444330u || caps != exp_caps) {
        fprintf(stderr, "FAIL [S2]: FULL ID/CAPS mismatch id=0x%08x caps=0x%08x exp=0x%08x\n",
                id, caps, exp_caps);
        return false;
    }

    const uint32_t W = 40, H = 24;
    const TimingParams tm{W, 20, 12, 20, H, 6, 3, 10, 1, 1, 1}; // generous blanking for 4-plane+WB contended prefetch
    std::mt19937 rng(0xF01150C2u);

    // Plane 0 Frame A & Frame B: t64k tiled ARGB8888 (exercises HAS_T64K_LINEBUF=1!)
    std::vector<uint8_t> fb_p0_a(65536, 0), fb_p0_b(65536, 0);
    for (uint32_t y = 0; y < H; ++y) {
        for (uint32_t x = 0; x < W; ++x) {
            uint32_t pxa = rng();
            uint32_t pxb = rng();
            uint64_t off = nicodc::t64k_2d_offset(x, y, W, H, 4);
            std::memcpy(fb_p0_a.data() + off, &pxa, 4);
            std::memcpy(fb_p0_b.data() + off, &pxb, 4);
        }
    }

    // Plane 1: Overlay XBGR8888 linear (zpos=2 -> ABOVE Plane 2)
    std::vector<uint8_t> fb_p1(20 * 4 * 12);
    for (auto &b : fb_p1) b = uint8_t(rng());

    // Plane 2: NV12 16x10 -> 32x20 (2x bilinear polyphase scaler + BT.709 limited CSC + Plane LUT/CTM, zpos=1)
    const uint32_t SW = 16, SH = 10, DW = 32, DH = 20;
    std::vector<uint8_t> fb_y(SW * SH), fb_uv(SW * (SH / 2));
    for (size_t i = 0; i < fb_y.size(); ++i)  fb_y[i]  = uint8_t(16 + (rng() % 220));
    for (size_t i = 0; i < fb_uv.size(); ++i) fb_uv[i] = uint8_t(16 + (rng() % 225));

    // Plane 3: Cursor ARGB2101010 (zpos=3, partially clipped at top-left!)
    std::vector<uint8_t> fb_p3(12 * 4 * 12);
    for (auto &b : fb_p3) b = uint8_t(rng());

    const uint64_t a_p0a = 0x020000ULL, a_p0b = 0x040000ULL;
    const uint64_t a_p1  = 0x060000ULL, a_y   = 0x070000ULL, a_uv = 0x078000ULL;
    const uint64_t a_p3  = 0x080000ULL, a_wb  = 0x100000ULL;
    h.mem.write_bytes(a_p0a, fb_p0_a.data(), fb_p0_a.size());
    h.mem.write_bytes(a_p0b, fb_p0_b.data(), fb_p0_b.size());
    h.mem.write_bytes(a_p1,  fb_p1.data(),   fb_p1.size());
    h.mem.write_bytes(a_y,   fb_y.data(),    fb_y.size());
    h.mem.write_bytes(a_uv,  fb_uv.data(),   fb_uv.size());
    h.mem.write_bytes(a_p3,  fb_p3.data(),   fb_p3.size());

    nicodc::PlaneConfig p0a{};
    p0a.enabled = true; p0a.id = 0; p0a.format = nicodc::PixelFormat::ARGB8888;
    p0a.modifier = nicodc::LayoutModifier::T64K;
    p0a.src_w = W; p0a.src_h = H; p0a.dst_w = W; p0a.dst_h = H;
    p0a.zpos = 0; p0a.plane_alpha = 220; p0a.blend_mode = nicodc::BlendMode::Coverage;
    p0a.fb0 = fb_p0_a.data(); p0a.fb0_size = fb_p0_a.size();

    nicodc::PlaneConfig p0b = p0a;
    p0b.fb0 = fb_p0_b.data(); p0b.fb0_size = fb_p0_b.size();

    nicodc::PlaneConfig p1{};
    p1.enabled = true; p1.id = 1; p1.format = nicodc::PixelFormat::XBGR8888;
    p1.src_w = 20; p1.src_h = 12; p1.dst_x = 14; p1.dst_y = 6; p1.dst_w = 20; p1.dst_h = 12;
    p1.zpos = 2; p1.plane_alpha = 150; p1.blend_mode = nicodc::BlendMode::None;
    p1.fb0 = fb_p1.data(); p1.fb0_size = fb_p1.size(); p1.fb0_pitch = 20 * 4;

    nicodc::PlaneConfig p2{};
    p2.enabled = true; p2.id = 2; p2.format = nicodc::PixelFormat::NV12;
    p2.src_w = SW; p2.src_h = SH; p2.dst_x = 4; p2.dst_y = 2; p2.dst_w = DW; p2.dst_h = DH;
    p2.zpos = 1; p2.plane_alpha = 230; p2.blend_mode = nicodc::BlendMode::None;
    p2.fb0 = fb_y.data();  p2.fb0_size = fb_y.size();  p2.fb0_pitch = SW;
    p2.fb1 = fb_uv.data(); p2.fb1_size = fb_uv.size(); p2.fb1_pitch = SW;
    p2.csc = nicodc::make_bt709_limited_csc();
    p2.scaler = nicodc::make_bilinear_scaler(SW, SH, DW, DH);
    p2.degamma = nicodc::make_identity_lut(true);
    p2.ctm.enabled = true;
    p2.ctm.coeff = {{{3891, 205, 0}, {0, 4096, 0}, {102, -102, 4096}}};

    nicodc::PlaneConfig p3{};
    p3.enabled = true; p3.id = 3; p3.format = nicodc::PixelFormat::ARGB2101010;
    p3.src_w = 12; p3.src_h = 12; p3.dst_x = -2; p3.dst_y = -2; p3.dst_w = 12; p3.dst_h = 12;
    p3.zpos = 3; p3.plane_alpha = 255; p3.blend_mode = nicodc::BlendMode::Coverage;
    p3.fb0 = fb_p3.data(); p3.fb0_size = fb_p3.size(); p3.fb0_pitch = 12 * 4;

    nicodc::CrtcConfig crtc1{};
    crtc1.width = W; crtc1.height = H;
    crtc1.bg_r10 = 90; crtc1.bg_g10 = 180; crtc1.bg_b10 = 360;
    crtc1.wb_enabled = true;
    crtc1.wb_format = nicodc::WritebackFormat::XRGB8888;
    crtc1.dither.enabled = false;
    crtc1.dither.out_bpc = nicodc::OutBpc::Bpc8;

    nicodc::FrameOutput gold1 = nicodc::render_frame(crtc1, {p0a, p1, p2, p3});
    nicodc::FrameOutput gold2 = nicodc::render_frame(crtc1, {p0b, p1, p2, p3});

    // Enable urgent boost + VBLANK & WB_DONE IRQs
    h.reg_wr(NICODC_SG_DMA_MEM_ROUTE_CFG, 0x13u);
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    h.reg_wr(NICODC_GLOBAL_IRQ_ENABLE,
             NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK | NICODC_GLOBAL_IRQ_STATUS_WB_DONE_MASK);

    // Program timing first with CRTC disabled
    h.program_timing_and_dpi(tm, NICODC_DPI_MODE_RGB24_SDR, false);
    h.reg_wr(NICODC_CRTC0_CTRL, 0u);
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u);
    for (int i = 0; i < 40; ++i) h.tick_core();

    // Program all 4 planes, scaler coeffs, LUTs & CRTC shadow regs BEFORE waiting for VBLANK!
    h.program_plane(0, p0a, a_p0a, 0);
    h.program_plane(1, p1,  a_p1,  0);
    h.program_plane(2, p2,  a_y,   a_uv);
    h.program_plane(3, p3,  a_p3,  0);
    h.program_crtc(crtc1, tm, a_wb, W * 4, 20, true);

    // Wait for real physical VBLANK before issuing single COMMIT for Frame 1 (seq=20)
    h.reg_wr(NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);
    if (!h.wait_vblank_irq(150000)) {
        fprintf(stderr, "FAIL [S2]: Pre-enable VBLANK timeout\n");
        return false;
    }
    h.hdmi_rx.clear(tm.de_pol, tm.hs_pol, tm.vs_pol);
    h.mem.reset_stats();
    h.reg_wr(NICODC_CRTC0_COMMIT, 3u); // APPLY + IMMEDIATE (Frame 1, seq=20)

    // While Frame 1 is scanning out, stage Frame 2 page flip (swap P0 -> fb_p0_b, seq=21)
    // using VBLANK-DEFERRED APPLY (bit 0 only!) -> must NOT tear Frame 1!
    for (int i = 0; i < 200; ++i) h.tick_core();
    h.reg_wr(NICODC_PLANE0_FB_ADDR0_LO, uint32_t(a_p0b & 0xFFFFFFFFULL));
    h.reg_wr(NICODC_PLANE0_FB_ADDR0_HI, uint32_t((a_p0b >> 32) & 0xFFFFULL));
    h.reg_wr(NICODC_CRTC0_COMMIT_SEQ, 21);
    h.reg_wr(NICODC_CRTC0_COMMIT, 1u); // VBLANK-deferred APPLY!

    // Wait for Frame 1 real physical VBLANK IRQ!
    if (!h.wait_vblank_irq(500000)) {
        fprintf(stderr, "FAIL [S2]: Timed out waiting for Frame 1 physical VBLANK IRQ\n");
        return false;
    }
    uint32_t seq_after_f1 = h.reg_rd(NICODC_CRTC0_ACTIVE_SEQ);
    uint32_t c1_r = h.reg_rd(NICODC_CRTC0_CRC_R);
    uint32_t c1_g = h.reg_rd(NICODC_CRTC0_CRC_G);
    uint32_t c1_b = h.reg_rd(NICODC_CRTC0_CRC_B);
    uint32_t wbst = h.reg_rd(NICODC_WRITEBACK_WB_STATUS);
    // Wait until Frame 1 closes at VSYNC in external HDMI TX bridge
    for (int g = 0; g < 30000 && h.hdmi_rx.frames.size() < 1; ++g) h.tick_core();

    if (seq_after_f1 != 21u) {
        fprintf(stderr, "FAIL [S2]: Physical VBLANK did not atomically flip ACTIVE_SEQ to 21 (got %u)\n", seq_after_f1);
        return false;
    }
    if (c1_r != gold1.crc.r || c1_g != gold1.crc.g || c1_b != gold1.crc.b) {
        fprintf(stderr, "FAIL [S2]: Frame 1 CRC mismatch! HW=%08x/%08x/%08x GOLD=%08x/%08x/%08x\n",
                c1_r, c1_g, c1_b, gold1.crc.r, gold1.crc.g, gold1.crc.b);
        return false;
    }
    if (!(wbst & NICODC_WRITEBACK_WB_STATUS_DONE_MASK)) {
        fprintf(stderr, "FAIL [S2]: Frame 1 Writeback DONE not set (0x%08x)\n", wbst);
        return false;
    }
    // Verify Frame 1 Writeback buffer bit-for-bit in shared SoC RAM!
    for (uint32_t y = 0; y < H; ++y) {
        for (uint32_t x = 0; x < W; ++x) {
            uint32_t got = h.mem.read_u32(a_wb + uint64_t(y) * (W * 4) + x * 4u);
            uint32_t exp = gold1.writeback_pixels[size_t(y) * W + x];
            if (got != exp) {
                fprintf(stderr, "FAIL [S2]: Frame 1 WB mismatch at (%u,%u): got=0x%08x exp=0x%08x\n",
                        x, y, got, exp);
                return false;
            }
        }
    }
    if (h.hdmi_rx.frames.size() < 1 ||
        !SocHarness::verify_dpi_frame("S2_FULL_Frame1", h.hdmi_rx.frames[0], gold1, tm,
                                      NICODC_DPI_MODE_RGB24_SDR, false)) {
        return false;
    }

    // Now wait for Frame 2 (post-page-flip with fb_p0_b!) physical VBLANK IRQ!
    if (!h.wait_vblank_irq(500000)) {
        fprintf(stderr, "FAIL [S2]: Timed out waiting for Frame 2 physical VBLANK IRQ\n");
        return false;
    }
    for (int g = 0; g < 30000 && h.hdmi_rx.frames.size() < 2; ++g) h.tick_core();

    uint32_t c2_r = h.reg_rd(NICODC_CRTC0_CRC_R);
    uint32_t c2_g = h.reg_rd(NICODC_CRTC0_CRC_G);
    uint32_t c2_b = h.reg_rd(NICODC_CRTC0_CRC_B);
    uint32_t uf   = h.reg_rd(NICODC_CRTC0_UNDERFLOW_CNT);

    if (uf != 0u) {
        fprintf(stderr, "FAIL [S2]: Underrun during 4-plane contended scanout! UF=%u\n", uf);
        return false;
    }
    if (c2_r != gold2.crc.r || c2_g != gold2.crc.g || c2_b != gold2.crc.b) {
        fprintf(stderr, "FAIL [S2]: Frame 2 (page-flipped) CRC mismatch! HW=%08x/%08x/%08x GOLD=%08x/%08x/%08x\n",
                c2_r, c2_g, c2_b, gold2.crc.r, gold2.crc.g, gold2.crc.b);
        return false;
    }
    if (h.hdmi_rx.frames.size() < 2 ||
        !SocHarness::verify_dpi_frame("S2_FULL_Frame2_Flipped", h.hdmi_rx.frames[1], gold2, tm,
                                      NICODC_DPI_MODE_RGB24_SDR, false)) {
        return false;
    }

    double avg_lat = h.mem.rd_bursts ? (double(h.mem.sum_rd_lat) / double(h.mem.rd_bursts)) : 0.0;
    printf("  PASS [S2]: 4-plane FULL (t64k+Overlay+NV12_2xScale+Cursor) + WB + CRC32 + Physical VBLANK Page-Flip 100%% bit-exact!\n");
    printf("             UF=0, rd_bursts=%u, wr_bursts=%u, max_arlen=%u, lat=%u..%u(avg %.1f), F1_CRC=%08x/%08x/%08x, F2_CRC=%08x/%08x/%08x\n",
           h.mem.rd_bursts, h.mem.wr_bursts, h.mem.max_arlen_seen,
           h.mem.min_rd_lat_seen, h.mem.max_rd_lat_seen, avg_lat,
           c1_r, c1_g, c1_b, c2_r, c2_g, c2_b);
    return true;
}
#endif

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *top = new Vnicodc_soc_macro;
    SocHarness h(top);

#ifdef NICODC_TB_MPW_BASIC
    if (!run_scenario1_mpw_basic(h))      { delete top; return 1; }
#else
    if (!run_scenario2_full_profile(h))   { delete top; return 1; }
#endif
    if (!run_scenario3_ddc_hpd(h))        { delete top; return 1; }
    if (!run_scenario4_wdog_recovery(h))  { delete top; return 1; }
    if (!run_scenario5_dft_smoke(h))      { delete top; return 1; }

    delete top;
#ifdef NICODC_TB_MPW_BASIC
    printf("\nALL MPW_BASIC ASIC SoC MACRO END-TO-END SIGN-OFF SCENARIOS PASSED BIT-EXACT! (core_cyc=%llu, pix_cyc=%llu)\n",
           (unsigned long long)h.core_cycles, (unsigned long long)h.pix_cycles);
#else
    printf("\nALL FULL ASIC SoC MACRO END-TO-END SIGN-OFF SCENARIOS PASSED BIT-EXACT! (core_cyc=%llu, pix_cyc=%llu)\n",
           (unsigned long long)h.core_cycles, (unsigned long long)h.pix_cycles);
#endif
    return 0;
}
