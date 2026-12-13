// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_dpi_out.cpp
// Verilator verification suite for ICS55 55nm ASIC display/PHY/I2C modules:
//   Test 1: nicodc_i2c_master E-DDC 0x30 segment pointer write + 512B (2x256B) EDID readback
//           + legacy non-E-DDC monitor fallback (0x60 NACK on seg 0).
//   Test 2: nicodc_i2c_master 9-clock SDA bus recovery (stuck SDA slave -> 9 SCL pulses + STOP
//           -> bus recovered -> normal EDID read succeeds).
//   Test 3: nicodc_timing_gen_1p standalone verification:
//           custom non-mult-of-4 (77x29), VRR stretch & early commit exit, polarity inversion,
//           and full-frame 480p / 720p / 1080p exact active/sync/vblank counts.
//   Test 4: nicodc_dpi_out standalone verification:
//           RGB24_SDR, RGB12_DDR, YUV422_16_DDR (BT.709 primaries + 2-pixel chroma pair averaging
//           + odd line width edge case + polarity & pclk_inv).
//   Test 5: nicodc_dpi_bridge_1p async CDC (dc_clk 150 MHz -> pix_clk 74.25 MHz / 148.5 MHz)
//           under -DNICODC_SIM_RAND_SRAM:
//           fallback bars, SOF frame-lock with stale-pixel drain, non-mult-of-4 live scanout in
//           all 3 DPI modes, real vblank_pulse_dc / in_vblank_dc / cur_line_dc / tx_frame_cnt_dc,
//           plus async MCP mode switches (480p -> 720p -> 1080p).
//   Test 6: Upgraded 4p nicodc_disp_bridge async CDC verification under -DNICODC_SIM_RAND_SRAM.

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vnicodc_dpi_tb_wrap.h"
#include "verilated.h"

double sc_time_stamp() { return 0.0; }

namespace {

// Reference BT.709 limited-range RGB -> YCbCr (exact integer model matching RTL)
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

// E-DDC I2C slave model supporting 7'h30 segment pointer + 7'h50 512B EEPROM + stuck-SDA fault injection
struct SimEddcSlave {
    uint8_t mem[512];
    bool support_seg_addr = true;
    uint8_t seg_ptr = 0;
    uint8_t cur_offset = 0;
    std::vector<uint8_t> seg_writes;

    // Stuck-SDA fault injection state
    bool stuck_sda_low = false;
    bool stuck_scl_low = false;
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
            mem[i] = static_cast<uint8_t>((i * 37 + (i >> 8) * 0x5A + 0x11) & 0xFF);
        }
        // Standard EDID header at segment 0 offset 0
        const uint8_t hdr[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
        for (int i = 0; i < 8; ++i) mem[i] = hdr[i];
        // CEA-861 tag at segment 1 offset 0
        mem[256] = 0x02;
        mem[257] = 0x03;
    }

    void step(bool m_scl_oe, bool m_sda_oe, bool &scl_line, bool &sda_line) {
        bool scl = (!m_scl_oe) && (!stuck_scl_low);

        // If stuck holding SDA low, count SCL rising edges with SDA released by master
        if (stuck_sda_low) {
            if (!prev_scl && scl) {
                if (m_sda_oe) recover_sda_oe_violation = true;
                recover_scl_pulses++;
                if (recover_scl_pulses >= 9) {
                    stuck_sda_low = false; // slave releases SDA on 9th clock!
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

        // Detect START / STOP while SCL high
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
                seg_ptr = 0; // Per VESA E-DDC: segment pointer auto-resets to 0 on STOP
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

        // Falling edge of SCL: drive ACK or read data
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

struct TimingMode {
    const char *name;
    uint16_t h_act, h_fp, h_sync, h_bp;
    uint16_t v_act, v_fp, v_sync, v_bp;
    uint8_t  hs_pol, vs_pol, de_pol;
};

static inline uint32_t gen_test_pixel(int x, int y, int frame) {
    uint8_t r = static_cast<uint8_t>((x * 5 + frame * 17 + 13) & 0xFF);
    uint8_t g = static_cast<uint8_t>((y * 7 + x * 3 + 41) & 0xFF);
    uint8_t b = static_cast<uint8_t>(((x ^ y) * 9 + frame * 31 + 7) & 0xFF);
    return (uint32_t(r) << 16) | (uint32_t(g) << 8) | uint32_t(b);
}

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *top = new Vnicodc_dpi_tb_wrap;

    // Initialize all clocks & resets to safe inactive values
    top->i2c_clk = 0; top->i2c_rst_n = 0;
    top->tg_clk  = 0; top->tg_rst_n  = 0;
    top->do_clk  = 0; top->do_rst_n  = 0;
    top->br_dc_clk = 0; top->br_dc_rst_n = 0;
    top->br_pix_clk = 0; top->br_pix_rst_n = 0;
    top->b4_dc_clk = 0; top->b4_dc_rst_n = 0;
    top->b4_tx_clk = 0; top->b4_tx_rst_n = 0;
    top->eval();

    // =========================================================================
    // TEST 1: nicodc_i2c_master E-DDC 0x30 segment write + 512B EDID readback
    // =========================================================================
    printf("[TEST 1] I2C E-DDC 0x30 segment write + 2x256B EDID readback + legacy fallback...\n");
    {
        SimEddcSlave slave;
        auto tick_i2c = [&]() {
            bool scl = true, sda = true;
            top->i2c_clk = 0; top->eval();
            slave.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
            top->i2c_scl_in = scl; top->i2c_sda_in = sda;
            top->i2c_clk = 1; top->eval();
            slave.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
            top->i2c_scl_in = scl; top->i2c_sda_in = sda;
        };

        top->i2c_rst_n = 0;
        top->i2c_start = 0;
        top->i2c_recover_pulse = 0;
        top->i2c_scl_in = 1;
        top->i2c_sda_in = 1;
        for (int i = 0; i < 8; ++i) tick_i2c();
        top->i2c_rst_n = 1;
        for (int i = 0; i < 4; ++i) tick_i2c();

        // Read all 512 bytes across Segment 0 (256B) and Segment 1 (256B) in 4-byte bursts
        for (int seg = 0; seg < 2; ++seg) {
            for (int off = 0; off < 256; off += 4) {
                top->i2c_op       = 2; // OP_RD_REG
                top->i2c_addr     = 0x50;
                top->i2c_reg_addr = static_cast<uint8_t>(off);
                top->i2c_nrd      = 4;
                top->i2c_nwr      = 0;
                top->i2c_wdata    = 0;
                top->i2c_seg_en   = 1;
                top->i2c_seg_ptr  = static_cast<uint8_t>(seg);
                top->i2c_start    = 1;
                tick_i2c();
                top->i2c_start    = 0;

                int guard = 0;
                while (top->i2c_busy && guard < 10000) { tick_i2c(); guard++; }
                if (top->i2c_busy || top->i2c_timeout || top->i2c_acks != 0xF) {
                    fprintf(stderr, "FAIL: E-DDC seg=%d off=%d busy=%u to=%u acks=0x%x\n",
                            seg, off, top->i2c_busy, top->i2c_timeout, top->i2c_acks);
                    return 1;
                }
                for (int b = 0; b < 4; ++b) {
                    uint8_t got = static_cast<uint8_t>((top->i2c_rdata >> (b * 8)) & 0xFFu);
                    uint8_t exp = slave.mem[seg * 256 + off + b];
                    if (got != exp) {
                        fprintf(stderr, "FAIL: E-DDC data mismatch seg=%d off=%d got=0x%02x exp=0x%02x\n",
                                seg, off + b, got, exp);
                        return 1;
                    }
                }
            }
        }
        if (slave.seg_writes.size() != 128 || slave.seg_writes[0] != 0 || slave.seg_writes[64] != 1) {
            fprintf(stderr, "FAIL: E-DDC 0x30 segment write log unexpected (count=%zu)\n",
                    slave.seg_writes.size());
            return 1;
        }

        // Legacy non-E-DDC monitor (NACKs 0x60 for seg_ptr=0): should still read EDID header!
        slave.support_seg_addr = false;
        top->i2c_op       = 2;
        top->i2c_addr     = 0x50;
        top->i2c_reg_addr = 0x00;
        top->i2c_nrd      = 4;
        top->i2c_seg_en   = 1;
        top->i2c_seg_ptr  = 0;
        top->i2c_start    = 1;
        tick_i2c();
        top->i2c_start    = 0;
        int guard = 0;
        while (top->i2c_busy && guard < 10000) { tick_i2c(); guard++; }
        if (top->i2c_busy || top->i2c_timeout || top->i2c_rdata != 0xFFFFFF00u || top->i2c_acks != 0x7) {
            fprintf(stderr, "FAIL: legacy seg0 fallback mismatch busy=%u to=%u acks=0x%x rdata=0x%08x\n",
                    top->i2c_busy, top->i2c_timeout, top->i2c_acks, top->i2c_rdata);
            return 1;
        }
        printf("  PASS: E-DDC 0x30 segment write (128 txns, 512B seg0+seg1 bit-exact) + legacy seg0 fallback PASS!\n");
    }

    // =========================================================================
    // TEST 2: nicodc_i2c_master 9-clock SDA bus recovery
    // =========================================================================
    printf("[TEST 2] I2C 9-clock SDA bus recovery after stuck bus & timeout...\n");
    {
        SimEddcSlave slave;
        auto tick_i2c = [&]() {
            bool scl = true, sda = true;
            top->i2c_clk = 0; top->eval();
            slave.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
            top->i2c_scl_in = scl; top->i2c_sda_in = sda;
            top->i2c_clk = 1; top->eval();
            slave.step(top->i2c_scl_oe, top->i2c_sda_oe, scl, sda);
            top->i2c_scl_in = scl; top->i2c_sda_in = sda;
        };

        top->i2c_rst_n = 0;
        top->i2c_start = 0;
        top->i2c_recover_pulse = 0;
        for (int i = 0; i < 6; ++i) tick_i2c();
        top->i2c_rst_n = 1;
        for (int i = 0; i < 4; ++i) tick_i2c();

        // First force a timeout by holding SCL low (clock-stretch hang)
        slave.stuck_scl_low = true;
        top->i2c_op = 2; top->i2c_addr = 0x50; top->i2c_reg_addr = 0; top->i2c_nrd = 4; top->i2c_seg_en = 0;
        top->i2c_start = 1; tick_i2c(); top->i2c_start = 0;
        int guard = 0;
        while (top->i2c_busy && guard < 10000) { tick_i2c(); guard++; }
        if (!top->i2c_timeout) {
            fprintf(stderr, "FAIL: expected watchdog timeout when SCL held low\n");
            return 1;
        }
        // Release SCL, now inject stuck SDA low (slave stuck mid-byte)
        slave.stuck_scl_low = false;
        slave.stuck_sda_low = true;
        slave.recover_scl_pulses = 0;
        slave.recover_saw_stop = false;
        slave.recover_sda_oe_violation = false;
        for (int i = 0; i < 8; ++i) tick_i2c();

        // Trigger 9-clock recovery right after timeout!
        top->i2c_recover_pulse = 1;
        tick_i2c();
        top->i2c_recover_pulse = 0;

        guard = 0;
        while (top->i2c_busy && guard < 5000) { tick_i2c(); guard++; }
        if (top->i2c_busy || top->i2c_timeout || slave.stuck_sda_low ||
            slave.recover_scl_pulses != 9 || !slave.recover_saw_stop || slave.recover_sda_oe_violation) {
            fprintf(stderr, "FAIL: 9-clk recovery failed: busy=%u to=%u stuck=%d pulses=%d stop=%d sda_viol=%d\n",
                    top->i2c_busy, top->i2c_timeout, int(slave.stuck_sda_low),
                    slave.recover_scl_pulses, int(slave.recover_saw_stop), int(slave.recover_sda_oe_violation));
            return 1;
        }

        // Verify normal EDID read now works cleanly after recovery
        top->i2c_op = 2; top->i2c_addr = 0x50; top->i2c_reg_addr = 0; top->i2c_nrd = 4; top->i2c_seg_en = 0;
        top->i2c_start = 1; tick_i2c(); top->i2c_start = 0;
        guard = 0;
        while (top->i2c_busy && guard < 5000) { tick_i2c(); guard++; }
        if (top->i2c_busy || top->i2c_timeout || top->i2c_rdata != 0xFFFFFF00u) {
            fprintf(stderr, "FAIL: post-recovery EDID read failed: rdata=0x%08x\n", top->i2c_rdata);
            return 1;
        }
        printf("  PASS: 9-clock SDA recovery emitted exact 9 SCL pulses (SDA Hi-Z) + STOP, bus unstuck & EDID OK!\n");
    }

    // =========================================================================
    // TEST 3: nicodc_timing_gen_1p (non-mult-of-4, VRR, polarity, 480p/720p/1080p)
    // =========================================================================
    printf("[TEST 3] nicodc_timing_gen_1p (non-mult-of-4, VRR, polarity, 480p/720p/1080p)...\n");
    {
        auto tick_tg = [&]() {
            top->tg_clk = 0; top->eval();
            top->tg_clk = 1; top->eval();
        };

        auto run_mode_check = [&](const TimingMode &m) -> bool {
            top->tg_rst_n = 0;
            top->tg_en = 1;
            top->tg_reinit = 0;
            top->tg_h_active = m.h_act; top->tg_h_fp = m.h_fp; top->tg_h_sync = m.h_sync; top->tg_h_bp = m.h_bp;
            top->tg_v_active = m.v_act; top->tg_v_fp = m.v_fp; top->tg_v_sync = m.v_sync; top->tg_v_bp = m.v_bp;
            top->tg_hs_pol = m.hs_pol; top->tg_vs_pol = m.vs_pol; top->tg_de_pol = m.de_pol;
            top->tg_vrr_en = 0; top->tg_vfp_max = 0; top->tg_commit_pending = 0;
            top->tg_pat_sel = 0;
            for (int i = 0; i < 3; ++i) tick_tg();
            top->tg_rst_n = 1;

            int h_tot = m.h_act + m.h_fp + m.h_sync + m.h_bp;
            int v_tot = m.v_act + m.v_fp + m.v_sync + m.v_bp;
            int total_cycles = h_tot * v_tot;

            int act_px = 0, hs_cnt = 0, vs_cnt = 0, vb_pulses = 0, vb_cycles = 0;
            int vb_pulse_line = -1;
            for (int c = 0; c < total_cycles; ++c) {
                tick_tg();
                bool de_act = (top->tg_pix_de == m.de_pol);
                bool hs_act = (top->tg_pix_hs == m.hs_pol);
                bool vs_act = (top->tg_pix_vs == m.vs_pol);
                if (de_act) act_px++;
                if (hs_act) hs_cnt++;
                if (vs_act) vs_cnt++;
                if (top->tg_vblank_pulse) {
                    vb_pulses++;
                    vb_pulse_line = top->tg_cur_line;
                }
                if (top->tg_in_vblank) vb_cycles++;
            }
            int exp_act = int(m.h_act) * int(m.v_act);
            int exp_hs  = int(m.h_sync) * v_tot;
            int exp_vs  = int(m.v_sync) * h_tot;
            int exp_vb  = (v_tot - int(m.v_act)) * h_tot;
            if (act_px != exp_act || hs_cnt != exp_hs || vs_cnt != exp_vs ||
                vb_pulses != 1 || vb_pulse_line != m.v_act || vb_cycles != exp_vb ||
                top->tg_frame_cnt != 1) {
                fprintf(stderr, "FAIL [%s]: act=%d(%d) hs=%d(%d) vs=%d(%d) vbp=%d@L%d(1@L%u) vbc=%d(%d) f=%u\n",
                        m.name, act_px, exp_act, hs_cnt, exp_hs, vs_cnt, exp_vs,
                        vb_pulses, vb_pulse_line, m.v_act, vb_cycles, exp_vb, top->tg_frame_cnt);
                return false;
            }
            printf("  PASS [%s]: %ux%u (tot %dx%d) act=%d hs=%d vs=%d vblank_pulse=1@L%d\n",
                   m.name, m.h_act, m.v_act, h_tot, v_tot, act_px, hs_cnt, vs_cnt, vb_pulse_line);
            return true;
        };

        const TimingMode modes[] = {
            {"Custom 77x29 (non-mult4, act-hi)", 77, 3, 5, 7,   29, 2, 3, 4,   1, 1, 1},
            {"Custom 77x29 (act-lo polarity)",   77, 3, 5, 7,   29, 2, 3, 4,   0, 0, 0},
            {"480p60 (640x480)",                640, 16, 96, 48, 480, 10, 2, 33, 0, 0, 1},
            {"720p60 (1280x720)",              1280, 110, 40, 220, 720, 5, 5, 20, 1, 1, 1},
            {"1080p60 (1920x1080)",            1920, 88, 44, 148, 1080, 4, 5, 36, 1, 1, 1},
        };
        for (const auto &m : modes) {
            if (!run_mode_check(m)) return 1;
        }

        // VRR test on 77x29 (h_total=92, v_fp=2, v_sync=3, v_bp=4, vfp_max=10)
        // 1) Without commit_pending: v_total should stretch to 29 + 10 + 3 + 4 = 46 lines (4232 cycles)
        top->tg_rst_n = 0;
        top->tg_h_active = 77; top->tg_h_fp = 3; top->tg_h_sync = 5; top->tg_h_bp = 7;
        top->tg_v_active = 29; top->tg_v_fp = 2; top->tg_v_sync = 3; top->tg_v_bp = 4;
        top->tg_hs_pol = 1; top->tg_vs_pol = 1; top->tg_de_pol = 1;
        top->tg_vrr_en = 1; top->tg_vfp_max = 10; top->tg_commit_pending = 0;
        for (int i = 0; i < 3; ++i) tick_tg();
        top->tg_rst_n = 1;

        int cyc = 0;
        while (top->tg_frame_cnt == 0 && cyc < 10000) { tick_tg(); cyc++; }
        if (cyc != 46 * 92) {
            fprintf(stderr, "FAIL: VRR max-stretch frame took %d cycles, exp %d (46 lines)\n", cyc, 46 * 92);
            return 1;
        }
        // 2) Next frame: assert commit_pending at cur_line == 33 (5th VFP line -> v_fp_actual = 5 -> v_total = 41)
        cyc = 0;
        while (top->tg_frame_cnt == 1 && cyc < 10000) {
            top->tg_commit_pending = (top->tg_cur_line >= 33) ? 1 : 0;
            tick_tg();
            cyc++;
        }
        if (cyc != 41 * 92) {
            fprintf(stderr, "FAIL: VRR commit-exit frame took %d cycles, exp %d (41 lines)\n", cyc, 41 * 92);
            return 1;
        }
        printf("  PASS [VRR]: stretched to vfp_max=10 (46 lines) & exited early on commit_pending (41 lines)\n");
    }

    // =========================================================================
    // TEST 4: nicodc_dpi_out standalone (RGB24_SDR, RGB12_DDR, YUV422_16_DDR)
    // =========================================================================
    printf("[TEST 4] nicodc_dpi_out standalone (RGB24_SDR, RGB12_DDR, YUV422_16_DDR BT.709)...\n");
    {
        auto tick_do = [&]() {
            top->do_clk = 0; top->eval();
            top->do_clk = 1; top->eval();
        };

        // Test all 3 modes with a 7-pixel line (odd width tests pair + tail pixel!)
        const std::array<std::array<uint8_t, 3>, 7> line_px = {{
            {0, 0, 0},         // Black
            {255, 255, 255},   // White
            {255, 0, 0},       // Red
            {0, 255, 0},       // Green
            {0, 0, 255},       // Blue
            {200, 100, 50},    // Arbitrary color
            {123, 210, 45}     // Odd tail pixel
        }};

        for (int mode = 0; mode < 3; ++mode) {
            top->do_rst_n = 0;
            top->do_dpi_en = 1;
            top->do_dpi_mode = mode;
            top->do_pclk_inv = (mode == 1) ? 1 : 0;
            top->do_de_pol = 1; top->do_hs_pol = 1; top->do_vs_pol = 1;
            top->do_in_de = 0; top->do_in_hs = 0; top->do_in_vs = 0;
            top->do_in_r = 0; top->do_in_g = 0; top->do_in_b = 0;
            for (int i = 0; i < 4; ++i) tick_do();
            top->do_rst_n = 1;

            std::vector<std::pair<uint32_t, uint32_t>> cap;
            for (int c = 0; c < 14; ++c) {
                if (c < 7) {
                    top->do_in_de = 1;
                    top->do_in_r = line_px[c][0];
                    top->do_in_g = line_px[c][1];
                    top->do_in_b = line_px[c][2];
                } else {
                    top->do_in_de = 0;
                    top->do_in_r = 0; top->do_in_g = 0; top->do_in_b = 0;
                }
                tick_do();
                if (top->do_dpi_de) {
                    cap.push_back({top->do_dpi_data_hi, top->do_dpi_data_lo});
                    bool exp_ddr = (mode != 0);
                    if (bool(top->do_dpi_ddr_mode) != exp_ddr ||
                        bool(top->do_dpi_pclk_inv) != (mode == 1)) {
                        fprintf(stderr, "FAIL: dpi_out mode=%d ddr=%u inv=%u\n",
                                mode, top->do_dpi_ddr_mode, top->do_dpi_pclk_inv);
                        return 1;
                    }
                }
            }
            if (cap.size() != 7) {
                fprintf(stderr, "FAIL: dpi_out mode=%d expected 7 active pixels, got %zu\n", mode, cap.size());
                return 1;
            }
            for (size_t i = 0; i < 7; ++i) {
                uint8_t r = line_px[i][0], g = line_px[i][1], b = line_px[i][2];
                uint32_t hi = cap[i].first, lo = cap[i].second;
                if (mode == 0) {
                    uint32_t exp = (uint32_t(r) << 16) | (uint32_t(g) << 8) | uint32_t(b);
                    if (hi != exp || lo != exp) {
                        fprintf(stderr, "FAIL: RGB24_SDR px=%zu hi=0x%06x lo=0x%06x exp=0x%06x\n", i, hi, lo, exp);
                        return 1;
                    }
                } else if (mode == 1) {
                    uint32_t exp_hi = (uint32_t(r) << 4) | (uint32_t(g) >> 4);
                    uint32_t exp_lo = (uint32_t(g & 0x0F) << 8) | uint32_t(b);
                    if (hi != exp_hi || lo != exp_lo) {
                        fprintf(stderr, "FAIL: RGB12_DDR px=%zu hi=0x%03x(%03x) lo=0x%03x(%03x)\n",
                                i, hi, exp_hi, lo, exp_lo);
                        return 1;
                    }
                } else {
                    uint8_t y0, cb0, cr0;
                    rgb_to_bt709(r, g, b, y0, cb0, cr0);
                    if ((i & 1u) == 0) {
                        uint8_t y1 = y0, cb1 = cb0, cr1 = cr0;
                        uint8_t cb_avg = cb0, cr_avg = cr0;
                        if (i + 1 < 7) {
                            rgb_to_bt709(line_px[i+1][0], line_px[i+1][1], line_px[i+1][2], y1, cb1, cr1);
                            cb_avg = static_cast<uint8_t>((int(cb0) + int(cb1) + 1) >> 1);
                            cr_avg = static_cast<uint8_t>((int(cr0) + int(cr1) + 1) >> 1);
                        }
                        uint32_t exp_hi = (uint32_t(y0) << 8) | cb_avg;
                        uint32_t exp_lo = (uint32_t(y1) << 8) | cr_avg;
                        if (hi != exp_hi || lo != exp_lo) {
                            fprintf(stderr, "FAIL: YUV422 even px=%zu hi=0x%04x(%04x) lo=0x%04x(%04x)\n",
                                    i, hi, exp_hi, lo, exp_lo);
                            return 1;
                        }
                    } else {
                        uint8_t yp, cbp, crp;
                        rgb_to_bt709(line_px[i-1][0], line_px[i-1][1], line_px[i-1][2], yp, cbp, crp);
                        uint8_t cr_avg = static_cast<uint8_t>((int(crp) + int(cr0) + 1) >> 1);
                        uint32_t exp_w = (uint32_t(y0) << 8) | cr_avg;
                        if (hi != exp_w || lo != exp_w) {
                            fprintf(stderr, "FAIL: YUV422 odd px=%zu hi=0x%04x lo=0x%04x exp=0x%04x\n",
                                    i, hi, lo, exp_w);
                            return 1;
                        }
                    }
                }
            }
        }
        printf("  PASS: RGB24_SDR, RGB12_DDR, YUV422_16_DDR (BT.709 + 2-pix pair + odd tail) ALL EXACT!\n");
    }

    // =========================================================================
    // TEST 5: nicodc_dpi_bridge_1p async CDC (150 MHz -> 74.25 / 148.5 MHz)
    // =========================================================================
    printf("[TEST 5] nicodc_dpi_bridge_1p async CDC (150 MHz -> 74.25/148.5 MHz, all 3 DPI modes)...\n");
    {
        // Fractional dual-clock scheduler (time in ps)
        auto run_bridge_live = [&](int dpi_mode, double pix_mhz, const TimingMode &m, int num_frames) -> bool {
            const uint64_t dc_half_ps  = 3333; // ~150 MHz
            const uint64_t pix_half_ps = static_cast<uint64_t>(500000.0 / pix_mhz);

            top->br_dc_rst_n = 0; top->br_pix_rst_n = 0;
            top->br_pix_valid = 0; top->br_pix_sof = 0; top->br_pix_eol = 0; top->br_pix_eof = 0;
            top->br_pix_r = 0; top->br_pix_g = 0; top->br_pix_b = 0; top->br_pix_bpc10 = 0;
            top->br_crtc_en = 0;
            top->br_h_active = m.h_act; top->br_h_fp = m.h_fp; top->br_h_sync = m.h_sync; top->br_h_bp = m.h_bp;
            top->br_v_active = m.v_act; top->br_v_fp = m.v_fp; top->br_v_sync = m.v_sync; top->br_v_bp = m.v_bp;
            top->br_polarity = (m.de_pol << 2) | (m.vs_pol << 1) | m.hs_pol;
            top->br_vrr_en = 0; top->br_vfp_max = 0; top->br_commit_pending = 0;
            top->br_timing_commit_pulse = 0;
            top->br_dpi_en = 1;
            top->br_dpi_mode = dpi_mode;
            top->br_dpi_pclk_inv_cfg = 0;
            top->br_force_fallback = 0;
            top->br_fallback_pat = 0;

            uint64_t t_dc = dc_half_ps, t_pix = pix_half_ps;
            bool dc_lvl = false, pix_lvl = false;

            auto step_one_edge = [&](bool &dc_rose, bool &pix_rose) {
                dc_rose = false; pix_rose = false;
                if (t_dc <= t_pix) {
                    dc_lvl = !dc_lvl;
                    top->br_dc_clk = dc_lvl ? 1 : 0;
                    top->eval();
                    dc_rose = dc_lvl;
                    t_dc += dc_half_ps;
                } else {
                    pix_lvl = !pix_lvl;
                    top->br_pix_clk = pix_lvl ? 1 : 0;
                    top->eval();
                    pix_rose = pix_lvl;
                    t_pix += pix_half_ps;
                }
            };

            // Hold reset for 16 edges
            for (int i = 0; i < 32; ++i) {
                bool dr, pr; step_one_edge(dr, pr);
            }
            top->br_dc_rst_n = 1;
            top->br_pix_rst_n = 1;

            // Phase A: fallback bars check while !crtc_en (wait for MCP transfer + sample active pixels)
            int fb_nonzero = 0, fb_active = 0;
            for (int i = 0; i < 4000 && fb_active < 200; ++i) {
                bool dr, pr; step_one_edge(dr, pr);
                if (pr && (top->br_dpi_de == m.de_pol)) {
                    fb_active++;
                    if (top->br_dpi_data_hi != 0) fb_nonzero++;
                }
            }
            if (fb_active < 100 || fb_nonzero == 0) {
                fprintf(stderr, "FAIL: bridge fallback bars mode=%d act=%d nz=%d\n", dpi_mode, fb_active, fb_nonzero);
                return false;
            }

            // Phase B: enable live scanout, inject 7 stale non-SOF pixels, then stream frames
            top->br_crtc_en = 1;
            int stale_left = 7;
            int src_x = 0, src_y = 0, src_f = 0;
            int rx_f = 0, rx_x = 0, rx_y = 0;
            bool seen_nonzero_frame = false;
            int vblank_pulses_dc = 0;
            int in_vblank_dc_seen = 0;
            uint16_t max_cur_line_dc = 0;
            bool prev_de = false;
            int cap_active_this_frame = 0;
            std::vector<std::pair<uint32_t, uint32_t>> frame_cap;
            frame_cap.reserve(m.h_act * m.v_act);

            // Wait until first vblank completes so we start feeding cleanly before next frame
            int max_edges = (m.h_act + m.h_fp + m.h_sync + m.h_bp) *
                            (m.v_act + m.v_fp + m.v_sync + m.v_bp) * (num_frames + 3) * 6;
            int verified_frames = 0;
            bool armed = false;

            for (int e = 0; e < max_edges && verified_frames < num_frames; ++e) {
                bool dr, pr;
                step_one_edge(dr, pr);

                if (dr) {
                    if (top->br_vblank_pulse_dc) {
                        vblank_pulses_dc++;
                        if (!armed) armed = true;
                    }
                    if (top->br_in_vblank_dc) in_vblank_dc_seen++;
                    if (top->br_cur_line_dc > max_cur_line_dc) max_cur_line_dc = top->br_cur_line_dc;

                    // Producer on dc_clk (drives next cycle's inputs right after posedge)
                    if (armed) {
                        if (top->br_pix_valid && top->br_pix_ready) {
                            if (stale_left > 0) {
                                stale_left--;
                            } else {
                                src_x++;
                                if (src_x == m.h_act) {
                                    src_x = 0;
                                    src_y++;
                                    if (src_y == m.v_act) {
                                        src_y = 0;
                                        src_f++;
                                    }
                                }
                            }
                        }
                        if (stale_left > 0) {
                            top->br_pix_valid = 1;
                            top->br_pix_sof   = 0;
                            top->br_pix_eol   = 0;
                            top->br_pix_eof   = 0;
                            top->br_pix_r     = 0xAA;
                            top->br_pix_g     = 0x55;
                            top->br_pix_b     = 0xCC;
                        } else if (src_f < num_frames + 2) {
                            uint32_t px = gen_test_pixel(src_x, src_y, src_f);
                            top->br_pix_valid = 1;
                            top->br_pix_sof   = (src_x == 0 && src_y == 0) ? 1 : 0;
                            top->br_pix_eol   = (src_x == m.h_act - 1) ? 1 : 0;
                            top->br_pix_eof   = (src_x == m.h_act - 1 && src_y == m.v_act - 1) ? 1 : 0;
                            top->br_pix_r     = (px >> 16) & 0xFFu;
                            top->br_pix_g     = (px >> 8)  & 0xFFu;
                            top->br_pix_b     =  px        & 0xFFu;
                        } else {
                            top->br_pix_valid = 0;
                        }
                    }
                }

                if (pr && armed) {
                    bool de_now = (top->br_dpi_de == m.de_pol);
                    if (de_now) {
                        frame_cap.push_back({top->br_dpi_data_hi, top->br_dpi_data_lo});
                        cap_active_this_frame++;
                    }
                    // Detect end of full active frame
                    if (cap_active_this_frame == int(m.h_act) * int(m.v_act)) {
                        // First frame after arming may have been partial/unlocked; check if first pixel matches frame 0!
                        uint32_t exp0 = gen_test_pixel(0, 0, verified_frames);
                        uint8_t r0 = (exp0 >> 16) & 0xFFu, g0 = (exp0 >> 8) & 0xFFu, b0 = exp0 & 0xFFu;
                        bool matches_start = false;
                        if (dpi_mode == 0) {
                            matches_start = (frame_cap[0].first == exp0);
                        } else if (dpi_mode == 1) {
                            uint32_t ehi = (uint32_t(r0) << 4) | (g0 >> 4);
                            uint32_t elo = ((g0 & 0xFu) << 8) | b0;
                            matches_start = (frame_cap[0].first == ehi && frame_cap[0].second == elo);
                        } else {
                            uint32_t exp1 = gen_test_pixel(1, 0, verified_frames);
                            uint8_t y0, cb0, cr0, y1, cb1, cr1;
                            rgb_to_bt709(r0, g0, b0, y0, cb0, cr0);
                            rgb_to_bt709((exp1 >> 16) & 0xFFu, (exp1 >> 8) & 0xFFu, exp1 & 0xFFu, y1, cb1, cr1);
                            uint8_t cba = static_cast<uint8_t>((int(cb0) + int(cb1) + 1) >> 1);
                            uint8_t cra = static_cast<uint8_t>((int(cr0) + int(cr1) + 1) >> 1);
                            matches_start = (frame_cap[0].first == ((uint32_t(y0) << 8) | cba) &&
                                             frame_cap[0].second == ((uint32_t(y1) << 8) | cra));
                        }
                        if (matches_start) {
                            seen_nonzero_frame = true;
                            // Verify EVERY pixel of the entire frame!
                            for (int y = 0; y < m.v_act; ++y) {
                                for (int x = 0; x < m.h_act; ++x) {
                                    int idx = y * m.h_act + x;
                                    uint32_t px = gen_test_pixel(x, y, verified_frames);
                                    uint8_t r = (px >> 16) & 0xFFu, g = (px >> 8) & 0xFFu, b = px & 0xFFu;
                                    uint32_t hi = frame_cap[idx].first, lo = frame_cap[idx].second;
                                    if (dpi_mode == 0) {
                                        if (hi != px || lo != px) {
                                            fprintf(stderr, "FAIL: bridge RGB24 f=%d (%d,%d) got=0x%06x exp=0x%06x\n",
                                                    verified_frames, x, y, hi, px);
                                            return false;
                                        }
                                    } else if (dpi_mode == 1) {
                                        uint32_t ehi = (uint32_t(r) << 4) | (g >> 4);
                                        uint32_t elo = ((g & 0xFu) << 8) | b;
                                        if (hi != ehi || lo != elo) {
                                            fprintf(stderr, "FAIL: bridge RGB12 f=%d (%d,%d) hi=0x%03x(%03x) lo=0x%03x(%03x)\n",
                                                    verified_frames, x, y, hi, ehi, lo, elo);
                                            return false;
                                        }
                                    } else {
                                        uint8_t y0, cb0, cr0;
                                        rgb_to_bt709(r, g, b, y0, cb0, cr0);
                                        if ((x & 1) == 0) {
                                            uint8_t y1 = y0, cb1 = cb0, cr1 = cr0;
                                            uint8_t cba = cb0, cra = cr0;
                                            if (x + 1 < m.h_act) {
                                                uint32_t p1 = gen_test_pixel(x + 1, y, verified_frames);
                                                rgb_to_bt709((p1 >> 16) & 0xFFu, (p1 >> 8) & 0xFFu, p1 & 0xFFu, y1, cb1, cr1);
                                                cba = static_cast<uint8_t>((int(cb0) + int(cb1) + 1) >> 1);
                                                cra = static_cast<uint8_t>((int(cr0) + int(cr1) + 1) >> 1);
                                            }
                                            uint32_t ehi = (uint32_t(y0) << 8) | cba;
                                            uint32_t elo = (uint32_t(y1) << 8) | cra;
                                            if (hi != ehi || lo != elo) {
                                                fprintf(stderr, "FAIL: bridge YUV422 even f=%d (%d,%d) hi=0x%04x(%04x) lo=0x%04x(%04x)\n",
                                                        verified_frames, x, y, hi, ehi, lo, elo);
                                                return false;
                                            }
                                        } else {
                                            uint32_t pp = gen_test_pixel(x - 1, y, verified_frames);
                                            uint8_t yp, cbp, crp;
                                            rgb_to_bt709((pp >> 16) & 0xFFu, (pp >> 8) & 0xFFu, pp & 0xFFu, yp, cbp, crp);
                                            uint8_t cra = static_cast<uint8_t>((int(crp) + int(cr0) + 1) >> 1);
                                            uint32_t ew = (uint32_t(y0) << 8) | cra;
                                            if (hi != ew || lo != ew) {
                                                fprintf(stderr, "FAIL: bridge YUV422 odd f=%d (%d,%d) got=0x%04x exp=0x%04x\n",
                                                        verified_frames, x, y, hi, ew);
                                                return false;
                                            }
                                        }
                                    }
                                }
                            }
                            verified_frames++;
                        }
                        frame_cap.clear();
                        cap_active_this_frame = 0;
                        rx_f++;
                    }
                    prev_de = de_now;
                    (void)prev_de; (void)rx_x; (void)rx_y; (void)rx_f;
                }
            }

            if (!seen_nonzero_frame || verified_frames < num_frames ||
                vblank_pulses_dc < num_frames || in_vblank_dc_seen == 0 ||
                max_cur_line_dc < m.v_act || top->br_tx_frame_cnt_dc < uint32_t(num_frames)) {
                fprintf(stderr, "FAIL: bridge mode=%d pix=%.2fMHz vf=%d/%d vbp_dc=%d invb=%d maxL=%u fcnt_dc=%u ur=%u\n",
                        dpi_mode, pix_mhz, verified_frames, num_frames, vblank_pulses_dc,
                        in_vblank_dc_seen, max_cur_line_dc, top->br_tx_frame_cnt_dc, top->br_underrun_cnt);
                return false;
            }
            printf("  PASS [mode=%d @ %.2f MHz, %s]: %d full frames bit-exact, vblank_dc=%d, max_line_dc=%u, frame_dc=%u\n",
                   dpi_mode, pix_mhz, m.name, verified_frames, vblank_pulses_dc, max_cur_line_dc, top->br_tx_frame_cnt_dc);
            return true;
        };

        const TimingMode custom_nm4 = {"Custom 77x29", 77, 3, 5, 7, 29, 2, 3, 4, 1, 1, 1};
        if (!run_bridge_live(0, 148.50, custom_nm4, 2)) return 1; // RGB24_SDR @ 148.5 MHz
        if (!run_bridge_live(1,  74.25, custom_nm4, 2)) return 1; // RGB12_DDR @ 74.25 MHz
        if (!run_bridge_live(2,  74.25, custom_nm4, 2)) return 1; // YUV422_16_DDR @ 74.25 MHz

        // Also test async MCP dynamic mode switch across 480p -> 720p -> 1080p (fallback mode, 150 MHz -> 148.5 MHz)
        const TimingMode std_modes[] = {
            {"480p",  640,  16, 96,  48,  480, 10, 2, 33, 0, 0, 1},
            {"720p", 1280, 110, 40, 220,  720,  5, 5, 20, 1, 1, 1},
            {"1080p",1920,  88, 44, 148, 1080,  4, 5, 36, 1, 1, 1},
        };
        top->br_dc_rst_n = 0; top->br_pix_rst_n = 0;
        top->br_crtc_en = 0; top->br_force_fallback = 1; top->br_dpi_en = 1; top->br_dpi_mode = 0;
        for (int i = 0; i < 16; ++i) {
            top->br_dc_clk = i & 1; top->br_pix_clk = i & 1; top->eval();
        }
        top->br_dc_rst_n = 1; top->br_pix_rst_n = 1;

        for (const auto &sm : std_modes) {
            top->br_h_active = sm.h_act; top->br_h_fp = sm.h_fp; top->br_h_sync = sm.h_sync; top->br_h_bp = sm.h_bp;
            top->br_v_active = sm.v_act; top->br_v_fp = sm.v_fp; top->br_v_sync = sm.v_sync; top->br_v_bp = sm.v_bp;
            top->br_polarity = (sm.de_pol << 2) | (sm.vs_pol << 1) | sm.hs_pol;
            top->br_timing_commit_pulse = 1;
            // Let MCP transfer settle (~30 cycles)
            for (int c = 0; c < 30; ++c) {
                top->br_dc_clk = 0; top->br_pix_clk = 0; top->eval();
                top->br_dc_clk = 1; top->br_pix_clk = 1; top->eval();
                top->br_timing_commit_pulse = 0;
            }
            // Wait for 1 full frame from start of vblank to next vblank, verifying exact active pixel count!
            int h_tot = sm.h_act + sm.h_fp + sm.h_sync + sm.h_bp;
            int v_tot = sm.v_act + sm.v_fp + sm.v_sync + sm.v_bp;
            int exp_act = int(sm.h_act) * int(sm.v_act);
            int act_cnt = 0;
            bool in_frame = false;
            int vb_dc = 0;
            uint64_t t_dc = 3333, t_pix = 3367; // 150 MHz vs 148.5 MHz
            bool dl = false, pl = false;
            int max_e = (h_tot * v_tot) * 10;
            bool prev_vb = false;
            for (int e = 0; e < max_e; ++e) {
                bool dr = false, pr = false;
                if (t_dc <= t_pix) {
                    dl = !dl; top->br_dc_clk = dl ? 1 : 0; top->eval(); dr = dl; t_dc += 3333;
                } else {
                    pl = !pl; top->br_pix_clk = pl ? 1 : 0; top->eval(); pr = pl; t_pix += 3367;
                }
                if (dr && in_frame && top->br_vblank_pulse_dc) vb_dc++;
                if (pr) {
                    bool vs_now = (top->br_dpi_vsync == sm.vs_pol);
                    if (!prev_vb && vs_now) {
                        if (!in_frame) {
                            in_frame = true;
                            act_cnt = 0;
                            vb_dc = 0;
                        } else {
                            break; // full frame measured between consecutive VSYNC rising edges!
                        }
                    }
                    prev_vb = vs_now;
                    if (in_frame && (top->br_dpi_de == sm.de_pol)) act_cnt++;
                }
            }
            if (act_cnt != exp_act || vb_dc != 1) {
                fprintf(stderr, "FAIL: MCP mode [%s] act=%d(exp %d) vblank_pulse_dc=%d(exp 1)\n",
                        sm.name, act_cnt, exp_act, vb_dc);
                return 1;
            }
            printf("  PASS [MCP async switch -> %s @ 148.5 MHz]: exact %d active pixels, vblank_pulse_dc=%d\n",
                   sm.name, act_cnt, vb_dc);
        }
    }

    // =========================================================================
    // TEST 6: Upgraded 4p nicodc_disp_bridge async CDC (with prim_ram_2p/sync/mcp)
    // =========================================================================
    printf("[TEST 6] Upgraded 4p nicodc_disp_bridge (prim_ram_2p + prim_sync + prim_mcp)...\n");
    {
        const int W = 64, H = 16;
        top->b4_dc_rst_n = 0; top->b4_tx_rst_n = 0;
        top->b4_pix_valid = 0; top->b4_pix_sof = 0; top->b4_pix_eol = 0; top->b4_pix_eof = 0;
        top->b4_pix_r = 0; top->b4_pix_g = 0; top->b4_pix_b = 0; top->b4_pix_bpc10 = 0;
        top->b4_crtc_en = 1;
        top->b4_crtc_h_active = W; top->b4_crtc_v_active = H;
        top->b4_force_fallback = 0;
        top->b4_fallback_mode = 0; top->b4_fallback_pat = 0;
        top->b4_mode_override_en = 1; top->b4_mode_override = 3; // custom compact
        top->b4_tx_pix_ready = 1;

        uint64_t t_dc = 3333, t_tx = 13468; // 150 MHz vs 37.125 MHz
        bool dl = false, tl = false;
        auto step4 = [&](bool &dr, bool &tr) {
            dr = false; tr = false;
            if (t_dc <= t_tx) {
                dl = !dl; top->b4_dc_clk = dl ? 1 : 0; top->eval(); dr = dl; t_dc += 3333;
            } else {
                tl = !tl; top->b4_tx_clk = tl ? 1 : 0; top->eval(); tr = tl; t_tx += 13468;
            }
        };

        for (int i = 0; i < 40; ++i) { bool d, t; step4(d, t); }
        top->b4_dc_rst_n = 1; top->b4_tx_rst_n = 1;

        // Wait for MCP to deliver custom 64x16 mode before feeding pixels
        for (int i = 0; i < 200; ++i) { bool d, t; step4(d, t); }

        int sx = 0, sy = 0, sf = 0;
        std::vector<uint32_t> cap_px;
        cap_px.reserve(W * H);
        int verified = 0;

        for (int e = 0; e < 200000 && verified < 2; ++e) {
            bool dr, tr;
            step4(dr, tr);
            if (dr) {
                if (top->b4_pix_valid && top->b4_pix_ready) {
                    sx++;
                    if (sx == W) { sx = 0; sy++; if (sy == H) { sy = 0; sf++; } }
                }
                if (sf < 4) {
                    uint32_t px = gen_test_pixel(sx, sy, sf);
                    top->b4_pix_valid = 1;
                    top->b4_pix_sof   = (sx == 0 && sy == 0) ? 1 : 0;
                    top->b4_pix_eol   = (sx == W - 1) ? 1 : 0;
                    top->b4_pix_eof   = (sx == W - 1 && sy == H - 1) ? 1 : 0;
                    top->b4_pix_r     = (px >> 16) & 0xFFu;
                    top->b4_pix_g     = (px >> 8)  & 0xFFu;
                    top->b4_pix_b     =  px        & 0xFFu;
                } else {
                    top->b4_pix_valid = 0;
                }
            }
            if (tr && top->b4_out_vsync) {
                cap_px.clear();
            }
            if (tr && top->b4_out_de) {
                uint32_t p0 = (uint32_t(top->b4_out_r0) << 16) | (uint32_t(top->b4_out_g0) << 8) | top->b4_out_b0;
                uint32_t p1 = (uint32_t(top->b4_out_r1) << 16) | (uint32_t(top->b4_out_g1) << 8) | top->b4_out_b1;
                uint32_t p2 = (uint32_t(top->b4_out_r2) << 16) | (uint32_t(top->b4_out_g2) << 8) | top->b4_out_b2;
                uint32_t p3 = (uint32_t(top->b4_out_r3) << 16) | (uint32_t(top->b4_out_g3) << 8) | top->b4_out_b3;
                cap_px.push_back(p0); cap_px.push_back(p1); cap_px.push_back(p2); cap_px.push_back(p3);
                if (int(cap_px.size()) == W * H) {
                    if (cap_px[0] == gen_test_pixel(0, 0, verified)) {
                        for (int y = 0; y < H; ++y) {
                            for (int x = 0; x < W; ++x) {
                                uint32_t exp = gen_test_pixel(x, y, verified);
                                if (cap_px[y * W + x] != exp) {
                                    fprintf(stderr, "FAIL: 4p bridge f=%d (%d,%d) got=0x%06x exp=0x%06x\n",
                                            verified, x, y, cap_px[y * W + x], exp);
                                    return 1;
                                }
                            }
                        }
                        verified++;
                    }
                    cap_px.clear();
                }
            }
        }
        if (verified < 2) {
            fprintf(stderr, "FAIL: 4p bridge only verified %d/2 frames (ur=%u)\n", verified, top->b4_underrun_cnt);
            return 1;
        }
        printf("  PASS: Upgraded 4p nicodc_disp_bridge verified %d full 64x16 frames bit-exact under RAND_SRAM!\n", verified);
    }

    delete top;
    printf("\nALL NICODC ICS55 DPI / E-DDC / ASYNC BRIDGE VERILATOR TESTS PASSED!\n");
    return 0;
}
