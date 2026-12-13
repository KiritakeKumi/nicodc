// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// tb_pcie_recal.cpp — Verilator testbench for nicodc_pcie_recal.sv
#include "Vnicodc_pcie_recal.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>

struct AvmmModel {
    uint8_t regs[4][512]; // up to 4 channels, 9-bit addr
    int     rd_cnt;
    bool    rd_prev;
    int     cal_busy_cnt;
    bool    force_hang;
    int     cal_triggers[4];

    void reset() {
        memset(regs, 0, sizeof(regs));
        for (int c = 0; c < 4; c++) {
            regs[c][0x000] = 0x06; // exact Arria 10 silicon value: arbiter=PLD(0), cal_done=1, reserved[2]=1
            regs[c][0x100] = 0x40; // pre-set bit 6 to test clearing on PHY
            regs[c][0x166] = 0x85; // bit 7 = 1 (rate_switch_flag)
            cal_triggers[c] = 0;
        }
        rd_cnt = 0;
        rd_prev = false;
        cal_busy_cnt = 0;
        force_hang = false;
    }

    void eval_comb(uint16_t addr, bool rd, bool wr, uint32_t wdata,
                   uint32_t &rdata_out, uint8_t &wait_out) {
        int ch = (addr >> 10) & 3;
        int off = addr & 0x1FF;
        rdata_out = regs[ch][off];
        bool rd_wait = (rd && !rd_prev) || (rd_cnt > 0 && rd_cnt <= 3);
        bool wr_wait = (cal_busy_cnt > 0) || force_hang;
        wait_out = (rd_wait || wr_wait) ? 1 : 0;
    }

    void tick(uint16_t addr, bool rd, bool wr, uint32_t wdata) {
        int ch = (addr >> 10) & 3;
        int off = addr & 0x1FF;
        bool wr_wait = (cal_busy_cnt > 0) || force_hang;

        if (cal_busy_cnt > 0) {
            cal_busy_cnt--;
            if (cal_busy_cnt == 0) {
                // PreSICE finishes: sets cal_done (bit 1), clears arbiter (bit 0)
                regs[ch][0x000] = (regs[ch][0x000] & ~0x01) | 0x02;
                regs[ch][0x166] |= 0x80; // PreSICE restores bit 7
            }
        }

        if (wr && !wr_wait) {
            if (off == 0x000 && (wdata & 0x01)) {
                // Verify RMW preserved upper bits (bit[1]=hip_cal_done, bit[2]=1 -> 0x07)
                if ((wdata & 0x06) != 0x06) {
                    fprintf(stderr, "FAIL: 0x000 trigger write clobbered upper bits: 0x%02X\n", wdata & 0xFF);
                    force_hang = true;
                } else {
                    regs[ch][0x000] = (uint8_t)(wdata & 0xFF);
                    cal_busy_cnt = 30; // simulate PreSICE calibration duration
                    cal_triggers[ch]++;
                }
            } else {
                regs[ch][off] = (uint8_t)(wdata & 0xFF);
            }
        }

        if (cal_busy_cnt == 0 && rd && rd_cnt == 0)
            rd_cnt = 1;
        else if (cal_busy_cnt == 0 && rd_cnt > 0 && rd_cnt <= 3)
            rd_cnt++;
        else
            rd_cnt = 0;

        rd_prev = rd;
    }
};

static Vnicodc_pcie_recal *dut;
static AvmmModel m_pll0, m_pll1, m_xcvr;
static bool coreclk_en = false;
static int  cycle_cnt = 0;
double sc_time_stamp() { return (double)cycle_cnt; }

static void step_cycle() {
    uint32_t r0, r1, rx;
    uint8_t  w0, w1, wx;

    // Rising edge of sys_clk (and pcie_coreclk if enabled, 2x speed)
    dut->clk = 1;
    if (coreclk_en) dut->pcie_coreclk = 1;
    dut->eval();
    m_pll0.eval_comb(dut->pll0_address, dut->pll0_read, dut->pll0_write, dut->pll0_writedata, r0, w0);
    m_pll1.eval_comb(dut->pll1_address, dut->pll1_read, dut->pll1_write, dut->pll1_writedata, r1, w1);
    m_xcvr.eval_comb(dut->xcvr_address, dut->xcvr_read, dut->xcvr_write, dut->xcvr_writedata, rx, wx);
    dut->pll0_readdata = r0; dut->pll0_waitrequest = w0;
    dut->pll1_readdata = r1; dut->pll1_waitrequest = w1;
    dut->xcvr_readdata = rx; dut->xcvr_waitrequest = wx;
    dut->eval();

    m_pll0.tick(dut->pll0_address, dut->pll0_read, dut->pll0_write, dut->pll0_writedata);
    m_pll1.tick(dut->pll1_address, dut->pll1_read, dut->pll1_write, dut->pll1_writedata);
    m_xcvr.tick(dut->xcvr_address, dut->xcvr_read, dut->xcvr_write, dut->xcvr_writedata);

    // Falling edge
    dut->clk = 0;
    if (coreclk_en) dut->pcie_coreclk = 0;
    dut->eval();
    m_pll0.eval_comb(dut->pll0_address, dut->pll0_read, dut->pll0_write, dut->pll0_writedata, r0, w0);
    m_pll1.eval_comb(dut->pll1_address, dut->pll1_read, dut->pll1_write, dut->pll1_writedata, r1, w1);
    m_xcvr.eval_comb(dut->xcvr_address, dut->xcvr_read, dut->xcvr_write, dut->xcvr_writedata, rx, wx);
    dut->pll0_readdata = r0; dut->pll0_waitrequest = w0;
    dut->pll1_readdata = r1; dut->pll1_waitrequest = w1;
    dut->xcvr_readdata = rx; dut->xcvr_waitrequest = wx;
    dut->eval();

    // Extra pcie_coreclk pulse (2x sys_clk -> simulates 200 MHz coreclk)
    if (coreclk_en) {
        dut->pcie_coreclk = 1; dut->eval();
        dut->pcie_coreclk = 0; dut->eval();
    }
    cycle_cnt++;
}

#define CHECK(cond, msg, ...) do { \
    if (!(cond)) { fprintf(stderr, "FAIL: " msg "\n", ##__VA_ARGS__); exit(1); } \
} while (0)

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vnicodc_pcie_recal;
    m_pll0.reset(); m_pll1.reset(); m_xcvr.reset();

    // Reset
    dut->rst_n = 0;
    dut->auto_en = 1;
    dut->force_recal_pulse = 0;
    dut->perst_n_raw = 0;
    dut->pcie_dlup_raw = 0;
    dut->pcie_coreclk = 0;
    for (int i = 0; i < 10; i++) step_cycle();
    dut->rst_n = 1;

    // 1. Cold boot: PERST#=0, even if coreclk glitches/starts while PERST#=0 -> MUST stay armed (runs==0)!
    coreclk_en = true;
    for (int i = 0; i < 400; i++) step_cycle();
    CHECK(dut->pcie_npor == 1, "npor must stay 1 while PERST#=0");
    CHECK(dut->recal_need == 1, "recal_need must stay 1 while PERST#=0");
    CHECK(dut->recal_runs == 0, "must NOT fire prematurely while PERST#=0 (runs=%d)", dut->recal_runs);

    // 2. Host releases PERST#=1 with valid REFCLK -> FSM must assert npor=0, recal all 6 blocks, release npor=1
    dut->perst_n_raw = 1;
    bool saw_npor_low = false;
    for (int i = 0; i < 2000; i++) {
        step_cycle();
        if (dut->pcie_npor == 0) saw_npor_low = true;
        if (dut->recal_runs == 1 && dut->pcie_npor == 1) break;
    }
    CHECK(saw_npor_low, "FSM never asserted pcie_npor=0 during recalibration");
    CHECK(dut->recal_runs == 1, "expected recal_runs==1, got %d", dut->recal_runs);
    CHECK(dut->pcie_npor == 1, "pcie_npor did not release back to 1");
    CHECK(dut->cal_done_mask == 0x3F, "expected cal_done_mask==0x3F, got 0x%02X", dut->cal_done_mask);
    CHECK(dut->recal_timeout_seen == 0, "unexpected timeout");
    CHECK(m_pll0.cal_triggers[0] == 1 && (m_pll0.regs[0][0x100] & 0x02), "fPLL 0x100[1] not set");
    CHECK(m_pll1.cal_triggers[0] == 1 && (m_pll1.regs[0][0x100] & 0x01), "ATX PLL 0x100[0] not set");
    for (int ch = 0; ch < 4; ch++) {
        CHECK(m_xcvr.cal_triggers[ch] == 1, "XCVR ch%d not triggered", ch);
        CHECK((m_xcvr.regs[ch][0x100] & 0x43) == 0x03, "XCVR ch%d 0x100=0x%02X expected 0x03", ch, m_xcvr.regs[ch][0x100]);
    }
    printf("TEST 1 PASS: Cold-boot waits for PERST#=1 + valid coreclk, then calibrates 6/6 (cal_done=0x%02X, coreclk=%u)\n",
           dut->cal_done_mask, dut->coreclk_khz);

    // 3. UEFI->Linux handoff test: PERST# drops and rises again with dlup=0 -> must NOT re-run after clean 0x3F with valid clk
    dut->perst_n_raw = 0;
    for (int i = 0; i < 20; i++) step_cycle();
    dut->perst_n_raw = 1;
    for (int i = 0; i < 500; i++) {
        step_cycle();
        CHECK(dut->pcie_npor == 1, "must NOT interrupt Linux PERST# after cal_ok_ever");
    }
    CHECK(dut->recal_runs == 1, "expected recal_runs==1 (no redundant recal), got %d", dut->recal_runs);
    printf("TEST 2 PASS: Zero interruption on UEFI->Linux PERST# handoff after cal_done=0x3F\n");

    // 4. Warm reboot test after dlup=1: must NOT recalibrate again
    dut->pcie_dlup_raw = 1;
    for (int i = 0; i < 20; i++) step_cycle();
    dut->pcie_dlup_raw = 0;
    dut->perst_n_raw = 0;
    for (int i = 0; i < 20; i++) step_cycle();
    dut->perst_n_raw = 1;
    for (int i = 0; i < 500; i++) {
        step_cycle();
        CHECK(dut->pcie_npor == 1, "must NOT assert npor on warm reboot after dlup_ever");
    }
    CHECK(dut->recal_runs == 1, "must NOT re-run recalibration after dlup_ever");
    printf("TEST 3 PASS: Zero overhead on warm reboot after dlup achieved\n");

    // 5. Watchdog timeout & auto-retry test: reset DUT, stall pll1 on run 1, verify retry succeeds on run 2
    dut->rst_n = 0; dut->perst_n_raw = 0; dut->pcie_dlup_raw = 0; coreclk_en = false;
    m_pll0.reset(); m_pll1.reset(); m_xcvr.reset();
    for (int i = 0; i < 10; i++) step_cycle();
    dut->rst_n = 1;
    for (int i = 0; i < 200; i++) step_cycle();
    m_pll1.force_hang = true;
    coreclk_en = true;
    dut->perst_n_raw = 1;
    for (int i = 0; i < 3000; i++) {
        step_cycle();
        if (dut->recal_runs == 1 && dut->pcie_npor == 1) break;
    }
    CHECK(dut->recal_timeout_seen == 1, "watchdog did not set recal_timeout_seen");
    CHECK(dut->cal_ok_ever == 0, "cal_ok_ever must stay 0 after watchdog timeout");
    CHECK(dut->recal_runs == 1 && dut->pcie_npor == 1, "watchdog failed to recover npor=1");
    // Now un-hang pll1 and pulse PERST# low->high -> must auto-retry and get 0x3F!
    m_pll1.force_hang = false;
    dut->perst_n_raw = 0;
    for (int i = 0; i < 20; i++) step_cycle();
    CHECK(dut->recal_need == 1, "must re-arm on PERST# fall after failed/timed-out run");
    dut->perst_n_raw = 1;
    for (int i = 0; i < 2000; i++) {
        step_cycle();
        if (dut->recal_runs == 2 && dut->pcie_npor == 1) break;
    }
    CHECK(dut->recal_runs == 2 && dut->cal_done_mask == 0x3F && dut->recal_timeout_seen == 0 && dut->cal_ok_ever == 1,
          "auto-retry did not recover cleanly (runs=%d mask=0x%02X tout=%d ok=%d)",
          dut->recal_runs, dut->cal_done_mask, dut->recal_timeout_seen, dut->cal_ok_ever);
    printf("TEST 4 PASS: Watchdog recovery + automatic retry on next PERST# (cal_done=0x3F, cal_ok_ever=1)\n");

    // 6. SpacemiT K3 cold-boot test: PERST#=1 (pulled up) while REFCLK=0 Hz for a long time ->
    //    MUST NOT fire blindly at 0 Hz; once REFCLK turns on, MUST calibrate 6/6 immediately!
    dut->rst_n = 0; dut->perst_n_raw = 1; dut->pcie_dlup_raw = 0; coreclk_en = false;
    m_pll0.reset(); m_pll1.reset(); m_xcvr.reset();
    for (int i = 0; i < 10; i++) step_cycle();
    dut->rst_n = 1;
    for (int i = 0; i < 2000; i++) {
        step_cycle();
        CHECK(dut->pcie_npor == 1, "K3 test: must NOT assert npor while REFCLK=0 Hz (cycle %d)", i);
        CHECK(dut->recal_runs == 0, "K3 test: must NOT fire blindly at REFCLK=0 Hz (runs=%d)", dut->recal_runs);
    }
    // Host turns on REFCLK (even without pulsing PERST# low) -> must calibrate 6/6!
    coreclk_en = true;
    for (int i = 0; i < 2000; i++) {
        step_cycle();
        if (dut->recal_runs == 1 && dut->pcie_npor == 1) break;
    }
    CHECK(dut->recal_runs == 1 && dut->cal_done_mask == 0x3F && dut->recal_timeout_seen == 0 && dut->cal_ok_ever == 1,
          "K3 test: failed to calibrate once REFCLK turned on (runs=%d mask=0x%02X tout=%d ok=%d)",
          dut->recal_runs, dut->cal_done_mask, dut->recal_timeout_seen, dut->cal_ok_ever);
    printf("TEST 5 PASS: K3 bias-pull-up PERST#=1 with 0-Hz REFCLK holds off, then calibrates 6/6 on REFCLK start\n");

    // 7. Gen1 fallback link-up while !cal_ok_ever must NOT permanently lock out recalibration on next PERST#
    dut->rst_n = 0; dut->perst_n_raw = 1; dut->pcie_dlup_raw = 0; coreclk_en = false;
    m_pll0.reset(); m_pll1.reset(); m_xcvr.reset();
    for (int i = 0; i < 10; i++) step_cycle();
    dut->rst_n = 1;
    for (int i = 0; i < 150; i++) step_cycle(); // enter ST_WAIT_CLK
    dut->pcie_dlup_raw = 1; // Gen1 fallback link-up before calibration
    for (int i = 0; i < 30; i++) step_cycle();
    CHECK(dut->cal_ok_ever == 0, "Gen1 fallback in ST_WAIT_CLK must NOT set cal_ok_ever=1");
    dut->pcie_dlup_raw = 0;
    dut->perst_n_raw = 0;
    for (int i = 0; i < 20; i++) step_cycle();
    CHECK(dut->recal_need == 1, "must re-arm on PERST# fall after Gen1 fallback with !cal_ok_ever");
    coreclk_en = true;
    dut->perst_n_raw = 1;
    for (int i = 0; i < 2000; i++) {
        step_cycle();
        if (dut->recal_runs == 1 && dut->pcie_npor == 1) break;
    }
    CHECK(dut->recal_runs == 1 && dut->cal_done_mask == 0x3F && dut->cal_ok_ever == 1,
          "Gen1 fallback recovery failed (runs=%d mask=0x%02X ok=%d)",
          dut->recal_runs, dut->cal_done_mask, dut->cal_ok_ever);
    printf("TEST 6 PASS: Gen1 fallback (!cal_ok_ever) does not lock out subsequent PERST# recalibration\n");

    printf("ALL 6/6 PCIE RECAL TESTS PASSED!\n");
    delete dut;
    return 0;
}
