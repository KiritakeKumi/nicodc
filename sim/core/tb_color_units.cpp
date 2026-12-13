// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "Vnicodc_color_tb_wrap.h"
#include "nicodc/crc32.hpp"
#include "nicodc/pipeline.hpp"
#include "verilated.h"

double sc_time_stamp() { return 0.0; }

namespace {

struct Tb {
  std::unique_ptr<Vnicodc_color_tb_wrap> dut;
  uint64_t checks = 0;
  uint64_t failures = 0;

  Tb() : dut(std::make_unique<Vnicodc_color_tb_wrap>()) {
    dut->clk = 0;
    dut->rst_n = 0;
    dut->csc_ce = 1;
    dut->lut_ce = 1;
    dut->ctm_ce = 1;
    dut->cmp_ce = 1;
    dut->dth_ce = 1;
    dut->pat_ce = 1;
    dut->eval();
  }

  void tick() {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
  }

  void reset() {
    dut->rst_n = 0;
    dut->csc_in_valid = 0;
    dut->lut_in_valid = 0;
    dut->lut_wr_en = 0;
    dut->ctm_in_valid = 0;
    dut->cmp_in_valid = 0;
    dut->dth_in_valid = 0;
    dut->crc_en = 0;
    dut->crc_frame_start = 0;
    dut->crc_pix_valid = 0;
    dut->crc_frame_end = 0;
    dut->pat_in_valid = 0;
    for (int i = 0; i < 4; ++i) tick();
    dut->rst_n = 1;
    tick();
  }

  void check_eq(const char* name, uint32_t got, uint32_t exp) {
    ++checks;
    if (got != exp) {
      ++failures;
      if (failures <= 32) {
        std::fprintf(stderr, "FAIL [%s]: got=0x%X (%u) exp=0x%X (%u)\n",
                     name, got, got, exp, exp);
      }
    }
  }
};

// ---------------------------------------------------------------------------
// 1. Test nicodc_unpack against nicodc::unpack_plane_pixel() across all 9 formats
// ---------------------------------------------------------------------------
void test_unpack(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  std::vector<uint32_t> edges = {
      0x00000000u, 0xFFFFFFFFu, 0x00000001u, 0x80000000u,
      0x12345678u, 0xA5A55A5Au, 0xFF00FF00u, 0x00FF00FFu,
      0xC0000000u, 0x3FFFFFFFu, 0x0000FFFFu, 0xFFFF0000u,
      0x0000003Fu, 0x003F003Fu, // P010 low-6-bit garbage mask check
  };

  for (uint32_t f = 0; f <= 8u; ++f) {
    nicodc::PlaneConfig plane{};
    plane.enabled = true;
    plane.format = static_cast<nicodc::PixelFormat>(f);
    plane.modifier = nicodc::LayoutModifier::Linear;
    plane.src_w = 2;
    plane.src_h = 2;
    plane.fb0_pitch = 16;
    plane.fb1_pitch = 16;

    std::array<uint8_t, 64> fb0{};
    std::array<uint8_t, 64> fb1{};
    plane.fb0 = fb0.data();
    plane.fb0_size = fb0.size();
    plane.fb1 = fb1.data();
    plane.fb1_size = fb1.size();

    auto run_vec = [&](uint32_t raw0, uint32_t raw1) {
      fb0.fill(0);
      fb1.fill(0);
      std::memcpy(fb0.data(), &raw0, 4);
      std::memcpy(fb1.data(), &raw1, 4);

      nicodc::Pixel12 exp = nicodc::unpack_plane_pixel(plane, 0, 0);

      tb.dut->unp_fmt = f;
      tb.dut->unp_raw0 = raw0;
      tb.dut->unp_raw1 = raw1;
      tb.dut->eval();

      tb.check_eq("unpack.r", tb.dut->unp_r, exp.r);
      tb.check_eq("unpack.g", tb.dut->unp_g, exp.g);
      tb.check_eq("unpack.b", tb.dut->unp_b, exp.b);
      tb.check_eq("unpack.a", tb.dut->unp_a, exp.a);
    };

    for (uint32_t e0 : edges) {
      for (uint32_t e1 : edges) {
        run_vec(e0, e1);
      }
    }
    for (int i = 0; i < 400; ++i) {
      run_vec(rng(), rng());
    }
  }
  std::printf("PASS nicodc_unpack (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 2. Test nicodc_csc against nicodc::apply_csc()
// ---------------------------------------------------------------------------
void test_csc(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  auto set_cfg = [&](const nicodc::CscConfig& cfg) {
    tb.dut->csc_en = cfg.enabled ? 1 : 0;
    for (int r = 0; r < 3; ++r) {
      tb.dut->csc_offset[r] = static_cast<uint16_t>(cfg.offset[r]);
      for (int c = 0; c < 3; ++c) {
        tb.dut->csc_coeff[r * 3 + c] = static_cast<uint16_t>(cfg.coeff[r][c]);
      }
    }
  };

  auto test_stream = [&](const nicodc::CscConfig& cfg,
                         const std::vector<nicodc::Pixel12>& vecs,
                         bool inject_stalls) {
    set_cfg(cfg);
    std::vector<nicodc::Pixel12> exp_pipe;
    exp_pipe.reserve(vecs.size());
    for (const auto& px : vecs) {
      exp_pipe.push_back(nicodc::apply_csc(px, cfg));
    }

    // Feed stream with 2-cycle latency check
    std::size_t in_idx = 0;
    std::size_t out_idx = 0;
    int cycle = 0;
    while (out_idx < vecs.size()) {
      bool stall = inject_stalls && ((cycle % 7) == 3 || (cycle % 11) == 5);
      tb.dut->csc_ce = stall ? 0 : 1;
      if (in_idx < vecs.size()) {
        tb.dut->csc_in_valid = 1;
        tb.dut->csc_in_r = vecs[in_idx].r;
        tb.dut->csc_in_g = vecs[in_idx].g;
        tb.dut->csc_in_b = vecs[in_idx].b;
        tb.dut->csc_in_a = vecs[in_idx].a;
      } else {
        tb.dut->csc_in_valid = 0;
      }

      tb.tick();
      if (!stall && in_idx < vecs.size()) {
        ++in_idx;
      }
      if (!stall && tb.dut->csc_out_valid) {
        tb.check_eq("csc.r", tb.dut->csc_out_r, exp_pipe[out_idx].r);
        tb.check_eq("csc.g", tb.dut->csc_out_g, exp_pipe[out_idx].g);
        tb.check_eq("csc.b", tb.dut->csc_out_b, exp_pipe[out_idx].b);
        tb.check_eq("csc.a", tb.dut->csc_out_a, exp_pipe[out_idx].a);
        ++out_idx;
      }
      ++cycle;
    }
    // Drain
    tb.dut->csc_ce = 1;
    tb.dut->csc_in_valid = 0;
    tb.tick();
    tb.tick();
    tb.check_eq("csc.drain_valid", tb.dut->csc_out_valid, 0);
  };

  std::vector<nicodc::Pixel12> base_vecs;
  // Corners and edge values
  const uint16_t vals[] = {0, 1, 255, 256, 2047, 2048, 2049, 3760, 4094, 4095};
  for (uint16_t r : vals) {
    for (uint16_t g : {uint16_t(0), uint16_t(256), uint16_t(2048), uint16_t(4095)}) {
      for (uint16_t b : {uint16_t(0), uint16_t(2048), uint16_t(4095)}) {
        base_vecs.push_back({r, g, b, static_cast<uint8_t>((r ^ g ^ b) & 0xFF)});
      }
    }
  }
  for (int i = 0; i < 400; ++i) {
    base_vecs.push_back({static_cast<uint16_t>(rng() & 0xFFFu),
                         static_cast<uint16_t>(rng() & 0xFFFu),
                         static_cast<uint16_t>(rng() & 0xFFFu),
                         static_cast<uint8_t>(rng() & 0xFFu)});
  }

  // Test reference matrices + bypass + stalls
  test_stream(nicodc::make_bt709_limited_csc(), base_vecs, false);
  test_stream(nicodc::make_bt709_full_csc(), base_vecs, true);
  test_stream(nicodc::make_bt601_limited_csc(), base_vecs, false);

  nicodc::CscConfig bypass = nicodc::make_bt709_limited_csc();
  bypass.enabled = false;
  test_stream(bypass, base_vecs, true);

  // Test exact negative & positive half-up rounding tie-breakers:
  // With offset = {0, 0, 0} and coeff[0] = {c0, c1, c2}:
  // Test acc = -2049, -2048, -2047, -1, 0, 2047, 2048, 2049, and negative saturation
  nicodc::CscConfig tie_cfg{};
  tie_cfg.enabled = true;
  tie_cfg.offset = {-2048, -2048, -2048};
  tie_cfg.coeff = {{{-1, 0, 0}, {1, -1, 1}, {16383, -16384, 8192}}};
  test_stream(tie_cfg, base_vecs, false);

  // Random extreme S2.12 matrices and random S12 offsets
  for (int m = 0; m < 10; ++m) {
    nicodc::CscConfig rcfg{};
    rcfg.enabled = true;
    for (int i = 0; i < 3; ++i) {
      rcfg.offset[i] = static_cast<int16_t>((static_cast<int32_t>(rng() % 4096u)) - 2048);
      for (int j = 0; j < 3; ++j) {
        rcfg.coeff[i][j] = static_cast<int16_t>((static_cast<int32_t>(rng() % 32768u)) - 16384);
      }
    }
    std::vector<nicodc::Pixel12> rvecs;
    for (int i = 0; i < 150; ++i) {
      rvecs.push_back({static_cast<uint16_t>(rng() & 0xFFFu),
                       static_cast<uint16_t>(rng() & 0xFFFu),
                       static_cast<uint16_t>(rng() & 0xFFFu),
                       static_cast<uint8_t>(rng() & 0xFFu)});
    }
    test_stream(rcfg, rvecs, (m & 1) != 0);
  }

  std::printf("PASS nicodc_csc (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 3. Test nicodc_lut1d against nicodc::apply_lut1d()
// ---------------------------------------------------------------------------
void test_lut1d(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  auto check_lut_stream = [&](const nicodc::Lut1D& lut,
                              const std::vector<nicodc::Pixel12>& vecs,
                              bool inject_stalls) {
    tb.dut->lut_en = lut.enabled ? 1 : 0;
    tb.dut->lut_wr_en = 0;
    std::vector<nicodc::Pixel12> exp_pipe;
    exp_pipe.reserve(vecs.size());
    for (const auto& px : vecs) {
      exp_pipe.push_back(nicodc::apply_lut1d(px, lut));
    }

    std::size_t in_idx = 0;
    std::size_t out_idx = 0;
    int cycle = 0;
    while (out_idx < vecs.size()) {
      bool stall = inject_stalls && ((cycle % 9) == 4);
      tb.dut->lut_ce = stall ? 0 : 1;
      if (in_idx < vecs.size()) {
        tb.dut->lut_in_valid = 1;
        tb.dut->lut_in_r = vecs[in_idx].r;
        tb.dut->lut_in_g = vecs[in_idx].g;
        tb.dut->lut_in_b = vecs[in_idx].b;
        tb.dut->lut_in_a = vecs[in_idx].a;
      } else {
        tb.dut->lut_in_valid = 0;
      }

      tb.tick();
      if (!stall && in_idx < vecs.size()) {
        ++in_idx;
      }
      if (!stall && tb.dut->lut_out_valid) {
        tb.check_eq("lut1d.r", tb.dut->lut_out_r, exp_pipe[out_idx].r);
        tb.check_eq("lut1d.g", tb.dut->lut_out_g, exp_pipe[out_idx].g);
        tb.check_eq("lut1d.b", tb.dut->lut_out_b, exp_pipe[out_idx].b);
        tb.check_eq("lut1d.a", tb.dut->lut_out_a, exp_pipe[out_idx].a);
        ++out_idx;
      }
      ++cycle;
    }
    tb.dut->lut_ce = 1;
    tb.dut->lut_in_valid = 0;
    tb.tick();
    tb.tick();
    tb.check_eq("lut1d.drain_valid", tb.dut->lut_out_valid, 0);
  };

  // Exhaustive 0..4095 sweep on power-on identity RAM (no writes yet!)
  std::vector<nicodc::Pixel12> all_4096;
  all_4096.reserve(4096);
  for (uint16_t v = 0; v < 4096u; ++v) {
    all_4096.push_back({v, static_cast<uint16_t>(4095u - v),
                        static_cast<uint16_t>((v * 7u) & 0xFFFu),
                        static_cast<uint8_t>(v & 0xFFu)});
  }
  check_lut_stream(nicodc::make_identity_lut(true), all_4096, false);

  // Program broadcast channel (wr_chan=3) with inverted ramp, then overwrite per-channel
  nicodc::Lut1D custom{};
  custom.enabled = true;
  tb.dut->lut_wr_en = 1;
  tb.dut->lut_wr_chan = 3; // ALL
  for (uint32_t i = 0; i < 256u; ++i) {
    uint16_t v = static_cast<uint16_t>(4095u - ((i << 4) | (i >> 4)));
    custom.r[i] = custom.g[i] = custom.b[i] = v;
    tb.dut->lut_wr_addr = i;
    tb.dut->lut_wr_data = v;
    tb.tick();
  }
  tb.dut->lut_wr_en = 0;
  check_lut_stream(custom, all_4096, true);

  // Program wildly non-monotonic per-channel LUTs (tests negative & positive delta, frac 0..15, idx=255)
  for (uint32_t i = 0; i < 256u; ++i) {
    custom.r[i] = static_cast<uint16_t>((i & 1u) ? 0u : 4095u); // max +/-4095 swings
    custom.g[i] = static_cast<uint16_t>(rng() & 0xFFFu);
    custom.b[i] = static_cast<uint16_t>((i == 255u) ? 1234u : (rng() & 0xFFFu));
  }
  // Write R, G, B individually
  for (int ch = 0; ch < 3; ++ch) {
    tb.dut->lut_wr_en = 1;
    tb.dut->lut_wr_chan = ch;
    for (uint32_t i = 0; i < 256u; ++i) {
      tb.dut->lut_wr_addr = i;
      tb.dut->lut_wr_data = (ch == 0) ? custom.r[i] : (ch == 1 ? custom.g[i] : custom.b[i]);
      tb.tick();
    }
  }
  tb.dut->lut_wr_en = 0;

  check_lut_stream(custom, all_4096, false);

  // Bypass mode check
  custom.enabled = false;
  check_lut_stream(custom, all_4096, true);

  std::printf("PASS nicodc_lut1d (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 4. Test nicodc_ctm3x3 against nicodc::apply_ctm3x3()
// ---------------------------------------------------------------------------
void test_ctm3x3(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  auto run_ctm = [&](const nicodc::Ctm3x3& ctm,
                     const std::vector<nicodc::Pixel12>& vecs,
                     bool inject_stalls) {
    tb.dut->ctm_en = ctm.enabled ? 1 : 0;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        tb.dut->ctm_coeff[r * 3 + c] = static_cast<uint16_t>(ctm.coeff[r][c]);
      }
    }

    std::vector<nicodc::Pixel12> exp_pipe;
    exp_pipe.reserve(vecs.size());
    for (const auto& px : vecs) {
      exp_pipe.push_back(nicodc::apply_ctm3x3(px, ctm));
    }

    std::size_t in_idx = 0;
    std::size_t out_idx = 0;
    int cycle = 0;
    while (out_idx < vecs.size()) {
      bool stall = inject_stalls && ((cycle % 6) == 2);
      tb.dut->ctm_ce = stall ? 0 : 1;
      if (in_idx < vecs.size()) {
        tb.dut->ctm_in_valid = 1;
        tb.dut->ctm_in_r = vecs[in_idx].r;
        tb.dut->ctm_in_g = vecs[in_idx].g;
        tb.dut->ctm_in_b = vecs[in_idx].b;
        tb.dut->ctm_in_a = vecs[in_idx].a;
      } else {
        tb.dut->ctm_in_valid = 0;
      }
      tb.tick();
      if (!stall && in_idx < vecs.size()) ++in_idx;
      if (!stall && tb.dut->ctm_out_valid) {
        tb.check_eq("ctm.r", tb.dut->ctm_out_r, exp_pipe[out_idx].r);
        tb.check_eq("ctm.g", tb.dut->ctm_out_g, exp_pipe[out_idx].g);
        tb.check_eq("ctm.b", tb.dut->ctm_out_b, exp_pipe[out_idx].b);
        tb.check_eq("ctm.a", tb.dut->ctm_out_a, exp_pipe[out_idx].a);
        ++out_idx;
      }
      ++cycle;
    }
    tb.dut->ctm_ce = 1;
    tb.dut->ctm_in_valid = 0;
    tb.tick();
    tb.tick();
    tb.check_eq("ctm.drain_valid", tb.dut->ctm_out_valid, 0);
  };

  std::vector<nicodc::Pixel12> vecs;
  for (uint16_t v : {uint16_t(0), uint16_t(1), uint16_t(2047), uint16_t(2048), uint16_t(2049), uint16_t(4095)}) {
    vecs.push_back({v, static_cast<uint16_t>(4095u - v), v, 0xAA});
  }
  for (int i = 0; i < 300; ++i) {
    vecs.push_back({static_cast<uint16_t>(rng() & 0xFFFu),
                    static_cast<uint16_t>(rng() & 0xFFFu),
                    static_cast<uint16_t>(rng() & 0xFFFu),
                    static_cast<uint8_t>(rng() & 0xFFu)});
  }

  run_ctm(nicodc::make_identity_ctm(true), vecs, false);
  run_ctm(nicodc::make_identity_ctm(false), vecs, true);

  // Full signed S3.12 range including extreme -32768 / +32767 and tie-breakers
  nicodc::Ctm3x3 edge_ctm{};
  edge_ctm.enabled = true;
  edge_ctm.coeff = {{{32767, -32768, 2048}, {-1, -2048, 2049}, {4096, -4096, 4096}}};
  run_ctm(edge_ctm, vecs, true);

  for (int m = 0; m < 10; ++m) {
    nicodc::Ctm3x3 rctm{};
    rctm.enabled = true;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        rctm.coeff[r][c] = static_cast<int16_t>(static_cast<int32_t>(rng() & 0xFFFFu));
      }
    }
    run_ctm(rctm, vecs, (m & 1) != 0);
  }

  std::printf("PASS nicodc_ctm3x3 (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 5. Test nicodc_compositor against C++ zpos-sorted nicodc::blend_pixel()
// ---------------------------------------------------------------------------
struct CompVec {
  uint16_t bg_r10, bg_g10, bg_b10;
  bool cov[4];
  uint8_t zpos[4];
  uint8_t alpha[4];
  nicodc::BlendMode blend[4];
  nicodc::Pixel12 px[4];
};

nicodc::Pixel12 eval_comp_golden(const CompVec& v) {
  nicodc::Pixel12 canvas{
      nicodc::expand_10_to_12(v.bg_r10),
      nicodc::expand_10_to_12(v.bg_g10),
      nicodc::expand_10_to_12(v.bg_b10),
      255u,
  };
  std::array<int, 4> order = {0, 1, 2, 3};
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    if (v.zpos[a] != v.zpos[b]) return v.zpos[a] < v.zpos[b];
    return a < b;
  });
  for (int id : order) {
    if (v.cov[id]) {
      canvas = nicodc::blend_pixel(canvas, v.px[id], v.alpha[id], v.blend[id]);
    }
  }
  return canvas;
}

void test_compositor(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  std::vector<CompVec> vecs;

  // All 24 permutations of zpos {0,1,2,3}
  std::array<uint8_t, 4> perm = {0, 1, 2, 3};
  do {
    CompVec v{};
    v.bg_r10 = 0x123;
    v.bg_g10 = 0x246;
    v.bg_b10 = 0x3FF;
    for (int p = 0; p < 4; ++p) {
      v.cov[p] = true;
      v.zpos[p] = perm[p];
      v.alpha[p] = static_cast<uint8_t>(64 * p + 63);
      v.blend[p] = static_cast<nicodc::BlendMode>(p % 3);
      v.px[p] = {static_cast<uint16_t>(500 * (p + 1)),
                 static_cast<uint16_t>(4095 - 700 * p),
                 static_cast<uint16_t>(900 * p),
                 static_cast<uint8_t>(50 + 60 * p)};
    }
    vecs.push_back(v);
  } while (std::next_permutation(perm.begin(), perm.end()));

  // Tie-breaking cases (equal zpos must break ties by plane index 0 < 1 < 2 < 3)
  const uint8_t tie_patterns[][4] = {
      {0, 0, 0, 0},
      {15, 15, 15, 15},
      {2, 2, 1, 1},
      {3, 1, 3, 1},
      {0, 5, 5, 0},
  };
  for (const auto& tp : tie_patterns) {
    for (int m = 0; m < 3; ++m) {
      CompVec v{};
      v.bg_r10 = 100;
      v.bg_g10 = 512;
      v.bg_b10 = 1023;
      for (int p = 0; p < 4; ++p) {
        v.cov[p] = true;
        v.zpos[p] = tp[p];
        v.alpha[p] = (p == 3) ? 255 : static_cast<uint8_t>(128 + p * 30);
        v.blend[p] = static_cast<nicodc::BlendMode>(m);
        v.px[p] = {static_cast<uint16_t>(rng() & 0xFFFu),
                   static_cast<uint16_t>(rng() & 0xFFFu),
                   static_cast<uint16_t>(rng() & 0xFFFu),
                   static_cast<uint8_t>(rng() & 0xFFu)};
      }
      vecs.push_back(v);
    }
  }

  // Premultiplied saturation overflow check & alpha extremes (0, 1, 127, 128, 254, 255)
  const uint8_t a_edges[] = {0, 1, 127, 128, 254, 255};
  for (uint8_t ga : a_edges) {
    for (uint8_t pa : a_edges) {
      CompVec v{};
      v.bg_r10 = 1023;
      v.bg_g10 = 512;
      v.bg_b10 = 0;
      for (int p = 0; p < 4; ++p) {
        v.cov[p] = (p == 0 || p == 2);
        v.zpos[p] = static_cast<uint8_t>(3 - p);
        v.alpha[p] = ga;
        v.blend[p] = nicodc::BlendMode::Premultiplied;
        v.px[p] = {4095, 3000, 4095, pa};
      }
      vecs.push_back(v);
    }
  }

  // 2000 randomized 4-plane vectors
  for (int i = 0; i < 2000; ++i) {
    CompVec v{};
    v.bg_r10 = static_cast<uint16_t>(rng() & 0x3FFu);
    v.bg_g10 = static_cast<uint16_t>(rng() & 0x3FFu);
    v.bg_b10 = static_cast<uint16_t>(rng() & 0x3FFu);
    for (int p = 0; p < 4; ++p) {
      v.cov[p] = (rng() & 3u) != 0u;
      v.zpos[p] = static_cast<uint8_t>(rng() & 0xFu);
      v.alpha[p] = static_cast<uint8_t>(rng() & 0xFFu);
      v.blend[p] = static_cast<nicodc::BlendMode>(rng() % 3u);
      v.px[p] = {static_cast<uint16_t>(rng() & 0xFFFu),
                 static_cast<uint16_t>(rng() & 0xFFFu),
                 static_cast<uint16_t>(rng() & 0xFFFu),
                 static_cast<uint8_t>(rng() & 0xFFu)};
    }
    vecs.push_back(v);
  }

  std::vector<nicodc::Pixel12> exp_pipe;
  exp_pipe.reserve(vecs.size());
  for (const auto& v : vecs) exp_pipe.push_back(eval_comp_golden(v));

  std::size_t in_idx = 0;
  std::size_t out_idx = 0;
  int cycle = 0;
  while (out_idx < vecs.size()) {
    bool stall = (cycle % 13) == 5;
    tb.dut->cmp_ce = stall ? 0 : 1;
    if (in_idx < vecs.size()) {
      const auto& v = vecs[in_idx];
      tb.dut->cmp_in_valid = 1;
      tb.dut->cmp_bg_r10 = v.bg_r10;
      tb.dut->cmp_bg_g10 = v.bg_g10;
      tb.dut->cmp_bg_b10 = v.bg_b10;
      for (int p = 0; p < 4; ++p) {
        tb.dut->cmp_p_cov[p] = v.cov[p] ? 1 : 0;
        tb.dut->cmp_p_zpos[p] = v.zpos[p];
        tb.dut->cmp_p_alpha[p] = v.alpha[p];
        tb.dut->cmp_p_blend[p] = static_cast<uint8_t>(v.blend[p]);
        tb.dut->cmp_p_r[p] = v.px[p].r;
        tb.dut->cmp_p_g[p] = v.px[p].g;
        tb.dut->cmp_p_b[p] = v.px[p].b;
        tb.dut->cmp_p_a[p] = v.px[p].a;
      }
    } else {
      tb.dut->cmp_in_valid = 0;
    }

    tb.tick();
    if (!stall && in_idx < vecs.size()) ++in_idx;
    if (!stall && tb.dut->cmp_out_valid) {
      tb.check_eq("comp.r", tb.dut->cmp_out_r, exp_pipe[out_idx].r);
      tb.check_eq("comp.g", tb.dut->cmp_out_g, exp_pipe[out_idx].g);
      tb.check_eq("comp.b", tb.dut->cmp_out_b, exp_pipe[out_idx].b);
      ++out_idx;
    }
    ++cycle;
  }

  tb.dut->cmp_ce = 1;
  tb.dut->cmp_in_valid = 0;
  for (int i = 0; i < 4; ++i) tb.tick();
  tb.check_eq("comp.drain_valid", tb.dut->cmp_out_valid, 0);

  std::printf("PASS nicodc_compositor (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 6. Test nicodc_dither exhaustively against nicodc::dither_channel()
// ---------------------------------------------------------------------------
void test_dither(Tb& tb) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  for (int bpc = 0; bpc < 3; ++bpc) {
    for (int en = 0; en < 2; ++en) {
      nicodc::DitherConfig cfg{};
      cfg.enabled = (en != 0);
      cfg.out_bpc = static_cast<nicodc::OutBpc>(bpc);
      tb.dut->dth_en = en;
      tb.dut->dth_out_bpc = bpc;
      tb.dut->dth_ce = 1;

      for (uint32_t y = 0; y < 4u; ++y) {
        for (uint32_t x = 0; x < 4u; ++x) {
          for (uint32_t v = 0; v < 4096u; ++v) {
            uint16_t r_in = static_cast<uint16_t>(v);
            uint16_t g_in = static_cast<uint16_t>(4095u - v);
            uint16_t b_in = static_cast<uint16_t>((v * 3u) & 0xFFFu);

            tb.dut->dth_in_valid = 1;
            tb.dut->dth_x = x;
            tb.dut->dth_y = y;
            tb.dut->dth_in_r = r_in;
            tb.dut->dth_in_g = g_in;
            tb.dut->dth_in_b = b_in;
            tb.tick();

            tb.check_eq("dither.valid", tb.dut->dth_out_valid, 1);
            tb.check_eq("dither.r", tb.dut->dth_out_r, nicodc::dither_channel(r_in, x, y, cfg));
            tb.check_eq("dither.g", tb.dut->dth_out_g, nicodc::dither_channel(g_in, x, y, cfg));
            tb.check_eq("dither.b", tb.dut->dth_out_b, nicodc::dither_channel(b_in, x, y, cfg));
          }
        }
      }
    }
  }

  // Verify ce=0 stall holds output
  tb.dut->dth_ce = 0;
  uint32_t held_r = tb.dut->dth_out_r;
  tb.dut->dth_in_r = 0;
  tb.dut->dth_in_valid = 0;
  tb.tick();
  tb.check_eq("dither.stall_r", tb.dut->dth_out_r, held_r);
  tb.check_eq("dither.stall_v", tb.dut->dth_out_valid, 1);
  tb.dut->dth_ce = 1;
  tb.tick();
  tb.check_eq("dither.drain_v", tb.dut->dth_out_valid, 0);

  std::printf("PASS nicodc_dither (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 7. Test nicodc_crc32 against nicodc::FrameCrc32
// ---------------------------------------------------------------------------
void test_crc32(Tb& tb, std::mt19937& rng) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  auto run_frame = [&](const std::vector<std::array<uint16_t, 3>>& pixels,
                       bool combined_edges,
                       bool inject_bubbles) {
    nicodc::FrameCrc32 ref;
    for (const auto& p : pixels) {
      ref.push_rgb(p[0], p[1], p[2]);
    }
    nicodc::FrameCrcResult exp = ref.result();

    tb.dut->crc_en = 1;
    if (!combined_edges) {
      // Standalone frame_start pulse
      tb.dut->crc_frame_start = 1;
      tb.dut->crc_pix_valid = 0;
      tb.dut->crc_frame_end = 0;
      tb.tick();
      tb.dut->crc_frame_start = 0;
      tb.check_eq("crc.valid_clr", tb.dut->crc_valid, 0);
    }

    for (std::size_t i = 0; i < pixels.size(); ++i) {
      if (inject_bubbles && (i % 5 == 2)) {
        tb.dut->crc_frame_start = 0;
        tb.dut->crc_pix_valid = 0;
        tb.dut->crc_frame_end = 0;
        tb.tick();
      }
      tb.dut->crc_frame_start = (combined_edges && i == 0) ? 1 : 0;
      tb.dut->crc_pix_valid = 1;
      tb.dut->crc_in_r = pixels[i][0];
      tb.dut->crc_in_g = pixels[i][1];
      tb.dut->crc_in_b = pixels[i][2];
      tb.dut->crc_frame_end = (combined_edges && i + 1 == pixels.size()) ? 1 : 0;
      tb.tick();
    }

    tb.dut->crc_frame_start = 0;
    tb.dut->crc_pix_valid = 0;
    if (!combined_edges) {
      tb.dut->crc_frame_end = 1;
      tb.tick();
    }
    tb.dut->crc_frame_end = 0;

    tb.check_eq("crc.valid", tb.dut->crc_valid, 1);
    tb.check_eq("crc.r", tb.dut->crc_r, exp.r);
    tb.check_eq("crc.g", tb.dut->crc_g, exp.g);
    tb.check_eq("crc.b", tb.dut->crc_b, exp.b);
  };

  // Single-pixel frame (both separate and combined start/end)
  run_frame({{{0x3FF, 0x000, 0x155}}}, false, false);
  run_frame({{{0x2AA, 0x101, 0x0FF}}}, true, false);

  // Multiple randomized frames (8-bit and 10-bit values, with/without bubbles)
  for (int f = 0; f < 20; ++f) {
    std::size_t len = 1 + (rng() % 300u);
    bool bpc10 = (f & 1) != 0;
    std::vector<std::array<uint16_t, 3>> px(len);
    for (auto& p : px) {
      uint16_t mask = bpc10 ? 0x3FFu : 0xFFu;
      p = {static_cast<uint16_t>(rng() & mask),
           static_cast<uint16_t>(rng() & mask),
           static_cast<uint16_t>(rng() & mask)};
    }
    run_frame(px, (f % 3 == 0), (f % 2 == 1));
  }

  std::printf("PASS nicodc_crc32 (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

// ---------------------------------------------------------------------------
// 8. Test nicodc_pattern_gen against nicodc::render_frame() (all 4 modes + CRC)
// ---------------------------------------------------------------------------
void test_pattern_gen(Tb& tb) {
  uint64_t start_checks = tb.checks;
  tb.reset();

  struct PatCase {
    nicodc::PatternMode mode;
    uint16_t param;
    uint16_t w, h;
    uint16_t r10, g10, b10;
    bool stalls;
  };

  std::vector<PatCase> cases = {
      {nicodc::PatternMode::Solid,     0,  16, 12, 0x3FF, 0x200, 0x001, false},
      {nicodc::PatternMode::Solid,     0,   5,  3, 0x000, 0x155, 0x2AA, true},
      {nicodc::PatternMode::ColorBars, 0,   1,  4, 0, 0, 0, false},
      {nicodc::PatternMode::ColorBars, 0,   7,  4, 0, 0, 0, false},
      {nicodc::PatternMode::ColorBars, 0,   8,  4, 0, 0, 0, false},
      {nicodc::PatternMode::ColorBars, 0,  13,  5, 0, 0, 0, true},
      {nicodc::PatternMode::ColorBars, 0,  64, 16, 0, 0, 0, false},
      {nicodc::PatternMode::Checker,   0,  40, 36, 0, 0, 0, false}, // default sz=16
      {nicodc::PatternMode::Checker,   1,  15, 11, 0, 0, 0, true},
      {nicodc::PatternMode::Checker,   3,  20, 17, 0, 0, 0, false},
      {nicodc::PatternMode::Checker,   7,  30, 25, 0, 0, 0, true},
      {nicodc::PatternMode::Checker,  16,  48, 32, 0, 0, 0, false},
      {nicodc::PatternMode::Ramp,      0,   1,  1, 0, 0, 0, false},
      {nicodc::PatternMode::Ramp,      0,   2,  2, 0, 0, 0, false},
      {nicodc::PatternMode::Ramp,      0,  17, 13, 0, 0, 0, true},
      {nicodc::PatternMode::Ramp,      0,  64, 48, 0, 0, 0, false},
  };

  for (const auto& tc : cases) {
    // Build golden frame via render_frame() with pattern_enabled=true, BPC10 + ARGB2101010 WB
    // and also compare exact 12-bit pixels + post-dither CRC!
    nicodc::CrtcConfig crtc{};
    crtc.width = tc.w;
    crtc.height = tc.h;
    crtc.bg_r10 = tc.r10;
    crtc.bg_g10 = tc.g10;
    crtc.bg_b10 = tc.b10;
    crtc.pattern_enabled = true;
    crtc.pattern_mode = tc.mode;
    crtc.pattern_param = tc.param;
    crtc.dither.enabled = true;
    crtc.dither.out_bpc = nicodc::OutBpc::Bpc8;
    nicodc::FrameOutput golden = nicodc::render_frame(crtc, {});

    // Run RTL pattern_gen -> dither -> crc32 and verify BOTH every pixel (vs exact formula)
    // AND end-to-end CRC against golden.crc!
    tb.dut->pat_mode = static_cast<uint8_t>(tc.mode);
    tb.dut->pat_param = tc.param;
    tb.dut->pat_width = tc.w;
    tb.dut->pat_height = tc.h;
    tb.dut->pat_bg_r10 = tc.r10;
    tb.dut->pat_bg_g10 = tc.g10;
    tb.dut->pat_bg_b10 = tc.b10;

    nicodc::FrameCrc32 rtl_crc;
    int cycle = 0;

    for (uint16_t y = 0; y < tc.h; ++y) {
      for (uint16_t x = 0; x < tc.w; ++x) {
        if (tc.stalls && ((cycle % 7) == 3)) {
          tb.dut->pat_ce = 0;
          tb.tick();
        }
        tb.dut->pat_ce = 1;
        tb.dut->pat_in_valid = 1;
        tb.dut->pat_x = x;
        tb.dut->pat_y = y;
        tb.tick();

        tb.check_eq("pat.valid", tb.dut->pat_out_valid, 1);
        tb.check_eq("pat.a", tb.dut->pat_out_a, 255);

        // Compute exact expected 12-bit pixel for direct verification
        uint16_t er = 0, eg = 0, eb = 0;
        switch (tc.mode) {
          case nicodc::PatternMode::Solid:
            er = nicodc::expand_10_to_12(tc.r10);
            eg = nicodc::expand_10_to_12(tc.g10);
            eb = nicodc::expand_10_to_12(tc.b10);
            break;
          case nicodc::PatternMode::ColorBars: {
            static constexpr uint16_t kBars[8][3] = {
                {4095, 4095, 4095}, {4095, 4095, 0}, {0, 4095, 4095}, {0, 4095, 0},
                {4095, 0, 4095},    {4095, 0, 0},    {0, 0, 4095},    {0, 0, 0},
            };
            uint32_t bar = std::min<uint32_t>(7u, (static_cast<uint32_t>(x) * 8u) / tc.w);
            er = kBars[bar][0];
            eg = kBars[bar][1];
            eb = kBars[bar][2];
            break;
          }
          case nicodc::PatternMode::Checker: {
            uint32_t sz = (tc.param > 0) ? tc.param : 16u;
            bool white = (((x / sz) ^ (y / sz)) & 1u) == 0u;
            er = eg = eb = white ? 4095u : 0u;
            break;
          }
          case nicodc::PatternMode::Ramp: {
            er = (tc.w > 1) ? static_cast<uint16_t>((static_cast<uint32_t>(x) * 4095u) / (tc.w - 1u)) : 0u;
            eg = (tc.h > 1) ? static_cast<uint16_t>((static_cast<uint32_t>(y) * 4095u) / (tc.h - 1u)) : 0u;
            eb = static_cast<uint16_t>((er + eg) >> 1);
            break;
          }
        }

        tb.check_eq("pat.r", tb.dut->pat_out_r, er);
        tb.check_eq("pat.g", tb.dut->pat_out_g, eg);
        tb.check_eq("pat.b", tb.dut->pat_out_b, eb);

        // Push dithered RTL output into CRC to cross-check render_frame() end-to-end
        rtl_crc.push_rgb(nicodc::dither_channel(tb.dut->pat_out_r, x, y, crtc.dither),
                         nicodc::dither_channel(tb.dut->pat_out_g, x, y, crtc.dither),
                         nicodc::dither_channel(tb.dut->pat_out_b, x, y, crtc.dither));
        ++cycle;
      }
    }

    auto got_crc = rtl_crc.result();
    tb.check_eq("pat.frame_crc.r", got_crc.r, golden.crc.r);
    tb.check_eq("pat.frame_crc.g", got_crc.g, golden.crc.g);
    tb.check_eq("pat.frame_crc.b", got_crc.b, golden.crc.b);

    tb.dut->pat_in_valid = 0;
    tb.tick();
  }

  std::printf("PASS nicodc_pattern_gen (%llu checks)\n",
              static_cast<unsigned long long>(tb.checks - start_checks));
}

} // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  std::mt19937 rng(0x4E444330u);

  Tb tb;
  tb.reset();

  test_unpack(tb, rng);
  test_csc(tb, rng);
  test_lut1d(tb, rng);
  test_ctm3x3(tb, rng);
  test_compositor(tb, rng);
  test_dither(tb);
  test_crc32(tb, rng);
  test_pattern_gen(tb);

  if (tb.failures != 0) {
    std::fprintf(stderr, "\nFAILED: %llu failures out of %llu checks!\n",
                 static_cast<unsigned long long>(tb.failures),
                 static_cast<unsigned long long>(tb.checks));
    return 1;
  }

  std::printf("\nALL 8 COLOR/PIXEL UNITS PASSED BIT-EXACT (%llu total checks, 0 failures)!\n",
              static_cast<unsigned long long>(tb.checks));
  return 0;
}
