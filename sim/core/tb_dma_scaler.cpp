// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <vector>

#include "verilated.h"
#include "Vnicodc_dma_tb_wrap.h"

#include "nicodc/pipeline.hpp"
#include "nicodc/t64k.hpp"

double sc_time_stamp() { return 0.0; }

namespace {

// Helper to replicate RTL unpack of (out_raw0, out_raw1) into Pixel12 for verification against unpack_plane_pixel
nicodc::Pixel12 unpack_raw_words(nicodc::PixelFormat fmt, uint32_t raw0, uint32_t raw1) {
  nicodc::Pixel12 px{};
  switch (fmt) {
    case nicodc::PixelFormat::XRGB8888:
    case nicodc::PixelFormat::ARGB8888:
    case nicodc::PixelFormat::XBGR8888:
    case nicodc::PixelFormat::ABGR8888: {
      const uint8_t c2 = static_cast<uint8_t>((raw0 >> 16) & 0xFFu);
      const uint8_t c1 = static_cast<uint8_t>((raw0 >> 8) & 0xFFu);
      const uint8_t c0 = static_cast<uint8_t>(raw0 & 0xFFu);
      const uint8_t a8 = static_cast<uint8_t>((raw0 >> 24) & 0xFFu);
      const bool is_bgr = (fmt == nicodc::PixelFormat::XBGR8888 || fmt == nicodc::PixelFormat::ABGR8888);
      const bool has_a  = (fmt == nicodc::PixelFormat::ARGB8888 || fmt == nicodc::PixelFormat::ABGR8888);
      px.r = nicodc::expand_8_to_12(is_bgr ? c0 : c2);
      px.g = nicodc::expand_8_to_12(c1);
      px.b = nicodc::expand_8_to_12(is_bgr ? c2 : c0);
      px.a = has_a ? a8 : 255u;
      break;
    }
    case nicodc::PixelFormat::RGB565: {
      const uint16_t w = static_cast<uint16_t>(raw0 & 0xFFFFu);
      px.r = nicodc::expand_5_to_12((w >> 11) & 0x1Fu);
      px.g = nicodc::expand_6_to_12((w >> 5) & 0x3Fu);
      px.b = nicodc::expand_5_to_12(w & 0x1Fu);
      px.a = 255u;
      break;
    }
    case nicodc::PixelFormat::XRGB2101010:
    case nicodc::PixelFormat::ARGB2101010: {
      px.r = nicodc::expand_10_to_12((raw0 >> 20) & 0x3FFu);
      px.g = nicodc::expand_10_to_12((raw0 >> 10) & 0x3FFu);
      px.b = nicodc::expand_10_to_12(raw0 & 0x3FFu);
      px.a = (fmt == nicodc::PixelFormat::ARGB2101010) ? nicodc::expand_2_to_8((raw0 >> 30) & 3u) : 255u;
      break;
    }
    case nicodc::PixelFormat::NV12: {
      const uint8_t y8 = static_cast<uint8_t>(raw0 & 0xFFu);
      const uint8_t u8 = static_cast<uint8_t>(raw1 & 0xFFu);
      const uint8_t v8 = static_cast<uint8_t>((raw1 >> 8) & 0xFFu);
      px.r = static_cast<uint16_t>(y8) << 4;
      px.g = static_cast<uint16_t>(u8) << 4;
      px.b = static_cast<uint16_t>(v8) << 4;
      px.a = 255u;
      break;
    }
    case nicodc::PixelFormat::P010: {
      const uint16_t y16 = static_cast<uint16_t>(raw0 & 0xFFFFu);
      const uint16_t u16 = static_cast<uint16_t>(raw1 & 0xFFFFu);
      const uint16_t v16 = static_cast<uint16_t>((raw1 >> 16) & 0xFFFFu);
      px.r = static_cast<uint16_t>((y16 >> 4) & 0xFFCu);
      px.g = static_cast<uint16_t>((u16 >> 4) & 0xFFCu);
      px.b = static_cast<uint16_t>((v16 >> 4) & 0xFFCu);
      px.a = 255u;
      break;
    }
  }
  return px;
}

// Build a custom polyphase scaler with negative sidelobes (bicubic/Catmull-Rom + 8-tap Lanczos-like)
nicodc::ScalerConfig make_lanczos_scaler(uint32_t src_w, uint32_t src_h, uint32_t dst_w, uint32_t dst_h,
                                         uint8_t init_x, uint8_t init_y, bool h_en, bool v_en) {
  nicodc::ScalerConfig cfg{};
  cfg.enabled = true;
  cfg.h_en = h_en;
  cfg.v_en = v_en;
  cfg.nearest = false;
  cfg.step_x = static_cast<uint32_t>((static_cast<uint64_t>(src_w) << 16) / dst_w);
  cfg.step_y = static_cast<uint32_t>((static_cast<uint64_t>(src_h) << 16) / dst_h);
  cfg.init_phase_x = init_x;
  cfg.init_phase_y = init_y;

  auto sinc = [](double x) -> double {
    if (std::abs(x) < 1e-9) return 1.0;
    const double px = 3.14159265358979323846 * x;
    return std::sin(px) / px;
  };
  auto lanczos = [&](double x, double a) -> double {
    if (std::abs(x) >= a) return 0.0;
    return sinc(x) * sinc(x / a);
  };

  for (uint32_t p = 0; p < 64u; ++p) {
    const double f = static_cast<double>(p) / 64.0;
    // 8-tap horizontal (Lanczos4)
    double w_h[8];
    double sum_h = 0.0;
    for (int t = 0; t < 8; ++t) {
      w_h[t] = lanczos((t - 3) - f, 4.0);
      sum_h += w_h[t];
    }
    int sum_i = 0;
    for (int t = 0; t < 8; ++t) {
      int16_t v = static_cast<int16_t>(std::llround((w_h[t] / sum_h) * 1024.0));
      v = std::clamp<int16_t>(v, -2048, 2047);
      cfg.h_coeffs[p][t] = v;
      sum_i += v;
    }
    cfg.h_coeffs[p][3] = static_cast<int16_t>(cfg.h_coeffs[p][3] + (1024 - sum_i));

    // 4-tap vertical (Lanczos2)
    double w_v[4];
    double sum_v = 0.0;
    for (int t = 0; t < 4; ++t) {
      w_v[t] = lanczos((t - 1) - f, 2.0);
      sum_v += w_v[t];
    }
    int sum_vi = 0;
    for (int t = 0; t < 4; ++t) {
      int16_t v = static_cast<int16_t>(std::llround((w_v[t] / sum_v) * 1024.0));
      v = std::clamp<int16_t>(v, -2048, 2047);
      cfg.v_coeffs[p][t] = v;
      sum_vi += v;
    }
    cfg.v_coeffs[p][1] = static_cast<int16_t>(cfg.v_coeffs[p][1] + (1024 - sum_vi));
  }
  return cfg;
}

struct SimEnv {
  Vnicodc_dma_tb_wrap* dut = nullptr;
  uint64_t cycle = 0;

  void init_inputs() {
    dut->clk = 0;
    dut->rst_n = 0;
    dut->addr_modifier = 0;
    dut->addr_eb_log2 = 0;
    dut->addr_x = 0;
    dut->addr_y = 0;
    dut->addr_surf_w = 0;
    dut->addr_surf_h = 0;
    dut->addr_pitch = 0;

    dut->pf_line_start = 0;
    dut->pf_urgent = 0;
    dut->pf_out_ready = 0xF;
    for (int i = 0; i < 4; ++i) {
      dut->pf_src_y[i] = 0;
      dut->pf_src_w[i] = 0;
      dut->pf_src_h[i] = 0;
      dut->pf_fmt[i] = 0;
      dut->pf_mod[i] = 0;
      dut->pf_fb0[i] = 0;
      dut->pf_pitch0[i] = 0;
      dut->pf_fb1[i] = 0;
      dut->pf_pitch1[i] = 0;
    }
    dut->rd_arready = 1;
    dut->rd_rvalid = 0;
    dut->rd_rid = 0;
    dut->rd_rdata = 0;
    dut->rd_rlast = 0;
    dut->rd_rresp = 0;

    dut->sc_coeff_wr_en = 0;
    dut->sc_coeff_axis = 0;
    dut->sc_coeff_phase = 0;
    dut->sc_coeff_tap = 0;
    dut->sc_coeff_data = 0;
    dut->sc_frame_start = 0;
    dut->sc_scaler_en = 0;
    dut->sc_h_en = 0;
    dut->sc_v_en = 0;
    dut->sc_nearest = 0;
    dut->sc_src_w = 0;
    dut->sc_src_h = 0;
    dut->sc_dst_w = 0;
    dut->sc_dst_h = 0;
    dut->sc_step_x = 0x10000;
    dut->sc_step_y = 0x10000;
    dut->sc_init_phase_x = 0;
    dut->sc_init_phase_y = 0;
    dut->sc_req_line_ready = 1;
    dut->sc_in_valid = 0;
    dut->sc_in_r = 0;
    dut->sc_in_g = 0;
    dut->sc_in_b = 0;
    dut->sc_in_a = 0;
    dut->sc_in_eol = 0;
    dut->sc_dst_line_start = 0;
    dut->sc_dst_y = 0;
    dut->sc_out_ready = 1;

    dut->wb_frame_start = 0;
    dut->wb_en = 0;
    dut->wb_format = 0;
    dut->wb_out_bpc = 0;
    dut->wb_addr = 0;
    dut->wb_pitch = 0;
    dut->wb_width = 0;
    dut->wb_height = 0;
    dut->wb_in_valid = 0;
    dut->wb_in_r = 0;
    dut->wb_in_g = 0;
    dut->wb_in_b = 0;
    dut->wb_in_eol = 0;
    dut->wb_in_eof = 0;
    dut->wb_awready = 1;
    dut->wb_wready = 1;
    dut->wb_bvalid = 0;
    dut->wb_bresp = 0;
  }

  void tick() {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    ++cycle;
  }

  void reset() {
    dut->rst_n = 0;
    for (int i = 0; i < 4; ++i) tick();
    dut->rst_n = 1;
    tick();
  }
};

// =========================================================================
// Test 1: nicodc_t64k_addr vs nicodc::surface_2d_offset
// =========================================================================
void test_t64k_addr(SimEnv& env) {
  std::printf("[TEST 1] nicodc_t64k_addr vs nicodc::surface_2d_offset...\n");
  uint64_t checks = 0;
  std::mt19937 rng(0x12345678u);

  struct SurfCase {
    uint32_t w, h, pitch;
  };
  const SurfCase cases[] = {
      {1, 1, 256},
      {16, 16, 256},
      {63, 45, 512},
      {127, 127, 512},
      {128, 64, 512},
      {128, 128, 512},
      {255, 127, 1024},
      {256, 128, 1024},
      {256, 256, 1024},
      {333, 277, 1536},
      {1920, 1080, 7680},
      {3840, 2160, 15360},
  };

  for (uint32_t mod = 0; mod <= 1; ++mod) {
    for (uint32_t eb_log2 = 0; eb_log2 <= 2; ++eb_log2) {
      const uint32_t eb = 1u << eb_log2;
      for (const auto& sc : cases) {
        env.dut->addr_modifier = mod;
        env.dut->addr_eb_log2  = eb_log2;
        env.dut->addr_surf_w   = sc.w;
        env.dut->addr_surf_h   = sc.h;
        env.dut->addr_pitch    = sc.pitch;

        if (sc.w <= 64 && sc.h <= 64) {
          for (uint32_t y = 0; y < sc.h; ++y) {
            for (uint32_t x = 0; x < sc.w; ++x) {
              env.dut->addr_x = x;
              env.dut->addr_y = y;
              env.dut->eval();
              const uint64_t exp = nicodc::surface_2d_offset(
                  mod ? nicodc::LayoutModifier::T64K : nicodc::LayoutModifier::Linear,
                  x, y, sc.w, sc.h, sc.pitch, eb);
              if (env.dut->addr_byte_offset != exp) {
                std::fprintf(stderr,
                             "FAIL t64k_addr: mod=%u eb=%u (%u,%u) in %ux%u pitch=%u got=%u exp=%llu\n",
                             mod, eb, x, y, sc.w, sc.h, sc.pitch, env.dut->addr_byte_offset,
                             static_cast<unsigned long long>(exp));
                std::exit(1);
              }
              ++checks;
            }
          }
        } else {
          // Boundary corners + 500 random points
          const uint32_t bx[] = {0, 1, 7, 8, 15, 16, 127, 128, 255, 256, sc.w - 1};
          const uint32_t by[] = {0, 1, 7, 8, 15, 16, 127, 128, 255, 256, sc.h - 1};
          for (uint32_t y : by) {
            if (y >= sc.h) continue;
            for (uint32_t x : bx) {
              if (x >= sc.w) continue;
              env.dut->addr_x = x;
              env.dut->addr_y = y;
              env.dut->eval();
              const uint64_t exp = nicodc::surface_2d_offset(
                  mod ? nicodc::LayoutModifier::T64K : nicodc::LayoutModifier::Linear,
                  x, y, sc.w, sc.h, sc.pitch, eb);
              if (env.dut->addr_byte_offset != exp) {
                std::fprintf(stderr,
                             "FAIL t64k_addr boundary: mod=%u eb=%u (%u,%u) in %ux%u got=%u exp=%llu\n",
                             mod, eb, x, y, sc.w, sc.h, env.dut->addr_byte_offset,
                             static_cast<unsigned long long>(exp));
                std::exit(1);
              }
              ++checks;
            }
          }
          for (int k = 0; k < 500; ++k) {
            const uint32_t x = rng() % sc.w;
            const uint32_t y = rng() % sc.h;
            env.dut->addr_x = x;
            env.dut->addr_y = y;
            env.dut->eval();
            const uint64_t exp = nicodc::surface_2d_offset(
                mod ? nicodc::LayoutModifier::T64K : nicodc::LayoutModifier::Linear,
                x, y, sc.w, sc.h, sc.pitch, eb);
            if (env.dut->addr_byte_offset != exp) {
              std::fprintf(stderr,
                           "FAIL t64k_addr rand: mod=%u eb=%u (%u,%u) in %ux%u got=%u exp=%llu\n",
                           mod, eb, x, y, sc.w, sc.h, env.dut->addr_byte_offset,
                           static_cast<unsigned long long>(exp));
              std::exit(1);
            }
            ++checks;
          }
        }
      }
    }
  }
  std::printf("  PASS (%llu address checks bit-exact)\n", static_cast<unsigned long long>(checks));
}

// =========================================================================
// AXI4 Read Slave model for nicodc_plane_fetch + nicodc_axi_rd_arb
// Supports:
//   - Variable or fixed high latency (e.g. 200-cycle direct sys-mem scanout)
//   - True RID-based out-of-order & beat-interleaved R-channel responses
//   - Strict AXI4 AR stability & 4 KiB boundary protocol checks
// =========================================================================
struct AxiRdBurst {
  uint64_t addr;
  uint32_t len;
  uint32_t beat;
  uint32_t id;
  uint64_t seq;
  int delay;
};

struct AxiRdSlave {
  const std::vector<uint8_t>* mem = nullptr;
  std::deque<AxiRdBurst> id_q[4];
  std::mt19937 rng{0xCAFEBABEu};

  // Mode knobs
  bool ooo_interleave = false;
  int fixed_latency = -1; // >=0 forces exact burst latency (e.g. 200 cycles)

  // R-channel hold state (AXI4 requires RVALID/RDATA/RID/RLAST stable while !RREADY)
  bool r_holding = false;
  uint32_t active_rid = 0;
  uint32_t rr_rid_cursor = 0;
  uint32_t last_served_rid = 0xFFu;
  bool last_served_was_midburst = false;

  // Statistics
  uint64_t next_seq = 1;
  uint64_t max_completed_seq = 0;
  uint64_t total_bursts = 0;
  uint64_t urgent_bursts = 0;
  uint64_t master_grants[4] = {0, 0, 0, 0};
  uint64_t ooo_completions = 0;
  uint64_t beat_interleaves = 0;
  uint64_t max_in_flight_bursts = 0;
  uint64_t max_in_flight_beats = 0;

  // Stability check
  bool prev_arvalid = false;
  uint64_t prev_araddr = 0;
  uint32_t prev_arlen = 0;
  uint32_t prev_arid = 0;
  uint32_t prev_arqos = 0;

  void reset_stats() {
    total_bursts = 0;
    urgent_bursts = 0;
    for (int i = 0; i < 4; ++i) master_grants[i] = 0;
    ooo_completions = 0;
    beat_interleaves = 0;
    max_in_flight_bursts = 0;
    max_in_flight_beats = 0;
    max_completed_seq = 0;
    last_served_rid = 0xFFu;
    last_served_was_midburst = false;
  }

  std::size_t total_queued_bursts() const {
    return id_q[0].size() + id_q[1].size() + id_q[2].size() + id_q[3].size();
  }

  uint64_t total_queued_beats() const {
    uint64_t beats = 0;
    for (int i = 0; i < 4; ++i) {
      for (const auto& b : id_q[i]) {
        beats += (b.len + 1u - b.beat);
      }
    }
    return beats;
  }

  void step_before_posedge(Vnicodc_dma_tb_wrap* dut, bool stall_mode) {
    // Check AXI AR stability when stalled
    if (prev_arvalid) {
      if (!dut->rd_arvalid || dut->rd_araddr != prev_araddr ||
          dut->rd_arlen != prev_arlen || dut->rd_arid != prev_arid ||
          dut->rd_arqos != prev_arqos) {
        std::fprintf(stderr, "FAIL AXI4 RD protocol: AR changed while ARVALID && !ARREADY!\n");
        std::exit(1);
      }
    }

    // Choose which ready ID to drive on R channel if not currently holding an unaccepted beat
    if (!r_holding) {
      int chosen = -1;
      const bool drop_r = stall_mode && ((rng() % 5u) == 0u);
      if (!drop_r) {
        if (ooo_interleave) {
          // Rotate cursor each beat so different IDs actively interleave beat-by-beat!
          for (int k = 0; k < 4; ++k) {
            const uint32_t cand = (rr_rid_cursor + static_cast<uint32_t>(k)) & 3u;
            if (!id_q[cand].empty() && id_q[cand].front().delay <= 0) {
              chosen = static_cast<int>(cand);
              rr_rid_cursor = (cand + 1u) & 3u;
              break;
            }
          }
        } else {
          // In-order across all IDs by lowest seq
          uint64_t best_seq = ~0ull;
          for (int i = 0; i < 4; ++i) {
            if (!id_q[i].empty() && id_q[i].front().delay <= 0 && id_q[i].front().seq < best_seq) {
              best_seq = id_q[i].front().seq;
              chosen = i;
            }
          }
        }
      }
      if (chosen >= 0) {
        r_holding = true;
        active_rid = static_cast<uint32_t>(chosen);
      }
    }

    if (r_holding) {
      const auto& b = id_q[active_rid].front();
      const uint64_t byte_addr = b.addr + static_cast<uint64_t>(b.beat) * 8u;
      uint64_t word = 0;
      for (int i = 0; i < 8; ++i) {
        uint8_t v = (byte_addr + i < mem->size()) ? (*mem)[byte_addr + i] : 0u;
        word |= static_cast<uint64_t>(v) << (i * 8);
      }
      dut->rd_rvalid = 1;
      dut->rd_rdata  = word;
      dut->rd_rid    = b.id;
      dut->rd_rlast  = (b.beat == b.len) ? 1 : 0;
      dut->rd_rresp  = 0;
    } else {
      dut->rd_rvalid = 0;
      dut->rd_rlast  = 0;
    }

    // Drive ARREADY
    dut->rd_arready = (total_queued_bursts() < 8 && (!stall_mode || ((rng() % 3u) != 0u))) ? 1 : 0;
  }

  void sample_at_posedge(Vnicodc_dma_tb_wrap* dut) {
    // Sample AR handshake
    if (dut->rd_arvalid && dut->rd_arready) {
      prev_arvalid = false;
      // Protocol checks: 8B aligned, 64-bit ARSIZE=3, INCR ARBURST=1, max 64 beats, never crossing 4KiB
      const uint64_t addr  = dut->rd_araddr;
      const uint32_t len   = dut->rd_arlen;
      const uint32_t size  = dut->rd_arsize;
      const uint32_t burst = dut->rd_arburst;
      if ((addr & 7u) != 0 || size != 3u || burst != 1u || len > 63u) {
        std::fprintf(stderr, "FAIL AXI4 RD burst params: addr=0x%llx len=%u size=%u burst=%u\n",
                     static_cast<unsigned long long>(addr), len, size, burst);
        std::exit(1);
      }
      if ((addr >> 12) != ((addr + (len + 1u) * 8u - 1u) >> 12)) {
        std::fprintf(stderr, "FAIL AXI4 RD 4KiB crossing: addr=0x%llx len=%u\n",
                     static_cast<unsigned long long>(addr), len);
        std::exit(1);
      }
      AxiRdBurst b{};
      b.addr = addr;
      b.len  = len;
      b.beat = 0;
      b.id   = dut->rd_arid & 3u;
      b.seq  = next_seq++;
      if (fixed_latency >= 0) {
        b.delay = fixed_latency;
      } else if (ooo_interleave) {
        // Deliberately skew latencies across IDs so later bursts overtake earlier bursts!
        const int base_lat[4] = {18, 10, 4, 1};
        b.delay = base_lat[b.id] + static_cast<int>(rng() % 5u);
      } else {
        b.delay = static_cast<int>(rng() % 4u);
      }
      id_q[b.id].push_back(b);
      ++total_bursts;
      if (dut->rd_arqos >= 8) ++urgent_bursts;
      ++master_grants[b.id];
      max_in_flight_bursts = std::max<uint64_t>(max_in_flight_bursts, total_queued_bursts());
      max_in_flight_beats  = std::max<uint64_t>(max_in_flight_beats, total_queued_beats());
    } else if (dut->rd_arvalid && !dut->rd_arready) {
      prev_arvalid = true;
      prev_araddr  = dut->rd_araddr;
      prev_arlen   = dut->rd_arlen;
      prev_arid    = dut->rd_arid;
      prev_arqos   = dut->rd_arqos;
    } else {
      prev_arvalid = false;
    }

    // Advance delays for all queued bursts (models independent memory channels/pipelining)
    for (int i = 0; i < 4; ++i) {
      for (auto& b : id_q[i]) {
        if (b.delay > 0) b.delay--;
      }
    }

    // Advance R beat if accepted
    if (r_holding && dut->rd_rvalid && dut->rd_rready) {
      auto& b = id_q[active_rid].front();
      if (last_served_was_midburst && last_served_rid != active_rid) {
        ++beat_interleaves;
      }
      const bool is_last = (b.beat == b.len);
      last_served_rid = active_rid;
      last_served_was_midburst = !is_last;

      if (is_last) {
        if (b.seq < max_completed_seq) {
          ++ooo_completions;
        } else {
          max_completed_seq = b.seq;
        }
        id_q[active_rid].pop_front();
      } else {
        b.beat++;
      }
      r_holding = false;
    }
  }
};

// =========================================================================
// Test 2 & 3: nicodc_plane_fetch (all 9 formats, linear + t64k tail/full)
//             AND nicodc_axi_rd_arb (4 concurrent masters, urgent QoS,
//             true RID out-of-order + beat-interleaved completions,
//             200-cycle high-latency sys-mem scanout, and linebuf caching)
// =========================================================================
void test_plane_fetch_and_arb(SimEnv& env) {
  std::printf("[TEST 2] nicodc_plane_fetch + nicodc_axi_rd_arb (all 9 formats, linear & t64k)...\n");

  // 2 MiB simulated DRAM filled with deterministic pseudorandom data
  std::vector<uint8_t> dram(2u * 1024u * 1024u);
  std::mt19937 rng(0x55AA1234u);
  for (auto& b : dram) b = static_cast<uint8_t>(rng() & 0xFFu);

  AxiRdSlave axi;
  axi.mem = &dram;

  auto run_single_plane = [&](int idx, nicodc::PixelFormat fmt, nicodc::LayoutModifier mod,
                              uint32_t w, uint32_t h, uint32_t fb0_off, uint32_t pitch0,
                              uint32_t fb1_off, uint32_t pitch1, bool stall_mode,
                              const std::vector<uint32_t>* custom_rows = nullptr) {
    nicodc::PlaneConfig p{};
    p.format    = fmt;
    p.modifier  = mod;
    p.src_w     = w;
    p.src_h     = h;
    p.fb0       = dram.data() + fb0_off;
    p.fb0_size  = dram.size() - fb0_off;
    p.fb0_pitch = pitch0;
    p.fb1       = dram.data() + fb1_off;
    p.fb1_size  = dram.size() - fb1_off;
    p.fb1_pitch = pitch1;

    env.dut->pf_src_w[idx]  = w;
    env.dut->pf_src_h[idx]  = h;
    env.dut->pf_fmt[idx]    = static_cast<uint32_t>(fmt);
    env.dut->pf_mod[idx]    = static_cast<uint32_t>(mod);
    env.dut->pf_fb0[idx]    = fb0_off;
    env.dut->pf_pitch0[idx] = pitch0;
    env.dut->pf_fb1[idx]    = fb1_off;
    env.dut->pf_pitch1[idx] = pitch1;

    std::vector<uint32_t> rows;
    if (custom_rows) {
      rows = *custom_rows;
    } else if (h <= 16) {
      for (uint32_t y = 0; y < h; ++y) rows.push_back(y);
    } else {
      rows = {0, 1, 7, 8, 15, 16, 127, 128, h - 1};
    }

    for (uint32_t y : rows) {
      if (y >= h) continue;
      env.dut->pf_src_y[idx] = y;
      env.dut->pf_line_start = (1u << idx);
      axi.step_before_posedge(env.dut, stall_mode);
      env.dut->eval();
      axi.sample_at_posedge(env.dut);
      env.tick();
      env.dut->pf_line_start = 0;

      uint32_t x = 0;
      bool saw_done = false;
      int guard = 0;
      while (!saw_done) {
        if (++guard > 400000) {
          std::fprintf(stderr, "FAIL plane_fetch timeout fmt=%u mod=%u y=%u x=%u/%u\n",
                       static_cast<uint32_t>(fmt), static_cast<uint32_t>(mod), y, x, w);
          std::exit(1);
        }
        const bool rdy = !stall_mode || ((rng() % 3u) != 0u);
        env.dut->pf_out_ready = rdy ? 0xFu : 0u;
        axi.step_before_posedge(env.dut, stall_mode);
        env.dut->eval();

        if (((env.dut->pf_out_valid >> idx) & 1u) && rdy) {
          const uint32_t raw0 = env.dut->pf_out_raw0[idx];
          const uint32_t raw1 = env.dut->pf_out_raw1[idx];
          const bool eol      = ((env.dut->pf_out_eol >> idx) & 1u) != 0;
          const nicodc::Pixel12 got = unpack_raw_words(fmt, raw0, raw1);
          const nicodc::Pixel12 exp = nicodc::unpack_plane_pixel(p, x, y);
          if (got != exp || eol != (x == w - 1u)) {
            std::fprintf(stderr,
                         "FAIL plane_fetch fmt=%u mod=%u (%u,%u): got=(%u,%u,%u,%u eol=%d) exp=(%u,%u,%u,%u)\n",
                         static_cast<uint32_t>(fmt), static_cast<uint32_t>(mod), x, y,
                         got.r, got.g, got.b, got.a, static_cast<int>(eol),
                         exp.r, exp.g, exp.b, exp.a);
            std::exit(1);
          }
          ++x;
        }
        if ((env.dut->pf_line_done >> idx) & 1u) {
          saw_done = true;
        }
        axi.sample_at_posedge(env.dut);
        env.tick();
      }
      if (x != w) {
        std::fprintf(stderr, "FAIL plane_fetch short line fmt=%u y=%u got=%u exp=%u\n",
                     static_cast<uint32_t>(fmt), y, x, w);
        std::exit(1);
      }
    }
  };

  // Sweep all 9 formats in Linear, T64K mip-tail, and T64K full-tile!
  const nicodc::PixelFormat all_fmts[] = {
      nicodc::PixelFormat::XRGB8888,
      nicodc::PixelFormat::ARGB8888,
      nicodc::PixelFormat::XBGR8888,
      nicodc::PixelFormat::ABGR8888,
      nicodc::PixelFormat::RGB565,
      nicodc::PixelFormat::XRGB2101010,
      nicodc::PixelFormat::ARGB2101010,
      nicodc::PixelFormat::NV12,
      nicodc::PixelFormat::P010,
  };

  for (auto fmt : all_fmts) {
    // Linear 37x10 (odd width!)
    run_single_plane(0, fmt, nicodc::LayoutModifier::Linear, 37, 10, 0x00000, 256, 0x40000, 256, true);
    // T64K mip-tail 37x10
    run_single_plane(1, fmt, nicodc::LayoutModifier::T64K, 37, 10, 0x10000, 256, 0x50000, 256, true);
    // T64K full-tile (260x260 covers full-tile for eb=1,2,4 including NV12 UV 130x130!)
    run_single_plane(2, fmt, nicodc::LayoutModifier::T64K, 260, 260, 0x20000, 1024, 0x100000, 1024, false);
  }

  // Test cache invalidation on src_y==0 (mutated DRAM) AND mid-frame fb0_addr change (src_y!=0)
  {
    std::vector<uint32_t> y01 = {0, 1};
    run_single_plane(1, nicodc::PixelFormat::NV12, nicodc::LayoutModifier::T64K,
                     64, 8, 0x10000, 256, 0x50000, 256, false, &y01);
    // Mutate DRAM at 0x10000 and 0x50000, then restart at src_y==0 -> must invalidate cache!
    for (uint32_t off = 0; off < 4096; ++off) {
      dram[0x10000 + off] ^= 0x5Au;
      dram[0x50000 + off] ^= 0xA5u;
    }
    run_single_plane(1, nicodc::PixelFormat::NV12, nicodc::LayoutModifier::T64K,
                     64, 8, 0x10000, 256, 0x50000, 256, false, &y01);
    // Switch fb0_addr/fb1_addr at src_y==2 (without src_y==0!) -> must invalidate cache!
    std::vector<uint32_t> y23 = {2, 3};
    run_single_plane(1, nicodc::PixelFormat::NV12, nicodc::LayoutModifier::T64K,
                     64, 8, 0x14000, 256, 0x54000, 256, false, &y23);
  }

  // Verify t64k + NV12/P010 linebuf burst efficiency (especially when HAS_T64K_LINEBUF=1)
  {
    axi.reset_stats();
    std::vector<uint32_t> rows07 = {0, 1, 2, 3, 4, 5, 6, 7};
    run_single_plane(3, nicodc::PixelFormat::XRGB8888, nicodc::LayoutModifier::T64K,
                     64, 8, 0x30000, 256, 0x70000, 256, false, &rows07);
    const uint64_t t64k_rgb_bursts = axi.total_bursts;

    axi.reset_stats();
    run_single_plane(3, nicodc::PixelFormat::NV12, nicodc::LayoutModifier::T64K,
                     64, 8, 0x30000, 256, 0x70000, 256, false, &rows07);
    const uint64_t t64k_nv12_bursts = axi.total_bursts;

    axi.reset_stats();
    run_single_plane(3, nicodc::PixelFormat::P010, nicodc::LayoutModifier::T64K,
                     42, 8, 0x30000, 256, 0x70000, 256, false, &rows07);
    const uint64_t t64k_p010_bursts = axi.total_bursts;

    std::printf("  T64K 8-row cache bursts: RGB64x8=%llu, NV12_64x8=%llu, P010_42x8=%llu\n",
                static_cast<unsigned long long>(t64k_rgb_bursts),
                static_cast<unsigned long long>(t64k_nv12_bursts),
                static_cast<unsigned long long>(t64k_p010_bursts));
#ifdef TEST_ASIC_PROFILE
    // With 16-entry x 64B per-plane cache (HAS_T64K_LINEBUF=1):
    // - RGB 64x8 (8 micro-tiles wide): rows 0..3 share 16 lines, rows 4..7 share 16 lines => 32 bursts (vs 128 without linebuf!)
    // - NV12 64x8: Y=8 lines across all 8 rows, UV=4 lines across all 4 UV rows => 12 bursts total!
    // - P010 42x8: Y=6 lines (rows 0..3) + 6 lines (rows 4..7) = 12, UV=6 lines (rows 0..3) => 18 bursts total!
    if (t64k_rgb_bursts != 32 || t64k_nv12_bursts != 12 || t64k_p010_bursts != 18) {
      std::fprintf(stderr,
                   "FAIL HAS_T64K_LINEBUF cache efficiency: got RGB=%llu NV12=%llu P010=%llu exp 32/12/18\n",
                   static_cast<unsigned long long>(t64k_rgb_bursts),
                   static_cast<unsigned long long>(t64k_nv12_bursts),
                   static_cast<unsigned long long>(t64k_p010_bursts));
      std::exit(1);
    }
#endif
  }

  // Test 2B: High-latency (200-cycle) Direct System-Memory 1080p Linear Scanout
  std::printf("  Testing 200-cycle high-latency linear direct sys-mem scanout (1920px, 4KiB crossings, dynamic QoS)...\n");
  {
    axi.reset_stats();
    axi.fixed_latency = 200;
    axi.ooo_interleave = false;
    env.dut->pf_urgent = 0; // Verify dynamic watermark (< PREFETCH_DEPTH/4) raises ARQoS[3] automatically!
    std::vector<uint32_t> hi_rows = {0, 1, 2};
    // Start at non-8B-aligned address 0x01004 to stress unaligned start + 4KiB page crossings + 1920px line!
    run_single_plane(0, nicodc::PixelFormat::XRGB8888, nicodc::LayoutModifier::Linear,
                     1920, 4, 0x01004, 7680, 0x0, 0, false, &hi_rows);
    // Also test RGB565 1920px at 200-cycle latency with random downstream backpressure
    std::vector<uint32_t> hi_rows565 = {0, 1};
    run_single_plane(0, nicodc::PixelFormat::RGB565, nicodc::LayoutModifier::Linear,
                     1920, 2, 0x10002, 3844, 0x0, 0, true, &hi_rows565);

    std::printf("    PASS 200-cycle high-latency scanout: bursts=%llu, dyn_urgent=%llu, max_inflight_bursts=%llu, max_inflight_beats=%llu\n",
                static_cast<unsigned long long>(axi.total_bursts),
                static_cast<unsigned long long>(axi.urgent_bursts),
                static_cast<unsigned long long>(axi.max_in_flight_bursts),
                static_cast<unsigned long long>(axi.max_in_flight_beats));
    if (axi.urgent_bursts == 0) {
      std::fprintf(stderr, "FAIL: dynamic urgent watermark (fill < PREFETCH_DEPTH/4) never raised ARQoS!\n");
      std::exit(1);
    }
#ifdef TEST_ASIC_PROFILE
    // With PREFETCH_DEPTH=512 (4 KiB), linear prefetcher issues up to >256 beats (4-5 bursts) in flight!
    if (axi.max_in_flight_beats <= 192) {
      std::fprintf(stderr, "FAIL PREFETCH_DEPTH=512: expected >192 beats in flight at 200-cycle latency, got %llu\n",
                   static_cast<unsigned long long>(axi.max_in_flight_beats));
      std::exit(1);
    }
#endif
    axi.fixed_latency = -1;
  }

  // Test 2C: Concurrent 4-master stress test through nicodc_axi_rd_arb with
  //          TRUE RID-based Out-of-Order & Beat-Interleaved R-channel completions + urgent QoS!
  std::printf("  Testing 4 concurrent plane_fetch masters with RID Out-of-Order & Beat-Interleaved R responses...\n");
  axi.reset_stats();
  axi.ooo_interleave = true;
  axi.fixed_latency = -1;

  nicodc::PlaneConfig mp[4];
  const nicodc::PixelFormat m_fmts[4] = {
      nicodc::PixelFormat::XRGB8888,
      nicodc::PixelFormat::ARGB2101010,
      nicodc::PixelFormat::NV12,
      nicodc::PixelFormat::P010,
  };
  const nicodc::LayoutModifier m_mods[4] = {
      nicodc::LayoutModifier::Linear,
      nicodc::LayoutModifier::Linear,
      nicodc::LayoutModifier::T64K,
      nicodc::LayoutModifier::T64K,
  };
  const uint32_t m_w[4] = {160, 128, 64, 42};
  const uint32_t m_h[4] = {8, 8, 8, 8};

  for (int i = 0; i < 4; ++i) {
    const uint32_t fb0 = 0x10000u * (i * 2 + 1);
    const uint32_t fb1 = 0x10000u * (i * 2 + 2);
    mp[i].format    = m_fmts[i];
    mp[i].modifier  = m_mods[i];
    mp[i].src_w     = m_w[i];
    mp[i].src_h     = m_h[i];
    mp[i].fb0       = dram.data() + fb0;
    mp[i].fb0_size  = dram.size() - fb0;
    mp[i].fb0_pitch = 1024;
    mp[i].fb1       = dram.data() + fb1;
    mp[i].fb1_size  = dram.size() - fb1;
    mp[i].fb1_pitch = 1024;

    env.dut->pf_src_w[i]  = m_w[i];
    env.dut->pf_src_h[i]  = m_h[i];
    env.dut->pf_fmt[i]    = static_cast<uint32_t>(m_fmts[i]);
    env.dut->pf_mod[i]    = static_cast<uint32_t>(m_mods[i]);
    env.dut->pf_fb0[i]    = fb0;
    env.dut->pf_pitch0[i] = 1024;
    env.dut->pf_fb1[i]    = fb1;
    env.dut->pf_pitch1[i] = 1024;
  }
  env.dut->pf_urgent = (1u << 2); // Master 2 is urgent!

  for (uint32_t y = 0; y < 8; ++y) {
    for (int i = 0; i < 4; ++i) env.dut->pf_src_y[i] = y;
    env.dut->pf_line_start = 0xF;
    axi.step_before_posedge(env.dut, true);
    env.dut->eval();
    axi.sample_at_posedge(env.dut);
    env.tick();
    env.dut->pf_line_start = 0;

    uint32_t x[4] = {0, 0, 0, 0};
    bool done[4]  = {false, false, false, false};
    int guard = 0;
    while (!(done[0] && done[1] && done[2] && done[3])) {
      if (++guard > 300000) {
        std::fprintf(stderr, "FAIL concurrent OOO arb timeout y=%u\n", y);
        std::exit(1);
      }
      uint32_t rdy_mask = 0;
      for (int i = 0; i < 4; ++i) {
        if ((rng() % 4u) != 0u) rdy_mask |= (1u << i);
      }
      env.dut->pf_out_ready = rdy_mask;
      axi.step_before_posedge(env.dut, true);
      env.dut->eval();

      for (int i = 0; i < 4; ++i) {
        if (((env.dut->pf_out_valid >> i) & 1u) && ((rdy_mask >> i) & 1u)) {
          const nicodc::Pixel12 got = unpack_raw_words(m_fmts[i], env.dut->pf_out_raw0[i], env.dut->pf_out_raw1[i]);
          const nicodc::Pixel12 exp = nicodc::unpack_plane_pixel(mp[i], x[i], y);
          if (got != exp) {
            std::fprintf(stderr, "FAIL concurrent OOO arb m=%d (%u,%u): got=(%u,%u,%u,%u) exp=(%u,%u,%u,%u)\n",
                         i, x[i], y, got.r, got.g, got.b, got.a, exp.r, exp.g, exp.b, exp.a);
            std::exit(1);
          }
          ++x[i];
        }
        if ((env.dut->pf_line_done >> i) & 1u) done[i] = true;
      }
      axi.sample_at_posedge(env.dut);
      env.tick();
    }
    for (int i = 0; i < 4; ++i) {
      if (x[i] != m_w[i]) {
        std::fprintf(stderr, "FAIL concurrent OOO arb short line m=%d got=%u exp=%u\n", i, x[i], m_w[i]);
        std::exit(1);
      }
    }
  }
  env.dut->pf_urgent = 0;
  axi.ooo_interleave = false;

  if (axi.ooo_completions == 0 || axi.beat_interleaves == 0) {
    std::fprintf(stderr, "FAIL OOO/interleave coverage: ooo=%llu interleaves=%llu (both must be > 0!)\n",
                 static_cast<unsigned long long>(axi.ooo_completions),
                 static_cast<unsigned long long>(axi.beat_interleaves));
    std::exit(1);
  }

  std::printf("  PASS (all 9 formats + OOO/interleaved 4-master arbiter: %llu bursts, %llu urgent, %llu OOO, %llu beat-interleaves, grants=[%llu,%llu,%llu,%llu])\n",
              static_cast<unsigned long long>(axi.total_bursts),
              static_cast<unsigned long long>(axi.urgent_bursts),
              static_cast<unsigned long long>(axi.ooo_completions),
              static_cast<unsigned long long>(axi.beat_interleaves),
              static_cast<unsigned long long>(axi.master_grants[0]),
              static_cast<unsigned long long>(axi.master_grants[1]),
              static_cast<unsigned long long>(axi.master_grants[2]),
              static_cast<unsigned long long>(axi.master_grants[3]));
}

// =========================================================================
// Test 3: nicodc_scaler vs nicodc::scale_plane_surface
// =========================================================================
void program_scaler_coeffs(SimEnv& env, const nicodc::ScalerConfig& cfg) {
  for (uint32_t p = 0; p < 64u; ++p) {
    for (uint32_t t = 0; t < 8u; ++t) {
      env.dut->sc_coeff_wr_en = 1;
      env.dut->sc_coeff_axis  = 0;
      env.dut->sc_coeff_phase = p;
      env.dut->sc_coeff_tap   = t;
      env.dut->sc_coeff_data  = static_cast<uint16_t>(cfg.h_coeffs[p][t]);
      env.tick();
    }
    for (uint32_t t = 0; t < 4u; ++t) {
      env.dut->sc_coeff_wr_en = 1;
      env.dut->sc_coeff_axis  = 1;
      env.dut->sc_coeff_phase = p;
      env.dut->sc_coeff_tap   = t;
      env.dut->sc_coeff_data  = static_cast<uint16_t>(cfg.v_coeffs[p][t]);
      env.tick();
    }
  }
  env.dut->sc_coeff_wr_en = 0;
  env.tick();
}

void run_scaler_case(SimEnv& env, const char* name,
                     uint32_t src_w, uint32_t src_h, uint32_t dst_w, uint32_t dst_h,
                     const nicodc::ScalerConfig& cfg, bool random_stalls, uint32_t seed) {
  std::mt19937 rng(seed);
  std::vector<nicodc::Pixel12> src(static_cast<std::size_t>(src_w) * src_h);
  for (auto& px : src) {
    px.r = static_cast<uint16_t>(rng() & 0xFFFu);
    px.g = static_cast<uint16_t>(rng() & 0xFFFu);
    px.b = static_cast<uint16_t>(rng() & 0xFFFu);
    px.a = static_cast<uint8_t>(rng() & 0xFFu);
  }
  // Include saturation extremes at borders
  if (!src.empty()) {
    src[0] = {4095, 0, 4095, 255};
    src[src.size() - 1] = {0, 4095, 0, 0};
  }

  const auto expected = nicodc::scale_plane_surface(src, src_w, src_h, dst_w, dst_h, cfg);

  program_scaler_coeffs(env, cfg);

  env.dut->sc_scaler_en    = cfg.enabled ? 1 : 0;
  env.dut->sc_h_en         = cfg.h_en ? 1 : 0;
  env.dut->sc_v_en         = cfg.v_en ? 1 : 0;
  env.dut->sc_nearest      = cfg.nearest ? 1 : 0;
  env.dut->sc_src_w        = src_w;
  env.dut->sc_src_h        = src_h;
  env.dut->sc_dst_w        = dst_w;
  env.dut->sc_dst_h        = dst_h;
  env.dut->sc_step_x       = cfg.step_x;
  env.dut->sc_step_y       = cfg.step_y;
  env.dut->sc_init_phase_x = cfg.init_phase_x;
  env.dut->sc_init_phase_y = cfg.init_phase_y;
  env.dut->sc_frame_start  = 1;
  env.tick();
  env.dut->sc_frame_start  = 0;

  // Upstream row streamer state
  bool feeding = false;
  uint32_t feed_y = 0;
  uint32_t feed_x = 0;

  for (uint32_t dy = 0; dy < dst_h; ++dy) {
    env.dut->sc_dst_y = dy;
    env.dut->sc_dst_line_start = 1;
    env.dut->sc_in_valid = 0;
    env.dut->sc_out_ready = 0;
    env.dut->sc_req_line_ready = 0;
    env.tick();
    env.dut->sc_dst_line_start = 0;

    uint32_t dx = 0;
    int guard = 0;
    while (dx < dst_w) {
      if (++guard > 200000) {
        std::fprintf(stderr, "FAIL scaler '%s' timeout at dy=%u dx=%u/%u\n", name, dy, dx, dst_w);
        std::exit(1);
      }

      const bool req_rdy = !feeding && (!random_stalls || ((rng() % 3u) != 0u));
      const bool out_rdy = !random_stalls || ((rng() % 3u) != 0u);
      const bool in_vld  = feeding && (!random_stalls || ((rng() % 3u) != 0u));

      env.dut->sc_req_line_ready = req_rdy ? 1 : 0;
      env.dut->sc_out_ready      = out_rdy ? 1 : 0;
      env.dut->sc_in_valid       = in_vld ? 1 : 0;
      if (in_vld) {
        const auto& sp = src[static_cast<std::size_t>(feed_y) * src_w + feed_x];
        env.dut->sc_in_r   = sp.r;
        env.dut->sc_in_g   = sp.g;
        env.dut->sc_in_b   = sp.b;
        env.dut->sc_in_a   = sp.a;
        env.dut->sc_in_eol = (feed_x == src_w - 1u) ? 1 : 0;
      }

      env.dut->eval();

      // Check req_line handshake
      bool start_feed = false;
      uint32_t new_feed_y = 0;
      if (env.dut->sc_req_line_valid && req_rdy) {
        start_feed = true;
        new_feed_y = env.dut->sc_req_src_y;
        if (new_feed_y >= src_h) {
          std::fprintf(stderr, "FAIL scaler '%s' requested out-of-range src_y=%u >= %u\n",
                       name, new_feed_y, src_h);
          std::exit(1);
        }
      }

      // Check input pixel acceptance
      bool adv_in = (in_vld && env.dut->sc_in_ready);

      // Check output pixel
      if (env.dut->sc_out_valid && out_rdy) {
        const nicodc::Pixel12 got{
            static_cast<uint16_t>(env.dut->sc_out_r),
            static_cast<uint16_t>(env.dut->sc_out_g),
            static_cast<uint16_t>(env.dut->sc_out_b),
            static_cast<uint8_t>(env.dut->sc_out_a),
        };
        const bool eol = (env.dut->sc_out_eol != 0);
        const nicodc::Pixel12 exp = expected[static_cast<std::size_t>(dy) * dst_w + dx];
        if (got != exp || eol != (dx == dst_w - 1u)) {
          std::fprintf(stderr,
                       "FAIL scaler '%s' at (%u,%u): got=(%u,%u,%u,%u eol=%d) exp=(%u,%u,%u,%u)\n",
                       name, dx, dy, got.r, got.g, got.b, got.a, static_cast<int>(eol),
                       exp.r, exp.g, exp.b, exp.a);
          std::exit(1);
        }
        ++dx;
      }

      env.tick();

      if (adv_in) {
        ++feed_x;
        if (feed_x == src_w) {
          feeding = false;
          feed_x = 0;
        }
      }
      if (start_feed) {
        feeding = true;
        feed_y = new_feed_y;
        feed_x = 0;
      }
    }
  }
  env.dut->sc_in_valid = 0;
  env.dut->sc_out_ready = 1;
  env.tick();
  std::printf("  PASS scaler '%s' (%ux%u -> %ux%u, %zu px bit-exact)\n",
              name, src_w, src_h, dst_w, dst_h, expected.size());
}

void test_scaler(SimEnv& env) {
  std::printf("[TEST 3] nicodc_scaler vs nicodc::scale_plane_surface...\n");

  // 1. 2x bilinear upscale
  run_scaler_case(env, "2x_bilinear_up", 16, 12, 32, 24,
                  nicodc::make_bilinear_scaler(16, 12, 32, 24), true, 101);

  // 2. 2x Lanczos (negative lobes!) upscale
  run_scaler_case(env, "2x_lanczos_up", 18, 14, 36, 28,
                  make_lanczos_scaler(18, 14, 36, 28, 0, 0, true, true), true, 102);

  // 3. 0.5x downscale (bilinear & Lanczos)
  run_scaler_case(env, "0.5x_bilinear_down", 32, 24, 16, 12,
                  nicodc::make_bilinear_scaler(32, 24, 16, 12), true, 103);
  run_scaler_case(env, "0.5x_lanczos_down", 34, 26, 17, 13,
                  make_lanczos_scaler(34, 26, 17, 13, 0x40, 0x80, true, true), true, 104);

  // 4. 1.37x non-integer upscale with non-zero init_phase_x/y and negative-lobe coeffs
  run_scaler_case(env, "1.37x_nonint_up", 27, 19, 37, 26,
                  make_lanczos_scaler(27, 19, 37, 26, 0x53, 0xA7, true, true), true, 105);

  // 5. Nearest-neighbor upscale & downscale
  {
    auto cfg = nicodc::make_bilinear_scaler(15, 11, 35, 25);
    cfg.nearest = true;
    cfg.init_phase_x = 0x7F;
    cfg.init_phase_y = 0x33;
    run_scaler_case(env, "nearest_up", 15, 11, 35, 25, cfg, true, 106);
  }
  {
    auto cfg = nicodc::make_bilinear_scaler(29, 21, 17, 13);
    cfg.nearest = true;
    run_scaler_case(env, "nearest_down", 29, 21, 17, 13, cfg, true, 107);
  }

  // 6. Bypass and single-axis modes
  {
    nicodc::ScalerConfig cfg{};
    cfg.enabled = false;
    run_scaler_case(env, "bypass_1to1", 19, 11, 19, 11, cfg, true, 108);
    run_scaler_case(env, "bypass_clamp", 10, 8, 14, 11, cfg, true, 109);
  }
  run_scaler_case(env, "h_only_scale", 16, 10, 25, 10,
                  make_lanczos_scaler(16, 10, 25, 10, 0x22, 0, true, false), true, 110);
  run_scaler_case(env, "v_only_scale", 16, 10, 16, 19,
                  make_lanczos_scaler(16, 10, 16, 19, 0, 0x61, false, true), true, 111);

  // 7. Tiny edge widths/heights (1, 2, 3, 4)
  run_scaler_case(env, "tiny_1x1_to_7x5", 1, 1, 7, 5,
                  make_lanczos_scaler(1, 1, 7, 5, 0, 0, true, true), true, 112);
  run_scaler_case(env, "tiny_2x2_to_5x5", 2, 2, 5, 5,
                  make_lanczos_scaler(2, 2, 5, 5, 0x10, 0x20, true, true), true, 113);
  run_scaler_case(env, "tiny_3x3_to_9x7", 3, 3, 9, 7,
                  make_lanczos_scaler(3, 3, 9, 7, 0, 0, true, true), true, 114);
  run_scaler_case(env, "tiny_4x4_to_2x2", 4, 4, 2, 2,
                  make_lanczos_scaler(4, 4, 2, 2, 0, 0, true, true), true, 115);
}

// =========================================================================
// Test 4: nicodc_wb_dma vs nicodc::render_frame writeback
// =========================================================================
struct AxiWrSlave {
  std::vector<uint8_t> mem;
  std::mt19937 rng{0xBEEF4321u};
  bool in_burst = false;
  uint64_t cur_addr = 0;
  uint32_t beats_rem = 0;
  struct PendingB {
    int delay;
    uint8_t resp;
  };
  std::deque<PendingB> b_q;
  uint64_t total_bursts = 0;
  uint8_t inject_resp = 0;

  explicit AxiWrSlave(std::size_t sz) : mem(sz, 0xA5u) {}

  void step_before_posedge(Vnicodc_dma_tb_wrap* dut, bool stall_mode) {
    dut->wb_awready = (!in_burst && (!stall_mode || ((rng() % 3u) != 0u))) ? 1 : 0;
    dut->wb_wready  = (in_burst && (!stall_mode || ((rng() % 3u) != 0u))) ? 1 : 0;
    if (!b_q.empty() && b_q.front().delay <= 0) {
      dut->wb_bvalid = 1;
      dut->wb_bresp  = b_q.front().resp;
    } else {
      dut->wb_bvalid = 0;
      dut->wb_bresp  = 0;
    }
  }

  void sample_at_posedge(Vnicodc_dma_tb_wrap* dut, int b_latency) {
    if (dut->wb_awvalid && dut->wb_awready) {
      const uint64_t addr = dut->wb_awaddr;
      const uint32_t len  = dut->wb_awlen;
      const uint32_t size = dut->wb_awsize;
      const uint32_t burst = dut->wb_awburst;
      if ((addr & 7u) != 0 || size != 3u || burst != 1u || len > 15u) {
        std::fprintf(stderr, "FAIL AXI4 WR params: addr=0x%llx len=%u size=%u burst=%u\n",
                     static_cast<unsigned long long>(addr), len, size, burst);
        std::exit(1);
      }
      if ((addr >> 12) != ((addr + (len + 1u) * 8u - 1u) >> 12)) {
        std::fprintf(stderr, "FAIL AXI4 WR 4KiB crossing: addr=0x%llx len=%u\n",
                     static_cast<unsigned long long>(addr), len);
        std::exit(1);
      }
      in_burst  = true;
      cur_addr  = addr;
      beats_rem = len + 1u;
      ++total_bursts;
    }

    if (dut->wb_wvalid && dut->wb_wready) {
      if (!in_burst || beats_rem == 0) {
        std::fprintf(stderr, "FAIL AXI4 WR: W beat without active AW\n");
        std::exit(1);
      }
      const uint64_t data = dut->wb_wdata;
      const uint8_t  strb = dut->wb_wstrb;
      for (int i = 0; i < 8; ++i) {
        if ((strb >> i) & 1u) {
          if (cur_addr + i >= mem.size()) {
            std::fprintf(stderr, "FAIL AXI4 WR out of bounds addr=0x%llx\n",
                         static_cast<unsigned long long>(cur_addr + i));
            std::exit(1);
          }
          mem[cur_addr + i] = static_cast<uint8_t>((data >> (i * 8)) & 0xFFu);
        }
      }
      cur_addr += 8u;
      --beats_rem;
      const bool exp_last = (beats_rem == 0);
      if ((dut->wb_wlast != 0) != exp_last) {
        std::fprintf(stderr, "FAIL AXI4 WR WLAST mismatch (got=%d exp=%d rem=%u)\n",
                     static_cast<int>(dut->wb_wlast), static_cast<int>(exp_last), beats_rem);
        std::exit(1);
      }
      if (beats_rem == 0) {
        in_burst = false;
        b_q.push_back({b_latency, inject_resp});
      }
    }

    if (!b_q.empty()) {
      if (b_q.front().delay > 0) {
        b_q.front().delay--;
      } else if (dut->wb_bvalid && dut->wb_bready) {
        b_q.pop_front();
      }
    }
  }
};

void test_wb_dma(SimEnv& env) {
  std::printf("[TEST 4] nicodc_wb_dma vs nicodc::render_frame writeback...\n");

  struct WbCase {
    const char* name;
    uint32_t w, h;
    uint64_t base_addr;
    uint32_t pitch;
    nicodc::WritebackFormat wb_fmt;
    nicodc::OutBpc bpc;
    int b_latency;
    uint8_t bresp_inj;
  };

  const WbCase cases[] = {
      {"xrgb8888_bpc8_even",   32, 12, 0x0100, 128, nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc8,  2, 0},
      {"xrgb8888_bpc6_even",   24, 10, 0x0200, 128, nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc6,  3, 0},
      {"xrgb8888_bpc10_even",  20, 8,  0x0300, 128, nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc10, 2, 0},
      {"argb210_bpc8_even",    32, 12, 0x0400, 128, nicodc::WritebackFormat::ARGB2101010, nicodc::OutBpc::Bpc8,  2, 0},
      {"argb210_bpc6_even",    24, 10, 0x0500, 128, nicodc::WritebackFormat::ARGB2101010, nicodc::OutBpc::Bpc6,  2, 0},
      {"argb210_bpc10_even",   28, 9,  0x0600, 128, nicodc::WritebackFormat::ARGB2101010, nicodc::OutBpc::Bpc10, 2, 0},
      // Odd width + 4KiB boundary crossing + delayed BVALID!
      {"odd_w_4k_8b_pitch",    37, 13, 0x0FE0, 160, nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc8,  15, 0},
      // Odd width + tightly packed 4B-aligned pitch (odd lines start at addr[2]==1!) + 4KiB crossing!
      {"odd_w_4b_pitch_4k",    37, 13, 0x0FF4, 148, nicodc::WritebackFormat::ARGB2101010, nicodc::OutBpc::Bpc10, 12, 0},
      // Single-pixel width (1-beat bursts)
      {"single_px_1x5",        1,  5,  0x0704, 12,  nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc8,  4, 0},
      // SLVERR detection
      {"bresp_slverr",         17, 5,  0x0800, 80,  nicodc::WritebackFormat::XRGB8888,    nicodc::OutBpc::Bpc8,  5, 2},
      // Recovery frame after SLVERR: verifies err clears cleanly on next frame_start!
      {"bresp_err_clear",      19, 6,  0x0900, 80,  nicodc::WritebackFormat::ARGB2101010, nicodc::OutBpc::Bpc10, 3, 0},
  };

  std::mt19937 rng(0x98765432u);

  for (const auto& tc : cases) {
    // Use nicodc::render_frame with Ramp pattern to generate golden post-dither pixels AND golden writeback words!
    nicodc::CrtcConfig crtc{};
    crtc.width           = tc.w;
    crtc.height          = tc.h;
    crtc.pattern_enabled = true;
    crtc.pattern_mode    = nicodc::PatternMode::Ramp;
    crtc.dither.enabled  = true;
    crtc.dither.out_bpc  = tc.bpc;
    crtc.wb_enabled      = true;
    crtc.wb_format       = tc.wb_fmt;

    const nicodc::FrameOutput golden = nicodc::render_frame(crtc, {});

    // Also collect the exact post-dither RGB values fed to WB (same formula as render_frame)
    struct DitherPx { uint16_t r, g, b; };
    std::vector<DitherPx> in_px(static_cast<std::size_t>(tc.w) * tc.h);
    for (uint32_t y = 0; y < tc.h; ++y) {
      for (uint32_t x = 0; x < tc.w; ++x) {
        const uint16_t r12 = (tc.w > 1) ? static_cast<uint16_t>((x * 4095u) / (tc.w - 1u)) : 0u;
        const uint16_t g12 = (tc.h > 1) ? static_cast<uint16_t>((y * 4095u) / (tc.h - 1u)) : 0u;
        const uint16_t b12 = static_cast<uint16_t>((r12 + g12) >> 1);
        in_px[static_cast<std::size_t>(y) * tc.w + x] = {
            nicodc::dither_channel(r12, x, y, crtc.dither),
            nicodc::dither_channel(g12, x, y, crtc.dither),
            nicodc::dither_channel(b12, x, y, crtc.dither),
        };
      }
    }

    AxiWrSlave axi(65536);
    axi.inject_resp = tc.bresp_inj;

    env.dut->wb_en          = 1;
    env.dut->wb_format      = static_cast<uint32_t>(tc.wb_fmt);
    env.dut->wb_out_bpc     = static_cast<uint32_t>(tc.bpc);
    env.dut->wb_addr        = tc.base_addr;
    env.dut->wb_pitch       = tc.pitch;
    env.dut->wb_width       = tc.w;
    env.dut->wb_height      = tc.h;
    env.dut->wb_frame_start = 1;
    env.dut->wb_in_valid    = 0;
    axi.step_before_posedge(env.dut, true);
    env.dut->eval();
    axi.sample_at_posedge(env.dut, tc.b_latency);
    env.tick();
    env.dut->wb_frame_start = 0;

    uint32_t px_idx = 0;
    const uint32_t total_px = tc.w * tc.h;
    bool saw_done = false;
    int guard = 0;

    while (!saw_done) {
      if (++guard > 200000) {
        std::fprintf(stderr, "FAIL wb_dma '%s' timeout (sent=%u/%u busy=%d b_q=%zu)\n",
                     tc.name, px_idx, total_px, static_cast<int>(env.dut->wb_busy), axi.b_q.size());
        std::exit(1);
      }

      const bool push = (px_idx < total_px) && ((rng() % 3u) != 0u);
      env.dut->wb_in_valid = push ? 1 : 0;
      if (push) {
        const uint32_t x = px_idx % tc.w;
        const uint32_t y = px_idx / tc.w;
        env.dut->wb_in_r   = in_px[px_idx].r;
        env.dut->wb_in_g   = in_px[px_idx].g;
        env.dut->wb_in_b   = in_px[px_idx].b;
        env.dut->wb_in_eol = (x == tc.w - 1u) ? 1 : 0;
        env.dut->wb_in_eof = (x == tc.w - 1u && y == tc.h - 1u) ? 1 : 0;
      }

      axi.step_before_posedge(env.dut, true);
      env.dut->eval();

      if (env.dut->wb_done_pulse) {
        // Verify done_pulse NEVER fires while B responses are still pending!
        if (!axi.b_q.empty() || axi.in_burst) {
          std::fprintf(stderr, "FAIL wb_dma '%s': done_pulse fired BEFORE final BVALID! (b_q=%zu)\n",
                       tc.name, axi.b_q.size());
          std::exit(1);
        }
        saw_done = true;
      }

      const bool accepted = push && env.dut->wb_in_ready;
      axi.sample_at_posedge(env.dut, tc.b_latency);
      env.tick();
      if (accepted) ++px_idx;
    }

    if (px_idx != total_px || env.dut->wb_lines_written != tc.h) {
      std::fprintf(stderr, "FAIL wb_dma '%s': px=%u/%u lines=%u/%u\n",
                   tc.name, px_idx, total_px, env.dut->wb_lines_written, tc.h);
      std::exit(1);
    }
    const bool exp_err = (tc.bresp_inj != 0);
    if ((env.dut->wb_err != 0) != exp_err) {
      std::fprintf(stderr, "FAIL wb_dma '%s': err=%d exp=%d\n",
                   tc.name, static_cast<int>(env.dut->wb_err), static_cast<int>(exp_err));
      std::exit(1);
    }

    // Verify every single written pixel in DRAM against golden render_frame().writeback_pixels
    // AND verify untouched padding bytes remain 0xA5 (no overwrites!)
    for (uint32_t y = 0; y < tc.h; ++y) {
      for (uint32_t x = 0; x < tc.w; ++x) {
        const uint64_t off = tc.base_addr + static_cast<uint64_t>(y) * tc.pitch + static_cast<uint64_t>(x) * 4u;
        const uint32_t got = static_cast<uint32_t>(axi.mem[off]) |
                             (static_cast<uint32_t>(axi.mem[off + 1]) << 8) |
                             (static_cast<uint32_t>(axi.mem[off + 2]) << 16) |
                             (static_cast<uint32_t>(axi.mem[off + 3]) << 24);
        const uint32_t exp = golden.writeback_pixels[static_cast<std::size_t>(y) * tc.w + x];
        if (got != exp) {
          std::fprintf(stderr, "FAIL wb_dma '%s' at (%u,%u) addr=0x%llx: got=0x%08x exp=0x%08x\n",
                       tc.name, x, y, static_cast<unsigned long long>(off), got, exp);
          std::exit(1);
        }
      }
      // Check padding bytes after end of row are untouched (0xA5)
      for (uint32_t b = tc.w * 4u; b < tc.pitch; ++b) {
        const uint64_t off = tc.base_addr + static_cast<uint64_t>(y) * tc.pitch + b;
        if (axi.mem[off] != 0xA5u) {
          std::fprintf(stderr, "FAIL wb_dma '%s': clobbered padding byte at y=%u off=%u (0x%02x)\n",
                       tc.name, y, b, axi.mem[off]);
          std::exit(1);
        }
      }
    }
    // Check 4 bytes immediately before base_addr are untouched (crucial for addr[2]==1!)
    if (tc.base_addr >= 4u) {
      for (uint64_t off = tc.base_addr - 4u; off < tc.base_addr; ++off) {
        if (axi.mem[off] != 0xA5u) {
          std::fprintf(stderr, "FAIL wb_dma '%s': clobbered byte before base_addr at 0x%llx\n",
                       tc.name, static_cast<unsigned long long>(off));
          std::exit(1);
        }
      }
    }

    std::printf("  PASS wb_dma '%s' (%ux%u, pitch=%u, bursts=%llu, bit-exact)\n",
                tc.name, tc.w, tc.h, tc.pitch, static_cast<unsigned long long>(axi.total_bursts));
  }
}

} // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  SimEnv env;
  env.dut = new Vnicodc_dma_tb_wrap();
  env.init_inputs();
  env.reset();

#ifdef TEST_ASIC_PROFILE
  std::printf("=== NICODC DMA / MEM SUITE [ASIC PROFILE: PREFETCH_DEPTH=512, HAS_T64K_LINEBUF=1] ===\n");
#else
  std::printf("=== NICODC DMA / MEM SUITE [DEFAULT PROFILE: PREFETCH_DEPTH=256, HAS_T64K_LINEBUF=0] ===\n");
#endif

  test_t64k_addr(env);
  test_plane_fetch_and_arb(env);
  test_scaler(env);
  test_wb_dma(env);

  std::printf("\nALL DMA / UNTILER / ARBITER / SCALER / WRITEBACK RTL TESTS PASSED (100%% BIT-EXACT)!\n");
  delete env.dut;
  return 0;
}
