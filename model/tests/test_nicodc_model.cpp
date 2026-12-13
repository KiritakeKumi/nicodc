// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "nicodc/crc32.hpp"
#include "nicodc/pipeline.hpp"
#include "nicodc/t64k.hpp"
#include "nicodc/tmds.hpp"
#include "nicodc_regs.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                           \
  do {                                                                                        \
    if (!(cond)) {                                                                            \
      std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " << #cond << "\n";        \
      ++g_failures;                                                                           \
    }                                                                                         \
  } while (0)

#define CHECK_EQ(a, b)                                                                        \
  do {                                                                                        \
    const auto _va = (a);                                                                     \
    const auto _vb = (b);                                                                     \
    if (_va != _vb) {                                                                         \
      std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " << #a << " == " << #b     \
                << " (got " << static_cast<int64_t>(_va) << " vs "                            \
                << static_cast<int64_t>(_vb) << ")\n";                                        \
      ++g_failures;                                                                           \
    }                                                                                         \
  } while (0)

void test_regmap_header() {
  CHECK_EQ(NICODC_GLOBAL_ID, 0x0000u);
  CHECK_EQ(NICODC_GLOBAL_ID_RESET, 0x4E444330u);
  CHECK_EQ(NICODC_CRTC0_COMMIT, 0x0104u);
  CHECK_EQ(NICODC_WRITEBACK_WB_CTRL, 0x0200u);
  CHECK_EQ(NICODC_PLANE0_CTRL, 0x0400u);
  CHECK_EQ(NICODC_PLANE1_CTRL, 0x0500u);
  CHECK_EQ(NICODC_PLANE2_CTRL, 0x0600u);
  CHECK_EQ(NICODC_PLANE3_CTRL, 0x0700u);
  CHECK_EQ(NICODC_PLANE_BASE(2), NICODC_BLOCK_PLANE2_BASE);
  CHECK_EQ(NICODC_COLOR_CRTC_COLOR_CTRL, 0x0800u);
  CHECK_EQ(NICODC_QSFP_HDMI_PHY_PHY_CTRL, 0x1000u);
  CHECK_EQ(NICODC_QSFP_HDMI_PHY_PHY_STATUS_HPD_DEBOUNCED_SHIFT, 3u);
  CHECK_EQ(NICODC_MODIFIER_T64K, 1u);
}

void test_t64k_layout() {
  // Spot-check Morton interleave against nicogpu DESCRIPTORS.md §6.3
  // eb=4: micro 8x8 -> x0 y0 x1 y1 x2 y2
  CHECK_EQ(nicodc::morton_2d(0, 0, 8, 8), 0u);
  CHECK_EQ(nicodc::morton_2d(1, 0, 8, 8), 1u);
  CHECK_EQ(nicodc::morton_2d(0, 1, 8, 8), 2u);
  CHECK_EQ(nicodc::morton_2d(1, 1, 8, 8), 3u);
  CHECK_EQ(nicodc::morton_2d(7, 7, 8, 8), 63u);

  // eb=2: micro 16x8 -> x0 y0 x1 y1 x2 y2 x3 (bit 6 is x3!)
  CHECK_EQ(nicodc::morton_2d(8, 0, 16, 8), 64u);
  CHECK_EQ(nicodc::morton_2d(15, 7, 16, 8), 127u);

  // eb=1: micro 16x16 -> x0 y0 x1 y1 x2 y2 x3 y3
  CHECK_EQ(nicodc::morton_2d(15, 15, 16, 16), 255u);

  // Tail vs non-tail check
  CHECK(nicodc::t64k_2d_in_tail(64, 64, 4));     // < 128x128
  CHECK(!nicodc::t64k_2d_in_tail(128, 128, 4));  // == 128x128
  CHECK(nicodc::t64k_2d_in_tail(200, 100, 2));   // < 256x128
  CHECK(!nicodc::t64k_2d_in_tail(256, 128, 2));  // == 256x128
  CHECK(nicodc::t64k_2d_in_tail(256, 128, 1));   // h < 256
  CHECK(!nicodc::t64k_2d_in_tail(256, 256, 1));  // == 256x256

  // Exact address spot-checks for 256x256 eb=4 (2x2 tiles of 128x128):
  // (0,0) -> 0
  CHECK_EQ(nicodc::t64k_2d_offset(0, 0, 256, 256, 4), 0u);
  // (8,0) -> tile 0, micro (1,0) -> 256
  CHECK_EQ(nicodc::t64k_2d_offset(8, 0, 256, 256, 4), 256u);
  // (0,8) -> tile 0, micro (0,1), row of 16 micros -> 16 * 256 = 4096
  CHECK_EQ(nicodc::t64k_2d_offset(0, 8, 256, 256, 4), 4096u);
  // (128,0) -> tile (1,0) -> 65536
  CHECK_EQ(nicodc::t64k_2d_offset(128, 0, 256, 256, 4), 65536u);
  // (0,128) -> tile (0,1) -> 2 * 65536 = 131072
  CHECK_EQ(nicodc::t64k_2d_offset(0, 128, 256, 256, 4), 131072u);

  // Bijectivity check across both tail and non-tail sizes for eb=1, 2, 4
  struct Case {
    uint32_t w, h, eb;
  };
  const Case cases[] = {
      {32, 32, 1},   {256, 256, 1},
      {48, 24, 2},   {256, 128, 2},
      {40, 24, 4},   {144, 136, 4},
  };
  for (const auto& c : cases) {
    const uint64_t total = nicodc::t64k_2d_size(c.w, c.h, c.eb);
    std::vector<uint8_t> seen(total / c.eb, 0);
    for (uint32_t y = 0; y < c.h; ++y) {
      for (uint32_t x = 0; x < c.w; ++x) {
        const uint64_t off = nicodc::t64k_2d_offset(x, y, c.w, c.h, c.eb);
        CHECK(off % c.eb == 0);
        CHECK(off + c.eb <= total);
        const std::size_t slot = static_cast<std::size_t>(off / c.eb);
        CHECK_EQ(seen[slot], 0u);
        seen[slot] = 1;
      }
    }
  }
}

void test_crc32() {
  // Standard IEEE 802.3 check value: CRC-32("123456789") == 0xCBF43926
  const char* check_str = "123456789";
  const uint32_t got = nicodc::Crc32::compute(
      reinterpret_cast<const uint8_t*>(check_str), std::strlen(check_str));
  CHECK_EQ(got, 0xCBF43926u);

  // Verify FrameCrc32 feeds uint16_t little-endian per channel independently
  nicodc::FrameCrc32 fcrc;
  fcrc.push_rgb(0x0012u, 0x0034u, 0x02ABu);
  fcrc.push_rgb(0x00FFu, 0x0100u, 0x03FFu);
  const auto res = fcrc.result();

  const uint8_t r_bytes[] = {0x12, 0x00, 0xFF, 0x00};
  const uint8_t g_bytes[] = {0x34, 0x00, 0x00, 0x01};
  const uint8_t b_bytes[] = {0xAB, 0x02, 0xFF, 0x03};
  CHECK_EQ(res.r, nicodc::Crc32::compute(r_bytes, sizeof(r_bytes)));
  CHECK_EQ(res.g, nicodc::Crc32::compute(g_bytes, sizeof(g_bytes)));
  CHECK_EQ(res.b, nicodc::Crc32::compute(b_bytes, sizeof(b_bytes)));
}

void test_tmds_8b10b() {
  nicodc::TmdsEncoder enc;

  // Control tokens + disparity reset
  const uint16_t ctrl_expected[4] = {
      nicodc::kTmdsCtrl00, nicodc::kTmdsCtrl01, nicodc::kTmdsCtrl10, nicodc::kTmdsCtrl11};
  for (uint8_t c1 = 0; c1 < 2; ++c1) {
    for (uint8_t c0 = 0; c0 < 2; ++c0) {
      const uint16_t sym = enc.encode_control(c0, c1);
      CHECK_EQ(sym, ctrl_expected[(c1 << 1) | c0]);
      CHECK_EQ(enc.disparity(), 0);
      const auto dec = nicodc::tmds_decode(sym);
      CHECK(dec.is_control);
      CHECK_EQ(dec.c0, c0);
      CHECK_EQ(dec.c1, c1);
    }
  }

  // Exhaustive 256-value round-trip + DC balance check
  enc.reset();
  int running_ones_minus_zeros = 0;
  for (int pass = 0; pass < 4; ++pass) {
    for (int d = 0; d < 256; ++d) {
      const uint8_t val = static_cast<uint8_t>((d * 37 + pass * 13) & 0xFF);
      const uint16_t sym = enc.encode_video(val);
      const int sym_disp = 2 * nicodc::popcount10(sym) - 10;
      running_ones_minus_zeros += sym_disp;
      CHECK_EQ(enc.disparity(), running_ones_minus_zeros);
      CHECK(enc.disparity() >= -8 && enc.disparity() <= 8);

      const auto dec = nicodc::tmds_decode(sym);
      CHECK(!dec.is_control);
      CHECK_EQ(dec.data, val);
    }
  }

  // Stress DC balance on worst-case constant streams (0x00, 0xFF, 0x55, 0xAA, 0x0F)
  const uint8_t worst[] = {0x00, 0xFF, 0x55, 0xAA, 0x0F, 0xF0, 0x80, 0x7F};
  for (uint8_t w : worst) {
    enc.reset();
    int total_disp = 0;
    for (int i = 0; i < 2000; ++i) {
      const uint16_t sym = enc.encode_video(w);
      total_disp += 2 * nicodc::popcount10(sym) - 10;
      CHECK_EQ(enc.disparity(), total_disp);
      CHECK(total_disp >= -8 && total_disp <= 8);
      const auto dec = nicodc::tmds_decode(sym);
      CHECK(!dec.is_control);
      CHECK_EQ(dec.data, w);
    }
  }
}

void test_pixel_unpack() {
  // XRGB8888 & ARGB8888 & ABGR8888
  {
    const uint32_t pix = 0x80123456u; // A=0x80, R=0x12, G=0x34, B=0x56
    uint8_t buf[4];
    std::memcpy(buf, &pix, 4);

    nicodc::PlaneConfig p{};
    p.src_w = 1;
    p.src_h = 1;
    p.fb0 = buf;
    p.fb0_size = sizeof(buf);
    p.fb0_pitch = 4;

    p.format = nicodc::PixelFormat::XRGB8888;
    auto px = nicodc::unpack_plane_pixel(p, 0, 0);
    CHECK_EQ(px.r, nicodc::expand_8_to_12(0x12));
    CHECK_EQ(px.g, nicodc::expand_8_to_12(0x34));
    CHECK_EQ(px.b, nicodc::expand_8_to_12(0x56));
    CHECK_EQ(px.a, 255u);

    p.format = nicodc::PixelFormat::ARGB8888;
    px = nicodc::unpack_plane_pixel(p, 0, 0);
    CHECK_EQ(px.a, 0x80u);

    p.format = nicodc::PixelFormat::ABGR8888;
    px = nicodc::unpack_plane_pixel(p, 0, 0);
    CHECK_EQ(px.r, nicodc::expand_8_to_12(0x56));
    CHECK_EQ(px.g, nicodc::expand_8_to_12(0x34));
    CHECK_EQ(px.b, nicodc::expand_8_to_12(0x12));
    CHECK_EQ(px.a, 0x80u);
  }

  // RGB565 pure white and pure red
  {
    const uint16_t words[2] = {0xFFFFu, 0xF800u};
    uint8_t buf[4];
    std::memcpy(buf, words, 4);
    nicodc::PlaneConfig p{};
    p.format = nicodc::PixelFormat::RGB565;
    p.src_w = 2;
    p.src_h = 1;
    p.fb0 = buf;
    p.fb0_size = sizeof(buf);
    p.fb0_pitch = 4;

    auto white = nicodc::unpack_plane_pixel(p, 0, 0);
    CHECK_EQ(white.r, 4095u);
    CHECK_EQ(white.g, 4095u);
    CHECK_EQ(white.b, 4095u);
    auto red = nicodc::unpack_plane_pixel(p, 1, 0);
    CHECK_EQ(red.r, 4095u);
    CHECK_EQ(red.g, 0u);
    CHECK_EQ(red.b, 0u);
  }

  // ARGB2101010
  {
    const uint32_t w = (2u << 30) | (1023u << 20) | (512u << 10) | 0u;
    uint8_t buf[4];
    std::memcpy(buf, &w, 4);
    nicodc::PlaneConfig p{};
    p.format = nicodc::PixelFormat::ARGB2101010;
    p.src_w = 1;
    p.src_h = 1;
    p.fb0 = buf;
    p.fb0_size = 4;
    p.fb0_pitch = 4;
    auto px = nicodc::unpack_plane_pixel(p, 0, 0);
    CHECK_EQ(px.r, 4095u);
    CHECK_EQ(px.g, nicodc::expand_10_to_12(512u));
    CHECK_EQ(px.b, 0u);
    CHECK_EQ(px.a, 170u); // 2 * 85
  }

  // P010 MSB-aligned 10-bit YUV
  {
    // Y = 940 (limited white in 10-bit -> 940 << 6 = 0xEB00), U = 512 (0x8000), V = 512 (0x8000)
    const uint16_t y_plane[4] = {940u << 6, 940u << 6, 940u << 6, 940u << 6};
    const uint16_t uv_plane[2] = {512u << 6, 512u << 6};
    nicodc::PlaneConfig p{};
    p.format = nicodc::PixelFormat::P010;
    p.src_w = 2;
    p.src_h = 2;
    p.fb0 = reinterpret_cast<const uint8_t*>(y_plane);
    p.fb0_size = sizeof(y_plane);
    p.fb0_pitch = 4;
    p.fb1 = reinterpret_cast<const uint8_t*>(uv_plane);
    p.fb1_size = sizeof(uv_plane);
    p.fb1_pitch = 4;

    auto yuv = nicodc::unpack_plane_pixel(p, 1, 1);
    CHECK_EQ(yuv.r, 940u << 2);  // 3760
    CHECK_EQ(yuv.g, 512u << 2);  // 2048
    CHECK_EQ(yuv.b, 512u << 2);  // 2048
    auto rgb = nicodc::apply_csc(yuv, nicodc::make_bt709_limited_csc());
    CHECK_EQ(rgb.r, 4095u);
    CHECK_EQ(rgb.g, 4095u);
    CHECK_EQ(rgb.b, 4095u);
  }
}

void test_yuv_csc_lut_ctm() {
  // BT.709 limited range: black (Y=16, U=128, V=128) -> (0,0,0), white (Y=235, U=128, V=128) -> (4095,4095,4095)
  const auto csc709 = nicodc::make_bt709_limited_csc();
  const auto blk = nicodc::apply_csc({16u << 4, 128u << 4, 128u << 4, 255}, csc709);
  CHECK_EQ(blk.r, 0u);
  CHECK_EQ(blk.g, 0u);
  CHECK_EQ(blk.b, 0u);

  const auto wht = nicodc::apply_csc({235u << 4, 128u << 4, 128u << 4, 255}, csc709);
  CHECK_EQ(wht.r, 4095u);
  CHECK_EQ(wht.g, 4095u);
  CHECK_EQ(wht.b, 4095u);

  // BT.709 limited pure red: Y=63, Cb=102, Cr=240 -> R~4095, G~0, B~0
  const auto red = nicodc::apply_csc({63u << 4, 102u << 4, 240u << 4, 255}, csc709);
  CHECK(red.r >= 4060u);
  CHECK(red.g <= 35u);
  CHECK(red.b <= 35u);

  // BT.709 full range: white (Y=255, U=128, V=128) -> (4095,4095,4095)
  const auto csc709_full = nicodc::make_bt709_full_csc();
  const auto fwht = nicodc::apply_csc({255u << 4, 128u << 4, 128u << 4, 255}, csc709_full);
  CHECK_EQ(fwht.r, 4095u);
  CHECK_EQ(fwht.g, 4095u);
  CHECK_EQ(fwht.b, 4095u);

  // BT.601 limited white & black
  const auto csc601 = nicodc::make_bt601_limited_csc();
  const auto b601 = nicodc::apply_csc({16u << 4, 128u << 4, 128u << 4, 255}, csc601);
  const auto w601 = nicodc::apply_csc({235u << 4, 128u << 4, 128u << 4, 255}, csc601);
  CHECK_EQ(b601.r, 0u);
  CHECK_EQ(w601.r, 4095u);

  // 1D LUT piecewise linear interpolation
  const auto id_lut = nicodc::make_identity_lut(true);
  CHECK_EQ(nicodc::lookup_lut1d_channel(0, id_lut.r), 0u);
  CHECK_EQ(nicodc::lookup_lut1d_channel(4095, id_lut.r), 4095u);
  CHECK_EQ(nicodc::lookup_lut1d_channel(2048, id_lut.r), 2056u); // lut[128] = (128<<4)|(128>>4) = 2056

  // Inverted LUT test (negative slope rounding check!)
  nicodc::Lut1D inv_lut{};
  inv_lut.enabled = true;
  for (uint32_t i = 0; i < 256u; ++i) {
    const uint16_t v = nicodc::expand_8_to_12(255u - i);
    inv_lut.r[i] = inv_lut.g[i] = inv_lut.b[i] = v;
  }
  const auto inv_res = nicodc::apply_lut1d({0, 4095, 2048, 255}, inv_lut);
  CHECK_EQ(inv_res.r, 4095u);
  CHECK_EQ(inv_res.g, 0u);
  CHECK_EQ(inv_res.b, nicodc::expand_8_to_12(255u - 128u));

  // 3x3 CTM channel swap (R <-> B)
  nicodc::Ctm3x3 swap_ctm{};
  swap_ctm.enabled = true;
  swap_ctm.coeff = {{
      {0, 0, 4096},
      {0, 4096, 0},
      {4096, 0, 0},
  }};
  const auto swapped = nicodc::apply_ctm3x3({1000, 2000, 3000, 128}, swap_ctm);
  CHECK_EQ(swapped.r, 3000u);
  CHECK_EQ(swapped.g, 2000u);
  CHECK_EQ(swapped.b, 1000u);
  CHECK_EQ(swapped.a, 128u);
}

void test_scaler() {
  // 2x2 -> 4x4 bilinear upscale of uniform gradient
  std::vector<nicodc::Pixel12> src = {
      {0, 0, 0, 255},       {4095, 0, 0, 255},
      {0, 4095, 0, 255},    {4095, 4095, 0, 255},
  };
  auto sc = nicodc::make_bilinear_scaler(2, 2, 4, 4);
  auto up = nicodc::scale_plane_surface(src, 2, 2, 4, 4, sc);
  CHECK_EQ(up.size(), 16u);
  // (0,0) samples src(0,0) -> (0,0,0)
  CHECK_EQ(up[0].r, 0u);
  CHECK_EQ(up[0].g, 0u);
  // (1,0) is halfway between src(0,0) and src(1,0) -> R ~= 2048
  CHECK(up[1].r >= 2047u && up[1].r <= 2049u);
  CHECK_EQ(up[1].g, 0u);
  // (2,2) samples src(1,1) -> (4095, 4095, 0)
  CHECK_EQ(up[2 * 4 + 2].r, 4095u);
  CHECK_EQ(up[2 * 4 + 2].g, 4095u);
}

void test_alpha_blending() {
  const nicodc::Pixel12 bg{1000, 2000, 3000, 255};
  const nicodc::Pixel12 fg{4095, 0, 4095, 255};

  // Unity alpha -> exact foreground across all modes
  for (auto mode : {nicodc::BlendMode::Premultiplied, nicodc::BlendMode::Coverage, nicodc::BlendMode::None}) {
    const auto out = nicodc::blend_pixel(bg, fg, 255, mode);
    CHECK_EQ(out.r, fg.r);
    CHECK_EQ(out.g, fg.g);
    CHECK_EQ(out.b, fg.b);
  }

  // Zero plane alpha -> exact background across all modes
  for (auto mode : {nicodc::BlendMode::Premultiplied, nicodc::BlendMode::Coverage, nicodc::BlendMode::None}) {
    const auto out = nicodc::blend_pixel(bg, fg, 0, mode);
    CHECK_EQ(out.r, bg.r);
    CHECK_EQ(out.g, bg.g);
    CHECK_EQ(out.b, bg.b);
  }

  // Coverage 50% pixel alpha (128 -> a256 = 129)
  const nicodc::Pixel12 fg_half{4095, 0, 0, 128};
  const auto cov = nicodc::blend_pixel({0, 4095, 0, 255}, fg_half, 255, nicodc::BlendMode::Coverage);
  // a256=129: R = (4095*129 + 128) >> 8 = 2063, G = (4095*127 + 128) >> 8 = 2032 (sum == 4095)
  CHECK_EQ(cov.r, 2063u);
  CHECK_EQ(cov.g, 2032u);

  // Premultiplied transparent pixel (0,0,0, a=0) over bg -> exact bg
  const auto premul_trans = nicodc::blend_pixel(bg, {0, 0, 0, 0}, 255, nicodc::BlendMode::Premultiplied);
  CHECK_EQ(premul_trans.r, bg.r);
  CHECK_EQ(premul_trans.g, bg.g);
  CHECK_EQ(premul_trans.b, bg.b);

  // None ignores pixel alpha=0 when plane_alpha=255
  const auto none_out = nicodc::blend_pixel(bg, {500, 600, 700, 0}, 255, nicodc::BlendMode::None);
  CHECK_EQ(none_out.r, 500u);
  CHECK_EQ(none_out.g, 600u);
  CHECK_EQ(none_out.b, 700u);
}

void test_dithering() {
  nicodc::DitherConfig d8{true, nicodc::OutBpc::Bpc8};
  // Pure black and pure white must remain invariant across all 4x4 positions
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      CHECK_EQ(nicodc::dither_channel(0, x, y, d8), 0u);
      CHECK_EQ(nicodc::dither_channel(4095, x, y, d8), 255u);
    }
  }
  // Midpoint fractional value: val12 = (100 << 4) + 8 = 1608 -> half the 4x4 cells round to 101, half stay 100
  int sum = 0;
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      sum += nicodc::dither_channel(1608, x, y, d8);
    }
  }
  CHECK_EQ(sum, 100 * 8 + 101 * 8);

  // Disabled dither preserves 8-bit bit-replicated pass-through for all 256 values
  nicodc::DitherConfig d8_off{false, nicodc::OutBpc::Bpc8};
  for (uint32_t v = 0; v < 256; ++v) {
    CHECK_EQ(nicodc::dither_channel(nicodc::expand_8_to_12(v), 0, 0, d8_off), v);
  }
}

void test_full_frame_writeback_and_crc() {
  const uint32_t W = 32;
  const uint32_t H = 16;

  // Plane 0 (Primary): T64K XRGB8888 solid dark blue (R=0x10, G=0x20, B=0x80)
  std::vector<uint8_t> primary_t64k(nicodc::t64k_2d_size(W, H, 4), 0);
  const uint32_t primary_pix = 0xFF102080u;
  for (uint32_t y = 0; y < H; ++y) {
    for (uint32_t x = 0; x < W; ++x) {
      const uint64_t off = nicodc::t64k_2d_offset(x, y, W, H, 4);
      std::memcpy(primary_t64k.data() + off, &primary_pix, 4);
    }
  }

  nicodc::PlaneConfig p0{};
  p0.enabled = true;
  p0.id = 0;
  p0.format = nicodc::PixelFormat::XRGB8888;
  p0.modifier = nicodc::LayoutModifier::T64K;
  p0.src_w = W;
  p0.src_h = H;
  p0.dst_x = 0;
  p0.dst_y = 0;
  p0.dst_w = W;
  p0.dst_h = H;
  p0.zpos = 0;
  p0.plane_alpha = 255;
  p0.blend_mode = nicodc::BlendMode::None;
  p0.fb0 = primary_t64k.data();
  p0.fb0_size = primary_t64k.size();

  // Plane 2 (Overlay1 YUV+Scaler): 4x4 NV12 T64K limited-range white -> scaled 2x to 8x8 at (8,4)
  const uint32_t yuv_w = 4, yuv_h = 4;
  std::vector<uint8_t> y_t64k(nicodc::t64k_2d_size(yuv_w, yuv_h, 1), 0);
  std::vector<uint8_t> uv_t64k(nicodc::t64k_2d_size(yuv_w / 2, yuv_h / 2, 2), 0);
  for (uint32_t y = 0; y < yuv_h; ++y) {
    for (uint32_t x = 0; x < yuv_w; ++x) {
      y_t64k[nicodc::t64k_2d_offset(x, y, yuv_w, yuv_h, 1)] = 235u;
    }
  }
  for (uint32_t y = 0; y < yuv_h / 2; ++y) {
    for (uint32_t x = 0; x < yuv_w / 2; ++x) {
      const uint64_t off = nicodc::t64k_2d_offset(x, y, yuv_w / 2, yuv_h / 2, 2);
      uv_t64k[off] = 128u;
      uv_t64k[off + 1] = 128u;
    }
  }

  nicodc::PlaneConfig p2{};
  p2.enabled = true;
  p2.id = 2;
  p2.format = nicodc::PixelFormat::NV12;
  p2.modifier = nicodc::LayoutModifier::T64K;
  p2.src_w = yuv_w;
  p2.src_h = yuv_h;
  p2.dst_x = 8;
  p2.dst_y = 4;
  p2.dst_w = 8;
  p2.dst_h = 8;
  p2.zpos = 1;
  p2.plane_alpha = 255;
  p2.blend_mode = nicodc::BlendMode::None;
  p2.fb0 = y_t64k.data();
  p2.fb0_size = y_t64k.size();
  p2.fb1 = uv_t64k.data();
  p2.fb1_size = uv_t64k.size();
  p2.csc = nicodc::make_bt709_limited_csc();
  p2.scaler = nicodc::make_bilinear_scaler(yuv_w, yuv_h, 8, 8);

  // Plane 3 (Cursor): 4x4 ARGB8888 linear pure opaque red placed partially off-screen at (-2, -2)
  std::vector<uint32_t> cur_buf(4 * 4, 0xFFFF0000u);
  nicodc::PlaneConfig p3{};
  p3.enabled = true;
  p3.id = 3;
  p3.format = nicodc::PixelFormat::ARGB8888;
  p3.modifier = nicodc::LayoutModifier::Linear;
  p3.src_w = 4;
  p3.src_h = 4;
  p3.dst_x = -2;
  p3.dst_y = -2;
  p3.dst_w = 4;
  p3.dst_h = 4;
  p3.zpos = 3;
  p3.plane_alpha = 255;
  p3.blend_mode = nicodc::BlendMode::Premultiplied;
  p3.fb0 = reinterpret_cast<const uint8_t*>(cur_buf.data());
  p3.fb0_size = cur_buf.size() * sizeof(uint32_t);
  p3.fb0_pitch = 4 * sizeof(uint32_t);

  nicodc::CrtcConfig crtc{};
  crtc.width = W;
  crtc.height = H;
  crtc.dither = {false, nicodc::OutBpc::Bpc8};
  crtc.wb_enabled = true;
  crtc.wb_format = nicodc::WritebackFormat::XRGB8888;

  // Deliberately pass planes out of zpos order to verify compositor sorting
  const auto frame = nicodc::render_frame(crtc, {p3, p2, p0});
  CHECK_EQ(frame.writeback_pixels.size(), static_cast<std::size_t>(W * H));

  // Verify cursor clipped at top-left (0..1, 0..1) -> red
  CHECK_EQ(frame.writeback_pixels[0 * W + 0], 0xFFFF0000u);
  CHECK_EQ(frame.writeback_pixels[1 * W + 1], 0xFFFF0000u);
  // (2, 0) is outside cursor -> primary dark blue
  CHECK_EQ(frame.writeback_pixels[0 * W + 2], 0xFF102080u);
  // (10, 6) is inside scaled NV12 white overlay -> pure white
  CHECK_EQ(frame.writeback_pixels[6 * W + 10], 0xFFFFFFFFu);

  // Independently recompute CRC from writeback pixels and verify exact match
  nicodc::FrameCrc32 verify_crc;
  for (uint32_t px : frame.writeback_pixels) {
    verify_crc.push_rgb((px >> 16) & 0xFFu, (px >> 8) & 0xFFu, px & 0xFFu);
  }
  CHECK(frame.crc == verify_crc.result());

  // Also test 10-bit ARGB2101010 writeback + built-in ColorBars pattern
  nicodc::CrtcConfig crtc10{};
  crtc10.width = 16;
  crtc10.height = 4;
  crtc10.dither = {false, nicodc::OutBpc::Bpc10};
  crtc10.wb_enabled = true;
  crtc10.wb_format = nicodc::WritebackFormat::ARGB2101010;
  crtc10.pattern_enabled = true;
  crtc10.pattern_mode = nicodc::PatternMode::ColorBars;

  const auto f10 = nicodc::render_frame(crtc10, {});
  CHECK_EQ(f10.writeback_pixels.size(), 64u);
  // First bar (x=0) is White (1023, 1023, 1023)
  CHECK_EQ(f10.writeback_pixels[0], (3u << 30) | (1023u << 20) | (1023u << 10) | 1023u);
  // Last bar (x=15) is Black (0, 0, 0)
  CHECK_EQ(f10.writeback_pixels[15], (3u << 30));
  nicodc::FrameCrc32 verify_crc10;
  for (uint32_t px : f10.writeback_pixels) {
    verify_crc10.push_rgb((px >> 20) & 0x3FFu, (px >> 10) & 0x3FFu, px & 0x3FFu);
  }
  CHECK(f10.crc == verify_crc10.result());
}

} // namespace

int main() {
  test_regmap_header();
  test_t64k_layout();
  test_crc32();
  test_tmds_8b10b();
  test_pixel_unpack();
  test_yuv_csc_lut_ctm();
  test_scaler();
  test_alpha_blending();
  test_dithering();
  test_full_frame_writeback_and_crc();

  if (g_failures == 0) {
    std::cout << "ALL nicodc GOLDEN MODEL TESTS PASSED\n";
    return 0;
  }
  std::cerr << g_failures << " TEST FAILURE(S)\n";
  return 1;
}
