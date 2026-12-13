// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#include "nicodc/pipeline.hpp"

#include <algorithm>
#include <stdexcept>

namespace nicodc {

namespace {

constexpr uint8_t kBayer4x4[4][4] = {
    {0, 8, 2, 10},
    {12, 4, 14, 6},
    {3, 11, 1, 9},
    {15, 7, 13, 5},
};

inline uint16_t read_u16_le(const uint8_t* base, std::size_t size, uint64_t off) {
  if (base == nullptr || off + 2 > size) {
    throw std::out_of_range("nicodc framebuffer read_u16_le out of bounds");
  }
  return static_cast<uint16_t>(base[off]) |
         static_cast<uint16_t>(static_cast<uint16_t>(base[off + 1]) << 8);
}

inline uint32_t read_u32_le(const uint8_t* base, std::size_t size, uint64_t off) {
  if (base == nullptr || off + 4 > size) {
    throw std::out_of_range("nicodc framebuffer read_u32_le out of bounds");
  }
  return static_cast<uint32_t>(base[off]) |
         (static_cast<uint32_t>(base[off + 1]) << 8) |
         (static_cast<uint32_t>(base[off + 2]) << 16) |
         (static_cast<uint32_t>(base[off + 3]) << 24);
}

inline Pixel12 generate_pattern_pixel(const CrtcConfig& crtc, uint32_t x, uint32_t y) {
  switch (crtc.pattern_mode) {
    case PatternMode::Solid:
      return {expand_10_to_12(crtc.bg_r10),
              expand_10_to_12(crtc.bg_g10),
              expand_10_to_12(crtc.bg_b10),
              255};
    case PatternMode::ColorBars: {
      static constexpr uint16_t kBars[8][3] = {
          {4095, 4095, 4095}, // White
          {4095, 4095, 0},    // Yellow
          {0, 4095, 4095},    // Cyan
          {0, 4095, 0},       // Green
          {4095, 0, 4095},    // Magenta
          {4095, 0, 0},       // Red
          {0, 0, 4095},       // Blue
          {0, 0, 0},          // Black
      };
      const uint32_t bar = (crtc.width > 0) ? std::min<uint32_t>(7u, (x * 8u) / crtc.width) : 0u;
      return {kBars[bar][0], kBars[bar][1], kBars[bar][2], 255};
    }
    case PatternMode::Checker: {
      const uint32_t sz = (crtc.pattern_param > 0) ? crtc.pattern_param : 16u;
      const bool white = (((x / sz) ^ (y / sz)) & 1u) == 0u;
      const uint16_t v = white ? 4095u : 0u;
      return {v, v, v, 255};
    }
    case PatternMode::Ramp: {
      const uint16_t r = (crtc.width > 1) ? static_cast<uint16_t>((x * 4095u) / (crtc.width - 1u)) : 0u;
      const uint16_t g = (crtc.height > 1) ? static_cast<uint16_t>((y * 4095u) / (crtc.height - 1u)) : 0u;
      const uint16_t b = static_cast<uint16_t>((r + g) >> 1);
      return {r, g, b, 255};
    }
  }
  return {0, 0, 0, 255};
}

} // namespace

int64_t round_half_up_arith(int64_t val, int shift) {
  const int64_t half = int64_t{1} << (shift - 1);
  const int64_t num = val + half;
  if (num >= 0) {
    return num >> shift;
  }
  const int64_t mask = (int64_t{1} << shift) - 1;
  return -(((-num) + mask) >> shift);
}

uint16_t clamp_u12(int64_t v) {
  if (v < 0) return 0u;
  if (v > 4095) return 4095u;
  return static_cast<uint16_t>(v);
}

uint8_t clamp_u8(int64_t v) {
  if (v < 0) return 0u;
  if (v > 255) return 255u;
  return static_cast<uint8_t>(v);
}

CscConfig make_bt709_limited_csc() {
  CscConfig c{};
  c.enabled = true;
  c.offset = {-256, -2048, -2048};
  c.coeff = {{
      {4787, 0, 7371},
      {4787, -877, -2191},
      {4787, 8684, 0},
  }};
  return c;
}

CscConfig make_bt709_full_csc() {
  CscConfig c{};
  c.enabled = true;
  c.offset = {0, -2048, -2048};
  c.coeff = {{
      {4111, 0, 6474},
      {4111, -770, -1924},
      {4111, 7627, 0},
  }};
  return c;
}

CscConfig make_bt601_limited_csc() {
  CscConfig c{};
  c.enabled = true;
  c.offset = {-256, -2048, -2048};
  c.coeff = {{
      {4787, 0, 6562},
      {4787, -1611, -3342},
      {4787, 8293, 0},
  }};
  return c;
}

Lut1D make_identity_lut(bool enabled) {
  Lut1D lut{};
  lut.enabled = enabled;
  for (uint32_t i = 0; i < 256u; ++i) {
    const uint16_t v = expand_8_to_12(i);
    lut.r[i] = v;
    lut.g[i] = v;
    lut.b[i] = v;
  }
  return lut;
}

Ctm3x3 make_identity_ctm(bool enabled) {
  Ctm3x3 ctm{};
  ctm.enabled = enabled;
  return ctm;
}

ScalerConfig make_bilinear_scaler(uint32_t src_w, uint32_t src_h, uint32_t dst_w, uint32_t dst_h) {
  ScalerConfig cfg{};
  cfg.enabled = (src_w != dst_w) || (src_h != dst_h);
  cfg.h_en = (src_w != dst_w);
  cfg.v_en = (src_h != dst_h);
  cfg.nearest = false;
  cfg.step_x = (dst_w > 0) ? static_cast<uint32_t>((static_cast<uint64_t>(src_w) << 16) / dst_w) : 0x10000u;
  cfg.step_y = (dst_h > 0) ? static_cast<uint32_t>((static_cast<uint64_t>(src_h) << 16) / dst_h) : 0x10000u;

  for (uint32_t p = 0; p < 64u; ++p) {
    // phase p/64 -> weight w1 = p * 16 (out of 1024), w0 = 1024 - w1
    const int16_t w1 = static_cast<int16_t>(p * 16u);
    const int16_t w0 = static_cast<int16_t>(1024 - w1);
    cfg.h_coeffs[p].fill(0);
    cfg.h_coeffs[p][3] = w0;
    cfg.h_coeffs[p][4] = w1;
    cfg.v_coeffs[p].fill(0);
    cfg.v_coeffs[p][1] = w0;
    cfg.v_coeffs[p][2] = w1;
  }
  return cfg;
}

Pixel12 unpack_plane_pixel(const PlaneConfig& plane, uint32_t x, uint32_t y) {
  Pixel12 px{};
  switch (plane.format) {
    case PixelFormat::XRGB8888:
    case PixelFormat::ARGB8888:
    case PixelFormat::XBGR8888:
    case PixelFormat::ABGR8888: {
      const uint64_t off = surface_2d_offset(
          plane.modifier, x, y, plane.src_w, plane.src_h, plane.fb0_pitch, 4u);
      const uint32_t w = read_u32_le(plane.fb0, plane.fb0_size, off);
      const uint8_t c2 = static_cast<uint8_t>((w >> 16) & 0xFFu);
      const uint8_t c1 = static_cast<uint8_t>((w >> 8) & 0xFFu);
      const uint8_t c0 = static_cast<uint8_t>(w & 0xFFu);
      const uint8_t a8 = static_cast<uint8_t>((w >> 24) & 0xFFu);
      const bool is_bgr = (plane.format == PixelFormat::XBGR8888 || plane.format == PixelFormat::ABGR8888);
      const bool has_alpha = (plane.format == PixelFormat::ARGB8888 || plane.format == PixelFormat::ABGR8888);
      px.r = expand_8_to_12(is_bgr ? c0 : c2);
      px.g = expand_8_to_12(c1);
      px.b = expand_8_to_12(is_bgr ? c2 : c0);
      px.a = has_alpha ? a8 : 255u;
      return px;
    }

    case PixelFormat::RGB565: {
      const uint64_t off = surface_2d_offset(
          plane.modifier, x, y, plane.src_w, plane.src_h, plane.fb0_pitch, 2u);
      const uint16_t w = read_u16_le(plane.fb0, plane.fb0_size, off);
      px.r = expand_5_to_12((w >> 11) & 0x1Fu);
      px.g = expand_6_to_12((w >> 5) & 0x3Fu);
      px.b = expand_5_to_12(w & 0x1Fu);
      px.a = 255u;
      return px;
    }

    case PixelFormat::XRGB2101010:
    case PixelFormat::ARGB2101010: {
      const uint64_t off = surface_2d_offset(
          plane.modifier, x, y, plane.src_w, plane.src_h, plane.fb0_pitch, 4u);
      const uint32_t w = read_u32_le(plane.fb0, plane.fb0_size, off);
      px.r = expand_10_to_12((w >> 20) & 0x3FFu);
      px.g = expand_10_to_12((w >> 10) & 0x3FFu);
      px.b = expand_10_to_12(w & 0x3FFu);
      px.a = (plane.format == PixelFormat::ARGB2101010) ? expand_2_to_8((w >> 30) & 3u) : 255u;
      return px;
    }

    case PixelFormat::NV12: {
      const uint64_t y_off = surface_2d_offset(
          plane.modifier, x, y, plane.src_w, plane.src_h, plane.fb0_pitch, 1u);
      if (plane.fb0 == nullptr || y_off >= plane.fb0_size) {
        throw std::out_of_range("nicodc NV12 Y plane read out of bounds");
      }
      const uint8_t y8 = plane.fb0[y_off];
      const uint32_t uv_w = ceil_div(plane.src_w, 2u);
      const uint32_t uv_h = ceil_div(plane.src_h, 2u);
      const uint64_t uv_off = surface_2d_offset(
          plane.modifier, x >> 1, y >> 1, uv_w, uv_h, plane.fb1_pitch, 2u);
      if (plane.fb1 == nullptr || uv_off + 2 > plane.fb1_size) {
        throw std::out_of_range("nicodc NV12 UV plane read out of bounds");
      }
      const uint8_t u8 = plane.fb1[uv_off];
      const uint8_t v8 = plane.fb1[uv_off + 1];
      px.r = static_cast<uint16_t>(y8) << 4;
      px.g = static_cast<uint16_t>(u8) << 4;
      px.b = static_cast<uint16_t>(v8) << 4;
      px.a = 255u;
      return px;
    }

    case PixelFormat::P010: {
      const uint64_t y_off = surface_2d_offset(
          plane.modifier, x, y, plane.src_w, plane.src_h, plane.fb0_pitch, 2u);
      const uint16_t y16 = read_u16_le(plane.fb0, plane.fb0_size, y_off);
      const uint32_t uv_w = ceil_div(plane.src_w, 2u);
      const uint32_t uv_h = ceil_div(plane.src_h, 2u);
      const uint64_t uv_off = surface_2d_offset(
          plane.modifier, x >> 1, y >> 1, uv_w, uv_h, plane.fb1_pitch, 4u);
      const uint32_t uv32 = read_u32_le(plane.fb1, plane.fb1_size, uv_off);
      const uint16_t u16 = static_cast<uint16_t>(uv32 & 0xFFFFu);
      const uint16_t v16 = static_cast<uint16_t>((uv32 >> 16) & 0xFFFFu);
      px.r = static_cast<uint16_t>((y16 >> 4) & 0xFFCu);
      px.g = static_cast<uint16_t>((u16 >> 4) & 0xFFCu);
      px.b = static_cast<uint16_t>((v16 >> 4) & 0xFFCu);
      px.a = 255u;
      return px;
    }
  }
  return px;
}

std::vector<Pixel12> scale_plane_surface(const std::vector<Pixel12>& src,
                                         uint32_t src_w,
                                         uint32_t src_h,
                                         uint32_t dst_w,
                                         uint32_t dst_h,
                                         const ScalerConfig& cfg) {
  if (src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0) {
    return {};
  }

  // Horizontal pass: src_w x src_h -> dst_w x src_h
  std::vector<Pixel12> h_buf(static_cast<std::size_t>(dst_w) * src_h);
  if (!cfg.enabled || !cfg.h_en) {
    for (uint32_t y = 0; y < src_h; ++y) {
      for (uint32_t x = 0; x < dst_w; ++x) {
        const uint32_t sx = std::min(x, src_w - 1u);
        h_buf[static_cast<std::size_t>(y) * dst_w + x] = src[static_cast<std::size_t>(y) * src_w + sx];
      }
    }
  } else {
    for (uint32_t y = 0; y < src_h; ++y) {
      for (uint32_t x = 0; x < dst_w; ++x) {
        const uint64_t pos = static_cast<uint64_t>(x) * cfg.step_x + (static_cast<uint64_t>(cfg.init_phase_x) << 8);
        const int32_t base = static_cast<int32_t>(pos >> 16);
        const uint32_t phase = static_cast<uint32_t>((pos >> 10) & 0x3Fu);
        if (cfg.nearest) {
          const int32_t sx = std::clamp(base, 0, static_cast<int32_t>(src_w) - 1);
          h_buf[static_cast<std::size_t>(y) * dst_w + x] = src[static_cast<std::size_t>(y) * src_w + sx];
        } else {
          int64_t acc_r = 0, acc_g = 0, acc_b = 0, acc_a = 0;
          for (int t = 0; t < 8; ++t) {
            const int32_t sx = std::clamp(base + (t - 3), 0, static_cast<int32_t>(src_w) - 1);
            const Pixel12& p = src[static_cast<std::size_t>(y) * src_w + sx];
            const int64_t c = cfg.h_coeffs[phase][t];
            acc_r += c * p.r;
            acc_g += c * p.g;
            acc_b += c * p.b;
            acc_a += c * p.a;
          }
          h_buf[static_cast<std::size_t>(y) * dst_w + x] = {
              clamp_u12(round_half_up_arith(acc_r, 10)),
              clamp_u12(round_half_up_arith(acc_g, 10)),
              clamp_u12(round_half_up_arith(acc_b, 10)),
              clamp_u8(round_half_up_arith(acc_a, 10)),
          };
        }
      }
    }
  }

  // Vertical pass: dst_w x src_h -> dst_w x dst_h
  std::vector<Pixel12> out(static_cast<std::size_t>(dst_w) * dst_h);
  if (!cfg.enabled || !cfg.v_en) {
    for (uint32_t y = 0; y < dst_h; ++y) {
      const uint32_t sy = std::min(y, src_h - 1u);
      for (uint32_t x = 0; x < dst_w; ++x) {
        out[static_cast<std::size_t>(y) * dst_w + x] = h_buf[static_cast<std::size_t>(sy) * dst_w + x];
      }
    }
  } else {
    for (uint32_t y = 0; y < dst_h; ++y) {
      const uint64_t pos = static_cast<uint64_t>(y) * cfg.step_y + (static_cast<uint64_t>(cfg.init_phase_y) << 8);
      const int32_t base = static_cast<int32_t>(pos >> 16);
      const uint32_t phase = static_cast<uint32_t>((pos >> 10) & 0x3Fu);
      for (uint32_t x = 0; x < dst_w; ++x) {
        if (cfg.nearest) {
          const int32_t sy = std::clamp(base, 0, static_cast<int32_t>(src_h) - 1);
          out[static_cast<std::size_t>(y) * dst_w + x] = h_buf[static_cast<std::size_t>(sy) * dst_w + x];
        } else {
          int64_t acc_r = 0, acc_g = 0, acc_b = 0, acc_a = 0;
          for (int t = 0; t < 4; ++t) {
            const int32_t sy = std::clamp(base + (t - 1), 0, static_cast<int32_t>(src_h) - 1);
            const Pixel12& p = h_buf[static_cast<std::size_t>(sy) * dst_w + x];
            const int64_t c = cfg.v_coeffs[phase][t];
            acc_r += c * p.r;
            acc_g += c * p.g;
            acc_b += c * p.b;
            acc_a += c * p.a;
          }
          out[static_cast<std::size_t>(y) * dst_w + x] = {
              clamp_u12(round_half_up_arith(acc_r, 10)),
              clamp_u12(round_half_up_arith(acc_g, 10)),
              clamp_u12(round_half_up_arith(acc_b, 10)),
              clamp_u8(round_half_up_arith(acc_a, 10)),
          };
        }
      }
    }
  }

  return out;
}

Pixel12 apply_csc(Pixel12 in, const CscConfig& cfg) {
  if (!cfg.enabled) {
    return in;
  }
  const int64_t v0 = static_cast<int64_t>(in.r) + cfg.offset[0];
  const int64_t v1 = static_cast<int64_t>(in.g) + cfg.offset[1];
  const int64_t v2 = static_cast<int64_t>(in.b) + cfg.offset[2];

  const int64_t r = static_cast<int64_t>(cfg.coeff[0][0]) * v0 +
                    static_cast<int64_t>(cfg.coeff[0][1]) * v1 +
                    static_cast<int64_t>(cfg.coeff[0][2]) * v2;
  const int64_t g = static_cast<int64_t>(cfg.coeff[1][0]) * v0 +
                    static_cast<int64_t>(cfg.coeff[1][1]) * v1 +
                    static_cast<int64_t>(cfg.coeff[1][2]) * v2;
  const int64_t b = static_cast<int64_t>(cfg.coeff[2][0]) * v0 +
                    static_cast<int64_t>(cfg.coeff[2][1]) * v1 +
                    static_cast<int64_t>(cfg.coeff[2][2]) * v2;

  return {
      clamp_u12(round_half_up_arith(r, 12)),
      clamp_u12(round_half_up_arith(g, 12)),
      clamp_u12(round_half_up_arith(b, 12)),
      in.a,
  };
}

uint16_t lookup_lut1d_channel(uint16_t x12, const std::array<uint16_t, 256>& lut) {
  const uint32_t idx = (x12 >> 4) & 0xFFu;
  const int64_t frac = static_cast<int64_t>(x12 & 0xFu);
  const int64_t y0 = lut[idx];
  const int64_t y1 = (idx == 255u) ? y0 : static_cast<int64_t>(lut[idx + 1u]);
  const int64_t delta = y1 - y0;
  return clamp_u12(y0 + round_half_up_arith(delta * frac, 4));
}

Pixel12 apply_lut1d(Pixel12 in, const Lut1D& lut) {
  if (!lut.enabled) {
    return in;
  }
  return {
      lookup_lut1d_channel(in.r, lut.r),
      lookup_lut1d_channel(in.g, lut.g),
      lookup_lut1d_channel(in.b, lut.b),
      in.a,
  };
}

Pixel12 apply_ctm3x3(Pixel12 in, const Ctm3x3& ctm) {
  if (!ctm.enabled) {
    return in;
  }
  const int64_t r = static_cast<int64_t>(ctm.coeff[0][0]) * in.r +
                    static_cast<int64_t>(ctm.coeff[0][1]) * in.g +
                    static_cast<int64_t>(ctm.coeff[0][2]) * in.b;
  const int64_t g = static_cast<int64_t>(ctm.coeff[1][0]) * in.r +
                    static_cast<int64_t>(ctm.coeff[1][1]) * in.g +
                    static_cast<int64_t>(ctm.coeff[1][2]) * in.b;
  const int64_t b = static_cast<int64_t>(ctm.coeff[2][0]) * in.r +
                    static_cast<int64_t>(ctm.coeff[2][1]) * in.g +
                    static_cast<int64_t>(ctm.coeff[2][2]) * in.b;

  return {
      clamp_u12(round_half_up_arith(r, 12)),
      clamp_u12(round_half_up_arith(g, 12)),
      clamp_u12(round_half_up_arith(b, 12)),
      in.a,
  };
}

Pixel12 blend_pixel(Pixel12 bg, Pixel12 fg, uint8_t plane_alpha, BlendMode mode) {
  const uint32_t ga256 = static_cast<uint32_t>(plane_alpha) + (static_cast<uint32_t>(plane_alpha) >> 7);
  const uint32_t pa256 = static_cast<uint32_t>(fg.a) + (static_cast<uint32_t>(fg.a) >> 7);

  auto blend_ch = [&](uint16_t b_ch, uint16_t f_ch) -> uint16_t {
    if (mode == BlendMode::Premultiplied) {
      const uint32_t eff_a256 = (pa256 * ga256 + 128u) >> 8;
      const uint32_t fg_scaled = (static_cast<uint32_t>(f_ch) * ga256 + 128u) >> 8;
      const uint32_t bg_scaled = (static_cast<uint32_t>(b_ch) * (256u - eff_a256) + 128u) >> 8;
      return clamp_u12(static_cast<int64_t>(fg_scaled + bg_scaled));
    }
    if (mode == BlendMode::Coverage) {
      const uint32_t eff_a256 = (pa256 * ga256 + 128u) >> 8;
      const uint32_t val = (static_cast<uint32_t>(f_ch) * eff_a256 +
                            static_cast<uint32_t>(b_ch) * (256u - eff_a256) + 128u) >>
                           8;
      return clamp_u12(static_cast<int64_t>(val));
    }
    // BlendMode::None
    const uint32_t val = (static_cast<uint32_t>(f_ch) * ga256 +
                          static_cast<uint32_t>(b_ch) * (256u - ga256) + 128u) >>
                         8;
    return clamp_u12(static_cast<int64_t>(val));
  };

  return {
      blend_ch(bg.r, fg.r),
      blend_ch(bg.g, fg.g),
      blend_ch(bg.b, fg.b),
      255u,
  };
}

uint16_t dither_channel(uint16_t val12, uint32_t x, uint32_t y, const DitherConfig& cfg) {
  const uint32_t b = kBayer4x4[y & 3u][x & 3u];
  switch (cfg.out_bpc) {
    case OutBpc::Bpc8: {
      if (cfg.enabled) {
        return static_cast<uint16_t>(std::min<uint32_t>(255u, (static_cast<uint32_t>(val12) + b) >> 4));
      }
      return static_cast<uint16_t>(val12 >> 4);
    }
    case OutBpc::Bpc6: {
      uint32_t out6 = 0;
      if (cfg.enabled) {
        const uint32_t b6 = (b << 2) | (b >> 2);
        out6 = std::min<uint32_t>(63u, (static_cast<uint32_t>(val12) + b6) >> 6);
      } else {
        out6 = val12 >> 6;
      }
      return static_cast<uint16_t>((out6 << 2) | (out6 >> 4));
    }
    case OutBpc::Bpc10:
      return static_cast<uint16_t>(val12 >> 2);
  }
  return static_cast<uint16_t>(val12 >> 4);
}

FrameOutput render_frame(const CrtcConfig& crtc, const std::vector<PlaneConfig>& planes) {
  FrameOutput out{};
  out.width = crtc.width;
  out.height = crtc.height;
  const std::size_t total_px = static_cast<std::size_t>(crtc.width) * crtc.height;
  if (total_px == 0) {
    return out;
  }

  std::vector<Pixel12> canvas(total_px);

  if (crtc.pattern_enabled) {
    for (uint32_t y = 0; y < crtc.height; ++y) {
      for (uint32_t x = 0; x < crtc.width; ++x) {
        canvas[static_cast<std::size_t>(y) * crtc.width + x] = generate_pattern_pixel(crtc, x, y);
      }
    }
  } else {
    const Pixel12 bg{
        expand_10_to_12(crtc.bg_r10),
        expand_10_to_12(crtc.bg_g10),
        expand_10_to_12(crtc.bg_b10),
        255u,
    };
    std::fill(canvas.begin(), canvas.end(), bg);

    // Sort active planes by ascending zpos, breaking ties by ascending plane id.
    std::vector<const PlaneConfig*> active;
    active.reserve(planes.size());
    for (const auto& p : planes) {
      if (p.enabled && p.src_w > 0 && p.src_h > 0 && p.dst_w > 0 && p.dst_h > 0) {
        active.push_back(&p);
      }
    }
    std::stable_sort(active.begin(), active.end(), [](const PlaneConfig* a, const PlaneConfig* b) {
      if (a->zpos != b->zpos) return a->zpos < b->zpos;
      return a->id < b->id;
    });

    for (const PlaneConfig* p : active) {
      // Stage 1: Fetch & unpack source surface (src_w x src_h)
      std::vector<Pixel12> src_buf(static_cast<std::size_t>(p->src_w) * p->src_h);
      for (uint32_t sy = 0; sy < p->src_h; ++sy) {
        for (uint32_t sx = 0; sx < p->src_w; ++sx) {
          src_buf[static_cast<std::size_t>(sy) * p->src_w + sx] = unpack_plane_pixel(*p, sx, sy);
        }
      }

      // Stage 2: Optional polyphase scaling to dst_w x dst_h
      const std::vector<Pixel12>* scaled_ptr = &src_buf;
      std::vector<Pixel12> scaled_buf;
      if (p->scaler.enabled || p->src_w != p->dst_w || p->src_h != p->dst_h) {
        scaled_buf = scale_plane_surface(src_buf, p->src_w, p->src_h, p->dst_w, p->dst_h, p->scaler);
        scaled_ptr = &scaled_buf;
      }

      // Stage 3: Per-plane color pipeline (CSC -> degamma LUT -> 3x3 CTM -> gamma LUT) + compositor blend
      const int32_t x_begin = std::max<int32_t>(0, p->dst_x);
      const int32_t y_begin = std::max<int32_t>(0, p->dst_y);
      const int32_t x_end = std::min<int32_t>(static_cast<int32_t>(crtc.width), p->dst_x + static_cast<int32_t>(p->dst_w));
      const int32_t y_end = std::min<int32_t>(static_cast<int32_t>(crtc.height), p->dst_y + static_cast<int32_t>(p->dst_h));

      for (int32_t cy = y_begin; cy < y_end; ++cy) {
        const uint32_t py = static_cast<uint32_t>(cy - p->dst_y);
        for (int32_t cx = x_begin; cx < x_end; ++cx) {
          const uint32_t px_x = static_cast<uint32_t>(cx - p->dst_x);
          Pixel12 fg = (*scaled_ptr)[static_cast<std::size_t>(py) * p->dst_w + px_x];
          fg = apply_csc(fg, p->csc);
          fg = apply_lut1d(fg, p->degamma);
          fg = apply_ctm3x3(fg, p->ctm);
          fg = apply_lut1d(fg, p->gamma);

          const std::size_t idx = static_cast<std::size_t>(cy) * crtc.width + static_cast<std::size_t>(cx);
          canvas[idx] = blend_pixel(canvas[idx], fg, p->plane_alpha, p->blend_mode);
        }
      }
    }
  }

  // Stage 4: CRTC color pipeline -> dithering -> CRC + Writeback
  if (crtc.wb_enabled) {
    out.writeback_pixels.resize(total_px);
  }

  FrameCrc32 crc_engine;
  for (uint32_t y = 0; y < crtc.height; ++y) {
    for (uint32_t x = 0; x < crtc.width; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y) * crtc.width + x;
      Pixel12 p = canvas[idx];
      p = apply_lut1d(p, crtc.degamma);
      p = apply_ctm3x3(p, crtc.ctm);
      p = apply_lut1d(p, crtc.gamma);

      const uint16_t out_r = dither_channel(p.r, x, y, crtc.dither);
      const uint16_t out_g = dither_channel(p.g, x, y, crtc.dither);
      const uint16_t out_b = dither_channel(p.b, x, y, crtc.dither);

      crc_engine.push_rgb(out_r, out_g, out_b);

      if (crtc.wb_enabled) {
        if (crtc.wb_format == WritebackFormat::ARGB2101010) {
          const uint32_t r10 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? (out_r & 0x3FFu)
                                                                      : ((static_cast<uint32_t>(out_r) << 2) | (out_r >> 6));
          const uint32_t g10 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? (out_g & 0x3FFu)
                                                                      : ((static_cast<uint32_t>(out_g) << 2) | (out_g >> 6));
          const uint32_t b10 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? (out_b & 0x3FFu)
                                                                      : ((static_cast<uint32_t>(out_b) << 2) | (out_b >> 6));
          out.writeback_pixels[idx] = (3u << 30) | (r10 << 20) | (g10 << 10) | b10;
        } else {
          const uint32_t r8 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? ((out_r >> 2) & 0xFFu) : (out_r & 0xFFu);
          const uint32_t g8 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? ((out_g >> 2) & 0xFFu) : (out_g & 0xFFu);
          const uint32_t b8 = (crtc.dither.out_bpc == OutBpc::Bpc10) ? ((out_b >> 2) & 0xFFu) : (out_b & 0xFFu);
          out.writeback_pixels[idx] = (0xFFu << 24) | (r8 << 16) | (g8 << 8) | b8;
        }
      }
    }
  }

  out.crc = crc_engine.result();
  return out;
}

} // namespace nicodc
