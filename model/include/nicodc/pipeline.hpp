// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "nicodc/crc32.hpp"
#include "nicodc/t64k.hpp"

namespace nicodc {

enum class PixelFormat : uint32_t {
  XRGB8888 = 0,
  ARGB8888 = 1,
  XBGR8888 = 2,
  ABGR8888 = 3,
  RGB565 = 4,
  XRGB2101010 = 5,
  ARGB2101010 = 6,
  NV12 = 7,
  P010 = 8,
};

enum class BlendMode : uint32_t {
  Premultiplied = 0,
  Coverage = 1,
  None = 2,
};

enum class OutBpc : uint32_t {
  Bpc8 = 0,
  Bpc6 = 1,
  Bpc10 = 2,
};

enum class WritebackFormat : uint32_t {
  XRGB8888 = 0,
  ARGB2101010 = 1,
};

enum class PatternMode : uint32_t {
  Solid = 0,
  ColorBars = 1,
  Checker = 2,
  Ramp = 3,
};

// Internal pipeline pixel: U0.12 per RGB/YUV channel (0..4095) + U0.8 alpha (0..255).
struct Pixel12 {
  uint16_t r = 0; // or Y prior to CSC
  uint16_t g = 0; // or Cb prior to CSC
  uint16_t b = 0; // or Cr prior to CSC
  uint8_t a = 255;

  bool operator==(const Pixel12& o) const {
    return r == o.r && g == o.g && b == o.b && a == o.a;
  }
  bool operator!=(const Pixel12& o) const { return !(*this == o); }
};

struct CscConfig {
  bool enabled = false;
  // Signed S2.12 coefficients (1.0 = 4096)
  std::array<std::array<int16_t, 3>, 3> coeff = {{
      {4096, 0, 0},
      {0, 4096, 0},
      {0, 0, 4096},
  }};
  // Signed S12 pre-offsets [-2048, +2047]
  std::array<int16_t, 3> offset = {0, 0, 0};
};

struct Lut1D {
  bool enabled = false;
  std::array<uint16_t, 256> r{};
  std::array<uint16_t, 256> g{};
  std::array<uint16_t, 256> b{};
};

struct Ctm3x3 {
  bool enabled = false;
  // Signed S3.12 coefficients (1.0 = 4096)
  std::array<std::array<int16_t, 3>, 3> coeff = {{
      {4096, 0, 0},
      {0, 4096, 0},
      {0, 0, 4096},
  }};
};

struct ScalerConfig {
  bool enabled = false;
  bool h_en = false;
  bool v_en = false;
  bool nearest = false;
  uint32_t step_x = 0x00010000u; // U4.16 (1.0 = 0x10000)
  uint32_t step_y = 0x00010000u; // U4.16
  uint8_t init_phase_x = 0;      // U0.8
  uint8_t init_phase_y = 0;      // U0.8
  // Signed S1.10 polyphase FIR coefficients (1.0 = 1024)
  std::array<std::array<int16_t, 8>, 64> h_coeffs{};
  std::array<std::array<int16_t, 4>, 64> v_coeffs{};
};

struct PlaneConfig {
  bool enabled = false;
  uint32_t id = 0;
  PixelFormat format = PixelFormat::XRGB8888;
  LayoutModifier modifier = LayoutModifier::Linear;
  uint32_t src_w = 0;
  uint32_t src_h = 0;
  int32_t dst_x = 0; // Signed screen X
  int32_t dst_y = 0; // Signed screen Y
  uint32_t dst_w = 0;
  uint32_t dst_h = 0;
  uint32_t zpos = 0;
  uint8_t plane_alpha = 255;
  BlendMode blend_mode = BlendMode::Premultiplied;

  // Plane 0 (RGB or Y) buffer
  const uint8_t* fb0 = nullptr;
  std::size_t fb0_size = 0;
  uint32_t fb0_pitch = 0;

  // Plane 1 (NV12/P010 UV) buffer
  const uint8_t* fb1 = nullptr;
  std::size_t fb1_size = 0;
  uint32_t fb1_pitch = 0;

  CscConfig csc{};
  Lut1D degamma{};
  Ctm3x3 ctm{};
  Lut1D gamma{};
  ScalerConfig scaler{};
};

struct DitherConfig {
  bool enabled = false;
  OutBpc out_bpc = OutBpc::Bpc8;
};

struct CrtcConfig {
  uint32_t width = 0;
  uint32_t height = 0;
  uint16_t bg_r10 = 0;
  uint16_t bg_g10 = 0;
  uint16_t bg_b10 = 0;
  Lut1D degamma{};
  Ctm3x3 ctm{};
  Lut1D gamma{};
  DitherConfig dither{};
  bool wb_enabled = false;
  WritebackFormat wb_format = WritebackFormat::XRGB8888;
  bool pattern_enabled = false;
  PatternMode pattern_mode = PatternMode::Solid;
  uint16_t pattern_param = 16;
};

struct FrameOutput {
  uint32_t width = 0;
  uint32_t height = 0;
  // Post-dither output pixels packed as XRGB8888 or ARGB2101010 when wb_enabled (else empty)
  std::vector<uint32_t> writeback_pixels;
  FrameCrcResult crc{};
};

// Fixed-point rounding and bit-replication helpers (matching nicodc_fixedpoint.yaml).
int64_t round_half_up_arith(int64_t val, int shift);
uint16_t clamp_u12(int64_t v);
uint8_t clamp_u8(int64_t v);

inline constexpr uint16_t expand_5_to_12(uint32_t v) {
  return static_cast<uint16_t>(((v & 0x1Fu) << 7) | ((v & 0x1Fu) << 2) | ((v & 0x1Fu) >> 3));
}
inline constexpr uint16_t expand_6_to_12(uint32_t v) {
  return static_cast<uint16_t>(((v & 0x3Fu) << 6) | (v & 0x3Fu));
}
inline constexpr uint16_t expand_8_to_12(uint32_t v) {
  return static_cast<uint16_t>(((v & 0xFFu) << 4) | ((v & 0xFFu) >> 4));
}
inline constexpr uint16_t expand_10_to_12(uint32_t v) {
  return static_cast<uint16_t>(((v & 0x3FFu) << 2) | ((v & 0x3FFu) >> 8));
}
inline constexpr uint8_t expand_2_to_8(uint32_t a) {
  return static_cast<uint8_t>(((a & 3u) << 6) | ((a & 3u) << 4) | ((a & 3u) << 2) | (a & 3u));
}

// Reference configuration builders.
CscConfig make_bt709_limited_csc();
CscConfig make_bt709_full_csc();
CscConfig make_bt601_limited_csc();
Lut1D make_identity_lut(bool enabled = true);
Ctm3x3 make_identity_ctm(bool enabled = true);
ScalerConfig make_bilinear_scaler(uint32_t src_w, uint32_t src_h, uint32_t dst_w, uint32_t dst_h);

// Individual pipeline stage functions (exposed for fine-grained unit testing).
Pixel12 unpack_plane_pixel(const PlaneConfig& plane, uint32_t x, uint32_t y);
std::vector<Pixel12> scale_plane_surface(const std::vector<Pixel12>& src,
                                         uint32_t src_w,
                                         uint32_t src_h,
                                         uint32_t dst_w,
                                         uint32_t dst_h,
                                         const ScalerConfig& cfg);
Pixel12 apply_csc(Pixel12 in, const CscConfig& cfg);
uint16_t lookup_lut1d_channel(uint16_t x12, const std::array<uint16_t, 256>& lut);
Pixel12 apply_lut1d(Pixel12 in, const Lut1D& lut);
Pixel12 apply_ctm3x3(Pixel12 in, const Ctm3x3& ctm);
Pixel12 blend_pixel(Pixel12 bg, Pixel12 fg, uint8_t plane_alpha, BlendMode mode);
uint16_t dither_channel(uint16_t val12, uint32_t x, uint32_t y, const DitherConfig& cfg);

// Full-frame golden reference evaluation: planes -> compositor -> CRTC color -> dither -> CRC & writeback.
FrameOutput render_frame(const CrtcConfig& crtc, const std::vector<PlaneConfig>& planes);

} // namespace nicodc
