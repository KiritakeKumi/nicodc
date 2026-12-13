// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#pragma once

#include <cstdint>
#include <stdexcept>

namespace nicodc {

enum class LayoutModifier : uint32_t {
  Linear = 0,
  T64K = 1,
};

struct T64KGeometry {
  uint32_t eb;      // Element size in bytes (1, 2, 4, 8, 16)
  uint32_t tile_w;  // 64 KiB tile width in elements
  uint32_t tile_h;  // 64 KiB tile height in elements
  uint32_t micro_w; // 256 B micro-tile width in elements
  uint32_t micro_h; // 256 B micro-tile height in elements
};

inline constexpr uint32_t kT64KTileBytes = 65536u;
inline constexpr uint32_t kT64KMicroBytes = 256u;

inline constexpr uint32_t ceil_div(uint32_t a, uint32_t b) {
  return (a + b - 1u) / b;
}

inline constexpr uint32_t ilog2_pow2(uint32_t v) {
  uint32_t n = 0;
  while ((v >> n) > 1u) {
    ++n;
  }
  return n;
}

// Matches nicogpu spec/desc/DESCRIPTORS.md section 6.3 2D table.
inline T64KGeometry t64k_2d_geometry(uint32_t eb) {
  switch (eb) {
    case 1:  return {1u,  256u, 256u, 16u, 16u};
    case 2:  return {2u,  256u, 128u, 16u,  8u};
    case 4:  return {4u,  128u, 128u,  8u,  8u};
    case 8:  return {8u,  128u,  64u,  8u,  4u};
    case 16: return {16u,  64u,  64u,  4u,  4u};
    default:
      throw std::invalid_argument("Unsupported t64k element byte size");
  }
}

// Morton bit interleave matching nicogpu descgen.py morton((x, y), (mw, mh)):
// Interleaves x0, y0, x1, y1, ... skipping any dimension whose bit width is exhausted.
inline constexpr uint32_t morton_2d(uint32_t x, uint32_t y, uint32_t mw, uint32_t mh) {
  const uint32_t bx = ilog2_pow2(mw);
  const uint32_t by = ilog2_pow2(mh);
  const uint32_t max_b = (bx > by) ? bx : by;
  uint32_t out = 0;
  uint32_t pos = 0;
  for (uint32_t i = 0; i < max_b; ++i) {
    if (i < bx) {
      out |= ((x >> i) & 1u) << pos;
      ++pos;
    }
    if (i < by) {
      out |= ((y >> i) & 1u) << pos;
      ++pos;
    }
  }
  return out;
}

// True when level 0 surface is smaller than one 64 KiB tile (nicogpu DESCRIPTORS.md §6.5).
inline bool t64k_2d_in_tail(uint32_t width, uint32_t height, uint32_t eb) {
  const T64KGeometry g = t64k_2d_geometry(eb);
  return (width < g.tile_w) || (height < g.tile_h);
}

// Total allocation size in bytes for a 2D level-0 t64k surface.
inline uint64_t t64k_2d_size(uint32_t width, uint32_t height, uint32_t eb) {
  const T64KGeometry g = t64k_2d_geometry(eb);
  if (width < g.tile_w || height < g.tile_h) {
    const uint64_t gx = ceil_div(width, g.micro_w);
    const uint64_t gy = ceil_div(height, g.micro_h);
    return gx * gy * kT64KMicroBytes;
  }
  const uint64_t gx = ceil_div(width, g.tile_w);
  const uint64_t gy = ceil_div(height, g.tile_h);
  return gx * gy * kT64KTileBytes;
}

// Byte offset of 2D element (x, y) in a level-0 t64k surface.
inline uint64_t t64k_2d_offset(uint32_t x, uint32_t y, uint32_t width, uint32_t height, uint32_t eb) {
  const T64KGeometry g = t64k_2d_geometry(eb);
  const uint64_t inner = static_cast<uint64_t>(morton_2d(x % g.micro_w, y % g.micro_h, g.micro_w, g.micro_h)) * eb;

  if (width < g.tile_w || height < g.tile_h) {
    const uint64_t grid_x = ceil_div(width, g.micro_w);
    const uint64_t mi = static_cast<uint64_t>(y / g.micro_h) * grid_x + (x / g.micro_w);
    return mi * kT64KMicroBytes + inner;
  }

  const uint64_t grid_x = ceil_div(width, g.tile_w);
  const uint64_t ti = static_cast<uint64_t>(y / g.tile_h) * grid_x + (x / g.tile_w);
  const uint64_t mi = static_cast<uint64_t>((y % g.tile_h) / g.micro_h) * (g.tile_w / g.micro_w) +
                      ((x % g.tile_w) / g.micro_w);
  return ti * kT64KTileBytes + mi * kT64KMicroBytes + inner;
}

// Byte offset of 2D element (x, y) in a linear surface.
inline constexpr uint64_t linear_2d_offset(uint32_t x, uint32_t y, uint32_t pitch_bytes, uint32_t eb) {
  return static_cast<uint64_t>(y) * pitch_bytes + static_cast<uint64_t>(x) * eb;
}

// Unified 2D surface offset calculator for Linear and T64K modifiers.
inline uint64_t surface_2d_offset(LayoutModifier mod,
                                  uint32_t x,
                                  uint32_t y,
                                  uint32_t width,
                                  uint32_t height,
                                  uint32_t pitch_bytes,
                                  uint32_t eb) {
  if (mod == LayoutModifier::T64K) {
    return t64k_2d_offset(x, y, width, height, eb);
  }
  return linear_2d_offset(x, y, pitch_bytes, eb);
}

} // namespace nicodc
