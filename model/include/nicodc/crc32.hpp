// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace nicodc {

// IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320, init 0xFFFFFFFF, final XOR 0xFFFFFFFF).
// Matches spec/fixedpoint/nicodc_fixedpoint.yaml crc32 section.
class Crc32 {
 public:
  static constexpr uint32_t kPolyReflected = 0xEDB88320u;
  static constexpr uint32_t kInit = 0xFFFFFFFFu;
  static constexpr uint32_t kFinalXor = 0xFFFFFFFFu;

  Crc32() : state_(kInit) {}

  void reset() { state_ = kInit; }

  void update_byte(uint8_t byte) {
    const auto& tbl = table();
    state_ = (state_ >> 8) ^ tbl[(state_ ^ byte) & 0xFFu];
  }

  void update_u16_le(uint16_t val) {
    update_byte(static_cast<uint8_t>(val & 0xFFu));
    update_byte(static_cast<uint8_t>((val >> 8) & 0xFFu));
  }

  void update_bytes(const uint8_t* data, std::size_t len) {
    const auto& tbl = table();
    uint32_t s = state_;
    for (std::size_t i = 0; i < len; ++i) {
      s = (s >> 8) ^ tbl[(s ^ data[i]) & 0xFFu];
    }
    state_ = s;
  }

  uint32_t digest() const { return state_ ^ kFinalXor; }

  static uint32_t compute(const uint8_t* data, std::size_t len) {
    Crc32 c;
    c.update_bytes(data, len);
    return c.digest();
  }

 private:
  static const std::array<uint32_t, 256>& table() {
    static const std::array<uint32_t, 256> kTable = [] {
      std::array<uint32_t, 256> t{};
      for (uint32_t i = 0; i < 256u; ++i) {
        uint32_t c = i;
        for (int b = 0; b < 8; ++b) {
          c = (c & 1u) ? (kPolyReflected ^ (c >> 1)) : (c >> 1);
        }
        t[i] = c;
      }
      return t;
    }();
    return kTable;
  }

  uint32_t state_;
};

struct FrameCrcResult {
  uint32_t r = 0;
  uint32_t g = 0;
  uint32_t b = 0;

  bool operator==(const FrameCrcResult& o) const {
    return r == o.r && g == o.g && b == o.b;
  }
  bool operator!=(const FrameCrcResult& o) const { return !(*this == o); }
};

// Per-channel CRTC frame CRC accumulator.
// Active pixels are pushed in raster scan order; each channel value is zero-extended
// to uint16_t and fed little-endian (low byte then high byte).
class FrameCrc32 {
 public:
  void reset() {
    r_.reset();
    g_.reset();
    b_.reset();
  }

  void push_rgb(uint16_t r, uint16_t g, uint16_t b) {
    r_.update_u16_le(r);
    g_.update_u16_le(g);
    b_.update_u16_le(b);
  }

  FrameCrcResult result() const {
    return {r_.digest(), g_.digest(), b_.digest()};
  }

 private:
  Crc32 r_;
  Crc32 g_;
  Crc32 b_;
};

} // namespace nicodc
