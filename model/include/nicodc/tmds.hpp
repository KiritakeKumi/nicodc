// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

#pragma once

#include <cstdint>

namespace nicodc {

// DVI 1.0 Section 3.2.2 (Figure 3-5) TMDS 8b/10b encoder and decoder reference.
// Control tokens from DVI 1.0 Table 3-1 (transmitted LSB-first on the wire).
inline constexpr uint16_t kTmdsCtrl00 = 0x354u; // 10'b1101010100 (c1=0, c0=0)
inline constexpr uint16_t kTmdsCtrl01 = 0x0ABu; // 10'b0010101011 (c1=0, c0=1)
inline constexpr uint16_t kTmdsCtrl10 = 0x154u; // 10'b0101010100 (c1=1, c0=0)
inline constexpr uint16_t kTmdsCtrl11 = 0x2ABu; // 10'b1010101011 (c1=1, c0=1)

inline constexpr int popcount10(uint16_t v) {
  int n = 0;
  for (int i = 0; i < 10; ++i) {
    n += (v >> i) & 1;
  }
  return n;
}

inline constexpr int popcount8(uint8_t v) {
  int n = 0;
  for (int i = 0; i < 8; ++i) {
    n += (v >> i) & 1;
  }
  return n;
}

class TmdsEncoder {
 public:
  TmdsEncoder() : cnt_(0) {}

  void reset() { cnt_ = 0; }

  int disparity() const { return cnt_; }

  // Encode blanking/control period (DE == 0). Resets running disparity to 0.
  uint16_t encode_control(uint8_t c0, uint8_t c1) {
    cnt_ = 0;
    const uint8_t code = static_cast<uint8_t>(((c1 & 1u) << 1) | (c0 & 1u));
    switch (code) {
      case 0: return kTmdsCtrl00;
      case 1: return kTmdsCtrl01;
      case 2: return kTmdsCtrl10;
      default: return kTmdsCtrl11;
    }
  }

  // Encode active video byte (DE == 1) per DVI 1.0 Figure 3-5.
  uint16_t encode_video(uint8_t d) {
    const int n1_d = popcount8(d);
    uint16_t q_m = 0;

    if ((n1_d > 4) || (n1_d == 4 && ((d & 1u) == 0u))) {
      // XNOR encoding, q_m[8] = 0
      uint8_t prev = d & 1u;
      q_m = prev;
      for (int i = 1; i < 8; ++i) {
        const uint8_t bit = static_cast<uint8_t>(~(prev ^ ((d >> i) & 1u)) & 1u);
        q_m |= static_cast<uint16_t>(bit) << i;
        prev = bit;
      }
      // q_m[8] remains 0
    } else {
      // XOR encoding, q_m[8] = 1
      uint8_t prev = d & 1u;
      q_m = prev;
      for (int i = 1; i < 8; ++i) {
        const uint8_t bit = static_cast<uint8_t>((prev ^ ((d >> i) & 1u)) & 1u);
        q_m |= static_cast<uint16_t>(bit) << i;
        prev = bit;
      }
      q_m |= (1u << 8);
    }

    const uint8_t q_m_low = static_cast<uint8_t>(q_m & 0xFFu);
    const uint8_t q_m8 = static_cast<uint8_t>((q_m >> 8) & 1u);
    const int n1_qm = popcount8(q_m_low);
    const int n0_qm = 8 - n1_qm;

    uint16_t q_out = 0;
    if (cnt_ == 0 || n1_qm == n0_qm) {
      const uint16_t b9 = static_cast<uint16_t>(q_m8 ^ 1u);
      const uint16_t b8 = static_cast<uint16_t>(q_m8);
      const uint16_t low = q_m8 ? q_m_low : static_cast<uint8_t>(~q_m_low);
      q_out = static_cast<uint16_t>((b9 << 9) | (b8 << 8) | low);
      if (q_m8 == 0u) {
        cnt_ += (n0_qm - n1_qm);
      } else {
        cnt_ += (n1_qm - n0_qm);
      }
    } else if ((cnt_ > 0 && n1_qm > n0_qm) || (cnt_ < 0 && n0_qm > n1_qm)) {
      const uint16_t low = static_cast<uint8_t>(~q_m_low);
      q_out = static_cast<uint16_t>((1u << 9) | (static_cast<uint16_t>(q_m8) << 8) | low);
      cnt_ += 2 * static_cast<int>(q_m8) + (n0_qm - n1_qm);
    } else {
      q_out = static_cast<uint16_t>((static_cast<uint16_t>(q_m8) << 8) | q_m_low);
      cnt_ += -2 * static_cast<int>(q_m8 ^ 1u) + (n1_qm - n0_qm);
    }

    return q_out;
  }

  uint16_t encode(bool de, uint8_t d, uint8_t c0, uint8_t c1) {
    return de ? encode_video(d) : encode_control(c0, c1);
  }

 private:
  int cnt_;
};

struct TmdsDecoded {
  bool is_control = false;
  uint8_t data = 0;
  uint8_t c0 = 0;
  uint8_t c1 = 0;
};

// DVI 1.0 Section 3.2.3 TMDS 10b/8b decoder.
inline TmdsDecoded tmds_decode(uint16_t sym) {
  sym &= 0x3FFu;
  TmdsDecoded out{};
  switch (sym) {
    case kTmdsCtrl00: out.is_control = true; out.c0 = 0; out.c1 = 0; return out;
    case kTmdsCtrl01: out.is_control = true; out.c0 = 1; out.c1 = 0; return out;
    case kTmdsCtrl10: out.is_control = true; out.c0 = 0; out.c1 = 1; return out;
    case kTmdsCtrl11: out.is_control = true; out.c0 = 1; out.c1 = 1; return out;
    default: break;
  }

  const uint8_t q = (sym & 0x200u) ? static_cast<uint8_t>(~sym & 0xFFu)
                                   : static_cast<uint8_t>(sym & 0xFFu);
  const bool xor_mode = (sym & 0x100u) != 0u;

  uint8_t d = q & 1u;
  for (int i = 1; i < 8; ++i) {
    const uint8_t qi = static_cast<uint8_t>((q >> i) & 1u);
    const uint8_t qprev = static_cast<uint8_t>((q >> (i - 1)) & 1u);
    const uint8_t bit = xor_mode ? static_cast<uint8_t>(qi ^ qprev)
                                 : static_cast<uint8_t>(~(qi ^ qprev) & 1u);
    d |= static_cast<uint8_t>(bit << i);
  }

  out.is_control = false;
  out.data = d;
  return out;
}

} // namespace nicodc
