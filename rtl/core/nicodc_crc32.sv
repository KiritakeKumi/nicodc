// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc per-channel IEEE 802.3 CRC-32 accumulator.
// Reflected polynomial 0xEDB88320, init 0xFFFFFFFF, final XOR 0xFFFFFFFF.
// Feeds each 10-bit channel zero-extended to uint16_t little-endian (low byte
// then high byte) in 1 clock cycle per pixel.
//
// Timing contract:
//   - frame_start resets internal state to 0xFFFFFFFF and clears crc_valid.
//     Supports both a standalone pulse before the first pixel (pix_valid=0)
//     and assertion on the same cycle as the first pixel (pix_valid=1).
//   - pix_valid (when en=1) updates all 3 channel CRCs by 16 bits LE in 1 cycle.
//   - frame_end (when en=1) latches final-XORed digests to crc_r/g/b and sets
//     crc_valid=1. Supports both a standalone pulse after the last pixel
//     (pix_valid=0) and assertion on the same cycle as the last pixel (pix_valid=1).
// Bit-exact match to FrameCrc32 in model/include/nicodc/crc32.hpp.

module nicodc_crc32 (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        en,
  input  logic        frame_start,
  input  logic        pix_valid,
  input  logic [9:0]  in_r,
  input  logic [9:0]  in_g,
  input  logic [9:0]  in_b,
  input  logic        frame_end,
  output logic        crc_valid,
  output logic [31:0] crc_r,
  output logic [31:0] crc_g,
  output logic [31:0] crc_b
);

  localparam logic [31:0] CRC_INIT      = 32'hFFFF_FFFF;
  localparam logic [31:0] CRC_POLY_REFL = 32'hEDB8_8320;
  localparam logic [31:0] CRC_FINAL_XOR = 32'hFFFF_FFFF;

  function automatic logic [31:0] crc32_byte(
    input logic [31:0] crc_in,
    input logic [7:0]  data_byte
  );
    logic [31:0] c;
    c = crc_in ^ {24'd0, data_byte};
    for (int i = 0; i < 8; i = i + 1) begin
      if (c[0]) begin
        c = {1'b0, c[31:1]} ^ CRC_POLY_REFL;
      end else begin
        c = {1'b0, c[31:1]};
      end
    end
    return c;
  endfunction

  function automatic logic [31:0] crc32_u10_le(
    input logic [31:0] crc_in,
    input logic [9:0]  sample10
  );
    logic [31:0] c1;
    // Low byte first, then high byte ({6'd0, sample10[9:8]})
    c1 = crc32_byte(crc_in, sample10[7:0]);
    return crc32_byte(c1, {6'd0, sample10[9:8]});
  endfunction

  logic [31:0] state_r, state_g, state_b;
  logic [31:0] base_r,  base_g,  base_b;
  logic [31:0] next_r,  next_g,  next_b;

  always_comb begin
    base_r = frame_start ? CRC_INIT : state_r;
    base_g = frame_start ? CRC_INIT : state_g;
    base_b = frame_start ? CRC_INIT : state_b;

    if (en && pix_valid) begin
      next_r = crc32_u10_le(base_r, in_r);
      next_g = crc32_u10_le(base_g, in_g);
      next_b = crc32_u10_le(base_b, in_b);
    end else begin
      next_r = base_r;
      next_g = base_g;
      next_b = base_b;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_r   <= CRC_INIT;
      state_g   <= CRC_INIT;
      state_b   <= CRC_INIT;
      crc_valid <= 1'b0;
      crc_r     <= 32'd0;
      crc_g     <= 32'd0;
      crc_b     <= 32'd0;
    end else begin
      if (frame_start || (en && pix_valid)) begin
        state_r <= next_r;
        state_g <= next_g;
        state_b <= next_b;
      end

      if (en && frame_end) begin
        crc_r     <= next_r ^ CRC_FINAL_XOR;
        crc_g     <= next_g ^ CRC_FINAL_XOR;
        crc_b     <= next_b ^ CRC_FINAL_XOR;
        crc_valid <= 1'b1;
      end else if (frame_start) begin
        crc_valid <= 1'b0;
      end
    end
  end

endmodule
