# `nicodc` Architecture Overview

Copyright (c) 2026 Kiritake Kumi.

This document summarizes the hardware architecture of the `nicodc` display controller core (`rtl/core/nicodc_core.sv`), its memory/color pipelines, output PHYs, and configuration profiles.

---

## 1. High-Level Block Diagram

```text
                       32-bit AXI4-Lite CSR (0x0000..0x1FFF)
                                       │
                                       ▼
                              ┌─────────────────┐
                              │  nicodc_regfile  │  (Shadow regs, atomic VBLANK commit,
                              │  & IRQ control   │   LUT/CTM/scaler coeff writes, I2C/DPI)
                              └────────┬────────┘
                                       │
    64-bit AXI4 Read Master            ▼
 ┌─────────────────────────────────────────────────────────────────────────┐
 │ nicodc_axi_rd_arb ◄── NUM_PLANES × nicodc_plane_fetch (Linear + t64k)   │
 │                                   │                                     │
 │      ┌────────────────────────────┴────────────────────────────┐        │
 │      ▼ (P0, P1, P3)                                            ▼ (P2)   │
 │  nicodc_unpack                                            nicodc_scaler │
 │      │                                                   (8×4 64-phase) │
 │      ▼                                                         │        │
 │  Per-plane CSC ─► [Degamma LUT ─► 3×3 CTM ─► Gamma LUT] ◄──────┘        │
 │                                   │                                     │
 │                                   ▼                                     │
 │                        nicodc_compositor                                │
 │              (zpos-sorted Porter-Duff alpha blending)                   │
 │                                   │                                     │
 │                                   ▼                                     │
 │   nicodc_pattern_gen ──► CRTC Degamma ─► 3×3 CTM ─► CRTC Gamma          │
 │                                   │                                     │
 │                                   ▼                                     │
 │                             nicodc_dither (4×4 Bayer, 6/8/10 bpc)       │
 │                        ┌──────────┴──────────┐                          │
 │                        ▼                     ▼                          │
 │                  nicodc_crc32          nicodc_wb_dma                    │
 │             (IEEE 802.3 per-ch)    (64-bit AXI4 Writeback)              │
 └────────────────────────┬────────────────────────────────────────────────┘
                          │ 1 pix/clk (clk_core)
          ┌───────────────┴───────────────┐
          ▼ (FPGA QSFP-HDMI)              ▼ (ASIC / SoC DPI)
  nicodc_disp_bridge              nicodc_dpi_bridge_1p
  (async FIFO, 1p -> 4p)          (async FIFO, clk_core -> clk_pix)
          │                               │
          ▼                               ▼
  nicodc_tmds_4pix_phy            nicodc_dpi_out
  (4-pix DVI 1.0 TMDS + XCVR)     (RGB24 SDR / RGB12 DDR / YUV422 DDR)
```

---

## 2. Configuration Profiles

`nicodc_core` is parameterized so a single RTL codebase serves both full-featured FPGA/ASIC targets and compact shared-die MPW SoCs (see [`spec/asic/profiles.yaml`](../spec/asic/profiles.yaml)):

| Parameter | `FULL` (`PROFILE_ID=0`) | `MPW_BASIC` (`PROFILE_ID=1`) | Notes |
| :--- | :---: | :---: | :--- |
| `NUM_PLANES` | 4 (Primary, Overlay0, YUV/Scaler Overlay1, Cursor) | 2 (Primary + Cursor/Overlay) | Software discovers active count via `GLOBAL.CAPS` |
| `HAS_PLANE_LUT` | `1` | `0` | Disabling per-plane LUTs removes ~80% of LUT SRAMs while retaining CRTC LUTs & CTM |
| `HAS_SCALER` | `1` | `0` | Disabling Plane 2 8×4 polyphase FIR scaler saves line buffers and DSP/MAC area |
| `HAS_WRITEBACK` | `1` | `1` (or `0`) | Optional AXI4 writeback DMA for CRC/frame self-test or screen capture |
| `HAS_T64K_LINEBUF` | `0` (FPGA) / `1` (ASIC) | `0` | `0` uses a compact 64 B mini-cache; `1` enables multi-line untile buffering |
| `PREFETCH_DEPTH` | 256 (FPGA) / 512 (ASIC) | 512 | Per-plane 64-bit read prefetch FIFO depth |
| `HAS_QSFP_PHY` / `HAS_DPI_OUT` | Platform-selected | `0` / `1` | Selects TMDS/QSFP or Parallel DPI output control hooks |
| **ICS55 (55 nm) SoC Macro Area** | **`1.979–2.080 mm²`** (`746K–749K GE`, `74.7–82.7 KiB` SRAM) | **`0.535–0.553 mm²`** (`217K–224K GE`, `11.8–12.1 KiB` SRAM) | Yosys 0.66 + `icsprout55-pdk` (`ss_v1p08_125c`, `@72%` util); see [`docs/soc-integration.md` §8](soc-integration.md#8-ics55-55-nm-silicon-area-footprint-mpw_basic-vs-full) |
| **ICS55 (55 nm) Standalone Core / Die** | **`2.204–2.307 mm²` core** (`3.253–3.378 mm²` 116-pad die) | **`0.760–0.776 mm²` core** (`1.42–3.13 mm²` die, pitch-dep.) | Includes `2× PLL_TOP`, eFuse, JTAG, DFT, Host Bridge, Xbar, SG-DMA |

---

## 3. Scanout, Tiling, and Scaling

### 3.1 Supported Pixel Formats

| Enum | Format | Planes | Bits/Pixel | Notes |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `XRGB8888` | 1 | 32 | Opaque 8-bit RGB (`A` forced to `0xFF`) |
| `1` | `ARGB8888` | 1 | 32 | 8-bit RGBA with per-pixel alpha |
| `2` | `RGB565` | 1 | 16 | Bit-replicated expansion to internal precision |
| `3` | `XRGB2101010` | 1 | 32 | 10-bit per channel RGB |
| `4` | `ARGB2101010` | 1 | 32 | 10-bit RGB + 2-bit alpha |
| `5` | `NV12` | 2 | 8 + 4 | Semi-planar 4:2:0 Y + interleaved UV (Plane 2) |
| `6` | `P010` | 2 | 16 + 8 | Semi-planar 10-bit-in-16-bit MSB-aligned 4:2:0 (Plane 2) |

### 3.2 Framebuffer Modifiers

- **Linear (`MODIFIER_LINEAR = 0`)**: Standard row-major pitch addressing (`base + y * pitch + x * bpp`).
- **t64k Tiled (`MODIFIER_T64K = 1`)**: 64 KiB 2D macro-tile layout resolved directly in hardware by `rtl/core/nicodc_t64k_addr.sv` (and mirrored bit-for-bit in `model/include/nicodc/t64k.hpp`), enabling zero-copy scanout of tiled GPU/video buffers.

### 3.3 Polyphase Scaler (`nicodc_scaler`)

Plane 2 integrates a programmable **8-tap horizontal × 4-tap vertical, 64-phase polyphase FIR scaler** supporting arbitrary up/downscaling up to `MAX_SCALER_DST_W` (default `2048`). Signed fixed-point filter taps are programmed via the register file; scaling factors use `16.16` unsigned fixed-point step increments (`SRC_W / DST_W`, `SRC_H / DST_H`).

---

## 4. Color Pipeline & Fixed-Point Precision

All arithmetic is specified in [`spec/fixedpoint/nicodc_fixedpoint.yaml`](../spec/fixedpoint/nicodc_fixedpoint.yaml) and verified bit-exact against `model/src/pipeline.cpp`:

1. **Unpack & CSC (`nicodc_unpack`, `nicodc_csc`)**: Expands RGB formats to internal `u12` (12-bit unsigned) or converts YUV (`NV12`/`P010`) using programmable 3×3 CSC coefficients and offsets (`BT.601`, `BT.709`, `BT.2020`, limited or full range).
2. **Per-Plane Color (optional, `HAS_PLANE_LUT=1`)**: Degamma 1D LUT (`nicodc_lut1d`) → 3×3 signed CTM (`nicodc_ctm3x3`) → Gamma 1D LUT.
3. **Compositor (`nicodc_compositor`)**: Sorts active planes by `zpos` (`0..3`) over programmable `CRTC0.BG_COLOR`. Supports `NONE` (opaque), `COVERAGE` (straight alpha), and `PREMULTIPLIED` Porter-Duff blending combined with per-plane scalar `plane_alpha`.
4. **CRTC Color Pipeline**: Built-in `nicodc_pattern_gen` mux (solid, color bars, checkerboard, ramp) → CRTC 1D Degamma LUT → 3×3 CTM → CRTC 1D Gamma LUT.
5. **Dithering (`nicodc_dither`)**: 4×4 ordered Bayer matrix reducing internal 12-bit RGB to 6, 8, or 10 bpc (`OutBpc`).
6. **Post-Dither CRC & Writeback**:
   - `nicodc_crc32` computes independent per-channel (R, G, B) IEEE 802.3 CRC-32 values over every active pixel in the frame and latches them at VBLANK.
   - `nicodc_wb_dma` optionally writes the post-dither composited frame back to memory over a 64-bit AXI4 write master (`XRGB8888` or `XRGB2101010`).

---

## 5. Clock Domains & Synchronization

All clock-domain crossings are isolated through explicit primitives in `rtl/prim/`:

- **`clk_core`** (typically `150 MHz` for 1080p60): Register file, AXI4 read/write masters, plane fetch, scaler, compositor, color pipeline, CRC, and writeback.
- **`clk_pix` / `tx_clk`** (asynchronous to `clk_core`):
  - **FPGA QSFP-HDMI**: `tx_clk = pixel_clock / 4` (e.g., `37.125 MHz` for 1080p60 @ `148.5 MHz`), driven by the Arria 10 transceiver Native PHY TX clock via `nicodc_disp_bridge` (async FIFO + timing MCP synchronizer).
  - **ASIC / SoC DPI**: `clk_pix = pixel_clock` (1 pixel/clock, e.g., `148.5 MHz` for 1080p60), crossed via `nicodc_dpi_bridge_1p` with real hardware VBLANK/VLINE events synchronized back into `clk_core`.
- **Reset & DFT**: Asynchronous reset inputs are synchronized per domain via `nicodc_prim_rst_sync`, with `dft_scan_mode` and `dft_mbist_en` bypass hooks on `nicodc_prim_icg`, `nicodc_prim_clk_mux`, and `nicodc_prim_ram_{1p,2p}`.

---

## 6. Display Output Interfaces & Patent Hygiene

To avoid third-party licensing encumbrances in an open-source display controller:

- **No proprietary HDMI extensions**: The QSFP-HDMI transceiver path strictly outputs **DVI 1.0 Single-Link TMDS** (up to `165 MHz` pixel clock, 8 bpc RGB, supporting up to `1920×1080@60` or `1920×1200@60 RB`). No HDMI InfoFrames, audio packets, SCDC, scrambling, FRL, or CEC are implemented.
- **No HDCP, DSC, or proprietary framebuffer compression**: Only standard linear and open `t64k` tiled layouts are implemented.
- **ASIC / SoC output**: Uses standard parallel **DPI** (`RGB24_SDR`, `RGB12_DDR`, `YUV422_16_DDR`) plus standard **VESA E-DDC I²C** and **HPD**, delegating physical HDMI/DisplayPort signaling to an off-chip bridge IC when desired.
