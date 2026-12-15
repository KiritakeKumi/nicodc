# `nicodc` — Open-Source Display Controller IP

`nicodc` is a vendor-neutral SystemVerilog **Display Controller** designed around **Linux DRM/KMS** atomic modesetting semantics，, complete with a bit-exact C++ pixel reference model, Verilator verification suites, a unified out-of-tree Linux DRM/KMS driver (`nicodc.ko`), SoC/ASIC integration wrappers, and a silicon-proven **Microsoft 1768 (Intel/Altera Arria 10 `10AXF40AA`) FPGA PCIe display card** reference design.

It exists as a sister project of nicogpu, used to work with nicogpu to implement a complete open-source graphics pipeline, and of course it can also be used with other things（

## Key Features

- **DRM/KMS Atomic Pipeline**
  - 1 CRTC with programmable timing, shadow-buffered registers, atomic VBLANK commit, per-frame hardware IEEE 802.3 CRC-32, built-in test pattern generator, and memory **writeback connector**.
  - Configurable **2-plane (`MPW_BASIC`)** or **4-plane (`FULL`)** scanout:
    - Primary (`PLANE0`), Overlay (`PLANE1`), YUV + Polyphase Scaler Overlay (`PLANE2`), and Hardware Cursor (`PLANE3`).
  - Supported formats: `XRGB8888`, `ARGB8888`, `RGB565`, `XRGB2101010`, `ARGB2101010`, `NV12`, and `P010`.
  - Direct scanout of both **Linear** and **t64k** tiled framebuffers (`nicodc_t64k_addr`).
  - Plane 2 **8×4 64-phase polyphase FIR scaler** (`nicodc_scaler`).
- **Full Color Management**
  - Per-plane CSC (BT.601 / BT.709 / BT.2020, full & limited range), optional per-plane Degamma/CTM/Gamma, zpos-sorted Porter-Duff alpha compositor (`Coverage` & `Pre-multiplied`), CRTC 1D Degamma LUT → 3×3 CTM → 1D Gamma LUT, and 4×4 Bayer dithering.
- **Physical Display Output & Patent Hygiene**
  - **FPGA QSFP-HDMI (DVI 1.0 Single-Link TMDS)**: 4-pixel-per-clock TMDS encoder (`nicodc_tmds_enc_4p` / `nicodc_tmds_4pix_phy`), Arria 10 transceiver fPLL + 4×40-bit Native PHY, and autonomous I²C initializer for the MS1768 `DS250DF810` retimer and Plugcat `NB7NQ621M` linear redriver (`1080p60`, `720p60`, `480p60`).
  - **ASIC / SoC Parallel DPI**: `RGB24_SDR`, `RGB12_DDR`, and `YUV422_16_DDR` (`nicodc_dpi_out` + `nicodc_dpi_bridge_1p`) with E-DDC I²C master (`I2C_EDDC_SEG`) and debounced HPD for external HDMI/DP bridge chips (e.g., ADV7513, Sil9022A, LT8618).
  - **Zero Proprietary HDMI / HDCP IP**: The TMDS output strictly implements the public **DVI 1.0** single-link specification (no HDMI InfoFrames, audio, SCDC, FRL, CEC, HDCP, or DSC).
- **Multi-Target RTL & Verification**
  - **MS1768 FPGA PCIe Card**: Gen3 x4 PCIe Endpoint (`1172:DC01`, Class `0x038000`), BAR0 CRA/MSI IRQ, BAR2 64 KiB CSR, BAR4 256 MiB direct-mapped DDR4-2133 ECC VRAM, bus-master Pull DMA, and cold-boot Arria 10 PreSICE transceiver self-recalibration (`nicodc_pcie_recal`).
  - **SoC Macro (`rtl/soc/`)**: Plug-and-play AXI4-Lite or APB3/APB4 wrapper (`nicodc_soc_macro` / `nicodc_soc_macro_apb`) with AXI burst-limiting & watchdog bus guard (`nicodc_axi_bus_guard`).
  - **Standalone Chip Subsystem (`rtl/subsys/`, `rtl/chip/`)**: Crossbar (with optional 64-bit external GPU AXI4 master slot & prunable SG-DMA), host PCIe/parallel bridge (with external IRQ aggregation and regfile CDC FIFO option), parameterized 16/32-bit ADMUX external VRAM padring, unified `0x8000..0x9FFF` external GPU BAR0 window (Host + JTAG reachable), CRU with independent GPU clock/reset, OTP boot, JTAG debug, and DFT/MBIST/ICG primitives.
  - **ICS55 (55 nm) Silicon Footprint (`icsprout55-pdk`, `ss_v1p08_125c`, `@72%` util)**:
    - `MPW_BASIC`: **`0.535–0.553 mm²`** SoC macro (`78.1K–80.9K` StdCells / `217K–224K GE`, `11.8–12.1 KiB` SRAM); **`0.760–0.776 mm²`** standalone core (`1.42–3.13 mm²` full die depending on pad count & bond pitch); **`0.696 mm²`** fused GPU shell core (`HAS_EXT_GPU=1, HAS_SG_DMA=0`).
    - `FULL`: **`1.979–2.080 mm²`** SoC macro (`248.8K–252.8K` StdCells / `746K–749K GE`, `74.7–82.7 KiB` SRAM); **`2.204–2.307 mm²`** standalone core (**`3.253–3.378 mm²`** 116-pad die, core-limited). See [`docs/soc-integration.md`](docs/soc-integration.md#8-ics55-55-nm-silicon-area-footprint-mpw_basic-vs-full) for the full breakdown.
  - **Bit-Exact Verification**: C++17 golden model (`model/`) cross-checked pixel-for-pixel and CRC-for-CRC against SystemVerilog RTL in Verilator (`sim/`).

## Repository Layout

| Directory | Contents |
| :--- | :--- |
| [`rtl/`](rtl/) | SystemVerilog RTL: `core/`, `phy/`, `prim/`, `shell/`, `soc/`, `subsys/`, `chip/`, and generated `nicodc_regs_pkg.sv` |
| [`syn/ms1768_dc/`](syn/ms1768_dc/) | Microsoft 1768 (Arria 10 `10AXF40AA`) Quartus Prime Pro 26.3 FPGA example project, pinout, SDC, and build/flash scripts |
| [`spec/`](spec/) | Machine-readable specifications: YAML register map (single source of truth), fixed-point rules, KMS matrix, ASIC profiles |
| [`tools/`](tools/) | Register map validator and C/SystemVerilog header generator (`regmap_gen.py`) |
| [`model/`](model/) | Bit-exact C++ reference pixel model (`nicodc::`) and unit tests |
| [`sim/`](sim/) | Verilator testbenches covering primitives, core, color pipeline, DMA/scaler, PHY/DPI, FPGA shell, SoC macro, and full chip |
| [`sw/nicodc/`](sw/nicodc/) | Unified Linux DRM/KMS driver (`nicodc.ko` — PCIe & Platform/DT), KMS bring-up tool, and Device Tree binding |
| [`docs/`](docs/) | architecture, register map, MS1768 FPGA build/bring-up, and SoC integration guides |

## Quick Start

### 1. Validate & Regenerate the Register Map

```bash
python3 tools/regmap_gen.py --check-only
```

To regenerate both `nicodc_regs.h` and `nicodc_regs_pkg.sv`:

```bash
python3 tools/regmap_gen.py --out-dir build/gen
```

### 2. Build & Run the C++ Reference Model

```bash
cmake -S model -B model/build
cmake --build model/build
ctest --test-dir model/build --output-on-failure
```

### 3. Run Verilator RTL Simulations

Requires Verilator 5.x and a C++17 compiler:

```bash
bash sim/prim/run_prim_sim.sh
bash sim/core/run_core_sim.sh
bash sim/phy/run_sim.sh
bash sim/shell/run_shell_sim.sh
bash sim/soc/run_soc_sim.sh
bash sim/asic/run_fused_gpu_sim.sh
```

### 4. Build the Microsoft 1768 Arria 10 FPGA Bitstream

Requires Quartus Prime Pro 26.3 (with Arria 10 device support):

```bash
export QUARTUS_BIN=/path/to/altera_pro/26.3/quartus/bin64   # or bin on Linux
export QSYS_BIN=/path/to/altera_pro/26.3/qsys/bin
bash syn/ms1768_dc/scripts/build.sh
```

See [`docs/ms1768-fpga-guide.md`](docs/ms1768-fpga-guide.md) for hardware setup, QSPI flash programming, cold-boot PreSICE recalibration, and Linux bring-up with `nicodc.ko`.

## Documentation

- [`docs/architecture.md`](docs/architecture.md) — Display pipeline architecture, clock domains, tiling, color math, and patent stance
- [`docs/register-map.md`](docs/register-map.md) — Register space layout, shadow commit semantics, interrupts, and shell CSRs
- [`docs/ms1768-fpga-guide.md`](docs/ms1768-fpga-guide.md) — Microsoft 1768 Arria 10 FPGA example project, build, QSPI flash, and bring-up guide
- [`docs/soc-integration.md`](docs/soc-integration.md) — Integrating `nicodc_soc_macro` / `nicodc_soc_macro_apb` into an ASIC or SoC
- [`sw/nicodc/README.md`](sw/nicodc/README.md) — Building and using the Linux DRM/KMS driver (`nicodc.ko`)
- [`docs/fpga-demo.md`](docs/fpga-demo.md) — Testing with FPGAs on Wayland or Xorg

## Licensing

Copyright (c) 2026 Kiritake Kumi.

`nicodc` is **dual-licensed**:

1. **Open-Source Hardware License (`CERN-OHL-S-2.0`)** — All RTL (`rtl/`), FPGA example files (`syn/ms1768_dc/`), specifications (`spec/`), models (`model/`), testbenches (`sim/`), and tools (`tools/`) are freely available under the **CERN Open Hardware Licence Version 2 – Strongly Reciprocal** ([`LICENSE`](LICENSE)). Open-source use, modification, simulation, and hardware distribution are unrestricted provided you satisfy the reciprocal source-disclosure terms of `CERN-OHL-S-2.0`.
2. **Commercial License (`LicenseRef-NICOWORKS-Commercial`)** — Proprietary or closed-source FPGA, ASIC, or SoC integration without `CERN-OHL-S-2.0` reciprocal disclosure obligations requires a separate written commercial license from the copyright holder. See [`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md) for details and contact information (`root@niconiconi.us`).
3. **Linux Kernel Driver (`sw/nicodc/`)** — Licensed under `GPL-2.0-only` (with shared headers and userspace test tools dual-licensed `GPL-2.0-only OR MIT`), matching Linux kernel licensing requirements. See [`LICENSES/`](LICENSES/) for full license texts.
