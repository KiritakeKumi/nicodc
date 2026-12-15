# `nicodc` Register Map & Programming Model

Copyright (c) 2026 Kiritake Kumi.

The machine-readable single source of truth for all `nicodc` core and subsystem registers is [`spec/regmap/nicodc_regmap.yaml`](../spec/regmap/nicodc_regmap.yaml) (spec v0.2). Use [`tools/regmap_gen.py`](../tools/regmap_gen.py) to validate the YAML and regenerate:

- `rtl/generated/nicodc_regs_pkg.sv` (SystemVerilog `nicodc_regs_pkg`)
- `model/generated/nicodc_regs.h` (C/C++ `NICODC_*` macros)

All CSR accesses are **32-bit aligned, little-endian** transactions over a 64 KiB MMIO aperture (`0x0000..0xFFFF`).

---

## 1. Address Map Overview

| Offset Range | Block | Availability | Description |
| :--- | :--- | :--- | :--- |
| `0x0000..0x00FF` | `GLOBAL` | All targets | Core ID (`"NDC0"`), `CAPS`, IRQ status/enable, soft reset, AXI bus error status, fine-grained clock gating control |
| `0x0100..0x01FF` | `CRTC0` | All targets | Enable/commit, frame/line status, H/V display timing, sync polarity, background color, CRC-32 R/G/B, pattern generator, VRR control |
| `0x0200..0x02FF` | `WRITEBACK` | When `HAS_WRITEBACK=1` | Memory writeback enable, format (`XRGB8888`/`XRGB2101010`), 48-bit destination address, stride, and status |
| `0x0400..0x04FF` | `PLANE0` | All targets | Primary plane (Linear/t64k, RGB formats, src/dst rects, alpha/zpos, CSC/CTM) |
| `0x0500..0x05FF` | `PLANE1` | All targets | Overlay 0 (or Hardware Cursor in `MPW_BASIC` 2-plane mode) |
| `0x0600..0x06FF` | `PLANE2` | `FULL` (`NUM_PLANES=4`) | YUV (`NV12`/`P010`) + 8×4 64-phase polyphase scaler overlay |
| `0x0700..0x07FF` | `PLANE3` | `FULL` (`NUM_PLANES=4`) | Hardware cursor / top overlay plane |
| `0x0800..0x08FF` | `COLOR` | All targets | LUT write index/data ports (CRTC & optional per-plane Degamma/Gamma), CRTC 3×3 CTM, 4×4 Bayer dither, scaler coefficient RAM port |
| `0x1000..0x1FFF` | `QSFP_HDMI_PHY` / `DPI` | Target-dependent | PHY status, I²C master (`I2C_CTRL/STAT/ADDR/REG/WDATA/RDATA`, E-DDC `I2C_EDDC_SEG`), DPI mode control (`DPI_CTRL`), fPLL/oversampling control |
| `0x2000..0x20FF` | `CRU` | SoC / Standalone ASIC | PLL config/status, software resets (`DC_CORE_RST`, `DISP_OUT_RST`, `GPU_RST`), `GPU_CLK_CTRL` (`0x201C`, enable & `/2` divider), reset cause |
| `0x2100..0x21FF` | `SG_DMA` | SoC / Standalone ASIC | Scatter-gather AXI DMA (`DMA_ID`, reads `0` when `HAS_SG_DMA=0`), runtime memory route (`MEM_ROUTE_CFG` at `0x2120`: local VRAM vs. system direct + QoS boost) |
| `0x2200..0x22FF` | `CHIP_SYS` | SoC / Standalone ASIC | Chip ID (`"NI55"`), boot status, AXI watchdog (`WDOG_CTRL`), DFT/MBIST status, SoC bus guard (`SOC_BUS_GUARD_CTRL`) |
| `0x4000..0x405F` | `MS1768_SHELL` | MS1768 FPGA only | Board shell magic (`"NDSH"`), link/EMIF/I²C status, fallback bar override, PreSICE recal telemetry, bus-master Pull DMA (`"NDMA"`) |
| `0x8000..0x9FFF` | `EXT_GPU_BAR0` | Standalone ASIC (`HAS_EXT_GPU=1`) | Optional 8 KiB external GPU/accelerator BAR0 aperture (`m_axil_ext_gpu_*`, `[12:0]`), reachable from both Host CSR and JTAG Debug TAP; returns `SLVERR` cleanly while `CRU.RST_CTRL.GPU_RST=1` |

---

## 2. Shadow Registers & Atomic Commit Semantics

`nicodc` mirrors Linux DRM/KMS atomic modesetting:

1. **Shadowed Plane, CRTC, and Color Configuration**:
   - Registers marked `shadowed: true` in `nicodc_regmap.yaml` write into a staging bank without disturbing the currently scanning frame.
   - Writing `CRTC0.COMMIT` (`0x0104`):
     - `bit[0] = 1` (`COMMIT`): Arms an atomic latch at the next **VBLANK** boundary.
     - `bit[1] = 1` (`IMMEDIATE`): Latches staged state immediately (useful during initial bring-up before the CRTC is enabled).
2. **Reading Hardware Capabilities (`GLOBAL.CAPS` at `0x0008`)**:
   - Drivers inspect `GLOBAL.ID` (`0x0000` = `0x4E44_4330`, `"NDC0"`) and `GLOBAL.CAPS` (`0x0008`) at probe time to discover `NUM_PLANES`, `PROFILE_ID` (`0=FULL`, `1=MPW_BASIC`), `HAS_SCALER`, `HAS_PLANE_LUT`, `HAS_WRITEBACK`, `HAS_QSFP_PHY`, `HAS_DPI_OUT`, `HAS_LOCAL_VRAM`, and `HAS_SYS_DIRECT`.
3. **Interrupt Handling (`GLOBAL.IRQ_STATUS` `0x000C` / `GLOBAL.IRQ_ENABLE` `0x0010`)**:
   - `IRQ_STATUS` is **RW1C** (write-1-to-clear).
   - Interrupt sources include `VBLANK`, `VLINE`, `UNDERFLOW`, `WB_DONE`, `HPD_CHANGE`, `I2C_DONE`, `BUS_ERR`, `WDOG_TIMEOUT`, and `SG_DMA_DONE`.

---

## 3. Hardware Pattern Generator & CRC Self-Test

For memoryless bring-up (no framebuffer required):

1. Program `CRTC0.H_ACTIVE..V_BP` (`0x0114..0x0130`) and `CRTC0.POLARITY` (`0x0134`) for the desired timing (e.g., `1920×1080@60`).
2. Write `CRTC0.PATTERN_CTRL` (`0x0158`):
   - `0x0` = Off (normal plane compositor)
   - `0x1` = Solid color (`CRTC0.BG_COLOR`)
   - `0x3` = Vertical color bars
   - `0x5` = Checkerboard
   - `0x7` = Horizontal/vertical RGB ramp
3. Write `CRTC0.CTRL` (`0x0100`) = `0x1` (enable CRTC) and `CRTC0.COMMIT` (`0x0104`) = `0x3` (immediate commit).
4. Enable `CRTC0.CRC_CTRL` to latch per-frame R/G/B IEEE 802.3 CRC-32 checksums in `CRTC0.CRC_R/G/B` (`0x0148..0x0150`) and compare directly against `model/src/pipeline.cpp`.

---

## 4. MS1768 FPGA Shell CSR Block (`0x4000..0x405C`)

In [`syn/ms1768_dc/rtl/nicodc_ms1768_top.sv`](../syn/ms1768_dc/rtl/nicodc_ms1768_top.sv), BAR2 addresses `0x4000..0x405F` are intercepted by the FPGA board shell:

| Offset | Name | Access | Description |
| :--- | :--- | :---: | :--- |
| `0x4000` | `SHELL_MAGIC` | RO | Fixed ASCII `"NDSH"` (`0x4E44_5348`) |
| `0x4004` | `SHELL_STATUS` | RO | Live board telemetry: IOPLL/fPLL lock, XCVR TX ready, DDR4 calibration pass/fail, PCIe link up, HPD/ModPrsL, DS250DF810 & NB7NQ621M I²C init done |
| `0x4008` | `SHELL_CTRL` | RW | `[0]` force fallback bars, `[2:1]` fallback/override video mode, `[5:3]` fallback pattern, `[6]` mode override enable, `[7]` toggle I²C re-init, `[8]` toggle manual PCIe PreSICE recalibration |
| `0x400C` | `SHELL_UNDERRUN_CNT` | RO | Display async FIFO underrun counter |
| `0x4010` | `SHELL_FRAME_CNT` | RO | Transmitted TMDS frame counter (`tx_clk` domain) |
| `0x4014` | `SHELL_UPTIME_SEC` | RO | Seconds elapsed since FPGA configuration |
| `0x4018` | `SHELL_VRAM_SIZE` | RO | BAR4 direct VRAM aperture size (`0x1000_0000` = 256 MiB) |
| `0x401C` | `SHELL_PCIE_RECAL_STAT` | RO | `nicodc_pcie_recal` state, `cal_done[5:0]` (`0x3F` = all 6 blocks passed), run count, busy, timeout |
| `0x4020` | `SHELL_PCIE_RECAL_DBG` | RO | Additional PCIe recalibration status bits |
| `0x4040` | `SHELL_DMA_MAGIC` | RO | Fixed ASCII `"NDMA"` (`0x4E44_4D41`) |
| `0x4044` | `SHELL_DMA_CTRL` | RW | `[0]` start pull DMA (self-clearing), `[1]` completion IRQ enable |
| `0x4048` | `SHELL_DMA_STATUS` | RO/W1C | Pull DMA busy, done, and error flags |
| `0x404C` | `SHELL_DMA_DESC_ADDR_LO` | RW | Host scatter-gather descriptor ring base address `[31:0]` |
| `0x4050` | `SHELL_DMA_DESC_ADDR_HI` | RW | Host scatter-gather descriptor ring base address `[47:32]` |
| `0x4054` | `SHELL_DMA_DESC_COUNT` | RW | Number of scatter-gather descriptors |
| `0x4058` | `SHELL_DMA_BYTES_DONE` | RO | Total bytes transferred in last DMA run |
| `0x405C` | `SHELL_DMA_CYCLES_LAST` | RO | Elapsed `pcie_coreclk` cycles for throughput profiling |
