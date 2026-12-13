# nicodc Linux DRM/KMS Driver & Bringup Tools (`sw/nicodc/`)

Unified out-of-tree Linux DRM/KMS driver (`nicodc.ko`), pure-C KMS bringup utility (`nicodc_kms_test`), Device Tree binding example (`nicodc-ics55.dtsi`), and host unit tests (`test_cru_calc`) for the **NICOWORKS `nicodc` Display Controller**.

## Supported Hardware Targets

| Target | Bus / Match | Memory Mode | Display PHY / Output |
|---|---|---|---|
| **MS1768 FPGA PCIe Card** | PCI `0x1172:0xDC01` (BAR0 CRA, BAR2 CSR, BAR4 VRAM) | Local BAR4 DDR4 VRAM (`direct-wc` or rev<2 `shadow-paced32`) + `SHELL_DMA` (`0x4040`) | Arria 10 QSFP-HDMI DVI-D (`1080p60`/`720p60`/`1080p30`) |
| **ICS55 Standalone ASIC (PCIe / Host-bridge)** | PCI `0x1172:0xDC55` or `0x1172:0xDC01` (`CHIP_ID="NI55"`) | **Runtime Dual Mode**: Local VRAM + Direct System Memory (`MEM_ROUTE_CFG` at `0x2120`, ASIC `SG_DMA` at `0x2100`) | Parallel DPI (`RGB24_SDR` / `RGB12_DDR` / `YUV422_16_DDR`) + `PHY_I2C` E-DDC + Dynamic CRU ECOS PLL |
| **ICS55 Shared-die MPW SoC Macro** | Platform/DT (`"nicoworks,nicodc-ics55"`, `"nicoworks,nicodc-ics55-mpw"`) | **Direct System Memory Scanout** (`dma_alloc_wc` / CMA + zero-copy contiguous PRIME DMA-BUF, no BAR4 VRAM required) | External DPI→HDMI `drm_bridge` via `of_graph` (Sil9022A / ADV7513 / LT8618) or built-in DPI/HDMI connector |

## Driver Architecture & File Layout

| File | Responsibility |
|---|---|
| `nicodc_regs.h` | Dual-use kernel/userspace register map (`0x0000..0x22FF` v0.2 ASIC + `0x4000..0x405C` MS1768 Shell) |
| `nicodc_ics55_hw.h` | Pure-C `NICODC_GLOBAL_CAPS` decoder & ICS55 ECOS Pixel PLL divider calculator (500–1200 MHz VCO, integer-N & 24-bit fractional-N) |
| `nicodc_priv.h` | Shared kernel driver structures, dual-memory GEM state, and internal prototypes |
| `nicodc_core_kms.c` | Core DRM/KMS pipeline: capability-driven planes (2 in `MPW_BASIC`, 4 in `FULL`), CRTC0, dynamic CRU PLL modeset, real Linux `i2c_adapter` (`PHY_I2C` + E-DDC `I2C_EDDC_SEG` + 9-clock `BUS_RECOVER`), unified SG DMA (`0x2100`/`0x4040`), Writeback, `BUS_ERR`/`WDOG_TIMEOUT`/`SG_DMA_DONE` IRQs, `CLKGATE_CTRL`, and DebugFS |
| `nicodc_pci.c` | PCIe probe/remove for MS1768 FPGA & ICS55 Standalone ASIC |
| `nicodc_platform.c` | Platform/DT probe/remove for ICS55 MPW SoC (`reg`, `interrupts`, optional `clocks`, `memory-region` CMA, `of_graph` `drm_bridge`) |
| `nicodc_drv.c` | Module entry point registering both PCIe and Platform drivers + module parameters |
| `nicodc-ics55.dtsi` | Device Tree binding example for MPW SoC integration (including CMA pool and Sil9022A/ADV7513/LT8618 bridge) |
| `test_cru_calc.c` | Host userspace unit test validating ECOS PLL synthesis across VESA/CTA modes and `GLOBAL_CAPS` profile decoding |

## Hardware Capability Discovery (`NICODC_GLOBAL_CAPS`)

The driver dynamically configures itself from `NICODC_GLOBAL_CAPS (0x0008)`:
- **`FULL` (`PROFILE_ID=0`)**: 4 planes (P0 Primary, P1 Overlay, P2 YUV+Scaler Overlay, P3 Cursor), per-plane LUT, Writeback, Local VRAM + Direct System Memory.
- **`MPW_BASIC` (`PROFILE_ID=1`)**: 2 planes (P0 Primary, P1 Cursor), CRTC LUT only, no scaler, Direct System Memory, default `rgb12-ddr` (~20-pin DPI).
- **Legacy MS1768 FPGA v0.1 (`0x0000F141` + `SHELL_MAGIC="NDSH"`)**: Automatically inferred for 100% backward compatibility.

## Build & Host Verification

```bash
# Build nicodc.ko and nicodc_kms_test against target Linux kernel headers
make KDIR=/lib/modules/$(uname -r)/build

# Run host unit tests (ECOS PLL calculator + CAPS decoding)
make unit-test

# Clean
make KDIR=/lib/modules/$(uname -r)/build clean
```

## Module Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `force_connected` | `bool` | `1` | Force built-in connector status to connected regardless of HPD |
| `use_irq` | `int` | `-1` | `-1` = auto (enabled on ICS55 and MS1768 rev>=2 with BAR0 CRA), `1` = enable, `0` = polling |
| `enable_crc` | `bool` | `1` | Enable CRTC0 hardware post-dither IEEE 802.3 CRC32 |
| `enable_pull_dma` | `bool` | `1` | Use hardware SG Pull DMA (`0x2100` ASIC or `0x4040` MS1768) for Local VRAM PRIME imports |
| `direct_vram` | `int` | `-1` | BAR4 VRAM mode: `-1` = auto, `1` = direct WC, `0` = rev<2 shadow 32-bit paced |
| `write_pace_ns` | `uint` | `220` | Per-dword pacing delay (ns) for MS1768 rev<2 shadow BAR4 uploads |
| `enable_clkgate` | `bool` | `1` | Enable ICS55 fine-grained clock gating via `GLOBAL_CLKGATE_CTRL (0x001C)` |
| `mem_mode` | `charp` | `"auto"` | Scanout memory mode: `auto`, `vram` (local BAR4), or `sys` (Direct System Memory / CMA) |
| `dpi_mode` | `charp` | `"auto"` | ICS55 DPI output mode: `auto`, `rgb24-sdr`, `rgb12-ddr`, or `yuv422-16-ddr` |
| `ref_clk_khz` | `uint` | `27000` | ICS55 ECOS PLL reference crystal frequency in kHz when not supplied by DT |

## DebugFS Interface

Once loaded (e.g. as `/dev/dri/cardN`):

- `/sys/kernel/debug/dri/<N>/nicodc_status` (RO): Live dump of target type, `GLOBAL_CAPS` profile, IRQ/BUS_ERR/WDOG counters, `CHIP_SYS`, `CRU_PLL` & last modeset dividers, `DPI_OUT`, `PHY_I2C` stats, `SHELL_*` (on MS1768 FPGA), `CRTC0_*`, `MEM_MODE`, `VRAM`, `PRIME` (including zero-copy count), and `SG_DMA`.
- `/sys/kernel/debug/dri/<N>/pattern` (RW): Hardware CRTC0 pattern generator (`off`, `solid`, `bars`, `checker`, `ramp`, or raw hex).
- `/sys/kernel/debug/dri/<N>/fallback_bars` (RW, MS1768 FPGA): Shell `FORCE_FALLBACK_BARS` (`0`, `1`, or `reinit`).
- `/sys/kernel/debug/dri/<N>/mem_route` (RW, ICS55 dual-mode): Runtime switch between `local-vram` and `sys-direct` (`MEM_ROUTE_CFG` at `0x2120`).
- `/sys/kernel/debug/dri/<N>/dpi_mode` (RW, ICS55 DPI): Live DPI output mode (`rgb24-sdr`, `rgb12-ddr`, `yuv422-16-ddr`).
