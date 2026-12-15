# SoC & ASIC Integration Guide (`nicodc_soc_macro`)

Copyright (c) 2026 Kiritake Kumi.

This guide describes how to integrate `nicodc` as a display subsystem macro inside an ASIC or multi-project wafer (MPW) SoC using [`rtl/soc/nicodc_soc_macro.sv`](../rtl/soc/nicodc_soc_macro.sv) (native AXI4-Lite) or [`rtl/soc/nicodc_soc_macro_apb.sv`](../rtl/soc/nicodc_soc_macro_apb.sv) (APB3/APB4 wrapper).

---

## 1. Subsystem Overview

`nicodc_soc_macro` packages `nicodc_core` together with shared-bus safety logic, an asynchronous pixel-output bridge, VESA E-DDC I²C controller, and HPD debouncer for **Direct System Memory Scanout** (zero dedicated VRAM controller required):

```text
Host SoC CPU (AXI4-Lite or APB3/APB4)
  │
  ▼ [optional: nicodc_apb_to_axil]
nicodc_soc_csr_mux
  ├─ 0x0000..0x1FFF ──► nicodc_core (MPW_BASIC: 2 Planes / FULL: 4 Planes + Scaler)
  └─ 0x2000..0x22FF ──► SoC CSRs (CRU status/reset, MEM_ROUTE, CHIP_SYS "NI55", WDOG)
                           │
        ┌──────────────────┴──────────────────┐
        ▼                                     ▼
nicodc_axi_bus_guard                  nicodc_dpi_bridge_1p (clk_core -> clk_pix)
  • Configurable MAX_BURST_LEN (def 16B×8) • Async pixel FIFO + MCP timing sync
  • ARQOS: 4'h8 normal / 4'hF urgent       • RGB24 SDR / RGB12 DDR / YUV422 16b DDR
  • Hardware AXI watchdog (synth SLVERR)   • Hardware VBLANK/VLINE sync back to core
        │                                     │
        ▼                                     ▼
  Shared SoC AXI4 Interconnect          External HDMI/DP TX Bridge (e.g. ADV7513,
  (64-bit m_axi_rd_* + opt m_axi_wr_*)  Sil9022A, LT8618) via DPI + I2C + HPD
```

---

## 2. Selecting a Profile

| Parameter | `MPW_BASIC` (`PROFILE_ID=1`, default) | `FULL` (`PROFILE_ID=0`) |
| :--- | :---: | :---: |
| `NUM_PLANES` | `2` (Primary + Cursor/Overlay) | `4` (Primary + 2 Overlays + Cursor) |
| `HAS_PLANE_LUT` | `0` (CRTC LUTs only) | `1` (Merged 2-bank per-plane LUTs) |
| `HAS_SCALER` | `0` | `1` (Plane 2 8×4 64-phase FIR scaler) |
| `HAS_WRITEBACK` | `1` (or `0` to prune write channel) | `1` |
| `HAS_T64K_LINEBUF` | `0` (64 B mini-cache) | `1` (multi-line untile buffer) |
| `PREFETCH_DEPTH` | `512` (4 KiB/plane) | `512` |
| `DISP_FIFO_DEPTH` | `512` | `1024` |
| `MAX_BURST_LEN` | `15` (16 beats = 128 B) | `15` |

---

## 3. Port Interface Summary

### 3.1 Clocks, Reset, and DFT

| Port | Dir | Width | Domain | Description |
| :--- | :---: | :---: | :---: | :--- |
| `clk_core` | IN | 1 | — | Main CSR, pipeline, and AXI4 clock (`≥150 MHz` recommended for 1080p60; `≥80 MHz` for 720p60) |
| `clk_pix` | IN | 1 | — | Pixel output clock (`148.5 MHz` for 1080p60, `74.25 MHz` for 720p60; fully asynchronous to `clk_core`) |
| `arst_n` | IN | 1 | Async | Active-low asynchronous reset, internally synchronized to each clock domain |
| `dft_scan_mode` | IN | 1 | Static | `1` bypasses ICG cells and reset synchronizers for scan shift/capture (tie `0` in functional mode) |
| `dft_mbist_en` | IN | 1 | Static | `1` enables SRAM MBIST isolation hooks on `nicodc_prim_ram_*` (tie `0` in functional mode) |

### 3.2 Control Bus

- **`nicodc_soc_macro`**: Standard 32-bit AXI4-Lite slave (`s_axil_*`, 16-bit byte address, `clk_core` domain).
- **`nicodc_soc_macro_apb`**: Standard 32-bit APB3/APB4 slave (`s_apb_*`, tie `s_apb_pstrb = 4'hF` for APB3-only masters).

### 3.3 Shared System Memory AXI4 Masters

- **Read Master (`m_axi_rd_*`, 64-bit, required)**: Burst length is bounded by `nicodc_axi_bus_guard` (`SOC_BUS_GUARD_CTRL[7:0]`, default `15` = 16 beats = 128 B) and never crosses 4 KiB boundaries. If the SoC physical address space is narrower than 48 bits, truncate the upper bits of `m_axi_rd_araddr`.
- **Write Master (`m_axi_wr_*`, 64-bit, optional)**: Used for memory writeback. When `HAS_WRITEBACK=0`, all write-channel outputs are tied cleanly to `0`.

### 3.4 Parallel DPI, E-DDC I²C, HPD, and IRQ

- **DPI Output (`clk_pix` domain)**: `dpi_de`, `dpi_hsync`, `dpi_vsync`, `dpi_data_hi[23:0]` (full 24-bit RGB in SDR mode or rising-edge data in DDR mode), `dpi_data_lo[23:0]` (falling-edge data in DDR mode), `dpi_ddr_mode`, and `dpi_pclk_inv`.
- **DDC I²C (`clk_core` domain)**: Open-drain `i2c_scl_oe` / `i2c_sda_oe` (`1` = drive low, `0` = Hi-Z) plus asynchronous pad inputs `i2c_scl_in` / `i2c_sda_in`. Supports VESA E-DDC segment pointer (`I2C_EDDC_SEG`) and 9-clock bus recovery.
- **HPD & IRQ**: Asynchronous `hpd_in` (internally synchronized and debounced) and active-high level `irq` (`clk_core` domain) for PLIC / GIC integration.

---

## 4. Shared-Bus Safety & Bandwidth Guidelines

- **AXI Watchdog (`CHIP_SYS.WDOG_CTRL` at `0x2214`)**: Enabled by default (`2^15` cycles ≈ `218 µs` @ `150 MHz`). If an AXI transaction stalls indefinitely, `nicodc_axi_bus_guard` synthesizes `SLVERR`, increments the saturating timeout counter in `SOC_BUS_GUARD_CTRL[31:16]` (`0x221C`), and raises `WDOG_TIMEOUT` IRQ so the host CPU can recover cleanly.
- **QoS Escalation**: `m_axi_rd_arqos` defaults to `4'h8` and automatically escalates to `4'hF` when prefetch FIFO fill drops below the urgent threshold (or unconditionally when `SG_DMA.MEM_ROUTE_CFG[4]` = `1`).
- **Typical Single-Plane Linear Bandwidth (`XRGB8888`, 4 B/pix)**:
  - **720p60** (`74.25 MHz`): `221 MB/s` average, `297 MB/s` active-line peak.
  - **1080p60** (`148.5 MHz`): `498 MB/s` average, `594 MB/s` active-line peak.

---

## 5. Technology Primitives & Target Defines

All vendor/foundry-specific constructs are isolated in `rtl/prim/`:

- Default (generic / simulation): Pure synthesizable behavioral SystemVerilog.
- `-DNICODC_TARGET_FPGA`: Adds FPGA-friendly attributes (e.g., RAM inference hints).
- `-DNICODC_TARGET_ICS55` + `-DSYNTHESIS`: Example 55 nm ASIC technology mapping (`ICsprout 55nm` 9T standard-cell ICG/SRAM/PLL wrappers). Replace or extend the `` `ifdef `` blocks in `rtl/prim/` and `rtl/chip/cru/` when targeting a different foundry PDK.

---

## 6. Linux Device Tree Integration

See [`sw/nicodc/nicodc-ics55.dtsi`](../sw/nicodc/nicodc-ics55.dtsi) for a complete Device Tree binding example connecting `nicodc_soc_macro` to a CMA memory region and an external DPI-to-HDMI `drm_bridge` via `of_graph`, supported out of the box by `sw/nicodc/nicodc_platform.c`.

---

## 7. Optional External GPU Fusion Shell (`nicodc_standalone_top` & `nicodc_padring`)

For co-packaged or shared-die graphics test chips (e.g., pairing `nicodc` with `nicogpu`), [`rtl/chip/nicodc_standalone_top.sv`](../rtl/chip/nicodc_standalone_top.sv), [`rtl/chip/nicodc_padring.sv`](../rtl/chip/nicodc_padring.sv), and [`rtl/subsys/nicodc_chip_xbar.sv`](../rtl/subsys/nicodc_chip_xbar.sv) expose strictly opt-in parameters (all disabled by default for 100% backward compatibility):

| Parameter / Port | Default | Description |
| :--- | :---: | :--- |
| `HAS_EXT_GPU` (`nicodc_standalone_top`) | `1'b0` | Enables the `0x8000..0x9FFF` (8 KiB, `[12:0]`) `m_axil_ext_gpu_*` BAR0 aperture (reachable from both Host CSR and JTAG Debug TAP, guarded with `SLVERR` while `CRU.RST_CTRL.GPU_RST=1`), `s_axi_ext_gpu_*` 64-bit shared-VRAM AXI4 master slot, `clk_gpu_o` / `rst_gpu_n_o`, and `ext_gpu_mbist_fail_i` aggregation. |
| `HAS_EXT_GPU_MST` (`nicodc_chip_xbar`) | `1'b0` | Allocates master ID slot `SEL_GPU = 2'd3` with ID-tracking FIFOs (`EXT_GPU_ID_W`, default `4`) while preserving strict `dc_rd` `arqos[3]` / `urgent_boost` preemption to prevent display underflow. |
| `HAS_SG_DMA` (`nicodc_standalone_top` / `nicodc_padring` / `nicodc_chip_xbar`) | `1'b1` | Set `0` when the attached GPU provides its own DMA engine to prune `nicodc_sg_dma_axi` and its 128b→64b downsizer; retains a 3-FF `0x2120` (`MEM_ROUTE_CFG`) stub (`DMA_ID` reads `0`). |
| `EXT_VRAM_DATA_W` (`nicodc_padring` / `nicodc_standalone_top`) | `16` | Parameterizes the ADMUX external VRAM bus to `16` (116 pads) or `32` (134 pads) bits for concurrent GPU rendering and 720p60 scanout. |
| `CRU.RST_CTRL.GPU_RST` (`0x2014[4]`) & `CRU.GPU_CLK_CTRL` (`0x201C`) | Reset `0` / `0x1` | Independent GPU soft reset (`rst_gpu_n_o`, isolated from DC/DPI scanout and bypassed under `dft_scan_mode=1`), clock gate (`GPU_CLK_EN`), and glitch-free `/2` divider (`GPU_CLK_DIV2`). |
| `ext_gpu_irq_i` / `ext_irq_i` (`nicodc_host_par_bridge`) | `1'b0` | Aggregated into active-low `hb_irq_n` and reported separately on `OP_SYS_POLL` idle word `bit[1]` (`bit[0]` = DC IRQ). |
| `HAS_WBE` (`nicodc_prim_ram_1p`) & `USE_REGFILE` / `CDC_USE_REGFILE` (`nicodc_prim_fifo_async` / `nicodc_host_par_bridge`) | `1'b0` | Optional byte write-enable on 1P SRAM (`ics55_sram_1p_wbe_macro`) and standard-cell DFF async FIFO storage for 1RW-only SRAM targets. |
| `MBIST_ADDR_DEPTH` (`nicodc_dft_ctrl`) | `32` | Automatically widens `mbist_addr_o` (`8` bits for depth `≤256`, `$clog2(MBIST_ADDR_DEPTH)` otherwise). |

Verify the full fused GPU configuration end-to-end with `bash sim/asic/run_fused_gpu_sim.sh`.
