# Microsoft 1768 (Arria 10) FPGA Example Project Guide

Copyright (c) 2026 Kiritake Kumi.

This guide explains how to build, flash, and run the complete `nicodc` PCIe display card reference design on a **Microsoft 1768 (Project Catapult v3 Longs Peak)** accelerator card.

---

## 1. Target Hardware & Requirements

| Component | Specification |
| :--- | :--- |
| **FPGA Board** | Microsoft 1768 (Catapult v3 Longs Peak), Intel/Altera **Arria 10 `10AXF40AA`** |
| **Host Interface** | PCIe#1 edge connector, **Gen3 x4** (`8 GT/s × 4`), Vendor:Device **`1172:DC01`**, Class `0x038000` |
| **Onboard Memory** | TOP DDR4-2133 ECC (`72-bit`, `2 GiB`, `266.667 MHz` `clk_y4` refclk) |
| **Physical Display Path** | Arria 10 QSFP TX lanes (`R37/T39/U37/V39`) → Onboard `U17` TI `DS250DF810` retimer (configured into CDR bypass over I²C Bus 1) → QSFP cage → **Plugcat `QSFP-HDMI-OUT-NB7NQ621M`** linear redriver adapter → DVI/HDMI monitor |
| **Video Signaling** | Strictly **DVI 1.0 Single-Link TMDS** (`1080p60` @ `148.5 MHz` / `1485 Mbps` per lane default; `720p60` and `480p60` supported via fPLL reconfig / oversampling) |
| **EDA Toolchain** | **Intel/Altera Quartus Prime Pro 26.3** with Arria 10 device family |
| **Host OS (Driver)** | Linux (x86_64, ARM64, or RISC-V) with kernel headers for [`sw/nicodc/`](../sw/nicodc/) |

### PCIe BAR Layout

| BAR | Size / Type | Function |
| :--- | :--- | :--- |
| **BAR0** | 16 KiB, 32-bit non-prefetchable | Arria 10 PCIe Hard IP CRA (`0x0050` MSI interrupt enable for `rxm_irq[0]`) |
| **BAR2** | 64 KiB, 32-bit non-prefetchable | `nicodc_core` CSRs (`0x0000..0x1FFF`) + MS1768 Shell & Pull DMA CSRs (`0x4000..0x405C`) @ `150 MHz` `dc_clk` |
| **BAR4** | 256 MiB, 64-bit prefetchable | 128-bit bursting direct VRAM window into the lower 256 MiB of TOP DDR4-2133 ECC |

### DDR4 Arbitration Priorities

Inside [`syn/ms1768_dc/scripts/make_nicodc_sys.tcl`](../syn/ms1768_dc/scripts/make_nicodc_sys.tcl), the 512-bit EMIF pipeline bridge (`emif_pipe`) assigns explicit arbitration weights so live display scanout never starves under heavy PCIe uploads:

- `dc_rd_pipe` (live display plane scanout): **16**
- `dc_wb_pipe` (display writeback DMA): **2**
- `dma_wr_pipe` (PCIe bus-master Pull DMA into VRAM): **2**
- `bar4_pipe` (CPU BAR4 MMIO/WC writes): **1**

---

## 2. Project Files

Located under [`syn/ms1768_dc/`](../syn/ms1768_dc/):

| File | Role |
| :--- | :--- |
| `rtl/nicodc_ms1768_top.sv` | Top-level integrating `nicodc_sys`, `nicodc_core`, shell bridges, `nicodc_pcie_recal`, `nicodc_pull_dma`, `nicodc_disp_bridge`, `nicodc_tmds_4pix_phy`, I²C initializer, and ISSP (`"NDCS"`) |
| `rtl/nicodc_ms1768.sdc` | Timing constraints, clock groups, and CDC/ISSP false paths |
| `scripts/gen_ip.sh` | Deploys all standalone Arria 10 IPs (`IOPLL`, `fPLL`, `Native PHY`, `Reset Controller`, `ISSP`) and runs `make_nicodc_sys.tcl` + `qsys-generate` |
| `scripts/make_nicodc_sys.tcl` | Platform Designer script building `nicodc_sys.qsys` (PCIe Gen3 x4 HIP + TOP DDR4-2133 EMIF + clock-crossing & pipeline bridges) |
| `scripts/build.sh` | Generates `build/nicodc_ms1768.qpf` / `.qsf` (with verified MS1768 pinout) and runs full Quartus compilation |
| `scripts/read_ndcs.tcl` | `quartus_stp` script decoding the 256-bit ISSP (`"NDCS"`) live telemetry probe |
| `scripts/load_and_read.ps1` | PowerShell helper to load `.sof` via JTAG and read `NDCS` ISSP telemetry |
| `scripts/flash_jic.ps1` | PowerShell helper to program and verify a `.jic` image into onboard QSPI flash |

---

## 3. Building the Bitstream

1. Ensure Quartus Prime Pro 26.3 is installed and licensed (`LM_LICENSE_FILE` configured if required by your installation).
2. Export tool directories (or have them on `PATH`):

```bash
# Example on Linux:
export QUARTUS_BIN=/opt/altera_pro/26.3/quartus/bin
export QSYS_BIN=/opt/altera_pro/26.3/qsys/bin

# Example on Windows (Git Bash / MSYS2):
export QUARTUS_BIN=/c/altera_pro/26.3/quartus/bin64
export QSYS_BIN=/c/altera_pro/26.3/qsys/bin
```

3. Run the build script from the repository root (or inside `syn/ms1768_dc/`):

```bash
bash syn/ms1768_dc/scripts/build.sh
```

Use `--no-compile` if you only want to generate the IP cores, `nicodc_sys.qsys`, `.qpf`, and `.qsf` to open in the Quartus GUI:

```bash
bash syn/ms1768_dc/scripts/build.sh --no-compile
```

Upon completion, the SRAM bitstream is written to:
`syn/ms1768_dc/build/output_files/nicodc_ms1768.sof`

---

## 4. Generating & Flashing a Cold-Boot QSPI `.jic` Image

The MS1768 boots in **Active Serial x4 (ASx4)** mode from its onboard 1 Gb QSPI flash (`MT25QU01G`).

1. Convert the `.sof` to a compressed `.jic` image using `quartus_cpf`:

```bash
"$QUARTUS_BIN/quartus_cpf" -c -d MT25QU01G -s 10AXF40AA --mode=ASX4 \
  -o bitstream_compression=on \
  syn/ms1768_dc/build/output_files/nicodc_ms1768.sof \
  syn/ms1768_dc/build/output_files/nicodc_ms1768.jic
```

2. Program and verify via JTAG (`quartus_pgm` or `scripts/flash_jic.ps1`):

```powershell
powershell -ExecutionPolicy Bypass -File syn/ms1768_dc/scripts/flash_jic.ps1
```

> **Important:** After flashing a `.jic` image, the FPGA remains loaded with the Quartus Serial Flash Loader helper image. Perform a **full 12 V power cycle** of the MS1768 card so it boots autonomously from QSPI flash.

---

## 5. Cold-Boot PCIe PreSICE Self-Recalibration (`nicodc_pcie_recal`)

When booting autonomously from QSPI flash (~0.3 s after power-on), some host platforms (especially ARM64 / RISC-V boards whose firmware enables the PCIe root-complex clock only during OS boot) have `clk_pcie1 = 0 Hz` during Arria 10 power-on PreSICE calibration. Without a valid 100 MHz `REFCLK` at power-on, the Gen3 8 GHz ATX PLL (`lcpll_g3xn`) and RX CDRs fail to calibrate, causing Gen1→Gen3 link-speed upgrades to fail.

To solve this cleanly in hardware:

- [`rtl/shell/nicodc_pcie_recal.sv`](../rtl/shell/nicodc_pcie_recal.sv) runs on the free-running onboard 100 MHz `sys_clk` (`clk_u59`).
- It continuously measures `coreclkout_hip` via a Gray-coded counter and monitors `pcie1_perstn`.
- After the initial 150 ms power-on PreSICE quiet window, as soon as `perst_sync == 1` and `coreclkout_hip` enters the valid `100–300 MHz` frequency window, it automatically executes Arria 10 **User PreSICE Recalibration** across all 6 blocks (`fPLL`, `Gen3 ATX PLL`, and 4 `Native PHY` channels) via read-modify-write of bit `[0]` at reconfig offset `0x000` (preserving `hip_cal_done`).
- Calibration completes in ~34 ms (`cal_done = 0x3F`, `tout = 0`), after which `cal_ok_ever` latches to prevent re-triggering during normal host link training.

---

## 6. JTAG Telemetry (`NDCS` ISSP) & Hardware Bring-Up Notes

You can inspect live board status without PCIe or host software by running:

```bash
"$QUARTUS_BIN/quartus_stp" -t syn/ms1768_dc/scripts/read_ndcs.tcl
```

A healthy board displays:
- `MAGIC=0x4E444353 ('NDCS')`
- `tx_clk` ≈ `37,125,000 Hz` (`148.5 MHz / 4` for 1080p60)
- `iopll=1 fpll=1 tx_ready=0xF ddr4_cal_ok=1 ddr4_cal_fail=0`
- `PCIe#1: perstn=1 dlup=1 speed=Gen3` (`lane_act=0x4`)
- `PCIe Recal: cal_done=0x3F runs=1 tout=0`
- `QSFP-HDMI: ds250=1 nb7=1 scl=1 sda=1`

### Plugcat `QSFP-HDMI-OUT-NB7NQ621M` Adapter Note

- On some Plugcat v1.1 boards, ESD protection IC `U6` (`TPD6E05U06RVZ`) may be assembled rotated 180°, which clamps `scl_ch1 (PIN_K20)` low and blocks I²C initialization of the MS1768 onboard `DS250DF810` retimer during cold boot (`scl=0, ds250=0`).
- If you observe `scl=0` in `read_ndcs.tcl` only while the adapter is inserted, verify `U6` orientation (or remove `U6`) on the Plugcat board, or hot-insert the adapter after FPGA boot and toggle I²C re-init via `SHELL_CTRL[7]`.

---

## 7. Loading the Linux DRM/KMS Driver

On the host Linux machine, build and load [`sw/nicodc/`](../sw/nicodc/):

```bash
cd sw/nicodc
make KDIR=/lib/modules/$(uname -r)/build
sudo insmod nicodc.ko
dmesg | grep nicodc
```

Verify live status and test pattern output via DebugFS:

```bash
cat /sys/kernel/debug/dri/0/nicodc_status
echo bars | sudo tee /sys/kernel/debug/dri/0/pattern
```
