// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Kiritake Kumi
/*
 * nicodc_drv.c - Module entry point & parameters for NICOWORKS nicodc DRM/KMS driver
 *
 * Registers both:
 *   - PCIe driver (MS1768 FPGA 0x1172:0xDC01 & ICS55 Standalone ASIC 0x1172:0xDC55)
 *   - Platform/DT driver ("nicoworks,nicodc-ics55" shared-die MPW SoC macro)
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/version.h>

#include "nicodc_priv.h"

bool nicodc_force_connected = true;
module_param_named(force_connected, nicodc_force_connected, bool, 0644);
MODULE_PARM_DESC(force_connected,
		 "Force connector status to connected regardless of HPD (default: 1)");

int nicodc_use_irq = -1;
module_param_named(use_irq, nicodc_use_irq, int, 0644);
MODULE_PARM_DESC(use_irq,
		 "Interrupts: -1=auto (enabled on ICS55 and MS1768 rev>=2 with BAR0 CRA), 1=enable, 0=polling");

bool nicodc_enable_crc = true;
module_param_named(enable_crc, nicodc_enable_crc, bool, 0644);
MODULE_PARM_DESC(enable_crc,
		 "Enable hardware post-dither IEEE 802.3 CRC32 on CRTC0 (default: 1)");

unsigned int nicodc_write_pace_ns = 220;
module_param_named(write_pace_ns, nicodc_write_pace_ns, uint, 0644);
MODULE_PARM_DESC(write_pace_ns,
		 "Per-dword pacing delay in ns for MS1768 rev<2 shadow-RAM 32-bit BAR4 uploads (default: 220)");

bool nicodc_enable_pull_dma = true;
module_param_named(enable_pull_dma, nicodc_enable_pull_dma, bool, 0644);
MODULE_PARM_DESC(enable_pull_dma,
		 "Use hardware SG Pull DMA (ICS55 0x2100 or MS1768 0x4040) for Local VRAM PRIME imports (default: 1)");

int nicodc_direct_vram = -1;
module_param_named(direct_vram, nicodc_direct_vram, int, 0644);
MODULE_PARM_DESC(direct_vram,
		 "BAR4 VRAM mode: -1=auto (direct WC on ICS55 and MS1768 rev>=2, shadow 32-bit on rev<2), 1=direct WC, 0=shadow");

bool nicodc_enable_clkgate = true;
module_param_named(enable_clkgate, nicodc_enable_clkgate, bool, 0644);
MODULE_PARM_DESC(enable_clkgate,
		 "Enable ICS55 fine-grained hardware clock gating via CLKGATE_CTRL (default: 1)");

char *nicodc_mem_mode_param = "auto";
module_param_named(mem_mode, nicodc_mem_mode_param, charp, 0644);
MODULE_PARM_DESC(mem_mode,
		 "Scanout memory mode: auto, vram (local BAR4), or sys (direct system memory / CMA)");

char *nicodc_dpi_mode_param = "auto";
module_param_named(dpi_mode, nicodc_dpi_mode_param, charp, 0644);
MODULE_PARM_DESC(dpi_mode,
		 "ICS55 DPI output mode: auto (rgb12-ddr on MPW_BASIC, rgb24-sdr on FULL), rgb24-sdr, rgb12-ddr, yuv422-16-ddr");

unsigned int nicodc_ref_clk_khz = 27000;
module_param_named(ref_clk_khz, nicodc_ref_clk_khz, uint, 0644);
MODULE_PARM_DESC(ref_clk_khz,
		 "ICS55 CRU ECOS PLL reference crystal clock in kHz when not supplied by DT (default: 27000)");

static int __init nicodc_init(void)
{
	int ret;

	ret = platform_driver_register(&nicodc_platform_driver);
	if (ret)
		return ret;

#ifdef CONFIG_PCI
	ret = pci_register_driver(&nicodc_pci_driver);
	if (ret) {
		platform_driver_unregister(&nicodc_platform_driver);
		return ret;
	}
#endif
	return 0;
}

static void __exit nicodc_exit(void)
{
#ifdef CONFIG_PCI
	pci_unregister_driver(&nicodc_pci_driver);
#endif
	platform_driver_unregister(&nicodc_platform_driver);
}

module_init(nicodc_init);
module_exit(nicodc_exit);

MODULE_AUTHOR("NICOWORKS Display Engineering");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS("DMA_BUF");
#else
MODULE_IMPORT_NS(DMA_BUF);
#endif
