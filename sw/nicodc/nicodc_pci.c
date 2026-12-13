// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Kiritake Kumi
/*
 * nicodc_pci.c - PCIe probe/remove glue for NICOWORKS nicodc
 *
 * Supports:
 *   - MS1768 FPGA PCIe card (0x1172:0xDC01, BAR0 CRA / BAR2 CSR / BAR4 VRAM)
 *   - ICS55 Standalone ASIC PCIe card (0x1172:0xDC55 or 0x1172:0xDC01 with CHIP_ID="NI55")
 *     with runtime dual memory mode (Local VRAM + Direct System Memory scanout)
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/sizes.h>

#include <drm/drm_drv.h>

#include "nicodc_priv.h"

#ifdef CONFIG_PCI

static int nicodc_pci_probe(struct pci_dev *pdev,
			    const struct pci_device_id *ent)
{
	struct nicodc_device *ndev;
	u32 shell_magic = 0, shell_vram = 0, chip_id = 0, raw_caps = 0;
	bool is_ics55_pci = false;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	pci_set_master(pdev);

	/* Both Arria 10 PCIe HIP TXS and ICS55 AXI4 master use 48-bit DMA addressing */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(48));
	if (ret) {
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
	}

	ndev = devm_drm_dev_alloc(&pdev->dev, &nicodc_drm_driver,
				  struct nicodc_device, drm);
	if (IS_ERR(ndev))
		return PTR_ERR(ndev);

	ndev->dev = &pdev->dev;
	ndev->pdev = pdev;
	ndev->bus_type = NICODC_BUS_PCI;
	pci_set_drvdata(pdev, ndev);

	if (pdev->device == NICODC_PCI_DEVICE_ID_ICS55) {
		is_ics55_pci = true;
		ndev->is_ics55_asic = true;
	}

	/* Optional BAR0 (16 KiB PCIe HIP CRA for MS1768 rev>=2 MSI forwarding) */
	ndev->cra_len = pci_resource_len(pdev, 0);
	if (ndev->cra_len >= 0x1000 && ndev->cra_len <= SZ_1M)
		ndev->cra = pcim_iomap(pdev, 0, 0);

	/* Map BAR2 MMIO (nicodc_core + ICS55 CRU/SG_DMA/CHIP_SYS or MS1768 Shell) */
	ndev->mmio_len = pci_resource_len(pdev, NICODC_BAR_MMIO);
	if (ndev->mmio_len < 0x2000) {
		dev_err(&pdev->dev, "BAR2 too small (%llu bytes)\n",
			(u64)ndev->mmio_len);
		return -ENODEV;
	}

	ndev->mmio = pcim_iomap(pdev, NICODC_BAR_MMIO, 0);
	if (!ndev->mmio) {
		dev_err(&pdev->dev, "Failed to iomap BAR2 MMIO\n");
		return -ENOMEM;
	}

	raw_caps = nicodc_read32(ndev, NICODC_GLOBAL_CAPS);
	if (ndev->mmio_len >= 0x2220) {
		chip_id = nicodc_read32(ndev, NICODC_CHIP_SYS_CHIP_ID);
		if (chip_id == NICODC_CHIP_SYS_CHIP_ID_RESET)
			is_ics55_pci = true;
	}
	if (ndev->mmio_len >= 0x4020) {
		shell_magic = nicodc_read32(ndev, NICODC_SHELL_MAGIC);
		shell_vram = nicodc_read32(ndev, NICODC_SHELL_VRAM_SIZE);
	}

	/*
	 * Map optional BAR4 Local VRAM.
	 * MS1768 FPGA always requires BAR4 DDR4 VRAM (>= 16 MiB).
	 * Standalone ICS55 ASIC supports dual mode: BAR4 VRAM + Direct System Memory
	 * (and can run purely in Direct System Memory mode even if BAR4 is absent).
	 */
	ndev->vram_base = pci_resource_start(pdev, NICODC_BAR_VRAM);
	ndev->vram_size = pci_resource_len(pdev, NICODC_BAR_VRAM);

	if (ndev->vram_base && ndev->vram_size >= SZ_16M) {
		if (shell_magic == NICODC_SHELL_MAGIC_EXPECTED &&
		    shell_vram >= SZ_16M && shell_vram <= ndev->vram_size)
			ndev->vram_size = shell_vram;

		ndev->direct_vram = (nicodc_direct_vram < 0) ?
				    (is_ics55_pci || pdev->revision >= 2) :
				    (nicodc_direct_vram != 0);

		if (ndev->direct_vram)
			ndev->vram_vaddr = devm_ioremap_wc(&pdev->dev,
							   ndev->vram_base,
							   ndev->vram_size);
		else
			ndev->vram_vaddr = devm_ioremap(&pdev->dev,
							ndev->vram_base,
							ndev->vram_size);
		if (!ndev->vram_vaddr) {
			dev_err(&pdev->dev,
				"Failed to ioremap BAR4 VRAM (%llu MiB)\n",
				(u64)ndev->vram_size >> 20);
			return -ENOMEM;
		}
		ndev->vram_available = true;
	} else if (!is_ics55_pci &&
		   !(raw_caps & NICODC_GLOBAL_CAPS_HAS_SYS_DIRECT_MASK)) {
		dev_err(&pdev->dev,
			"Invalid BAR4 VRAM resource (base=0x%llx size=0x%llx)\n",
			(u64)ndev->vram_base, (u64)ndev->vram_size);
		return -ENODEV;
	}

	ret = nicodc_core_init(ndev);
	if (ret)
		return ret;

	/*
	 * Enable PCIe MSI/INTx interrupts:
	 *   - MS1768 FPGA: auto-enabled on rev>=2 with BAR0 CRA (preserving v1 behavior)
	 *   - ICS55 ASIC:  auto-enabled unless use_irq=0
	 */
	if (nicodc_use_irq > 0 ||
	    (nicodc_use_irq < 0 && (ndev->cra != NULL || ndev->is_ics55_asic))) {
		ret = pci_alloc_irq_vectors(pdev, 1, 1,
					    PCI_IRQ_MSI | PCI_IRQ_INTX);
		if (ret > 0) {
			ndev->irq_num = pci_irq_vector(pdev, 0);
			ret = request_irq(ndev->irq_num, nicodc_irq_handler,
					  IRQF_SHARED, DRIVER_NAME, ndev);
			if (!ret) {
				ndev->irq_is_pci_vec = true;
				nicodc_core_enable_irqs(ndev);
			} else {
				pci_free_irq_vectors(pdev);
				dev_warn(&pdev->dev,
					 "request_irq failed (%d); using polling mode\n",
					 ret);
			}
		} else {
			dev_warn(&pdev->dev,
				 "pci_alloc_irq_vectors failed (%d); using polling mode\n",
				 ret);
		}
	}

	return nicodc_core_register(ndev);
}

static void nicodc_pci_remove(struct pci_dev *pdev)
{
	struct nicodc_device *ndev = pci_get_drvdata(pdev);

	nicodc_core_remove(ndev);
}

static void nicodc_pci_shutdown(struct pci_dev *pdev)
{
	struct nicodc_device *ndev = pci_get_drvdata(pdev);

	nicodc_core_shutdown(ndev);
}

static const struct pci_device_id nicodc_pci_ids[] = {
	{ PCI_DEVICE(NICODC_PCI_VENDOR_ID, NICODC_PCI_DEVICE_ID) },
	{ PCI_DEVICE(NICODC_PCI_VENDOR_ID, NICODC_PCI_DEVICE_ID_ICS55) },
	{ 0 }
};
MODULE_DEVICE_TABLE(pci, nicodc_pci_ids);

struct pci_driver nicodc_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = nicodc_pci_ids,
	.probe = nicodc_pci_probe,
	.remove = nicodc_pci_remove,
	.shutdown = nicodc_pci_shutdown,
};

#endif /* CONFIG_PCI */
