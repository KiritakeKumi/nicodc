// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Kiritake Kumi
/*
 * nicodc_platform.c - Platform / Device Tree driver for ICS55 Shared-die MPW SoC
 *
 * Compatible strings:
 *   - "nicoworks,nicodc-ics55"
 *   - "nicoworks,nicodc-ics55-mpw"
 *
 * Features:
 *   - Direct System Memory Scanout via dma_alloc_wc() / CMA & zero-copy PRIME DMA-BUF
 *   - Optional dedicated local VRAM carveout ("vram" reg resource) for hybrid SoCs
 *   - Optional DT clocks ("core", "pix", "ref")
 *   - Optional of_graph external DPI->HDMI bridge (Sil9022A / ADV7513 / LT8618) or panel
 *   - DT properties: nicoworks,dpi-mode, nicoworks,mem-mode, nicoworks,ref-clock-hz
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include <drm/drm_bridge.h>
#include <drm/drm_drv.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

#include "nicodc_priv.h"

static void nicodc_clk_disable_unprepare(void *data)
{
	clk_disable_unprepare(data);
}

static int nicodc_get_opt_clk(struct device *dev, const char *name,
			      struct clk **clk_out)
{
	struct clk *clk;
	int ret;

	clk = devm_clk_get_optional(dev, name);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (!clk) {
		*clk_out = NULL;
		return 0;
	}

	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, nicodc_clk_disable_unprepare, clk);
	if (ret)
		return ret;

	*clk_out = clk;
	return 0;
}

static int nicodc_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nicodc_device *ndev;
	struct resource *mmio_res, *vram_res;
	const char *str_prop = NULL;
	u32 ref_hz_prop = 0;
	int irq, ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(48));
	if (ret) {
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
	}

#ifdef CONFIG_OF
	/* Attach optional DT memory-region (e.g. dedicated CMA pool for display scanout) */
	if (dev->of_node)
		of_reserved_mem_device_init(dev);
#endif

	ndev = devm_drm_dev_alloc(dev, &nicodc_drm_driver,
				  struct nicodc_device, drm);
	if (IS_ERR(ndev))
		return PTR_ERR(ndev);

	ndev->dev = dev;
	ndev->pdev = NULL;
	ndev->bus_type = NICODC_BUS_PLATFORM;
	ndev->is_ics55_asic = true;
	ndev->mem_mode = NICODC_MEM_SYS_DIRECT;
	platform_set_drvdata(pdev, ndev);

	/* Primary MMIO register block (0x0000..0x2FFF or 0x7FFF) */
	ndev->mmio = devm_platform_get_and_ioremap_resource(pdev, 0, &mmio_res);
	if (IS_ERR(ndev->mmio))
		return PTR_ERR(ndev->mmio);
	ndev->mmio_len = resource_size(mmio_res);
	if (ndev->mmio_len < 0x2000) {
		dev_err(dev, "Platform MMIO window too small (%llu bytes)\n",
			(u64)ndev->mmio_len);
		return -ENODEV;
	}

	/* Optional local VRAM resource for hybrid host-bridge / SoC integrations */
	vram_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "vram");
	if (vram_res && resource_size(vram_res) >= SZ_4M) {
		ndev->vram_base = vram_res->start;
		ndev->vram_size = resource_size(vram_res);
		ndev->direct_vram = true;
		ndev->vram_vaddr = devm_ioremap_wc(dev, ndev->vram_base,
						   ndev->vram_size);
		if (ndev->vram_vaddr)
			ndev->vram_available = true;
	}

	/* Optional SoC clocks: core, pix (external), ref (ECOS PLL reference) */
	ret = nicodc_get_opt_clk(dev, "core", &ndev->clk_core);
	if (ret)
		return ret;
	ret = nicodc_get_opt_clk(dev, "pix", &ndev->clk_pix);
	if (ret)
		return ret;
	ret = nicodc_get_opt_clk(dev, "ref", &ndev->clk_ref);
	if (ret)
		return ret;

	if (ndev->clk_ref) {
		unsigned long rate = clk_get_rate(ndev->clk_ref);

		if (rate >= NICODC_ECOS_PFD_MIN_HZ)
			ndev->ref_clk_hz = rate;
	}

#ifdef CONFIG_OF
	if (dev->of_node) {
		struct drm_panel *panel = NULL;
		struct drm_bridge *bridge = NULL;

		if (!ndev->ref_clk_hz &&
		    !of_property_read_u32(dev->of_node, "nicoworks,ref-clock-hz",
					  &ref_hz_prop) &&
		    ref_hz_prop >= NICODC_ECOS_PFD_MIN_HZ) {
			ndev->ref_clk_hz = ref_hz_prop;
		}

		if (!of_property_read_string(dev->of_node, "nicoworks,dpi-mode",
					     &str_prop)) {
			if (nicodc_parse_dpi_mode_str(str_prop, &ndev->dpi_mode))
				dev_warn(dev, "Unknown DT nicoworks,dpi-mode='%s'\n",
					 str_prop);
		}

		if (!of_property_read_string(dev->of_node, "nicoworks,mem-mode",
					     &str_prop)) {
			enum nicodc_mem_mode dt_mode;

			if (!nicodc_parse_mem_mode_str(str_prop, &dt_mode))
				ndev->mem_mode = dt_mode;
		}

		/*
		 * Discover optional external DPI->HDMI bridge (e.g. Sil9022A,
		 * ADV7513, LT8618) or DPI panel wired via DT of_graph port@0.
		 */
		ret = drm_of_find_panel_or_bridge(dev->of_node, 0, 0,
						  &panel, &bridge);
		if (ret == -EPROBE_DEFER) {
			return -EPROBE_DEFER;
		} else if (ret == 0) {
			if (panel) {
				bridge = devm_drm_panel_bridge_add(dev, panel);
				if (IS_ERR(bridge))
					return PTR_ERR(bridge);
			}
			ndev->ext_bridge = bridge;
		} else if (ret != -ENODEV) {
			dev_warn(dev, "DT of_graph bridge lookup returned %d; using built-in connector\n",
				 ret);
		}
	}
#endif

	ret = nicodc_core_init(ndev);
	if (ret)
		return ret;

	/* Optional platform interrupt line */
	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0 && nicodc_use_irq != 0) {
		ndev->irq_num = irq;
		ret = request_irq(ndev->irq_num, nicodc_irq_handler,
				  IRQF_SHARED, DRIVER_NAME, ndev);
		if (!ret) {
			ndev->irq_is_pci_vec = false;
			nicodc_core_enable_irqs(ndev);
		} else {
			dev_warn(dev,
				 "request_irq(%d) failed (%d); using polling mode\n",
				 irq, ret);
		}
	}

	return nicodc_core_register(ndev);
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
static int nicodc_platform_remove(struct platform_device *pdev)
#else
static void nicodc_platform_remove(struct platform_device *pdev)
#endif
{
	struct nicodc_device *ndev = platform_get_drvdata(pdev);

	nicodc_core_remove(ndev);
#ifdef CONFIG_OF
	if (pdev->dev.of_node)
		of_reserved_mem_device_release(&pdev->dev);
#endif
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
	return 0;
#endif
}

static void nicodc_platform_shutdown(struct platform_device *pdev)
{
	struct nicodc_device *ndev = platform_get_drvdata(pdev);

	nicodc_core_shutdown(ndev);
}

static const struct of_device_id nicodc_of_match[] = {
	{ .compatible = "nicoworks,nicodc-ics55" },
	{ .compatible = "nicoworks,nicodc-ics55-mpw" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nicodc_of_match);

struct platform_driver nicodc_platform_driver = {
	.driver = {
		.name = DRIVER_NAME "-platform",
		.of_match_table = of_match_ptr(nicodc_of_match),
	},
	.probe = nicodc_platform_probe,
	.remove = nicodc_platform_remove,
	.shutdown = nicodc_platform_shutdown,
};
