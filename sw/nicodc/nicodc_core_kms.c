// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Kiritake Kumi
/*
 * nicodc_core_kms.c - Shared Linux DRM/KMS Core for NICOWORKS nicodc
 *
 * Supports:
 *   1. MS1768 FPGA PCIe card (0x1172:0xDC01, BAR0 CRA / BAR2 CSR / BAR4 VRAM + SHELL_DMA)
 *   2. ICS55 Shared-die MPW SoC Platform/DT Macro (Direct System Memory + DPI/Bridge)
 *   3. ICS55 Standalone ASIC PCIe / Host-bridge (Dual Local VRAM + Direct System Memory)
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/iosys-map.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
#include <drm/drm_dumb_buffers.h>
#endif
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_file.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_mm.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_prime.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>

#include "nicodc_priv.h"

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
static inline int nicodc_size_dumb(struct drm_device *dev,
				   struct drm_mode_create_dumb *args,
				   u32 pitch_align, u32 size_align)
{
	u32 cpp;
	u64 pitch, size;

	if (!args->width || !args->height || !args->bpp)
		return -EINVAL;

	cpp = DIV_ROUND_UP(args->bpp, 8);
	if (!cpp || cpp > 8)
		return -EINVAL;

	pitch = (u64)args->width * cpp;
	if (pitch_align)
		pitch = roundup(pitch, pitch_align);
	if (pitch > U32_MAX)
		return -EINVAL;

	size = pitch * args->height;
	if (size_align)
		size = roundup(size, size_align);
	if (!size)
		return -EINVAL;

	args->pitch = (u32)pitch;
	args->size = size;
	return 0;
}
#else
static inline int nicodc_size_dumb(struct drm_device *dev,
				   struct drm_mode_create_dumb *args,
				   u32 pitch_align, u32 size_align)
{
	return drm_mode_size_dumb(dev, args, pitch_align, size_align);
}
#endif

/* ========================================================================= */
/* Configuration String Parsers & Runtime Memory Route Helper                */
/* ========================================================================= */

int nicodc_parse_dpi_mode_str(const char *str, u32 *mode_out)
{
	if (!str || !mode_out)
		return -EINVAL;

	if (!strcmp(str, "rgb24-sdr") || !strcmp(str, "rgb24") || !strcmp(str, "0")) {
		*mode_out = NICODC_DPI_MODE_RGB24_SDR;
		return 0;
	}
	if (!strcmp(str, "rgb12-ddr") || !strcmp(str, "rgb12") || !strcmp(str, "1")) {
		*mode_out = NICODC_DPI_MODE_RGB12_DDR;
		return 0;
	}
	if (!strcmp(str, "yuv422-16-ddr") || !strcmp(str, "yuv422") || !strcmp(str, "2")) {
		*mode_out = NICODC_DPI_MODE_YUV422_16_DDR;
		return 0;
	}
	return -EINVAL;
}

int nicodc_parse_mem_mode_str(const char *str, enum nicodc_mem_mode *mode_out)
{
	if (!str || !mode_out)
		return -EINVAL;

	if (!strcmp(str, "vram") || !strcmp(str, "local") || !strcmp(str, "0")) {
		*mode_out = NICODC_MEM_LOCAL_VRAM;
		return 0;
	}
	if (!strcmp(str, "sys") || !strcmp(str, "sys-direct") ||
	    !strcmp(str, "direct") || !strcmp(str, "1")) {
		*mode_out = NICODC_MEM_SYS_DIRECT;
		return 0;
	}
	return -EINVAL;
}

/*
 * Program NICODC_SG_DMA_MEM_ROUTE_CFG (0x2120) on ICS55 ASICs supporting
 * runtime routing between Local VRAM and Direct System Memory scanout.
 */
void nicodc_apply_mem_route(struct nicodc_device *ndev, enum nicodc_mem_mode mode)
{
	u32 route = 0;

	if (!ndev->has_mem_route)
		return;

	if (mode == NICODC_MEM_SYS_DIRECT) {
		route = NICODC_SG_DMA_MEM_ROUTE_CFG_DC_RD_ROUTE_MASK |
			NICODC_SG_DMA_MEM_ROUTE_CFG_DC_WB_ROUTE_MASK |
			NICODC_SG_DMA_MEM_ROUTE_CFG_URGENT_BOOST_MASK;
	}
	nicodc_write32(ndev, NICODC_SG_DMA_MEM_ROUTE_CFG, route);
}

static inline u64 nicodc_gem_scanout_addr(const struct nicodc_gem_object *gobj)
{
	if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT)
		return (u64)gobj->dma_addr;
	return gobj->vram_offset;
}

/* ========================================================================= */
/* ICS55 PHY I2C Master & E-DDC Linux i2c_adapter (0x1010..0x102C)           */
/* ========================================================================= */

#define NICODC_DDC_SEGMENT_ADDR	0x30u
#define NICODC_DDC_EDID_ADDR	0x50u
#define NICODC_I2C_TIMEOUT_US	50000u

static void nicodc_i2c_bus_recover(struct nicodc_device *ndev)
{
	u32 dpi;

	if (!ndev->caps.has_dpi_out && !ndev->is_ics55_asic)
		return;

	dpi = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_DPI_CTRL);
	dpi &= ~NICODC_QSFP_HDMI_PHY_DPI_CTRL_BUS_RECOVER_MASK;
	nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_DPI_CTRL,
		       dpi | NICODC_QSFP_HDMI_PHY_DPI_CTRL_BUS_RECOVER_MASK);
	ndev->i2c_recover_cnt++;
	/* 9 SCL clocks @ 100 kHz = 90 us; allow margin for synchronization */
	usleep_range(200, 400);
}

static int nicodc_i2c_wait_done(struct nicodc_device *ndev, u32 *stat_out)
{
	u32 stat = 0;
	int ret;

	if (ndev->irq_enabled &&
	    (nicodc_read32(ndev, NICODC_GLOBAL_IRQ_ENABLE) &
	     NICODC_GLOBAL_IRQ_ENABLE_I2C_DONE_MASK)) {
		if (!wait_for_completion_timeout(&ndev->i2c_done,
						 msecs_to_jiffies(50))) {
			stat = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_I2C_STAT);
			if (stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK)
				return -ETIMEDOUT;
		} else {
			stat = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_I2C_STAT);
		}
	} else {
		ret = readl_poll_timeout(ndev->mmio + NICODC_QSFP_HDMI_PHY_I2C_STAT,
					 stat,
					 !(stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK),
					 50, NICODC_I2C_TIMEOUT_US);
		if (ret)
			return -ETIMEDOUT;
	}

	if (stat_out)
		*stat_out = stat;

	if (stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_ARB_LOST_MASK)
		return -EAGAIN;
	if (stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_NACK_MASK)
		return -ENXIO;
	return 0;
}

static int nicodc_i2c_do_txn(struct nicodc_device *ndev, u16 slave_addr,
			     bool is_read, u8 reg_addr_bytes, u16 reg_addr,
			     u8 wdata, u8 *rdata_out,
			     bool eddc_seg_en, u8 eddc_seg_ptr)
{
	u32 ctrl, addr_reg, seg_reg = 0, stat = 0;
	int ret;

	/* Ensure controller is idle; recover bus if SDA/SCL wedged */
	stat = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_I2C_STAT);
	if (stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK) {
		nicodc_i2c_bus_recover(ndev);
		stat = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_I2C_STAT);
		if (stat & NICODC_QSFP_HDMI_PHY_I2C_STAT_BUSY_MASK)
			return -EBUSY;
	}

	addr_reg = (slave_addr & NICODC_QSFP_HDMI_PHY_I2C_ADDR_SLAVE_ADDR_MASK) |
		   (((u32)reg_addr_bytes <<
		     NICODC_QSFP_HDMI_PHY_I2C_ADDR_REG_ADDR_BYTES_SHIFT) &
		    NICODC_QSFP_HDMI_PHY_I2C_ADDR_REG_ADDR_BYTES_MASK);
	nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_I2C_ADDR, addr_reg);
	nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_I2C_REG,
		       reg_addr & NICODC_QSFP_HDMI_PHY_I2C_REG_REG_ADDR_MASK);

	if (!is_read)
		nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_I2C_WDATA, wdata);

	if (ndev->is_ics55_asic || ndev->caps.has_dpi_out) {
		seg_reg = (1u << NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG_NBYTES_SHIFT);
		if (eddc_seg_en) {
			seg_reg |= NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG_SEG_EN_MASK |
				   ((u32)eddc_seg_ptr &
				    NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG_SEG_PTR_MASK);
		}
		nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG, seg_reg);
	}

	reinit_completion(&ndev->i2c_done);
	ctrl = NICODC_QSFP_HDMI_PHY_I2C_CTRL_START_MASK |
	       NICODC_QSFP_HDMI_PHY_I2C_CTRL_STOP_EN_MASK |
	       ((ndev->i2c_clk_div << NICODC_QSFP_HDMI_PHY_I2C_CTRL_CLK_DIV_SHIFT) &
		NICODC_QSFP_HDMI_PHY_I2C_CTRL_CLK_DIV_MASK);
	if (is_read)
		ctrl |= NICODC_QSFP_HDMI_PHY_I2C_CTRL_RW_DIR_MASK;
	nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_I2C_CTRL, ctrl);

	ret = nicodc_i2c_wait_done(ndev, &stat);
	if (ret == -ETIMEDOUT || ret == -EAGAIN) {
		nicodc_i2c_bus_recover(ndev);
		return ret;
	}
	if (ret)
		return ret;

	if (is_read && rdata_out)
		*rdata_out = (u8)(nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_I2C_RDATA) &
				  NICODC_QSFP_HDMI_PHY_I2C_RDATA_DATA_MASK);

	return 0;
}

static int nicodc_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct nicodc_device *ndev = i2c_get_adapdata(adap);
	int i = 0, ret = 0;
	bool seg_active = false;
	u8 seg_ptr = 0;

	mutex_lock(&ndev->i2c_lock);

	while (i < num) {
		struct i2c_msg *m = &msgs[i];

		if (m->flags & I2C_M_TEN) {
			ret = -EOPNOTSUPP;
			break;
		}

		/* Capture E-DDC segment pointer write (0x30) for subsequent 0x50 read */
		if (m->addr == NICODC_DDC_SEGMENT_ADDR &&
		    !(m->flags & I2C_M_RD) && m->len == 1) {
			seg_active = true;
			seg_ptr = m->buf[0];
			i++;
			continue;
		}

		/*
		 * Combined write-reg-offset + read sequence:
		 *   msgs[i]   = write 1 or 2 byte register offset
		 *   msgs[i+1] = read N bytes from same slave
		 * Standard pattern used by drm_edid_read_ddc() and HDMI bridges.
		 */
		if (!(m->flags & I2C_M_RD) && (m->len == 1 || m->len == 2) &&
		    (i + 1 < num) && (msgs[i + 1].flags & I2C_M_RD) &&
		    msgs[i + 1].addr == m->addr) {
			struct i2c_msg *rm = &msgs[i + 1];
			u16 base_reg = (m->len == 1) ? m->buf[0] :
				       (((u16)m->buf[0] << 8) | m->buf[1]);
			u16 k;

			for (k = 0; k < rm->len; k++) {
				bool use_seg = seg_active &&
					       (m->addr == NICODC_DDC_EDID_ADDR);

				ret = nicodc_i2c_do_txn(ndev, m->addr, true,
							(u8)m->len,
							(u16)(base_reg + k),
							0, &rm->buf[k],
							use_seg, seg_ptr);
				if (ret)
					break;
			}
			seg_active = false;
			if (ret)
				break;
			i += 2;
			continue;
		}

		if (m->flags & I2C_M_RD) {
			u16 k;

			for (k = 0; k < m->len; k++) {
				ret = nicodc_i2c_do_txn(ndev, m->addr, true,
							0, 0, 0, &m->buf[k],
							false, 0);
				if (ret)
					break;
			}
			seg_active = false;
			if (ret)
				break;
			i++;
		} else {
			if (m->len == 0) {
				ret = nicodc_i2c_do_txn(ndev, m->addr, false,
							0, 0, 0, NULL,
							false, 0);
			} else if (m->len == 1) {
				ret = nicodc_i2c_do_txn(ndev, m->addr, false,
							0, 0, m->buf[0], NULL,
							false, 0);
			} else {
				u16 k;

				for (k = 1; k < m->len; k++) {
					ret = nicodc_i2c_do_txn(ndev, m->addr,
								false, 1,
								(u16)(m->buf[0] + (k - 1)),
								m->buf[k], NULL,
								false, 0);
					if (ret)
						break;
				}
			}
			seg_active = false;
			if (ret)
				break;
			i++;
		}
	}

	if (ret)
		ndev->i2c_err_cnt++;
	else
		ndev->i2c_xfer_cnt++;

	mutex_unlock(&ndev->i2c_lock);
	return ret ? ret : num;
}

static u32 nicodc_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm nicodc_i2c_algo = {
	.master_xfer = nicodc_i2c_xfer,
	.functionality = nicodc_i2c_func,
};

static void nicodc_i2c_release(struct drm_device *dev, void *res)
{
	struct nicodc_device *ndev = to_nicodc_dev(dev);

	if (ndev->has_ddc_i2c) {
		i2c_del_adapter(&ndev->ddc_adap);
		ndev->has_ddc_i2c = false;
	}
}

static int nicodc_i2c_init(struct nicodc_device *ndev)
{
	int ret;

	/* PHY_I2C registers live at 0x1010..0x102C */
	if (ndev->mmio_len < 0x1030)
		return 0;

	/* Default 100 kHz I2C divider assuming 100 MHz core clock: 100M / (4*250) */
	ndev->i2c_clk_div = 250u;
	if (ndev->clk_core) {
		unsigned long core_hz = clk_get_rate(ndev->clk_core);

		if (core_hz >= 400000UL) {
			u32 div = (u32)(core_hz / 400000UL);

			ndev->i2c_clk_div = clamp_t(u32, div, 16u, 0xFFFFu);
		}
	}

	memset(&ndev->ddc_adap, 0, sizeof(ndev->ddc_adap));
	ndev->ddc_adap.owner = THIS_MODULE;
	ndev->ddc_adap.algo = &nicodc_i2c_algo;
	ndev->ddc_adap.dev.parent = ndev->dev;
#ifdef CONFIG_OF
	ndev->ddc_adap.dev.of_node = ndev->dev->of_node;
#endif
	snprintf(ndev->ddc_adap.name, sizeof(ndev->ddc_adap.name),
		 "nicodc-phy-i2c");
	i2c_set_adapdata(&ndev->ddc_adap, ndev);

	ret = i2c_add_adapter(&ndev->ddc_adap);
	if (ret) {
		dev_warn(ndev->dev, "Failed to register PHY I2C adapter: %d\n", ret);
		return 0;
	}

	ndev->has_ddc_i2c = true;
	return drmm_add_action_or_reset(&ndev->drm, nicodc_i2c_release, NULL);
}

/* ========================================================================= */
/* ICS55 CRU Pixel PLL Dynamic Modeset (0x2000..0x2018) & DPI Config         */
/* ========================================================================= */

static int nicodc_cru_set_pix_clk(struct nicodc_device *ndev, u64 target_pix_hz)
{
	struct nicodc_cru_pll_cfg cfg;
	u32 pll_ctrl, status;
	bool ddr_half;
	int ret;

	/* Optional external SoC pixel clock override */
	if (!ndev->has_cru && ndev->clk_pix) {
		ret = clk_set_rate(ndev->clk_pix, (unsigned long)target_pix_hz);
		if (ret)
			dev_warn(ndev->dev,
				 "External pix clk_set_rate(%llu Hz) failed: %d\n",
				 target_pix_hz, ret);
		return ret;
	}

	if (!ndev->has_cru)
		return 0;

	ret = nicodc_cru_calc_pix_pll(ndev->ref_clk_hz, target_pix_hz, &cfg);
	if (ret) {
		dev_err(ndev->dev,
			"CRU ECOS PLL cannot synthesize %llu Hz from ref %llu Hz\n",
			target_pix_hz, ndev->ref_clk_hz);
		return ret;
	}

	ddr_half = (ndev->dpi_mode != NICODC_DPI_MODE_RGB24_SDR);

	/* 1. Switch glitch-free pixel clock mux to bypass before reprogramming */
	pll_ctrl = nicodc_read32(ndev, NICODC_CRU_PLL_CTRL);
	pll_ctrl |= NICODC_CRU_PLL_CTRL_PIX_BYPASS_MASK;
	nicodc_write32(ndev, NICODC_CRU_PLL_CTRL, pll_ctrl);
	readl_poll_timeout(ndev->mmio + NICODC_CRU_PLL_STATUS, status,
			   !(status & NICODC_CRU_PLL_STATUS_PIX_ON_PLL_MASK),
			   5, 1000);

	/* 2. Assert Pixel PLL reset while updating dividers */
	pll_ctrl |= NICODC_CRU_PLL_CTRL_PIX_PLL_RST_MASK;
	nicodc_write32(ndev, NICODC_CRU_PLL_CTRL, pll_ctrl);

	/* 3. Program ECOS PLL dividers (VCO 500-1200 MHz) & glitch-free post-div */
	nicodc_write32(ndev, NICODC_CRU_PIX_PLL_CFG0, nicodc_cru_pack_cfg0(&cfg));
	nicodc_write32(ndev, NICODC_CRU_PIX_PLL_CFG1, nicodc_cru_pack_cfg1(&cfg));
	nicodc_write32(ndev, NICODC_CRU_PIX_DIV_CFG,
		       nicodc_cru_pack_div_cfg(&cfg, ddr_half));

	/* 4. Enable & release Pixel PLL reset */
	pll_ctrl &= ~NICODC_CRU_PLL_CTRL_PIX_PLL_RST_MASK;
	pll_ctrl |= NICODC_CRU_PLL_CTRL_PIX_PLL_EN_MASK;
	nicodc_write32(ndev, NICODC_CRU_PLL_CTRL, pll_ctrl);

	/* 5. Wait for ECOS PLL lock */
	ret = readl_poll_timeout(ndev->mmio + NICODC_CRU_PLL_STATUS, status,
				 status & NICODC_CRU_PLL_STATUS_PIX_LOCKED_MASK,
				 10, 5000);
	if (ret) {
		dev_warn(ndev->dev,
			 "CRU Pixel PLL lock timeout (status=0x%08x target=%llu Hz); keeping bypass\n",
			 status, target_pix_hz);
		return ret;
	}

	/* 6. Switch glitch-free mux back to locked Pixel PLL */
	pll_ctrl &= ~NICODC_CRU_PLL_CTRL_PIX_BYPASS_MASK;
	nicodc_write32(ndev, NICODC_CRU_PLL_CTRL, pll_ctrl);
	readl_poll_timeout(ndev->mmio + NICODC_CRU_PLL_STATUS, status,
			   status & NICODC_CRU_PLL_STATUS_PIX_ON_PLL_MASK,
			   5, 1000);

	ndev->last_pll_cfg = cfg;
	ndev->pll_configured = true;

	dev_dbg(ndev->dev,
		"CRU PIX PLL locked: target=%llu Hz actual=%llu Hz (err=%llu Hz) VCO=%llu Hz refdiv=%u fbdiv=%u frac=0x%06x(%d) postdiv=%u ddr_half=%d\n",
		target_pix_hz, cfg.actual_pix_hz, cfg.error_hz, cfg.vco_hz,
		cfg.refdiv, cfg.fbdiv, cfg.frac, cfg.frac_en,
		cfg.post_div, ddr_half);
	return 0;
}

static void nicodc_program_dpi_ctrl(struct nicodc_device *ndev, bool enable)
{
	u32 dpi = 0;

	if (!ndev->caps.has_dpi_out)
		return;

	if (enable)
		dpi |= NICODC_QSFP_HDMI_PHY_DPI_CTRL_DPI_EN_MASK;
	dpi |= ((ndev->dpi_mode << NICODC_QSFP_HDMI_PHY_DPI_CTRL_MODE_SHIFT) &
		NICODC_QSFP_HDMI_PHY_DPI_CTRL_MODE_MASK);
	nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_DPI_CTRL, dpi);
}

static void nicodc_program_clkgate(struct nicodc_device *ndev)
{
	u32 val = 0;

	if (!ndev->is_ics55_asic && ndev->caps.is_legacy_fpga_v01)
		return;

	if (nicodc_enable_clkgate) {
		val |= NICODC_GLOBAL_CLKGATE_CTRL_AUTO_ICG_EN_MASK |
		       NICODC_GLOBAL_CLKGATE_CTRL_PLANE0_ICG_EN_MASK;
		if (ndev->caps.num_planes >= 2)
			val |= NICODC_GLOBAL_CLKGATE_CTRL_PLANE1_ICG_EN_MASK;
		if (ndev->caps.num_planes >= 3)
			val |= NICODC_GLOBAL_CLKGATE_CTRL_PLANE2_ICG_EN_MASK;
		if (ndev->caps.num_planes >= 4)
			val |= NICODC_GLOBAL_CLKGATE_CTRL_PLANE3_ICG_EN_MASK;
		if (ndev->caps.has_yuv_scaler)
			val |= NICODC_GLOBAL_CLKGATE_CTRL_SCALER_ICG_EN_MASK;
		if (ndev->caps.has_writeback)
			val |= NICODC_GLOBAL_CLKGATE_CTRL_WB_ICG_EN_MASK;
	}
	nicodc_write32(ndev, NICODC_GLOBAL_CLKGATE_CTRL, val);
}

/* ========================================================================= */
/* Unified GEM Manager (Local BAR4 VRAM + Direct System Memory / CMA)        */
/* ========================================================================= */

static inline void nicodc_vram_write32_paced(u32 val, u32 __iomem *dst,
					     unsigned int pace_ns)
{
	writel_relaxed(val, dst);
	if (pace_ns)
		ndelay(pace_ns);
}

static void nicodc_gem_sync_to_vram(struct nicodc_device *ndev,
				    struct nicodc_gem_object *gobj,
				    size_t start_off, size_t len_bytes)
{
	unsigned int pace_ns;
	size_t end_off, qwords, off;
	size_t wrote_cnt = 0;

	if (gobj->mem_mode != NICODC_MEM_LOCAL_VRAM)
		return;
	if (ndev->direct_vram || !ndev->vram_vaddr || !gobj->shadow || !gobj->vram_mirror)
		return;

	start_off &= ~7UL;
	end_off = min_t(size_t, ALIGN(start_off + len_bytes, 8UL),
			gobj->base.size);
	if (start_off >= end_off)
		return;

	pace_ns = READ_ONCE(ndev->crtc_enabled) ? READ_ONCE(nicodc_write_pace_ns) : 0;

	mutex_lock(&gobj->sync_lock);

	if (!gobj->vram_synced) {
		const u32 *s32 = gobj->shadow;
		u32 *m32 = gobj->vram_mirror;
		u32 __iomem *d32 = ndev->vram_vaddr + gobj->vram_offset;
		size_t words = gobj->base.size >> 2;
		size_t i;

		for (i = 0; i < words; i++) {
			u32 v = s32[i];

			nicodc_vram_write32_paced(v, &d32[i], pace_ns);
			m32[i] = v;
			if ((++wrote_cnt & 0xFFFu) == 0)
				cond_resched();
		}
		wmb();
		gobj->vram_synced = true;
		mutex_unlock(&gobj->sync_lock);
		return;
	}

	{
		const u64 *s64 = (const u64 *)((const u8 *)gobj->shadow + start_off);
		u64 *m64 = (u64 *)((u8 *)gobj->vram_mirror + start_off);
		const u32 *s32 = (const u32 *)s64;
		u32 *m32 = (u32 *)m64;
		u32 __iomem *d32 = ndev->vram_vaddr + gobj->vram_offset + start_off;

		qwords = (end_off - start_off) >> 3;
		for (off = 0; off < qwords; off++) {
			if (likely(s64[off] == m64[off]))
				continue;

			{
				size_t w = off << 1;
				u32 v0 = s32[w];
				u32 v1 = s32[w + 1];

				if (v0 != m32[w]) {
					nicodc_vram_write32_paced(v0, &d32[w], pace_ns);
					m32[w] = v0;
					if ((++wrote_cnt & 0xFFFu) == 0)
						cond_resched();
				}
				if (v1 != m32[w + 1]) {
					nicodc_vram_write32_paced(v1, &d32[w + 1], pace_ns);
					m32[w + 1] = v1;
					if ((++wrote_cnt & 0xFFFu) == 0)
						cond_resched();
				}
			}
		}
		if (wrote_cnt)
			wmb();
	}

	mutex_unlock(&gobj->sync_lock);
}

static void nicodc_gem_sync_from_vram(struct nicodc_device *ndev,
				      struct nicodc_gem_object *gobj,
				      size_t start_off, size_t len_bytes)
{
	size_t end_off, words, i;
	const u32 __iomem *s32;
	u32 *d32, *m32;

	if (gobj->mem_mode != NICODC_MEM_LOCAL_VRAM)
		return;
	if (ndev->direct_vram || !ndev->vram_vaddr || !gobj->shadow || !gobj->vram_mirror)
		return;

	start_off &= ~3UL;
	end_off = min_t(size_t, ALIGN(start_off + len_bytes, 4UL),
			gobj->base.size);
	if (start_off >= end_off)
		return;

	mutex_lock(&gobj->sync_lock);

	s32 = ndev->vram_vaddr + gobj->vram_offset + start_off;
	d32 = (u32 *)((u8 *)gobj->shadow + start_off);
	m32 = (u32 *)((u8 *)gobj->vram_mirror + start_off);
	words = (end_off - start_off) >> 2;

	for (i = 0; i < words; i++) {
		u32 v = readl_relaxed(&s32[i]);

		d32[i] = v;
		m32[i] = v;
	}
	rmb();

	mutex_unlock(&gobj->sync_lock);
}

static void nicodc_prime_copy_span(struct nicodc_device *ndev,
				   struct nicodc_gem_object *gobj,
				   const struct iosys_map *map,
				   size_t off, size_t len)
{
	if (!len || off >= gobj->base.size)
		return;
	if (len > gobj->base.size - off)
		len = gobj->base.size - off;

	if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT) {
		if (gobj->dma_vaddr)
			iosys_map_memcpy_from((u8 *)gobj->dma_vaddr + off,
					      map, off, len);
		return;
	}

	if (ndev->direct_vram && ndev->vram_vaddr) {
		void __iomem *dst = ndev->vram_vaddr + gobj->vram_offset + off;

		if (!map->is_iomem) {
			memcpy_toio(dst, (const u8 *)map->vaddr + off, len);
		} else {
			u8 bounce[512];
			size_t pos = 0;

			while (pos < len) {
				size_t chunk = min_t(size_t, sizeof(bounce),
						     len - pos);
				memcpy_fromio(bounce,
					      map->vaddr_iomem + off + pos,
					      chunk);
				memcpy_toio(dst + pos, bounce, chunk);
				pos += chunk;
			}
		}
	} else if (gobj->shadow) {
		iosys_map_memcpy_from((u8 *)gobj->shadow + off, map, off, len);
	}
}

/* ========================================================================= */
/* Unified Scatter-Gather DMA Engine (ASIC 0x2100 or MS1768 Shell 0x4040)    */
/* ========================================================================= */

static int nicodc_pull_dma_exec(struct nicodc_device *ndev, u32 desc_count)
{
	u32 base = ndev->dma_reg_base;
	u32 status, ctrl;
	ktime_t t0, t1;
	int ret = 0;

	if (!desc_count)
		return 0;

	/* Flush coherent descriptor writes to host DRAM before kicking DMA */
	dma_wmb();

	reinit_completion(&ndev->dma_done);
	nicodc_write32(ndev, base + NICODC_DMA_OFF_CTRL,
		       NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_MASK);
	nicodc_write32(ndev, base + NICODC_DMA_OFF_DESC_ADDR_LO,
		       lower_32_bits(ndev->dma_desc_phys));
	nicodc_write32(ndev, base + NICODC_DMA_OFF_DESC_ADDR_HI,
		       upper_32_bits(ndev->dma_desc_phys) & 0xFFFFu);
	nicodc_write32(ndev, base + NICODC_DMA_OFF_DESC_COUNT,
		       desc_count & 0xFFFFu);

	/* DIR_PUSH=0 -> Pull (Host System Memory -> Local VRAM) */
	ctrl = NICODC_SG_DMA_DMA_CTRL_START_MASK;
	if (ndev->irq_enabled)
		ctrl |= NICODC_SG_DMA_DMA_CTRL_IRQ_EN_MASK;

	t0 = ktime_get();
	nicodc_write32(ndev, base + NICODC_DMA_OFF_CTRL, ctrl);

	if (ndev->irq_enabled) {
		unsigned long rem = wait_for_completion_timeout(&ndev->dma_done,
								msecs_to_jiffies(250));
		if (!rem) {
			status = nicodc_read32(ndev, base + NICODC_DMA_OFF_STATUS);
			if (!(status & NICODC_SG_DMA_DMA_STATUS_DONE_MASK))
				ret = -ETIMEDOUT;
		}
	} else {
		ret = readl_poll_timeout(ndev->mmio + base + NICODC_DMA_OFF_STATUS,
					 status,
					 (status & NICODC_SG_DMA_DMA_STATUS_DONE_MASK) &&
					 !(status & NICODC_SG_DMA_DMA_STATUS_BUSY_MASK),
					 20, 250000);
	}
	t1 = ktime_get();

	status = nicodc_read32(ndev, base + NICODC_DMA_OFF_STATUS);
	if (ret || (status & NICODC_SG_DMA_DMA_STATUS_ERR_MASK)) {
		dev_warn_ratelimited(ndev->dev,
				     "SG Pull DMA failed (ret=%d status=0x%08x descs=%u); soft-resetting\n",
				     ret, status, desc_count);
		nicodc_write32(ndev, base + NICODC_DMA_OFF_CTRL,
			       NICODC_SG_DMA_DMA_CTRL_SOFT_RST_MASK |
			       NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_MASK);
		udelay(5);
		return ret ? ret : -EIO;
	}

	nicodc_write32(ndev, base + NICODC_DMA_OFF_CTRL,
		       NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_MASK);
	ndev->dma_sync_cnt++;
	WRITE_ONCE(ndev->dma_last_bytes,
		   nicodc_read32(ndev, base + NICODC_DMA_OFF_BYTES_DONE));
	WRITE_ONCE(ndev->dma_last_cycles,
		   nicodc_read32(ndev, base + NICODC_DMA_OFF_CYCLES_LAST));
	WRITE_ONCE(ndev->dma_last_us, (u32)ktime_to_us(ktime_sub(t1, t0)));
	return 0;
}

static int nicodc_pull_dma_emit_range(struct nicodc_device *ndev,
				      struct sg_table *sgt,
				      u64 vram_base,
				      size_t range_off, size_t range_len,
				      u32 *desc_idx)
{
	struct scatterlist *sg;
	unsigned int i;
	size_t cur_off = 0;
	size_t range_end = range_off + range_len;

	if ((range_off & 0xFu) || (range_len & 0xFu) || (vram_base & 0xFu))
		return -EINVAL;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		size_t sg_len = sg_dma_len(sg);
		dma_addr_t sg_addr = sg_dma_address(sg);
		size_t sg_end = cur_off + sg_len;

		if (sg_end > range_off && cur_off < range_end) {
			size_t ov_start = max(cur_off, range_off);
			size_t ov_end = min(sg_end, range_end);
			size_t delta = ov_start - cur_off;
			size_t len = ov_end - ov_start;
			u64 src = (u64)sg_addr + delta;
			u64 dst = vram_base + ov_start;

			if ((src & 0xFu) || (len & 0xFu) || (src >> 48) ||
			    (dst >> 31) || len > 0xFFFFF0u)
				return -EINVAL;

			if (*desc_idx >= NICODC_DMA_MAX_DESCS) {
				int ret = nicodc_pull_dma_exec(ndev, *desc_idx);
				if (ret)
					return ret;
				*desc_idx = 0;
			}

			ndev->dma_descs[*desc_idx].src_addr = cpu_to_le64(src);
			ndev->dma_descs[*desc_idx].dst_addr = cpu_to_le32((u32)dst);
			ndev->dma_descs[*desc_idx].len_flags = cpu_to_le32((u32)len);
			(*desc_idx)++;
		}

		cur_off = sg_end;
		if (cur_off >= range_end)
			break;
	}

	return 0;
}

static bool nicodc_prime_sync_pull_dma(struct nicodc_device *ndev,
				       struct nicodc_gem_object *gobj,
				       struct drm_plane_state *old_state,
				       struct drm_plane_state *new_state,
				       unsigned int plane_idx,
				       size_t plane_offset,
				       u32 pitch, u32 height, u8 cpp)
{
	size_t full_len = (size_t)height * pitch;
	u32 desc_idx = 0;
	int ret = 0;

	if (gobj->mem_mode != NICODC_MEM_LOCAL_VRAM)
		return false;
	if (!ndev->has_pull_dma || !READ_ONCE(nicodc_enable_pull_dma) ||
	    !ndev->dma_descs || !gobj->sgt || !full_len)
		return false;

	mutex_lock(&ndev->dma_lock);
	if (plane_idx == 0 && gobj->prime_synced && old_state &&
	    old_state->fb == new_state->fb && new_state->fb_damage_clips) {
		struct drm_atomic_helper_damage_iter iter;
		struct drm_rect clip;

		drm_atomic_helper_damage_iter_init(&iter, old_state, new_state);
		drm_atomic_for_each_plane_damage(&iter, &clip) {
			u32 y1 = max_t(int, 0, clip.y1);
			u32 y2 = min_t(u32, height, max_t(int, 0, clip.y2));
			size_t x_off = ((size_t)max_t(int, 0, clip.x1) * cpp) & ~15UL;
			size_t x_end = min_t(size_t,
					     ALIGN((size_t)max_t(int, 0, clip.x2) * cpp, 16UL),
					     pitch);
			size_t span;

			if (y1 >= y2 || x_off >= x_end)
				continue;
			span = x_end - x_off;
			if (x_off == 0 && span == pitch) {
				ret = nicodc_pull_dma_emit_range(ndev, gobj->sgt,
								 gobj->vram_offset,
								 plane_offset + (size_t)y1 * pitch,
								 (size_t)(y2 - y1) * pitch,
								 &desc_idx);
			} else {
				u32 y;

				for (y = y1; y < y2 && !ret; y++) {
					ret = nicodc_pull_dma_emit_range(ndev, gobj->sgt,
									 gobj->vram_offset,
									 plane_offset + (size_t)y * pitch + x_off,
									 span, &desc_idx);
				}
			}
			if (ret)
				break;
		}
		if (!ret && desc_idx)
			ret = nicodc_pull_dma_exec(ndev, desc_idx);
		if (!ret)
			ndev->prime_clip_sync_cnt++;
	} else {
		ret = nicodc_pull_dma_emit_range(ndev, gobj->sgt,
						 gobj->vram_offset,
						 plane_offset, full_len,
						 &desc_idx);
		if (!ret && desc_idx)
			ret = nicodc_pull_dma_exec(ndev, desc_idx);
		if (!ret)
			gobj->prime_synced = true;
	}
	mutex_unlock(&ndev->dma_lock);

	if (ret)
		return false;

	ndev->prime_sync_cnt++;
	return true;
}

static void nicodc_prime_sync_to_backing(struct nicodc_device *ndev,
					 struct nicodc_gem_object *gobj,
					 struct drm_plane_state *old_state,
					 struct drm_plane_state *new_state,
					 unsigned int plane_idx,
					 size_t plane_offset,
					 u32 pitch, u32 height, u8 cpp)
{
	struct dma_buf *dmabuf;
	size_t full_len = (size_t)height * pitch;
	ktime_t t0, t1, t2;
	int ret;

	if (!gobj->base.import_attach || !full_len)
		return;

	/* Direct System Memory zero-copy PRIME scanout requires no copy */
	if (gobj->prime_zero_copy)
		return;

	/* Fast path: Hardware SG Pull DMA (Host -> Local VRAM, 0% CPU copy) */
	if (nicodc_prime_sync_pull_dma(ndev, gobj, old_state, new_state,
				       plane_idx, plane_offset,
				       pitch, height, cpp))
		return;

	dmabuf = gobj->base.import_attach->dmabuf;
	if (!dmabuf)
		return;

	mutex_lock(&gobj->sync_lock);

	if (!gobj->prime_mapped) {
		ret = dma_buf_vmap_unlocked(dmabuf, &gobj->prime_map);
		if (ret) {
			dev_warn_ratelimited(ndev->dev,
					     "PRIME dma_buf_vmap_unlocked failed: %d\n",
					     ret);
			mutex_unlock(&gobj->sync_lock);
			return;
		}
		gobj->prime_mapped = true;
	}

	t0 = ktime_get();
	ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (ret) {
		dev_warn_ratelimited(ndev->dev,
				     "PRIME dma_buf_begin_cpu_access failed: %d\n",
				     ret);
		mutex_unlock(&gobj->sync_lock);
		return;
	}
	t1 = ktime_get();

	if (plane_idx == 0 && gobj->prime_synced && old_state &&
	    old_state->fb == new_state->fb && new_state->fb_damage_clips) {
		struct drm_atomic_helper_damage_iter iter;
		struct drm_rect clip;

		drm_atomic_helper_damage_iter_init(&iter, old_state, new_state);
		drm_atomic_for_each_plane_damage(&iter, &clip) {
			u32 y1 = max_t(int, 0, clip.y1);
			u32 y2 = min_t(u32, height, max_t(int, 0, clip.y2));
			size_t x_off = ((size_t)max_t(int, 0, clip.x1) * cpp) & ~7UL;
			size_t x_end = min_t(size_t,
					     ALIGN((size_t)max_t(int, 0, clip.x2) * cpp, 8UL),
					     pitch);
			size_t span;

			if (y1 >= y2 || x_off >= x_end)
				continue;
			span = x_end - x_off;
			if (x_off == 0 && span == pitch) {
				nicodc_prime_copy_span(ndev, gobj, &gobj->prime_map,
						       plane_offset + (size_t)y1 * pitch,
						       (size_t)(y2 - y1) * pitch);
			} else {
				u32 y;

				for (y = y1; y < y2; y++) {
					nicodc_prime_copy_span(ndev, gobj, &gobj->prime_map,
							       plane_offset + (size_t)y * pitch + x_off,
							       span);
				}
			}
		}
		ndev->prime_clip_sync_cnt++;
	} else {
		nicodc_prime_copy_span(ndev, gobj, &gobj->prime_map,
				       plane_offset, full_len);
		gobj->prime_synced = true;
	}

	if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT || ndev->direct_vram)
		dma_wmb();
	t2 = ktime_get();

	dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);

	ndev->prime_sync_cnt++;
	WRITE_ONCE(ndev->prime_last_cache_us,
		   (u32)ktime_to_us(ktime_sub(t1, t0)));
	WRITE_ONCE(ndev->prime_last_copy_us,
		   (u32)ktime_to_us(ktime_sub(t2, t1)));
	mutex_unlock(&gobj->sync_lock);
}

static bool nicodc_sgt_is_contiguous(struct sg_table *sgt, dma_addr_t *base_out)
{
	struct scatterlist *sg;
	unsigned int i;
	dma_addr_t expected = 0;
	dma_addr_t base = 0;

	if (!sgt || !sgt->sgl || sgt->nents == 0)
		return false;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t addr = sg_dma_address(sg);
		unsigned int len = sg_dma_len(sg);

		if (i == 0) {
			base = addr;
			expected = addr + len;
		} else {
			if (addr != expected)
				return false;
			expected += len;
		}
	}

	/* Hardware AXI4 scanout master supports 48-bit, 16-byte aligned addresses */
	if (((u64)base & 0xFu) || ((u64)base >> 48))
		return false;

	*base_out = base;
	return true;
}

static const struct vm_operations_struct nicodc_gem_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static void nicodc_gem_free_object(struct drm_gem_object *obj)
{
	struct nicodc_gem_object *gobj = to_nicodc_gem(obj);
	struct nicodc_device *ndev = to_nicodc_dev(obj->dev);

	if (gobj->mem_mode == NICODC_MEM_LOCAL_VRAM) {
		mutex_lock(&ndev->vram_lock);
		if (drm_mm_node_allocated(&gobj->vram_node)) {
			ndev->vram_used -= gobj->vram_node.size;
			ndev->gem_obj_count--;
			drm_mm_remove_node(&gobj->vram_node);
		}
		mutex_unlock(&ndev->vram_lock);
	} else {
		mutex_lock(&ndev->vram_lock);
		if (ndev->sys_gem_count)
			ndev->sys_gem_count--;
		mutex_unlock(&ndev->vram_lock);
		if (gobj->dma_vaddr)
			dma_free_wc(ndev->dev, obj->size, gobj->dma_vaddr,
				    gobj->dma_addr);
	}

	if (obj->import_attach) {
		if (gobj->prime_mapped && obj->import_attach->dmabuf) {
			dma_buf_vunmap_unlocked(obj->import_attach->dmabuf,
						&gobj->prime_map);
			gobj->prime_mapped = false;
		}
		drm_prime_gem_destroy(obj, gobj->sgt);
	}
	vfree(gobj->vram_mirror);
	vfree(gobj->shadow);
	mutex_destroy(&gobj->sync_lock);
	drm_gem_object_release(obj);
	kfree(gobj);
}

static int nicodc_gem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct nicodc_gem_object *gobj = to_nicodc_gem(obj);
	struct nicodc_device *ndev = to_nicodc_dev(obj->dev);
	unsigned long size = vma->vm_end - vma->vm_start;
	u64 offset;

	if (obj->import_attach)
		return -EOPNOTSUPP;

	if (vma->vm_pgoff < drm_vma_node_start(&obj->vma_node))
		return -EINVAL;
	vma->vm_pgoff -= drm_vma_node_start(&obj->vma_node);
	offset = (u64)vma->vm_pgoff << PAGE_SHIFT;

	if (offset > obj->size || size > obj->size - offset)
		return -EINVAL;

	vma->vm_ops = &nicodc_gem_vm_ops;

	if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT) {
		if (!gobj->dma_vaddr)
			return -ENOMEM;
		return dma_mmap_wc(ndev->dev, vma, gobj->dma_vaddr,
				   gobj->dma_addr, obj->size);
	}

	if (ndev->direct_vram) {
		unsigned long pfn = (ndev->vram_base + gobj->vram_offset + offset) >> PAGE_SHIFT;

		vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
		vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
		return remap_pfn_range(vma, vma->vm_start, pfn, size, vma->vm_page_prot);
	}

	if (!gobj->shadow)
		return -ENOMEM;

	vm_flags_clear(vma, VM_IO | VM_PFNMAP);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = vm_get_page_prot(vma->vm_flags);

	return remap_vmalloc_range(vma, gobj->shadow, vma->vm_pgoff);
}

static struct sg_table *nicodc_gem_get_sg_table(struct drm_gem_object *obj)
{
	struct nicodc_gem_object *gobj = to_nicodc_gem(obj);
	struct nicodc_device *ndev = to_nicodc_dev(obj->dev);
	struct sg_table *sgt;
	int ret;

	if (gobj->mem_mode != NICODC_MEM_SYS_DIRECT || !gobj->dma_vaddr)
		return ERR_PTR(-EOPNOTSUPP);

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = dma_get_sgtable(ndev->dev, sgt, gobj->dma_vaddr,
			      gobj->dma_addr, obj->size);
	if (ret < 0) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	return sgt;
}

static int nicodc_gem_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct nicodc_gem_object *gobj = to_nicodc_gem(obj);

	if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT && gobj->dma_vaddr) {
		iosys_map_set_vaddr(map, gobj->dma_vaddr);
		return 0;
	}
	return -EOPNOTSUPP;
}

static void nicodc_gem_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	iosys_map_clear(map);
}

static const struct drm_gem_object_funcs nicodc_gem_funcs = {
	.free = nicodc_gem_free_object,
	.mmap = nicodc_gem_mmap,
	.get_sg_table = nicodc_gem_get_sg_table,
	.vmap = nicodc_gem_vmap,
	.vunmap = nicodc_gem_vunmap,
	.vm_ops = &nicodc_gem_vm_ops,
};

static struct nicodc_gem_object *nicodc_gem_create(struct nicodc_device *ndev,
						   size_t size)
{
	struct nicodc_gem_object *gobj;
	enum nicodc_mem_mode mode = READ_ONCE(ndev->mem_mode);
	size_t aligned_size;
	int ret;

	if (!size)
		return ERR_PTR(-EINVAL);

	aligned_size = ALIGN(size, (mode == NICODC_MEM_SYS_DIRECT) ?
			     PAGE_SIZE : NICODC_VRAM_ALIGN);
	if (aligned_size < size)
		return ERR_PTR(-ENOMEM);

	gobj = kzalloc(sizeof(*gobj), GFP_KERNEL);
	if (!gobj)
		return ERR_PTR(-ENOMEM);

	gobj->mem_mode = mode;
	mutex_init(&gobj->sync_lock);

	if (mode == NICODC_MEM_SYS_DIRECT) {
		gobj->dma_vaddr = dma_alloc_wc(ndev->dev, aligned_size,
					       &gobj->dma_addr, GFP_KERNEL);
		if (!gobj->dma_vaddr) {
			mutex_destroy(&gobj->sync_lock);
			kfree(gobj);
			return ERR_PTR(-ENOMEM);
		}
		if ((u64)gobj->dma_addr >> 48) {
			dma_free_wc(ndev->dev, aligned_size,
				    gobj->dma_vaddr, gobj->dma_addr);
			mutex_destroy(&gobj->sync_lock);
			kfree(gobj);
			return ERR_PTR(-ERANGE);
		}
		memset(gobj->dma_vaddr, 0, aligned_size);
		mutex_lock(&ndev->vram_lock);
		ndev->sys_gem_count++;
		mutex_unlock(&ndev->vram_lock);
	} else {
		if (!ndev->vram_available || aligned_size > ndev->vram_size) {
			mutex_destroy(&gobj->sync_lock);
			kfree(gobj);
			return ERR_PTR(-ENOMEM);
		}

		if (!ndev->direct_vram) {
			gobj->shadow = vmalloc_user(aligned_size);
			if (!gobj->shadow) {
				mutex_destroy(&gobj->sync_lock);
				kfree(gobj);
				return ERR_PTR(-ENOMEM);
			}
			gobj->vram_mirror = vzalloc(aligned_size);
			if (!gobj->vram_mirror) {
				vfree(gobj->shadow);
				mutex_destroy(&gobj->sync_lock);
				kfree(gobj);
				return ERR_PTR(-ENOMEM);
			}
		}

		mutex_lock(&ndev->vram_lock);
		ret = drm_mm_insert_node_generic(&ndev->vram_mm, &gobj->vram_node,
						 aligned_size, NICODC_VRAM_ALIGN, 0,
						 DRM_MM_INSERT_BEST);
		if (!ret) {
			gobj->vram_offset = gobj->vram_node.start;
			ndev->vram_used += aligned_size;
			ndev->gem_obj_count++;
		}
		mutex_unlock(&ndev->vram_lock);
		if (ret) {
			mutex_destroy(&gobj->sync_lock);
			vfree(gobj->vram_mirror);
			vfree(gobj->shadow);
			kfree(gobj);
			return ERR_PTR(ret);
		}

		if (ndev->direct_vram && ndev->vram_vaddr)
			memset_io(ndev->vram_vaddr + gobj->vram_offset, 0,
				  aligned_size);
	}

	gobj->base.funcs = &nicodc_gem_funcs;
	drm_gem_private_object_init(&ndev->drm, &gobj->base, aligned_size);
	return gobj;
}

static struct drm_gem_object *
nicodc_gem_prime_import_sg_table(struct drm_device *dev,
				 struct dma_buf_attachment *attach,
				 struct sg_table *sgt)
{
	struct nicodc_device *ndev = to_nicodc_dev(dev);
	struct nicodc_gem_object *gobj;
	dma_addr_t contig_addr = 0;

	/*
	 * Zero-copy Direct System Memory PRIME scanout:
	 * When running in SYS_DIRECT mode and the imported DMA-BUF is physically
	 * or IOMMU-contiguous, scan out directly from its DMA address without
	 * allocating any staging buffer or copying pixels.
	 */
	if (READ_ONCE(ndev->mem_mode) == NICODC_MEM_SYS_DIRECT &&
	    nicodc_sgt_is_contiguous(sgt, &contig_addr)) {
		gobj = kzalloc(sizeof(*gobj), GFP_KERNEL);
		if (!gobj)
			return ERR_PTR(-ENOMEM);

		gobj->mem_mode = NICODC_MEM_SYS_DIRECT;
		gobj->dma_addr = contig_addr;
		gobj->prime_zero_copy = true;
		gobj->sgt = sgt;
		gobj->prime_synced = true;
		mutex_init(&gobj->sync_lock);

		gobj->base.funcs = &nicodc_gem_funcs;
		drm_gem_private_object_init(&ndev->drm, &gobj->base,
					    ALIGN(attach->dmabuf->size, PAGE_SIZE));

		mutex_lock(&ndev->vram_lock);
		ndev->sys_gem_count++;
		mutex_unlock(&ndev->vram_lock);

		ndev->prime_import_cnt++;
		ndev->prime_zerocopy_cnt++;
		return &gobj->base;
	}

	/* Local VRAM (via SG Pull DMA or WC copy) or non-contiguous SYS_DIRECT staging */
	gobj = nicodc_gem_create(ndev, attach->dmabuf->size);
	if (IS_ERR(gobj))
		return ERR_CAST(gobj);

	gobj->sgt = sgt;
	gobj->prime_synced = false;
	ndev->prime_import_cnt++;
	return &gobj->base;
}

static int nicodc_dumb_create(struct drm_file *file, struct drm_device *dev,
			      struct drm_mode_create_dumb *args)
{
	struct nicodc_device *ndev = to_nicodc_dev(dev);
	struct nicodc_gem_object *gobj;
	u32 size_align = (READ_ONCE(ndev->mem_mode) == NICODC_MEM_SYS_DIRECT) ?
			 PAGE_SIZE : NICODC_VRAM_ALIGN;
	int ret;

	ret = nicodc_size_dumb(dev, args, NICODC_PITCH_ALIGN, size_align);
	if (ret)
		return ret;

	gobj = nicodc_gem_create(ndev, args->size);
	if (IS_ERR(gobj))
		return PTR_ERR(gobj);

	ret = drm_gem_handle_create(file, &gobj->base, &args->handle);
	drm_gem_object_put(&gobj->base);
	return ret;
}

static void nicodc_vram_mm_release(struct drm_device *dev, void *res)
{
	struct nicodc_device *ndev = to_nicodc_dev(dev);

	mutex_lock(&ndev->vram_lock);
	if (ndev->vram_available)
		drm_mm_takedown(&ndev->vram_mm);
	mutex_unlock(&ndev->vram_lock);
}

/* ========================================================================= */
/* Hardware Helpers: Scaler Coefficients, YUV BT.709 CSC, Format Mapping     */
/* ========================================================================= */

static void nicodc_program_default_scaler_coeffs(struct nicodc_device *ndev)
{
	u32 phase, tap;

	if (!ndev->caps.has_yuv_scaler || ndev->caps.num_planes < 3)
		return;

	/* Horizontal: axis = 0, 64 phases x 8 taps */
	nicodc_write32(ndev, NICODC_PLANE2_SCALER_COEFF_IDX,
		       NICODC_PLANE2_SCALER_COEFF_IDX_AUTO_INC_MASK);
	for (phase = 0; phase < 64; phase++) {
		u16 w1 = (u16)(phase * 16u);
		u16 w0 = (u16)(1024u - w1);

		for (tap = 0; tap < 8; tap++) {
			u32 val = 0;

			if (tap == 3)
				val = w0;
			else if (tap == 4)
				val = w1;
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_COEFF_DATA, val);
		}
	}

	/* Vertical: axis = 1, 64 phases x 4 taps */
	nicodc_write32(ndev, NICODC_PLANE2_SCALER_COEFF_IDX,
		       NICODC_PLANE2_SCALER_COEFF_IDX_AXIS_MASK |
		       NICODC_PLANE2_SCALER_COEFF_IDX_AUTO_INC_MASK);
	for (phase = 0; phase < 64; phase++) {
		u16 w1 = (u16)(phase * 16u);
		u16 w0 = (u16)(1024u - w1);

		for (tap = 0; tap < 4; tap++) {
			u32 val = 0;

			if (tap == 1)
				val = w0;
			else if (tap == 2)
				val = w1;
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_COEFF_DATA, val);
		}
	}
}

static void nicodc_program_bt709_csc(struct nicodc_device *ndev, u32 pbase)
{
	static const s16 bt709_coeff[9] = {
		4787,     0,  7371,
		4787,  -877, -2191,
		4787,  8684,     0,
	};
	static const s16 bt709_offset[3] = {
		-256, -2048, -2048,
	};
	unsigned int i;

	for (i = 0; i < 9; i++)
		nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_CSC_COEFF0 + i * 4u,
			       (u16)bt709_coeff[i]);
	for (i = 0; i < 3; i++)
		nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_CSC_OFFSET0 + i * 4u,
			       (u16)bt709_offset[i]);
}

static int nicodc_drm_fourcc_to_hw(u32 fourcc, u32 *hw_fmt, bool *is_yuv)
{
	*is_yuv = false;
	switch (fourcc) {
	case DRM_FORMAT_XRGB8888:
		*hw_fmt = NICODC_PIXEL_FORMAT_XRGB8888;
		return 0;
	case DRM_FORMAT_ARGB8888:
		*hw_fmt = NICODC_PIXEL_FORMAT_ARGB8888;
		return 0;
	case DRM_FORMAT_XBGR8888:
		*hw_fmt = NICODC_PIXEL_FORMAT_XBGR8888;
		return 0;
	case DRM_FORMAT_ABGR8888:
		*hw_fmt = NICODC_PIXEL_FORMAT_ABGR8888;
		return 0;
	case DRM_FORMAT_RGB565:
		*hw_fmt = NICODC_PIXEL_FORMAT_RGB565;
		return 0;
	case DRM_FORMAT_XRGB2101010:
		*hw_fmt = NICODC_PIXEL_FORMAT_XRGB2101010;
		return 0;
	case DRM_FORMAT_ARGB2101010:
		*hw_fmt = NICODC_PIXEL_FORMAT_ARGB2101010;
		return 0;
	case DRM_FORMAT_NV12:
		*hw_fmt = NICODC_PIXEL_FORMAT_NV12;
		*is_yuv = true;
		return 0;
	case DRM_FORMAT_P010:
		*hw_fmt = NICODC_PIXEL_FORMAT_P010;
		*is_yuv = true;
		return 0;
	default:
		return -EINVAL;
	}
}

static u32 nicodc_blend_mode_to_hw(u16 drm_blend, bool has_alpha)
{
	if (!has_alpha)
		return NICODC_BLEND_MODE_NONE;

	switch (drm_blend) {
	case DRM_MODE_BLEND_COVERAGE:
		return NICODC_BLEND_MODE_COVERAGE;
	case DRM_MODE_BLEND_PIXEL_NONE:
		return NICODC_BLEND_MODE_NONE;
	case DRM_MODE_BLEND_PREMULTI:
	default:
		return NICODC_BLEND_MODE_PREMULTIPLIED;
	}
}

static void nicodc_commit_hw_locked(struct nicodc_device *ndev, bool immediate)
{
	u32 cmd = NICODC_CRTC0_COMMIT_APPLY_MASK;

	ndev->commit_seq++;
	nicodc_write32(ndev, NICODC_CRTC0_COMMIT_SEQ, ndev->commit_seq);
	if (immediate)
		cmd |= NICODC_CRTC0_COMMIT_IMMEDIATE_MASK;
	nicodc_write32(ndev, NICODC_CRTC0_COMMIT, cmd);
}

/* ========================================================================= */
/* Capability-Driven Planes (2 in MPW_BASIC, 4 in FULL)                      */
/* ========================================================================= */

static const u32 nicodc_rgb_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
};

static const u32 nicodc_plane2_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_NV12,
	DRM_FORMAT_P010,
};

static const u32 nicodc_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
};

static const u64 nicodc_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int nicodc_plane_atomic_check(struct drm_plane *plane,
				     nicodc_atomic_state_t *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct nicodc_device *ndev = to_nicodc_dev(plane->dev);
	struct nicodc_plane *nplane = to_nicodc_plane(plane);
	struct drm_crtc_state *crtc_state;
	int min_scale, max_scale;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	if (nplane->hw_idx == 2 && ndev->caps.has_yuv_scaler) {
		min_scale = 1 << 14; /* 0.25 (4x upscale) */
		max_scale = 2 << 16; /* 2.00 (0.5x downscale) */
	} else {
		min_scale = DRM_PLANE_NO_SCALING;
		max_scale = DRM_PLANE_NO_SCALING;
	}

	return drm_atomic_helper_check_plane_state(new_state, crtc_state,
						   min_scale, max_scale,
						   true, true);
}

static void nicodc_plane_atomic_disable(struct drm_plane *plane,
					nicodc_atomic_state_t *state)
{
	struct nicodc_device *ndev = to_nicodc_dev(plane->dev);
	struct nicodc_plane *nplane = to_nicodc_plane(plane);
	u32 pbase = NICODC_PLANE_BASE(nplane->hw_idx);

	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_CTRL, 0);
	if (nplane->hw_idx == 2 && ndev->caps.has_yuv_scaler) {
		nicodc_write32(ndev, NICODC_PLANE2_SCALER_CTRL, 0);
		nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_X, 0x00010000u);
		nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_Y, 0x00010000u);
	}
}

static void nicodc_plane_atomic_update(struct drm_plane *plane,
				       nicodc_atomic_state_t *state)
{
	struct drm_plane_state *old_state =
		drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct nicodc_device *ndev = to_nicodc_dev(plane->dev);
	struct nicodc_plane *nplane = to_nicodc_plane(plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_gem_object *obj0, *obj1;
	struct nicodc_gem_object *gobj0, *gobj1;
	u32 pbase = NICODC_PLANE_BASE(nplane->hw_idx);
	u32 hw_fmt = 0, ctrl = NICODC_PLANE0_CTRL_ENABLE_MASK;
	u32 src_w, src_h, dst_w, dst_h;
	s16 dst_x, dst_y;
	u64 addr0, addr1 = 0;
	u32 pitch0, pitch1 = 0;
	u32 alpha8, blend_hw, zpos;
	bool is_yuv = false;

	if (!fb || !new_state->visible) {
		nicodc_plane_atomic_disable(plane, state);
		return;
	}

	if (nicodc_drm_fourcc_to_hw(fb->format->format, &hw_fmt, &is_yuv)) {
		nicodc_plane_atomic_disable(plane, state);
		return;
	}

	obj0 = drm_gem_fb_get_obj(fb, 0);
	if (!obj0) {
		nicodc_plane_atomic_disable(plane, state);
		return;
	}
	gobj0 = to_nicodc_gem(obj0);
	addr0 = nicodc_gem_scanout_addr(gobj0) + fb->offsets[0];
	pitch0 = fb->pitches[0];
	nicodc_prime_sync_to_backing(ndev, gobj0, old_state, new_state, 0,
				     fb->offsets[0], pitch0, fb->height,
				     fb->format->cpp[0]);
	nicodc_gem_sync_to_vram(ndev, gobj0, fb->offsets[0],
				(size_t)fb->height * pitch0);

	if (is_yuv) {
		obj1 = drm_gem_fb_get_obj(fb, 1);
		if (!obj1) {
			nicodc_plane_atomic_disable(plane, state);
			return;
		}
		gobj1 = to_nicodc_gem(obj1);
		addr1 = nicodc_gem_scanout_addr(gobj1) + fb->offsets[1];
		pitch1 = fb->pitches[1];
		nicodc_prime_sync_to_backing(ndev, gobj1, old_state, new_state, 1,
					     fb->offsets[1], pitch1,
					     (fb->height + 1) >> 1,
					     fb->format->cpp[1]);
		nicodc_gem_sync_to_vram(ndev, gobj1, fb->offsets[1],
					(size_t)((fb->height + 1) >> 1) * pitch1);
	}

	{
		u32 sx = new_state->src.x1 >> 16;
		u32 sy = new_state->src.y1 >> 16;

		if (is_yuv) {
			sx &= ~1u;
			sy &= ~1u;
			addr1 += (u64)(sy >> 1) * pitch1 +
				 (u64)(sx >> 1) * fb->format->cpp[1];
		}
		addr0 += (u64)sy * pitch0 + (u64)sx * fb->format->cpp[0];

		src_w = drm_rect_width(&new_state->src) >> 16;
		src_h = drm_rect_height(&new_state->src) >> 16;
		dst_x = (s16)new_state->dst.x1;
		dst_y = (s16)new_state->dst.y1;
		dst_w = drm_rect_width(&new_state->dst);
		dst_h = drm_rect_height(&new_state->dst);
	}

	if (!src_w || !src_h || !dst_w || !dst_h) {
		nicodc_plane_atomic_disable(plane, state);
		return;
	}

	/* Ensure hardware memory route matches this plane's BO backing */
	if (ndev->has_mem_route && nplane->hw_idx == 0)
		nicodc_apply_mem_route(ndev, gobj0->mem_mode);

	if (is_yuv) {
		ctrl |= NICODC_PLANE0_CTRL_CSC_EN_MASK;
		nicodc_program_bt709_csc(ndev, pbase);
	}

	if (nplane->hw_idx == 2 && ndev->caps.has_yuv_scaler) {
		if (src_w != dst_w || src_h != dst_h) {
			u32 sc_ctrl = 0;
			u32 step_x = 0x00010000u;
			u32 step_y = 0x00010000u;

			ctrl |= NICODC_PLANE0_CTRL_SCALER_EN_MASK;
			if (src_w != dst_w) {
				sc_ctrl |= NICODC_PLANE2_SCALER_CTRL_H_EN_MASK;
				step_x = (u32)div64_u64((u64)src_w << 16, dst_w);
				if (step_x > NICODC_PLANE2_SCALER_STEP_X_STEP_MASK)
					step_x = NICODC_PLANE2_SCALER_STEP_X_STEP_MASK;
			}
			if (src_h != dst_h) {
				sc_ctrl |= NICODC_PLANE2_SCALER_CTRL_V_EN_MASK;
				step_y = (u32)div64_u64((u64)src_h << 16, dst_h);
				if (step_y > NICODC_PLANE2_SCALER_STEP_Y_STEP_MASK)
					step_y = NICODC_PLANE2_SCALER_STEP_Y_STEP_MASK;
			}

			nicodc_write32(ndev, NICODC_PLANE2_SCALER_CTRL, sc_ctrl);
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_X, step_x);
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_Y, step_y);
		} else {
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_CTRL, 0);
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_X, 0x00010000u);
			nicodc_write32(ndev, NICODC_PLANE2_SCALER_STEP_Y, 0x00010000u);
		}
	}

	alpha8 = new_state->alpha >> 8;
	blend_hw = nicodc_blend_mode_to_hw(new_state->pixel_blend_mode,
					   fb->format->has_alpha);
	zpos = new_state->zpos & NICODC_PLANE0_ZPOS_ZPOS_MASK;

	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FORMAT, hw_fmt);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_MODIFIER,
		       NICODC_MODIFIER_LINEAR);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_SRC_SIZE,
		       (src_h << 16) | (src_w & 0xFFFFu));
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_DST_POS,
		       ((u32)(u16)dst_y << 16) | (u16)dst_x);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_DST_SIZE,
		       (dst_h << 16) | (dst_w & 0xFFFFu));
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_ZPOS, zpos);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_ALPHA, alpha8);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_BLEND_MODE, blend_hw);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_ADDR0_LO,
		       lower_32_bits(addr0));
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_ADDR0_HI,
		       upper_32_bits(addr0) & 0xFFFFu);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_PITCH0,
		       pitch0 & 0xFFFFu);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_ADDR1_LO,
		       lower_32_bits(addr1));
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_ADDR1_HI,
		       upper_32_bits(addr1) & 0xFFFFu);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_FB_PITCH1,
		       pitch1 & 0xFFFFu);
	nicodc_write32(ndev, pbase + NICODC_PLANE_OFF_CTRL, ctrl);
}

static bool nicodc_plane_format_mod_supported(struct drm_plane *plane,
					      u32 format, u64 modifier)
{
	return modifier == DRM_FORMAT_MOD_LINEAR;
}

static const struct drm_plane_helper_funcs nicodc_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = nicodc_plane_atomic_check,
	.atomic_update = nicodc_plane_atomic_update,
	.atomic_disable = nicodc_plane_atomic_disable,
};

static const struct drm_plane_funcs nicodc_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = nicodc_plane_format_mod_supported,
};

static int nicodc_init_planes(struct nicodc_device *ndev)
{
	unsigned int num_planes = ndev->caps.num_planes;
	unsigned int i;
	int ret;

	for (i = 0; i < num_planes; i++) {
		struct nicodc_plane *nplane = &ndev->planes[i];
		enum drm_plane_type type;
		const u32 *fmts;
		unsigned int nfmts;
		unsigned int blend_caps;

		nplane->hw_idx = i;
		if (i == 0) {
			type = DRM_PLANE_TYPE_PRIMARY;
			fmts = nicodc_rgb_formats;
			nfmts = ARRAY_SIZE(nicodc_rgb_formats);
		} else if (i == num_planes - 1) {
			/* MPW_BASIC: P1 is Cursor; FULL: P3 is Cursor */
			type = DRM_PLANE_TYPE_CURSOR;
			fmts = nicodc_cursor_formats;
			nfmts = ARRAY_SIZE(nicodc_cursor_formats);
		} else if (i == 2 && ndev->caps.has_yuv_scaler) {
			type = DRM_PLANE_TYPE_OVERLAY;
			fmts = nicodc_plane2_formats;
			nfmts = ARRAY_SIZE(nicodc_plane2_formats);
		} else {
			type = DRM_PLANE_TYPE_OVERLAY;
			fmts = nicodc_rgb_formats;
			nfmts = ARRAY_SIZE(nicodc_rgb_formats);
		}

		ret = drm_universal_plane_init(&ndev->drm, &nplane->base,
					       BIT(0), &nicodc_plane_funcs,
					       fmts, nfmts,
					       nicodc_format_modifiers,
					       type, "nicodc-plane%u", i);
		if (ret)
			return ret;

		drm_plane_helper_add(&nplane->base, &nicodc_plane_helper_funcs);

		ret = drm_plane_create_zpos_property(&nplane->base, i, 0,
						     num_planes - 1);
		if (ret)
			return ret;

		ret = drm_plane_create_alpha_property(&nplane->base);
		if (ret)
			return ret;

		blend_caps = BIT(DRM_MODE_BLEND_PREMULTI) |
			     BIT(DRM_MODE_BLEND_COVERAGE) |
			     BIT(DRM_MODE_BLEND_PIXEL_NONE);
		ret = drm_plane_create_blend_mode_property(&nplane->base,
							   blend_caps);
		if (ret)
			return ret;

		drm_plane_enable_fb_damage_clips(&nplane->base);
	}

	return 0;
}

/* ========================================================================= */
/* CRTC0                                                                     */
/* ========================================================================= */

static enum drm_mode_status
nicodc_crtc_mode_valid(struct drm_crtc *crtc,
		       const struct drm_display_mode *mode)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);

	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->hdisplay == 0 || mode->vdisplay == 0)
		return MODE_BAD;
	if (mode->hdisplay > NICODC_MAX_WIDTH ||
	    mode->vdisplay > NICODC_MAX_HEIGHT)
		return MODE_BAD;
	if (ndev->has_cru) {
		struct nicodc_cru_pll_cfg cfg;

		/* ICS55 PPC=1 max pixel clock <= 165 MHz (1080p60 = 148.5 MHz) */
		if (ndev->caps.ppc == 1 && mode->clock > 165000)
			return MODE_CLOCK_HIGH;
		if (nicodc_cru_calc_pix_pll(ndev->ref_clk_hz,
					    (u64)mode->clock * 1000ULL, &cfg))
			return MODE_CLOCK_RANGE;
	}
	return MODE_OK;
}

static void nicodc_crtc_atomic_enable(struct drm_crtc *crtc,
				      nicodc_atomic_state_t *state)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	u32 h_active, h_fp, h_sync, h_bp;
	u32 v_active, v_fp, v_sync, v_bp;
	u32 polarity, oversample, ctrl;

	h_active = mode->hdisplay;
	h_fp = mode->hsync_start - mode->hdisplay;
	h_sync = mode->hsync_end - mode->hsync_start;
	h_bp = mode->htotal - mode->hsync_end;

	v_active = mode->vdisplay;
	v_fp = mode->vsync_start - mode->vdisplay;
	v_sync = mode->vsync_end - mode->vsync_start;
	v_bp = mode->vtotal - mode->vsync_end;

	polarity = NICODC_CRTC0_POLARITY_DE_POL_MASK;
	if (mode->flags & DRM_MODE_FLAG_PHSYNC)
		polarity |= NICODC_CRTC0_POLARITY_HSYNC_POL_MASK;
	if (mode->flags & DRM_MODE_FLAG_PVSYNC)
		polarity |= NICODC_CRTC0_POLARITY_VSYNC_POL_MASK;

	oversample = (mode->clock <= 85000) ? NICODC_OVERSAMPLE_FACTOR_X2
					    : NICODC_OVERSAMPLE_FACTOR_X1;

	mutex_lock(&ndev->hw_lock);

	/* Dynamic ICS55 CRU Pixel PLL / external pixclk programming */
	nicodc_cru_set_pix_clk(ndev, (u64)mode->clock * 1000ULL);
	nicodc_program_dpi_ctrl(ndev, true);

	nicodc_write32(ndev, NICODC_CRTC0_H_ACTIVE, h_active);
	nicodc_write32(ndev, NICODC_CRTC0_H_FP, h_fp);
	nicodc_write32(ndev, NICODC_CRTC0_H_SYNC, h_sync);
	nicodc_write32(ndev, NICODC_CRTC0_H_BP, h_bp);

	nicodc_write32(ndev, NICODC_CRTC0_V_ACTIVE, v_active);
	nicodc_write32(ndev, NICODC_CRTC0_V_FP, v_fp);
	nicodc_write32(ndev, NICODC_CRTC0_V_SYNC, v_sync);
	nicodc_write32(ndev, NICODC_CRTC0_V_BP, v_bp);

	nicodc_write32(ndev, NICODC_CRTC0_POLARITY, polarity);
	nicodc_write32(ndev, NICODC_CRTC0_BG_COLOR, 0x00000000u);
	nicodc_write32(ndev, NICODC_CRTC0_CRC_CTRL,
		       (nicodc_enable_crc && ndev->caps.has_crc) ?
		       NICODC_CRTC0_CRC_CTRL_ENABLE_MASK : 0u);
	if (ndev->caps.has_qsfp_phy)
		nicodc_write32(ndev, NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG, oversample);

	/* MS1768 FPGA Shell fallback-bars handoff (skipped on ICS55 ASIC) */
	if (ndev->has_shell_csr) {
		u32 shell_ctrl = nicodc_read32(ndev, NICODC_SHELL_CTRL);

		shell_ctrl &= ~(NICODC_SHELL_CTRL_I2C_REINIT_PULSE |
				NICODC_SHELL_CTRL_FORCE_MODE_OVERRIDE |
				NICODC_SHELL_CTRL_FALLBACK_MODE_MASK);
		if (!ndev->fallback_forced)
			shell_ctrl &= ~NICODC_SHELL_CTRL_FORCE_FALLBACK_BARS;
		if (h_active > 1280 && oversample == NICODC_OVERSAMPLE_FACTOR_X2) {
			shell_ctrl |= NICODC_SHELL_CTRL_FORCE_MODE_OVERRIDE |
				      (NICODC_SHELL_CTRL_FALLBACK_MODE_1080P30 <<
				       NICODC_SHELL_CTRL_FALLBACK_MODE_SHIFT);
		}
		nicodc_write32(ndev, NICODC_SHELL_CTRL, shell_ctrl);
	}

	ctrl = NICODC_CRTC0_CTRL_ENABLE_MASK |
	       (NICODC_OUT_BPC_BPC8 << NICODC_CRTC0_CTRL_OUT_BPC_SHIFT);
	if (ndev->wb_pending)
		ctrl |= NICODC_CRTC0_CTRL_WRITEBACK_EN_MASK;

	ndev->crtc_ctrl_shadow = ctrl;
	ndev->crtc_enabled = true;
	nicodc_write32(ndev, NICODC_CRTC0_CTRL, ctrl);

	mutex_unlock(&ndev->hw_lock);

	drm_crtc_vblank_on(crtc);
}

static void nicodc_crtc_atomic_disable(struct drm_crtc *crtc,
				       nicodc_atomic_state_t *state)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);
	struct drm_pending_vblank_event *event;
	unsigned long flags;
	u32 status;

	drm_crtc_vblank_off(crtc);

	mutex_lock(&ndev->hw_lock);
	ndev->crtc_ctrl_shadow = 0;
	ndev->crtc_enabled = false;
	nicodc_write32(ndev, NICODC_CRTC0_CTRL, 0);

	status = nicodc_read32(ndev, NICODC_CRTC0_STATUS);
	if (status & NICODC_CRTC0_STATUS_SCANOUT_ACTIVE_MASK) {
		nicodc_commit_hw_locked(ndev, false);
		if (readl_poll_timeout(ndev->mmio + NICODC_CRTC0_STATUS,
				       status,
				       !(status & NICODC_CRTC0_STATUS_SCANOUT_ACTIVE_MASK),
				       500, 100000)) {
			dev_warn(ndev->dev,
				 "CRTC0 disable wait timed out (status=0x%08x); soft-resetting core\n",
				 status);
			nicodc_commit_hw_locked(ndev, true);
			nicodc_write32(ndev, NICODC_GLOBAL_SOFT_RESET,
				       NICODC_GLOBAL_SOFT_RESET_CORE_RST_MASK);
			udelay(10);
			nicodc_write32(ndev, NICODC_GLOBAL_SOFT_RESET, 0);
			nicodc_program_default_scaler_coeffs(ndev);
			nicodc_program_clkgate(ndev);
		}
	} else {
		nicodc_commit_hw_locked(ndev, true);
	}

	nicodc_program_dpi_ctrl(ndev, false);

	if (ndev->has_shell_csr) {
		u32 sctrl = nicodc_read32(ndev, NICODC_SHELL_CTRL);

		sctrl &= ~(NICODC_SHELL_CTRL_I2C_REINIT_PULSE |
			   NICODC_SHELL_CTRL_FORCE_MODE_OVERRIDE |
			   NICODC_SHELL_CTRL_FALLBACK_MODE_MASK);
		nicodc_write32(ndev, NICODC_SHELL_CTRL, sctrl);
	}
	mutex_unlock(&ndev->hw_lock);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = crtc->state->event;
	crtc->state->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void nicodc_crtc_atomic_flush(struct drm_crtc *crtc,
				     nicodc_atomic_state_t *state)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);
	struct drm_crtc_state *old_state =
		drm_atomic_get_old_crtc_state(state, crtc);
	struct drm_crtc_state *new_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_pending_vblank_event *event;
	unsigned long flags;
	bool immediate;
	u32 status, target_seq, active_seq;

	if (!new_state->active)
		return;

	mutex_lock(&ndev->hw_lock);
	if (ndev->wb_pending) {
		ndev->crtc_ctrl_shadow |= NICODC_CRTC0_CTRL_WRITEBACK_EN_MASK;
		nicodc_write32(ndev, NICODC_CRTC0_CTRL, ndev->crtc_ctrl_shadow);
	}
	status = nicodc_read32(ndev, NICODC_CRTC0_STATUS);
	immediate = (!old_state->active || drm_atomic_crtc_needs_modeset(new_state)) &&
		    !(status & NICODC_CRTC0_STATUS_SCANOUT_ACTIVE_MASK);
	nicodc_commit_hw_locked(ndev, immediate);
	target_seq = ndev->commit_seq;
	mutex_unlock(&ndev->hw_lock);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = crtc->state->event;
	crtc->state->event = NULL;
	if (event) {
		if (ndev->irq_enabled && drm_crtc_vblank_get(crtc) == 0) {
			drm_crtc_arm_vblank_event(crtc, event);
			spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
			return;
		}
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

		readl_poll_timeout(ndev->mmio + NICODC_CRTC0_ACTIVE_SEQ,
				   active_seq, active_seq == target_seq,
				   500, 35000);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		return;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static int nicodc_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);
	u32 en;

	if (!ndev->irq_enabled)
		return 0;

	en = nicodc_read32(ndev, NICODC_GLOBAL_IRQ_ENABLE);
	en |= NICODC_GLOBAL_IRQ_ENABLE_VBLANK_MASK;
	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_ENABLE, en);
	return 0;
}

static void nicodc_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct nicodc_device *ndev = to_nicodc_dev(crtc->dev);
	u32 en;

	if (!ndev->irq_enabled)
		return;

	en = nicodc_read32(ndev, NICODC_GLOBAL_IRQ_ENABLE);
	en &= ~NICODC_GLOBAL_IRQ_ENABLE_VBLANK_MASK;
	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_ENABLE, en);
}

static const struct drm_crtc_helper_funcs nicodc_crtc_helper_funcs = {
	.mode_valid = nicodc_crtc_mode_valid,
	.atomic_enable = nicodc_crtc_atomic_enable,
	.atomic_disable = nicodc_crtc_atomic_disable,
	.atomic_flush = nicodc_crtc_atomic_flush,
};

static const struct drm_crtc_funcs nicodc_crtc_funcs = {
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = nicodc_crtc_enable_vblank,
	.disable_vblank = nicodc_crtc_disable_vblank,
};

/* ========================================================================= */
/* Display Connector & Encoder (DVI-D / DPI + EDID via PHY_I2C + Bridge)     */
/* ========================================================================= */

struct nicodc_mode_desc {
	u32 clock;
	u16 hdisplay, hsync_start, hsync_end, htotal;
	u16 vdisplay, vsync_start, vsync_end, vtotal;
	u32 flags;
	bool preferred;
	bool asic_cru_only;
};

static const struct nicodc_mode_desc nicodc_builtin_modes[] = {
	/* 1920x1080 @ 60 Hz (CEA-861 VIC 16, 148.5 MHz) */
	{
		.clock = 148500,
		.hdisplay = 1920, .hsync_start = 2008, .hsync_end = 2052, .htotal = 2200,
		.vdisplay = 1080, .vsync_start = 1084, .vsync_end = 1089, .vtotal = 1125,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
		.preferred = true,
	},
	/* 1280x720 @ 60 Hz (CEA-861 VIC 4, 74.25 MHz) */
	{
		.clock = 74250,
		.hdisplay = 1280, .hsync_start = 1390, .hsync_end = 1430, .htotal = 1650,
		.vdisplay = 720,  .vsync_start = 725,  .vsync_end = 730,  .vtotal = 750,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
	},
	/* 1920x1080 @ 30 Hz (CEA-861 VIC 34, 74.25 MHz) */
	{
		.clock = 74250,
		.hdisplay = 1920, .hsync_start = 2008, .hsync_end = 2052, .htotal = 2200,
		.vdisplay = 1080, .vsync_start = 1084, .vsync_end = 1089, .vtotal = 1125,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
	},
	/* 1600x900 @ 60 Hz (VESA DMT, 108.0 MHz, dynamic CRU PLL) */
	{
		.clock = 108000,
		.hdisplay = 1600, .hsync_start = 1624, .hsync_end = 1704, .htotal = 1800,
		.vdisplay = 900,  .vsync_start = 901,  .vsync_end = 904,  .vtotal = 1000,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
		.asic_cru_only = true,
	},
	/* 800x600 @ 60 Hz (VESA DMT, 40.0 MHz, dynamic CRU PLL) */
	{
		.clock = 40000,
		.hdisplay = 800,  .hsync_start = 840,  .hsync_end = 968,  .htotal = 1056,
		.vdisplay = 600,  .vsync_start = 601,  .vsync_end = 605,  .vtotal = 628,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
		.asic_cru_only = true,
	},
	/* 640x480 @ 60 Hz (VESA DMT, 25.175 MHz, dynamic CRU PLL) */
	{
		.clock = 25175,
		.hdisplay = 640,  .hsync_start = 656,  .hsync_end = 752,  .htotal = 800,
		.vdisplay = 480,  .vsync_start = 490,  .vsync_end = 492,  .vtotal = 525,
		.flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC,
		.asic_cru_only = true,
	},
};

static int nicodc_add_builtin_modes(struct drm_connector *connector)
{
	struct nicodc_device *ndev = to_nicodc_dev(connector->dev);
	unsigned int i;
	int count = 0;

	for (i = 0; i < ARRAY_SIZE(nicodc_builtin_modes); i++) {
		const struct nicodc_mode_desc *d = &nicodc_builtin_modes[i];
		struct drm_display_mode *mode;

		if (d->asic_cru_only && !ndev->has_cru)
			continue;

		mode = drm_mode_create(connector->dev);
		if (!mode)
			break;

		mode->clock = d->clock;
		mode->hdisplay = d->hdisplay;
		mode->hsync_start = d->hsync_start;
		mode->hsync_end = d->hsync_end;
		mode->htotal = d->htotal;
		mode->vdisplay = d->vdisplay;
		mode->vsync_start = d->vsync_start;
		mode->vsync_end = d->vsync_end;
		mode->vtotal = d->vtotal;
		mode->flags = d->flags;
		mode->type = DRM_MODE_TYPE_DRIVER;
		if (d->preferred)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	return count;
}

static int nicodc_conn_get_modes(struct drm_connector *connector)
{
	struct nicodc_device *ndev = to_nicodc_dev(connector->dev);
	int count = 0;

	/* Try live E-DDC EDID read via PHY_I2C on ICS55 ASIC (or when enabled) */
	if (ndev->has_ddc_i2c && (ndev->is_ics55_asic || !ndev->has_shell_csr)) {
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 9, 0)
		const struct drm_edid *drm_edid;

		drm_edid = drm_edid_read_ddc(connector, &ndev->ddc_adap);
		drm_edid_connector_update(connector, drm_edid);
		if (drm_edid) {
			count = drm_edid_connector_add_modes(connector);
			drm_edid_free(drm_edid);
		}
#else
		struct edid *edid;

		edid = drm_get_edid(connector, &ndev->ddc_adap);
		drm_connector_update_edid_property(connector, edid);
		if (edid) {
			count = drm_add_edid_modes(connector, edid);
			kfree(edid);
		}
#endif
	}

	if (count == 0)
		count = nicodc_add_builtin_modes(connector);

	return count;
}

static enum drm_connector_status
nicodc_conn_detect(struct drm_connector *connector, bool force)
{
	struct nicodc_device *ndev = to_nicodc_dev(connector->dev);
	u32 status;

	if (nicodc_force_connected)
		return connector_status_connected;

	if (ndev->has_shell_csr) {
		status = nicodc_read32(ndev, NICODC_SHELL_STATUS);
		return (status & NICODC_SHELL_STATUS_HPD) ?
			connector_status_connected : connector_status_disconnected;
	}

	status = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_PHY_STATUS);
	return (status & NICODC_QSFP_HDMI_PHY_PHY_STATUS_HPD_DEBOUNCED_MASK) ?
		connector_status_connected : connector_status_disconnected;
}

static const struct drm_connector_helper_funcs nicodc_conn_helper_funcs = {
	.get_modes = nicodc_conn_get_modes,
};

static const struct drm_connector_funcs nicodc_conn_funcs = {
	.detect = nicodc_conn_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_funcs nicodc_enc_funcs = {
	.destroy = drm_encoder_cleanup,
};

/* ========================================================================= */
/* DRM Writeback Connector (XRGB8888 & ARGB2101010)                          */
/* ========================================================================= */

static const u32 nicodc_wb_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB2101010,
};

static int nicodc_wb_atomic_check(struct drm_connector *connector,
				  nicodc_atomic_state_t *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_writeback_job *job = conn_state->writeback_job;
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb;

	if (!job || !job->fb)
		return 0;

	if (!conn_state->crtc)
		return -EINVAL;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (!crtc_state || !crtc_state->active)
		return -EINVAL;

	fb = job->fb;
	if (fb->format->format != DRM_FORMAT_XRGB8888 &&
	    fb->format->format != DRM_FORMAT_ARGB2101010)
		return -EINVAL;

	if (fb->width < crtc_state->mode.hdisplay ||
	    fb->height < crtc_state->mode.vdisplay)
		return -EINVAL;

	return 0;
}

static void nicodc_wb_atomic_commit(struct drm_connector *connector,
				    nicodc_atomic_state_t *state)
{
	struct nicodc_device *ndev = to_nicodc_dev(connector->dev);
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_writeback_job *job = conn_state->writeback_job;
	struct drm_framebuffer *fb;
	struct drm_gem_object *obj;
	struct nicodc_gem_object *gobj;
	u64 wb_addr;
	u32 wb_fmt;

	if (!job || !job->fb)
		return;

	fb = job->fb;
	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return;
	gobj = to_nicodc_gem(obj);
	wb_addr = nicodc_gem_scanout_addr(gobj) + fb->offsets[0];
	wb_fmt = (fb->format->format == DRM_FORMAT_ARGB2101010) ?
		 NICODC_WB_FORMAT_ARGB2101010 : NICODC_WB_FORMAT_XRGB8888;

	mutex_lock(&ndev->hw_lock);
	reinit_completion(&ndev->wb_done);

	if (ndev->has_mem_route) {
		u32 route = nicodc_read32(ndev, NICODC_SG_DMA_MEM_ROUTE_CFG);

		if (gobj->mem_mode == NICODC_MEM_SYS_DIRECT)
			route |= NICODC_SG_DMA_MEM_ROUTE_CFG_DC_WB_ROUTE_MASK;
		else
			route &= ~NICODC_SG_DMA_MEM_ROUTE_CFG_DC_WB_ROUTE_MASK;
		nicodc_write32(ndev, NICODC_SG_DMA_MEM_ROUTE_CFG, route);
	}

	nicodc_write32(ndev, NICODC_WRITEBACK_WB_STATUS,
		       NICODC_WRITEBACK_WB_STATUS_DONE_MASK |
		       NICODC_WRITEBACK_WB_STATUS_ERR_MASK);

	nicodc_write32(ndev, NICODC_WRITEBACK_WB_FORMAT, wb_fmt);
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_ADDR_LO, lower_32_bits(wb_addr));
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_ADDR_HI,
		       upper_32_bits(wb_addr) & 0xFFFFu);
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_PITCH, fb->pitches[0] & 0xFFFFu);
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_CTRL,
		       NICODC_WRITEBACK_WB_CTRL_ENABLE_MASK |
		       NICODC_WRITEBACK_WB_CTRL_ONESHOT_MASK);

	drm_gem_object_get(&gobj->base);
	ndev->wb_gobj = gobj;
	ndev->wb_fb_offset = fb->offsets[0];
	ndev->wb_copy_size = (size_t)fb->height * fb->pitches[0];
	ndev->wb_pending = true;
	mutex_unlock(&ndev->hw_lock);

	drm_writeback_queue_job(&ndev->wb_conn, conn_state);
}

static const struct drm_connector_helper_funcs nicodc_wb_conn_helper_funcs = {
	.get_modes = nicodc_add_builtin_modes,
	.atomic_check = nicodc_wb_atomic_check,
	.atomic_commit = nicodc_wb_atomic_commit,
};

static const struct drm_connector_funcs nicodc_wb_conn_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_helper_funcs nicodc_wb_enc_helper_funcs = {
};

/* ========================================================================= */
/* Atomic Commit Tail                                                        */
/* ========================================================================= */

static void nicodc_finish_writeback(struct nicodc_device *ndev)
{
	struct nicodc_gem_object *wb_gobj;
	size_t wb_fb_offset, wb_copy_size;
	u32 wb_stat = 0;
	int status = 0;
	int ret;

	if (ndev->irq_enabled) {
		if (!wait_for_completion_timeout(&ndev->wb_done,
						 msecs_to_jiffies(250))) {
			wb_stat = nicodc_read32(ndev, NICODC_WRITEBACK_WB_STATUS);
			if (!(wb_stat & NICODC_WRITEBACK_WB_STATUS_DONE_MASK))
				status = -ETIMEDOUT;
		} else {
			wb_stat = nicodc_read32(ndev, NICODC_WRITEBACK_WB_STATUS);
		}
	} else {
		ret = readl_poll_timeout(ndev->mmio + NICODC_WRITEBACK_WB_STATUS,
					 wb_stat,
					 wb_stat & (NICODC_WRITEBACK_WB_STATUS_DONE_MASK |
						    NICODC_WRITEBACK_WB_STATUS_ERR_MASK),
					 500, 250000);
		if (ret)
			status = -ETIMEDOUT;
	}

	if (!status && (wb_stat & NICODC_WRITEBACK_WB_STATUS_ERR_MASK))
		status = -EIO;

	mutex_lock(&ndev->hw_lock);
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_STATUS,
		       NICODC_WRITEBACK_WB_STATUS_DONE_MASK |
		       NICODC_WRITEBACK_WB_STATUS_ERR_MASK);
	nicodc_write32(ndev, NICODC_WRITEBACK_WB_CTRL, 0);
	ndev->crtc_ctrl_shadow &= ~NICODC_CRTC0_CTRL_WRITEBACK_EN_MASK;
	nicodc_write32(ndev, NICODC_CRTC0_CTRL, ndev->crtc_ctrl_shadow);
	if (ndev->crtc_enabled)
		nicodc_commit_hw_locked(ndev, false);
	wb_gobj = ndev->wb_gobj;
	wb_fb_offset = ndev->wb_fb_offset;
	wb_copy_size = ndev->wb_copy_size;
	ndev->wb_gobj = NULL;
	ndev->wb_pending = false;
	mutex_unlock(&ndev->hw_lock);

	if (wb_gobj) {
		if (!status) {
			if (wb_gobj->mem_mode == NICODC_MEM_SYS_DIRECT)
				dma_rmb();
			else
				nicodc_gem_sync_from_vram(ndev, wb_gobj,
							  wb_fb_offset,
							  wb_copy_size);
		}
		drm_gem_object_put(&wb_gobj->base);
	}

	drm_writeback_signal_completion(&ndev->wb_conn, status);
}

static void nicodc_atomic_commit_tail(nicodc_atomic_state_t *old_state)
{
	struct drm_device *dev = old_state->dev;
	struct nicodc_device *ndev = to_nicodc_dev(dev);
	struct drm_crtc *crtc;
	struct drm_crtc_state *new_crtc_state;
	struct drm_plane *plane;
	struct drm_plane_state *old_plane_state, *new_plane_state;
	bool wb_armed, need_vblank_wait = false;
	int i;

	drm_atomic_helper_commit_modeset_disables(dev, old_state);
	drm_atomic_helper_commit_modeset_enables(dev, old_state);
	drm_atomic_helper_commit_planes(dev, old_state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);

	drm_atomic_helper_commit_hw_done(old_state);

	wb_armed = READ_ONCE(ndev->wb_pending);
	if (wb_armed)
		nicodc_finish_writeback(ndev);

	for_each_new_crtc_in_state(old_state, crtc, new_crtc_state, i) {
		if (new_crtc_state->mode_changed ||
		    new_crtc_state->active_changed ||
		    new_crtc_state->event)
			need_vblank_wait = true;
	}
	for_each_oldnew_plane_in_state(old_state, plane, old_plane_state,
				       new_plane_state, i) {
		if (old_plane_state->fb != new_plane_state->fb)
			need_vblank_wait = true;
	}

	if (ndev->irq_enabled && need_vblank_wait)
		drm_atomic_helper_wait_for_vblanks(dev, old_state);

	drm_atomic_helper_cleanup_planes(dev, old_state);
}

static const struct drm_mode_config_helper_funcs nicodc_mode_config_helpers = {
	.atomic_commit_tail = nicodc_atomic_commit_tail,
};

static const struct drm_mode_config_funcs nicodc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* ========================================================================= */
/* Interrupt Handler (VBLANK, WB, UNDERFLOW, HPD, I2C, BUS_ERR, SG_DMA, WDOG)*/
/* ========================================================================= */

void nicodc_hpd_work_fn(struct work_struct *work)
{
	struct nicodc_device *ndev =
		container_of(work, struct nicodc_device, hpd_work);

	drm_kms_helper_hotplug_event(&ndev->drm);
}

irqreturn_t nicodc_irq_handler(int irq, void *data)
{
	struct nicodc_device *ndev = data;
	u32 status, dma_status = 0;
	bool handled = false;

	status = nicodc_read32(ndev, NICODC_GLOBAL_IRQ_STATUS);
	if (status) {
		handled = true;
		/* Write-1-to-clear latched IRQ status bits */
		nicodc_write32(ndev, NICODC_GLOBAL_IRQ_STATUS, status);

		if (status & NICODC_GLOBAL_IRQ_STATUS_VBLANK_MASK)
			drm_crtc_handle_vblank(&ndev->crtc);

		if (status & NICODC_GLOBAL_IRQ_STATUS_WB_DONE_MASK)
			complete_all(&ndev->wb_done);

		if (status & NICODC_GLOBAL_IRQ_STATUS_UNDERFLOW_MASK)
			dev_warn_ratelimited(ndev->dev,
					     "CRTC0 pixel FIFO underflow (cnt=%u)\n",
					     nicodc_read32(ndev, NICODC_CRTC0_UNDERFLOW_CNT));

		if (status & NICODC_GLOBAL_IRQ_STATUS_HPD_CHANGE_MASK)
			schedule_work(&ndev->hpd_work);

		if (status & NICODC_GLOBAL_IRQ_STATUS_I2C_DONE_MASK)
			complete_all(&ndev->i2c_done);

		if (status & NICODC_GLOBAL_IRQ_STATUS_BUS_ERR_MASK) {
			u32 berr = nicodc_read32(ndev, NICODC_GLOBAL_BUS_ERR_STATUS);

			nicodc_write32(ndev, NICODC_GLOBAL_BUS_ERR_STATUS, berr);
			ndev->last_bus_err_status = berr;
			ndev->bus_err_cnt++;
			dev_err_ratelimited(ndev->dev,
					    "AXI BUS_ERR (status=0x%08x rd=%u wb=%u wdog=%u plane=%u)\n",
					    berr,
					    !!(berr & NICODC_GLOBAL_BUS_ERR_STATUS_RD_ERR_MASK),
					    !!(berr & NICODC_GLOBAL_BUS_ERR_STATUS_WB_ERR_MASK),
					    !!(berr & NICODC_GLOBAL_BUS_ERR_STATUS_WDOG_ERR_MASK),
					    (berr & NICODC_GLOBAL_BUS_ERR_STATUS_ERR_PLANE_MASK) >>
					    NICODC_GLOBAL_BUS_ERR_STATUS_ERR_PLANE_SHIFT);
		}

		if (status & NICODC_GLOBAL_IRQ_STATUS_SG_DMA_DONE_MASK) {
			if (ndev->has_pull_dma && ndev->dma_is_asic) {
				nicodc_write32(ndev,
					       ndev->dma_reg_base + NICODC_DMA_OFF_CTRL,
					       NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_MASK);
			}
			complete_all(&ndev->dma_done);
		}

		if (status & NICODC_GLOBAL_IRQ_STATUS_WDOG_TIMEOUT_MASK) {
			u32 berr = nicodc_read32(ndev, NICODC_GLOBAL_BUS_ERR_STATUS);

			ndev->last_bus_err_status = berr;
			ndev->wdog_timeout_cnt++;
			dev_err_ratelimited(ndev->dev,
					    "AXI bus watchdog timeout! (bus_err=0x%08x cnt=%llu)\n",
					    berr, ndev->wdog_timeout_cnt);
		}
	}

	/* Legacy MS1768 Shell DMA IRQ (0x4040) is wired on separate CRA IRQ bit */
	if (ndev->has_pull_dma && !ndev->dma_is_asic) {
		dma_status = nicodc_read32(ndev, ndev->dma_reg_base + NICODC_DMA_OFF_STATUS);
		if (dma_status & NICODC_SHELL_DMA_STATUS_IRQ_PENDING) {
			handled = true;
			nicodc_write32(ndev, ndev->dma_reg_base + NICODC_DMA_OFF_CTRL,
				       NICODC_SHELL_DMA_CTRL_IRQ_CLR);
			complete_all(&ndev->dma_done);
		}
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/* ========================================================================= */
/* DebugFS (/sys/kernel/debug/dri/<N>/nicodc_status, pattern, mem_route...)  */
/* ========================================================================= */

static int nicodc_debugfs_status_show(struct seq_file *m, void *unused)
{
	struct drm_info_node *node = m->private;
	struct nicodc_device *ndev = to_nicodc_dev(node->minor->dev);
	u32 gid, gver, gcaps, irq_st, irq_en;
	u32 cctrl, cstat, cseq, aseq, cund, cpat, ccrc, crc_r, crc_g, crc_b;
	u32 pstat, pos, pfreq;
	u64 vram_used;
	u32 obj_cnt, sys_cnt;

	gid    = nicodc_read32(ndev, NICODC_GLOBAL_ID);
	gver   = nicodc_read32(ndev, NICODC_GLOBAL_VERSION);
	gcaps  = nicodc_read32(ndev, NICODC_GLOBAL_CAPS);
	irq_st = nicodc_read32(ndev, NICODC_GLOBAL_IRQ_STATUS);
	irq_en = nicodc_read32(ndev, NICODC_GLOBAL_IRQ_ENABLE);

	cctrl  = nicodc_read32(ndev, NICODC_CRTC0_CTRL);
	cstat  = nicodc_read32(ndev, NICODC_CRTC0_STATUS);
	cseq   = nicodc_read32(ndev, NICODC_CRTC0_COMMIT_SEQ);
	aseq   = nicodc_read32(ndev, NICODC_CRTC0_ACTIVE_SEQ);
	cund   = nicodc_read32(ndev, NICODC_CRTC0_UNDERFLOW_CNT);
	cpat   = nicodc_read32(ndev, NICODC_CRTC0_PATTERN_CTRL);
	ccrc   = nicodc_read32(ndev, NICODC_CRTC0_CRC_CTRL);
	crc_r  = nicodc_read32(ndev, NICODC_CRTC0_CRC_R);
	crc_g  = nicodc_read32(ndev, NICODC_CRTC0_CRC_G);
	crc_b  = nicodc_read32(ndev, NICODC_CRTC0_CRC_B);

	pstat  = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_PHY_STATUS);
	pos    = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG);
	pfreq  = nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_TX_CLK_FREQ_HZ);

	mutex_lock(&ndev->vram_lock);
	vram_used = ndev->vram_used;
	obj_cnt = ndev->gem_obj_count;
	sys_cnt = ndev->sys_gem_count;
	mutex_unlock(&ndev->vram_lock);

	seq_printf(m, "BUS_TARGET         : %s (%s)\n",
		   ndev->bus_type == NICODC_BUS_PCI ? "PCIe" : "Platform/DT",
		   ndev->is_ics55_asic ? "ICS55-ASIC" : "MS1768-FPGA");
	seq_printf(m, "GLOBAL_ID          : 0x%08x\n", gid);
	seq_printf(m, "GLOBAL_VERSION     : 0x%08x (%u.%u.%u)\n", gver,
		   (gver >> 16) & 0xFFFFu, (gver >> 8) & 0xFFu, gver & 0xFFu);
	seq_printf(m, "GLOBAL_CAPS        : 0x%08x (profile=%s planes=%u ppc=%u lut=%u scaler=%u wb=%u crc=%u qsfp=%u dpi=%u vram=%u sys_direct=%u)\n",
		   gcaps, nicodc_profile_name(ndev->caps.profile_id),
		   ndev->caps.num_planes, ndev->caps.ppc,
		   ndev->caps.has_plane_lut, ndev->caps.has_yuv_scaler,
		   ndev->caps.has_writeback, ndev->caps.has_crc,
		   ndev->caps.has_qsfp_phy, ndev->caps.has_dpi_out,
		   ndev->caps.has_local_vram, ndev->caps.has_sys_direct);
	seq_printf(m, "GLOBAL_IRQ         : status=0x%03x enable=0x%03x (driver_irq=%d bus_err=%llu wdog=%llu)\n",
		   irq_st, irq_en, ndev->irq_enabled ? 1 : 0,
		   ndev->bus_err_cnt, ndev->wdog_timeout_cnt);
	if (ndev->is_ics55_asic || !ndev->caps.is_legacy_fpga_v01) {
		seq_printf(m, "GLOBAL_CLKGATE     : 0x%08x BUS_ERR_STATUS=0x%08x\n",
			   nicodc_read32(ndev, NICODC_GLOBAL_CLKGATE_CTRL),
			   nicodc_read32(ndev, NICODC_GLOBAL_BUS_ERR_STATUS));
	}

	if (ndev->has_chip_sys) {
		seq_printf(m, "CHIP_SYS           : ID=0x%08x BOOT=0x%08x WDOG=0x%08x DFT=0x%08x\n",
			   nicodc_read32(ndev, NICODC_CHIP_SYS_CHIP_ID),
			   nicodc_read32(ndev, NICODC_CHIP_SYS_BOOT_STATUS),
			   nicodc_read32(ndev, NICODC_CHIP_SYS_WDOG_CTRL),
			   nicodc_read32(ndev, NICODC_CHIP_SYS_DFT_STATUS));
	}
	if (ndev->has_cru) {
		seq_printf(m, "CRU_PLL            : ctrl=0x%08x status=0x%08x cfg0=0x%08x cfg1=0x%08x div=0x%08x ref_hz=%llu\n",
			   nicodc_read32(ndev, NICODC_CRU_PLL_CTRL),
			   nicodc_read32(ndev, NICODC_CRU_PLL_STATUS),
			   nicodc_read32(ndev, NICODC_CRU_PIX_PLL_CFG0),
			   nicodc_read32(ndev, NICODC_CRU_PIX_PLL_CFG1),
			   nicodc_read32(ndev, NICODC_CRU_PIX_DIV_CFG),
			   ndev->ref_clk_hz);
		if (ndev->pll_configured) {
			seq_printf(m, "CRU_LAST_MODESET   : vco=%llu Hz pix=%llu Hz err=%llu Hz refdiv=%u fbdiv=%u frac=0x%06x(%u) postdiv=%u\n",
				   ndev->last_pll_cfg.vco_hz,
				   ndev->last_pll_cfg.actual_pix_hz,
				   ndev->last_pll_cfg.error_hz,
				   ndev->last_pll_cfg.refdiv,
				   ndev->last_pll_cfg.fbdiv,
				   ndev->last_pll_cfg.frac,
				   ndev->last_pll_cfg.frac_en ? 1 : 0,
				   ndev->last_pll_cfg.post_div);
		}
	}
	if (ndev->caps.has_dpi_out) {
		seq_printf(m, "DPI_OUT            : ctrl=0x%08x mode=%s bridge=%s\n",
			   nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_DPI_CTRL),
			   nicodc_dpi_mode_name(ndev->dpi_mode),
			   ndev->ext_bridge ? "attached" : "none");
	}
	if (ndev->has_ddc_i2c) {
		seq_printf(m, "PHY_I2C            : clk_div=%u xfers=%llu errs=%llu recoveries=%llu\n",
			   ndev->i2c_clk_div, ndev->i2c_xfer_cnt,
			   ndev->i2c_err_cnt, ndev->i2c_recover_cnt);
	}

	if (ndev->has_shell_csr) {
		u32 smagic = nicodc_read32(ndev, NICODC_SHELL_MAGIC);
		u32 sstat  = nicodc_read32(ndev, NICODC_SHELL_STATUS);
		u32 sctrl  = nicodc_read32(ndev, NICODC_SHELL_CTRL);
		u32 sund   = nicodc_read32(ndev, NICODC_SHELL_UNDERRUN_CNT);
		u32 stxf   = nicodc_read32(ndev, NICODC_SHELL_TX_FRAME_CNT);
		u32 supt   = nicodc_read32(ndev, NICODC_SHELL_UPTIME_SEC);
		u32 svram  = nicodc_read32(ndev, NICODC_SHELL_VRAM_SIZE);

		seq_printf(m, "SHELL_MAGIC        : 0x%08x\n", smagic);
		seq_printf(m, "SHELL_STATUS       : 0x%08x (ddr4_cal=%u fail=%u iopll=%u fpll=%u tx_rdy=0x%x ds250=%u nb7=%u hpd=%u modprsl=%u pcie_dlup=%u ltssm=0x%x lanes=%u spd=%u scanout=%u)\n",
			   sstat,
			   !!(sstat & NICODC_SHELL_STATUS_DDR4_CAL_SUCCESS),
			   !!(sstat & NICODC_SHELL_STATUS_DDR4_CAL_FAIL),
			   !!(sstat & NICODC_SHELL_STATUS_IOPLL_LOCKED),
			   !!(sstat & NICODC_SHELL_STATUS_FPLL_LOCKED),
			   (sstat & NICODC_SHELL_STATUS_TX_READY_MASK) >> NICODC_SHELL_STATUS_TX_READY_SHIFT,
			   !!(sstat & NICODC_SHELL_STATUS_DS250_READY),
			   !!(sstat & NICODC_SHELL_STATUS_NB7_READY),
			   !!(sstat & NICODC_SHELL_STATUS_HPD),
			   !!(sstat & NICODC_SHELL_STATUS_MODPRSL),
			   !!(sstat & NICODC_SHELL_STATUS_PCIE_DLUP),
			   (sstat & NICODC_SHELL_STATUS_PCIE_LTSSM_MASK) >> NICODC_SHELL_STATUS_PCIE_LTSSM_SHIFT,
			   (sstat & NICODC_SHELL_STATUS_PCIE_LANE_ACT_MASK) >> NICODC_SHELL_STATUS_PCIE_LANE_ACT_SHIFT,
			   (sstat & NICODC_SHELL_STATUS_PCIE_SPEED_MASK) >> NICODC_SHELL_STATUS_PCIE_SPEED_SHIFT,
			   !!(sstat & NICODC_SHELL_STATUS_DC_SCANOUT_ACTIVE));
		seq_printf(m, "SHELL_CTRL         : 0x%08x\n", sctrl);
		seq_printf(m, "SHELL_UNDERRUN_CNT : %u\n", sund);
		seq_printf(m, "SHELL_TX_FRAME_CNT : %u\n", stxf);
		seq_printf(m, "SHELL_UPTIME_SEC   : %u\n", supt);
		seq_printf(m, "SHELL_VRAM_SIZE    : 0x%08x (%u MiB)\n", svram, svram >> 20);
	}

	seq_printf(m, "CRTC0_CTRL         : 0x%08x (active=%d)\n", cctrl,
		   ndev->crtc_enabled ? 1 : 0);
	seq_printf(m, "CRTC0_STATUS       : 0x%08x (vblank=%u pending=%u scanout=%u line=%u)\n",
		   cstat,
		   !!(cstat & NICODC_CRTC0_STATUS_IN_VBLANK_MASK),
		   !!(cstat & NICODC_CRTC0_STATUS_COMMIT_PENDING_MASK),
		   !!(cstat & NICODC_CRTC0_STATUS_SCANOUT_ACTIVE_MASK),
		   (cstat & NICODC_CRTC0_STATUS_CUR_LINE_MASK) >> NICODC_CRTC0_STATUS_CUR_LINE_SHIFT);
	seq_printf(m, "CRTC0_SEQ          : commit=%u active=%u underflow=%u pattern=0x%08x\n",
		   cseq, aseq, cund, cpat);
	seq_printf(m, "CRTC0_CRC          : ctrl=0x%02x R=0x%08x G=0x%08x B=0x%08x\n",
		   ccrc, crc_r, crc_g, crc_b);
	seq_printf(m, "PHY_STATUS         : 0x%08x oversample=%ux TX_CLK_FREQ_HZ=%u\n",
		   pstat, pos & NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG_FACTOR_MASK, pfreq);
	seq_printf(m, "MEM_MODE           : active=%s (route_reg=0x%08x sys_objs=%u)\n",
		   READ_ONCE(ndev->mem_mode) == NICODC_MEM_SYS_DIRECT ? "sys-direct" : "local-vram",
		   ndev->has_mem_route ? nicodc_read32(ndev, NICODC_SG_DMA_MEM_ROUTE_CFG) : 0u,
		   sys_cnt);
	if (ndev->vram_available) {
		seq_printf(m, "VRAM               : bar4=0x%llx total=%llu used=%llu free=%llu objects=%u mode=%s\n",
			   (u64)ndev->vram_base, (u64)ndev->vram_size,
			   vram_used, (u64)ndev->vram_size - vram_used, obj_cnt,
			   ndev->direct_vram ? "direct-wc" : "shadow-paced32");
	}
	seq_printf(m, "PRIME              : imports=%llu zerocopy=%llu syncs=%llu clips=%llu last_cache_us=%u last_copy_us=%u\n",
		   READ_ONCE(ndev->prime_import_cnt),
		   READ_ONCE(ndev->prime_zerocopy_cnt),
		   READ_ONCE(ndev->prime_sync_cnt),
		   READ_ONCE(ndev->prime_clip_sync_cnt),
		   READ_ONCE(ndev->prime_last_cache_us),
		   READ_ONCE(ndev->prime_last_copy_us));
	seq_printf(m, "SG_DMA             : hw=%d type=%s base=0x%04x enabled=%d syncs=%llu last_bytes=%u last_cycles=%u last_us=%u\n",
		   ndev->has_pull_dma ? 1 : 0,
		   ndev->has_pull_dma ? (ndev->dma_is_asic ? "asic-sg-dma" : "shell-pull-dma") : "none",
		   ndev->dma_reg_base,
		   (ndev->has_pull_dma && READ_ONCE(nicodc_enable_pull_dma)) ? 1 : 0,
		   READ_ONCE(ndev->dma_sync_cnt),
		   READ_ONCE(ndev->dma_last_bytes),
		   READ_ONCE(ndev->dma_last_cycles),
		   READ_ONCE(ndev->dma_last_us));

	return 0;
}

static const struct drm_info_list nicodc_debugfs_list[] = {
	{ "nicodc_status", nicodc_debugfs_status_show, 0 },
};

static int nicodc_pattern_show(struct seq_file *m, void *unused)
{
	struct nicodc_device *ndev = m->private;
	u32 val = nicodc_read32(ndev, NICODC_CRTC0_PATTERN_CTRL);
	static const char *const names[] = { "solid", "bars", "checker", "ramp" };
	u32 mode = (val & NICODC_CRTC0_PATTERN_CTRL_MODE_MASK) >>
		   NICODC_CRTC0_PATTERN_CTRL_MODE_SHIFT;

	if (!(val & NICODC_CRTC0_PATTERN_CTRL_ENABLE_MASK))
		seq_printf(m, "off (0x%08x)\n", val);
	else
		seq_printf(m, "%s (0x%08x)\n",
			   mode < ARRAY_SIZE(names) ? names[mode] : "custom", val);
	return 0;
}

static int nicodc_pattern_open(struct inode *inode, struct file *file)
{
	return single_open(file, nicodc_pattern_show, inode->i_private);
}

static ssize_t nicodc_pattern_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct nicodc_device *ndev = m->private;
	char buf[32];
	size_t len = min(count, sizeof(buf) - 1);
	u32 val = 0;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	strim(buf);

	if (!strcmp(buf, "off") || !strcmp(buf, "0")) {
		val = 0;
	} else if (!strcmp(buf, "solid")) {
		val = NICODC_CRTC0_PATTERN_CTRL_ENABLE_MASK |
		      (NICODC_PATTERN_MODE_SOLID << NICODC_CRTC0_PATTERN_CTRL_MODE_SHIFT);
	} else if (!strcmp(buf, "bars")) {
		val = NICODC_CRTC0_PATTERN_CTRL_ENABLE_MASK |
		      (NICODC_PATTERN_MODE_COLOR_BARS << NICODC_CRTC0_PATTERN_CTRL_MODE_SHIFT);
	} else if (!strcmp(buf, "checker")) {
		val = NICODC_CRTC0_PATTERN_CTRL_ENABLE_MASK |
		      (NICODC_PATTERN_MODE_CHECKER << NICODC_CRTC0_PATTERN_CTRL_MODE_SHIFT);
	} else if (!strcmp(buf, "ramp")) {
		val = NICODC_CRTC0_PATTERN_CTRL_ENABLE_MASK |
		      (NICODC_PATTERN_MODE_RAMP << NICODC_CRTC0_PATTERN_CTRL_MODE_SHIFT);
	} else if (kstrtou32(buf, 0, &val)) {
		return -EINVAL;
	}

	mutex_lock(&ndev->hw_lock);
	nicodc_write32(ndev, NICODC_CRTC0_PATTERN_CTRL, val);
	nicodc_commit_hw_locked(ndev, !ndev->crtc_enabled);
	mutex_unlock(&ndev->hw_lock);

	return count;
}

static const struct file_operations nicodc_pattern_fops = {
	.owner = THIS_MODULE,
	.open = nicodc_pattern_open,
	.read = seq_read,
	.write = nicodc_pattern_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nicodc_fallback_show(struct seq_file *m, void *unused)
{
	struct nicodc_device *ndev = m->private;
	u32 ctrl = nicodc_read32(ndev, NICODC_SHELL_CTRL);

	seq_printf(m, "force=%u mode=%u pat=%u raw=0x%08x\n",
		   !!(ctrl & NICODC_SHELL_CTRL_FORCE_FALLBACK_BARS),
		   (ctrl & NICODC_SHELL_CTRL_FALLBACK_MODE_MASK) >>
		   NICODC_SHELL_CTRL_FALLBACK_MODE_SHIFT,
		   (ctrl & NICODC_SHELL_CTRL_FALLBACK_PAT_MASK) >>
		   NICODC_SHELL_CTRL_FALLBACK_PAT_SHIFT,
		   ctrl);
	return 0;
}

static int nicodc_fallback_open(struct inode *inode, struct file *file)
{
	return single_open(file, nicodc_fallback_show, inode->i_private);
}

static ssize_t nicodc_fallback_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct nicodc_device *ndev = m->private;
	char buf[32];
	size_t len = min(count, sizeof(buf) - 1);
	u32 ctrl, v;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	strim(buf);

	mutex_lock(&ndev->hw_lock);
	ctrl = nicodc_read32(ndev, NICODC_SHELL_CTRL);

	if (!strcmp(buf, "reinit")) {
		nicodc_write32(ndev, NICODC_SHELL_CTRL,
			       ctrl | NICODC_SHELL_CTRL_I2C_REINIT_PULSE);
	} else if (!kstrtou32(buf, 0, &v)) {
		if (v) {
			ctrl |= NICODC_SHELL_CTRL_FORCE_FALLBACK_BARS;
			ndev->fallback_forced = true;
		} else {
			ctrl &= ~NICODC_SHELL_CTRL_FORCE_FALLBACK_BARS;
			ndev->fallback_forced = false;
		}
		nicodc_write32(ndev, NICODC_SHELL_CTRL, ctrl);
	} else {
		mutex_unlock(&ndev->hw_lock);
		return -EINVAL;
	}
	mutex_unlock(&ndev->hw_lock);

	return count;
}

static const struct file_operations nicodc_fallback_fops = {
	.owner = THIS_MODULE,
	.open = nicodc_fallback_open,
	.read = seq_read,
	.write = nicodc_fallback_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nicodc_mem_route_show(struct seq_file *m, void *unused)
{
	struct nicodc_device *ndev = m->private;

	seq_printf(m, "%s (reg=0x%08x vram_avail=%u sys_direct=%u)\n",
		   READ_ONCE(ndev->mem_mode) == NICODC_MEM_SYS_DIRECT ? "sys-direct" : "local-vram",
		   ndev->has_mem_route ? nicodc_read32(ndev, NICODC_SG_DMA_MEM_ROUTE_CFG) : 0u,
		   ndev->vram_available ? 1 : 0,
		   ndev->caps.has_sys_direct ? 1 : 0);
	return 0;
}

static int nicodc_mem_route_open(struct inode *inode, struct file *file)
{
	return single_open(file, nicodc_mem_route_show, inode->i_private);
}

static ssize_t nicodc_mem_route_write(struct file *file, const char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct nicodc_device *ndev = m->private;
	enum nicodc_mem_mode new_mode;
	char buf[32];
	size_t len = min(count, sizeof(buf) - 1);

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	strim(buf);

	if (nicodc_parse_mem_mode_str(buf, &new_mode))
		return -EINVAL;

	if (new_mode == NICODC_MEM_LOCAL_VRAM && !ndev->vram_available)
		return -EOPNOTSUPP;
	if (new_mode == NICODC_MEM_SYS_DIRECT && !ndev->caps.has_sys_direct)
		return -EOPNOTSUPP;

	mutex_lock(&ndev->hw_lock);
	WRITE_ONCE(ndev->mem_mode, new_mode);
	nicodc_apply_mem_route(ndev, new_mode);
	mutex_unlock(&ndev->hw_lock);
	return count;
}

static const struct file_operations nicodc_mem_route_fops = {
	.owner = THIS_MODULE,
	.open = nicodc_mem_route_open,
	.read = seq_read,
	.write = nicodc_mem_route_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nicodc_dpi_mode_show(struct seq_file *m, void *unused)
{
	struct nicodc_device *ndev = m->private;

	seq_printf(m, "%s (dpi_ctrl=0x%08x)\n",
		   nicodc_dpi_mode_name(ndev->dpi_mode),
		   nicodc_read32(ndev, NICODC_QSFP_HDMI_PHY_DPI_CTRL));
	return 0;
}

static int nicodc_dpi_mode_open(struct inode *inode, struct file *file)
{
	return single_open(file, nicodc_dpi_mode_show, inode->i_private);
}

static ssize_t nicodc_dpi_mode_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct nicodc_device *ndev = m->private;
	char buf[32];
	size_t len = min(count, sizeof(buf) - 1);
	u32 mode;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	strim(buf);

	if (nicodc_parse_dpi_mode_str(buf, &mode))
		return -EINVAL;

	mutex_lock(&ndev->hw_lock);
	ndev->dpi_mode = mode;
	nicodc_program_dpi_ctrl(ndev, ndev->crtc_enabled);
	mutex_unlock(&ndev->hw_lock);
	return count;
}

static const struct file_operations nicodc_dpi_mode_fops = {
	.owner = THIS_MODULE,
	.open = nicodc_dpi_mode_open,
	.read = seq_read,
	.write = nicodc_dpi_mode_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void nicodc_debugfs_init(struct drm_minor *minor)
{
	struct nicodc_device *ndev = to_nicodc_dev(minor->dev);

	drm_debugfs_create_files(nicodc_debugfs_list,
				 ARRAY_SIZE(nicodc_debugfs_list),
				 minor->debugfs_root, minor);
	debugfs_create_file("pattern", 0644, minor->debugfs_root,
			    ndev, &nicodc_pattern_fops);
	if (ndev->has_shell_csr)
		debugfs_create_file("fallback_bars", 0644, minor->debugfs_root,
				    ndev, &nicodc_fallback_fops);
	if (ndev->has_mem_route)
		debugfs_create_file("mem_route", 0644, minor->debugfs_root,
				    ndev, &nicodc_mem_route_fops);
	if (ndev->caps.has_dpi_out)
		debugfs_create_file("dpi_mode", 0644, minor->debugfs_root,
				    ndev, &nicodc_dpi_mode_fops);
}

/* ========================================================================= */
/* DRM Driver Descriptor & Common Probe/Init/Remove Lifecycle                */
/* ========================================================================= */

DEFINE_DRM_GEM_FOPS(nicodc_fops);

const struct drm_driver nicodc_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_ATOMIC | DRIVER_GEM,
	.fops = &nicodc_fops,
	.dumb_create = nicodc_dumb_create,
	.dumb_map_offset = drm_gem_dumb_map_offset,
	.gem_prime_import_sg_table = nicodc_gem_prime_import_sg_table,
	.debugfs_init = nicodc_debugfs_init,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 14, 0)
	.date = "20261213",
#endif
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCH,
};

static int nicodc_detect_sg_dma(struct nicodc_device *ndev)
{
	u32 dma_base = 0;
	bool is_asic = false;

	/* Prefer standardized ICS55 ASIC SG_DMA at 0x2100..0x2120 */
	if (ndev->mmio_len >= 0x2124 &&
	    nicodc_read32(ndev, NICODC_SG_DMA_DMA_ID) == NICODC_SG_DMA_DMA_ID_RESET) {
		dma_base = NICODC_BLOCK_SG_DMA_BASE;
		is_asic = true;
		ndev->has_mem_route = true;
	} else if (ndev->mmio_len >= 0x4060 &&
		   nicodc_read32(ndev, NICODC_SHELL_DMA_MAGIC) == NICODC_SHELL_DMA_MAGIC_VAL) {
		/* Backward-compatible MS1768 FPGA Shell Pull DMA at 0x4040 */
		dma_base = NICODC_SHELL_DMA_MAGIC;
		is_asic = false;
	}

	if (!dma_base)
		return 0;

	ndev->dma_reg_base = dma_base;
	ndev->dma_is_asic = is_asic;

	/* Only allocate descriptor ring when Local VRAM pull DMA is usable */
	if (ndev->vram_available || is_asic) {
		ndev->dma_descs = dmam_alloc_coherent(ndev->dev,
						      NICODC_DMA_MAX_DESCS *
						      sizeof(*ndev->dma_descs),
						      &ndev->dma_desc_phys,
						      GFP_KERNEL);
		if (ndev->dma_descs && !((u64)ndev->dma_desc_phys >> 48)) {
			nicodc_write32(ndev, dma_base + NICODC_DMA_OFF_CTRL,
				       NICODC_SG_DMA_DMA_CTRL_SOFT_RST_MASK |
				       NICODC_SG_DMA_DMA_CTRL_IRQ_CLR_MASK);
			ndev->has_pull_dma = true;
		} else {
			dev_warn(ndev->dev,
				 "SG DMA descriptor allocation failed; falling back to CPU copy\n");
		}
	}
	return 0;
}

static int nicodc_modeset_init(struct nicodc_device *ndev)
{
	struct drm_device *drm = &ndev->drm;
	struct drm_plane *cursor_plane = NULL;
	int enc_type, conn_type;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 64;
	drm->mode_config.min_height = 64;
	drm->mode_config.max_width = NICODC_MAX_WIDTH;
	drm->mode_config.max_height = NICODC_MAX_HEIGHT;
	drm->mode_config.cursor_width = 64;
	drm->mode_config.cursor_height = 64;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &nicodc_mode_config_funcs;
	drm->mode_config.helper_private = &nicodc_mode_config_helpers;

	ret = nicodc_init_planes(ndev);
	if (ret)
		return ret;

	if (ndev->caps.num_planes >= 2)
		cursor_plane = &ndev->planes[ndev->caps.num_planes - 1].base;

	ret = drm_crtc_init_with_planes(drm, &ndev->crtc,
					&ndev->planes[0].base,
					cursor_plane,
					&nicodc_crtc_funcs, "nicodc-crtc0");
	if (ret)
		return ret;
	drm_crtc_helper_add(&ndev->crtc, &nicodc_crtc_helper_funcs);

	enc_type = ndev->caps.has_dpi_out ? DRM_MODE_ENCODER_DPI :
					    DRM_MODE_ENCODER_TMDS;
	ndev->encoder.possible_crtcs = BIT(0);
	ret = drm_encoder_init(drm, &ndev->encoder, &nicodc_enc_funcs,
			       enc_type,
			       ndev->caps.has_dpi_out ? "nicodc-dpi-enc" :
							"nicodc-dvid-enc");
	if (ret)
		return ret;

	/*
	 * External DPI->HDMI bridge (Sil9022A / ADV7513 / LT8618) via DT of_graph.
	 * Try modern DRM_BRIDGE_ATTACH_NO_CONNECTOR + drm_bridge_connector_init
	 * first, falling back gracefully to legacy bridge connector or built-in.
	 */
	if (ndev->ext_bridge) {
		ret = drm_bridge_attach(&ndev->encoder, ndev->ext_bridge, NULL,
					DRM_BRIDGE_ATTACH_NO_CONNECTOR);
		if (!ret) {
			ndev->bridge_conn = drm_bridge_connector_init(drm,
								      &ndev->encoder);
			if (IS_ERR(ndev->bridge_conn)) {
				ret = PTR_ERR(ndev->bridge_conn);
				ndev->bridge_conn = NULL;
				return ret;
			}
			ret = drm_connector_attach_encoder(ndev->bridge_conn,
							   &ndev->encoder);
			if (ret)
				return ret;
		} else if (ret == -EINVAL) {
			ret = drm_bridge_attach(&ndev->encoder,
						ndev->ext_bridge, NULL, 0);
			if (ret)
				return ret;
		} else {
			return ret;
		}
	} else {
		conn_type = ndev->caps.has_dpi_out ? DRM_MODE_CONNECTOR_HDMIA :
						     DRM_MODE_CONNECTOR_DVID;
		ret = drm_connector_init_with_ddc(drm, &ndev->connector,
						  &nicodc_conn_funcs, conn_type,
						  ndev->has_ddc_i2c ?
						  &ndev->ddc_adap : NULL);
		if (ret)
			return ret;
		drm_connector_helper_add(&ndev->connector,
					 &nicodc_conn_helper_funcs);
		ndev->connector.polled = DRM_CONNECTOR_POLL_HPD;

		ret = drm_connector_attach_encoder(&ndev->connector,
						   &ndev->encoder);
		if (ret)
			return ret;
	}

	if (ndev->caps.has_writeback) {
		u32 clone_mask;

		drm_connector_helper_add(&ndev->wb_conn.base,
					 &nicodc_wb_conn_helper_funcs);
		ret = drm_writeback_connector_init(drm, &ndev->wb_conn,
						   &nicodc_wb_conn_funcs,
						   &nicodc_wb_enc_helper_funcs,
						   nicodc_wb_formats,
						   ARRAY_SIZE(nicodc_wb_formats),
						   BIT(0));
		if (ret)
			return ret;
		ndev->wb_registered = true;

		clone_mask = drm_encoder_mask(&ndev->encoder) |
			     drm_encoder_mask(&ndev->wb_conn.encoder);
		ndev->encoder.possible_clones = clone_mask;
		ndev->wb_conn.encoder.possible_clones = clone_mask;
	}

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);
	return 0;
}

int nicodc_core_init(struct nicodc_device *ndev)
{
	u32 raw_caps;
	enum nicodc_mem_mode req_mem_mode;
	int ret;

	mutex_init(&ndev->vram_lock);
	mutex_init(&ndev->hw_lock);
	mutex_init(&ndev->dma_lock);
	mutex_init(&ndev->i2c_lock);
	init_completion(&ndev->wb_done);
	init_completion(&ndev->dma_done);
	init_completion(&ndev->i2c_done);
	INIT_WORK(&ndev->hpd_work, nicodc_hpd_work_fn);

	/* Verify nicodc_core magic "NDC0" */
	ndev->global_id = nicodc_read32(ndev, NICODC_GLOBAL_ID);
	if (ndev->global_id != NICODC_GLOBAL_ID_RESET) {
		dev_err(ndev->dev,
			"Unexpected GLOBAL_ID 0x%08x (expected 0x%08x)\n",
			ndev->global_id, NICODC_GLOBAL_ID_RESET);
		return -ENODEV;
	}

	ndev->global_version = nicodc_read32(ndev, NICODC_GLOBAL_VERSION);
	raw_caps = nicodc_read32(ndev, NICODC_GLOBAL_CAPS);

	if (ndev->mmio_len >= 0x4020) {
		ndev->shell_magic = nicodc_read32(ndev, NICODC_SHELL_MAGIC);
		if (ndev->shell_magic == NICODC_SHELL_MAGIC_EXPECTED)
			ndev->has_shell_csr = true;
	}

	if (ndev->mmio_len >= 0x2220) {
		ndev->chip_id = nicodc_read32(ndev, NICODC_CHIP_SYS_CHIP_ID);
		if (ndev->chip_id == NICODC_CHIP_SYS_CHIP_ID_RESET) {
			ndev->is_ics55_asic = true;
			ndev->has_chip_sys = true;
		}
	}

	nicodc_decode_caps(raw_caps, ndev->has_shell_csr && !ndev->is_ics55_asic,
			   &ndev->caps);

	if (ndev->bus_type == NICODC_BUS_PLATFORM || ndev->caps.has_dpi_out)
		ndev->is_ics55_asic = true;

	if (ndev->is_ics55_asic && ndev->mmio_len >= 0x2020)
		ndev->has_cru = true;

	/* Reference clock for CRU ECOS PLL */
	if (!ndev->ref_clk_hz) {
		if (nicodc_ref_clk_khz)
			ndev->ref_clk_hz = (u64)nicodc_ref_clk_khz * 1000ULL;
		else
			ndev->ref_clk_hz = NICODC_ECOS_DEFAULT_REF_HZ;
	}

	/* Default DPI mode: MPW_BASIC defaults to RGB12_DDR (~20 pins), FULL to RGB24_SDR */
	if (nicodc_dpi_mode_param && strcmp(nicodc_dpi_mode_param, "auto")) {
		if (nicodc_parse_dpi_mode_str(nicodc_dpi_mode_param, &ndev->dpi_mode))
			dev_warn(ndev->dev, "Invalid dpi_mode='%s'; keeping %s\n",
				 nicodc_dpi_mode_param,
				 nicodc_dpi_mode_name(ndev->dpi_mode));
	} else if (!ndev->dpi_mode &&
		   ndev->caps.profile_id == NICODC_PROFILE_ID_MPW_BASIC) {
		ndev->dpi_mode = NICODC_DPI_MODE_RGB12_DDR;
	}

	/* Initialize Local BAR4 VRAM allocator if caller mapped BAR4 VRAM */
	if (ndev->vram_available) {
		drm_mm_init(&ndev->vram_mm, 0, ndev->vram_size);
		ret = drmm_add_action_or_reset(&ndev->drm,
					       nicodc_vram_mm_release, NULL);
		if (ret)
			return ret;
	}

	/* Detect ASIC SG_DMA (0x2100) or MS1768 SHELL_DMA (0x4040) */
	nicodc_detect_sg_dma(ndev);

	/* Resolve active memory mode (Local VRAM vs Direct System Memory) */
	if (!ndev->vram_available) {
		ndev->mem_mode = NICODC_MEM_SYS_DIRECT;
	} else if (nicodc_mem_mode_param && strcmp(nicodc_mem_mode_param, "auto")) {
		if (!nicodc_parse_mem_mode_str(nicodc_mem_mode_param, &req_mem_mode)) {
			if (req_mem_mode == NICODC_MEM_SYS_DIRECT &&
			    ndev->caps.has_sys_direct)
				ndev->mem_mode = NICODC_MEM_SYS_DIRECT;
			else
				ndev->mem_mode = NICODC_MEM_LOCAL_VRAM;
		}
	} else if (!ndev->caps.has_local_vram && ndev->caps.has_sys_direct) {
		ndev->mem_mode = NICODC_MEM_SYS_DIRECT;
	} else {
		ndev->mem_mode = NICODC_MEM_LOCAL_VRAM;
	}
	nicodc_apply_mem_route(ndev, ndev->mem_mode);

	/* Ensure CRTC0 is cleanly idle before probe init */
	nicodc_write32(ndev, NICODC_CRTC0_CTRL, 0);
	nicodc_commit_hw_locked(ndev, true);
	if (nicodc_read32(ndev, NICODC_CRTC0_STATUS) &
	    NICODC_CRTC0_STATUS_SCANOUT_ACTIVE_MASK) {
		nicodc_write32(ndev, NICODC_GLOBAL_SOFT_RESET,
			       NICODC_GLOBAL_SOFT_RESET_CORE_RST_MASK);
		udelay(10);
		nicodc_write32(ndev, NICODC_GLOBAL_SOFT_RESET, 0);
	}

	/* Mask & clear all IRQs before registering handlers */
	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_ENABLE, 0);
	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_STATUS, 0x3FFu);

	/* Enable ASIC fine-grained ICG clock gating & default Plane 2 scaler coeffs */
	nicodc_program_clkgate(ndev);
	nicodc_program_default_scaler_coeffs(ndev);

	/* Register PHY_I2C Linux adapter before connector init so DDC can attach */
	ret = nicodc_i2c_init(ndev);
	if (ret)
		return ret;

	return nicodc_modeset_init(ndev);
}

int nicodc_core_enable_irqs(struct nicodc_device *ndev)
{
	u32 irq_en = NICODC_GLOBAL_IRQ_ENABLE_WB_DONE_MASK |
		     NICODC_GLOBAL_IRQ_ENABLE_UNDERFLOW_MASK |
		     NICODC_GLOBAL_IRQ_ENABLE_HPD_CHANGE_MASK;

	if (ndev->is_ics55_asic || !ndev->caps.is_legacy_fpga_v01) {
		irq_en |= NICODC_GLOBAL_IRQ_ENABLE_BUS_ERR_MASK |
			  NICODC_GLOBAL_IRQ_ENABLE_WDOG_TIMEOUT_MASK;
		if (ndev->has_pull_dma && ndev->dma_is_asic)
			irq_en |= NICODC_GLOBAL_IRQ_ENABLE_SG_DMA_DONE_MASK;
	}

	if (ndev->cra)
		writel(ndev->has_pull_dma ? 0x00000003u : 0x00000001u,
		       ndev->cra + NICODC_CRA_PCI_IRQ_ENABLE);

	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_ENABLE, irq_en);
	ndev->irq_enabled = true;
	return 0;
}

void nicodc_core_disable_irqs(struct nicodc_device *ndev)
{
	if (!ndev->irq_enabled)
		return;

	nicodc_write32(ndev, NICODC_GLOBAL_IRQ_ENABLE, 0);
	if (ndev->cra)
		writel(0x0u, ndev->cra + NICODC_CRA_PCI_IRQ_ENABLE);
	free_irq(ndev->irq_num, ndev);
	if (ndev->irq_is_pci_vec && ndev->pdev)
		pci_free_irq_vectors(ndev->pdev);
	ndev->irq_enabled = false;
}

int nicodc_core_register(struct nicodc_device *ndev)
{
	int ret;

	ret = drm_dev_register(&ndev->drm, 0);
	if (ret) {
		nicodc_core_disable_irqs(ndev);
		cancel_work_sync(&ndev->hpd_work);
		drm_kms_helper_poll_fini(&ndev->drm);
		return ret;
	}

	dev_info(ndev->dev,
		 "nicodc ready (%s %s): ID=0x%08x CAPS=0x%08x(%s,%up) CHIP=0x%08x SHELL=0x%08x MEM=%s DMA=%s I2C=%s IRQ=%s\n",
		 ndev->bus_type == NICODC_BUS_PCI ? "PCIe" : "Platform",
		 ndev->is_ics55_asic ? "ICS55" : "MS1768",
		 ndev->global_id, ndev->caps.raw,
		 nicodc_profile_name(ndev->caps.profile_id),
		 ndev->caps.num_planes,
		 ndev->chip_id, ndev->shell_magic,
		 ndev->mem_mode == NICODC_MEM_SYS_DIRECT ? "sys-direct" :
		 (ndev->direct_vram ? "vram-direct-wc" : "vram-shadow32"),
		 ndev->has_pull_dma ? (ndev->dma_is_asic ? "asic-sg" : "shell-sg") : "cpu",
		 ndev->has_ddc_i2c ? "phy-i2c" : "none",
		 ndev->irq_enabled ? "enabled" : "polling");
	return 0;
}

void nicodc_core_remove(struct nicodc_device *ndev)
{
	if (!ndev)
		return;

	drm_dev_unregister(&ndev->drm);
	drm_atomic_helper_shutdown(&ndev->drm);
	drm_kms_helper_poll_fini(&ndev->drm);
	nicodc_core_disable_irqs(ndev);
	cancel_work_sync(&ndev->hpd_work);
}

void nicodc_core_shutdown(struct nicodc_device *ndev)
{
	if (ndev)
		drm_atomic_helper_shutdown(&ndev->drm);
}
