/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2026 Kiritake Kumi */
/*
 * nicodc_priv.h - Internal definitions for NICOWORKS nicodc Linux DRM/KMS driver
 *
 * Supports:
 *   - MS1768 FPGA PCIe card (0x1172:0xDC01, BAR0 CRA / BAR2 CSR / BAR4 VRAM + SHELL_DMA)
 *   - ICS55 Standalone ASIC PCIe / Host-bridge (dual Local VRAM + Direct System Memory)
 *   - ICS55 Shared-die MPW SoC Platform/DT Macro (Direct System Memory + DPI->HDMI bridge)
 */
#ifndef _NICODC_PRIV_H_
#define _NICODC_PRIV_H_

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/version.h>
#include <linux/workqueue.h>

#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>
#include <drm/drm_writeback.h>

#include "nicodc_regs.h"
#include "nicodc_ics55_hw.h"

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
#define nicodc_atomic_state_t struct drm_atomic_commit
#else
#define nicodc_atomic_state_t struct drm_atomic_state
#endif

#ifndef PCI_IRQ_INTX
#define PCI_IRQ_INTX PCI_IRQ_LEGACY
#endif

#define DRIVER_NAME	"nicodc"
#define DRIVER_DESC	"NICOWORKS nicodc (MS1768 FPGA / ICS55 ASIC) Display Controller DRM/KMS Driver"
#define DRIVER_MAJOR	2
#define DRIVER_MINOR	0
#define DRIVER_PATCH	0

#define NICODC_VRAM_ALIGN		SZ_64K
#define NICODC_PITCH_ALIGN		256u
#define NICODC_MAX_WIDTH		4096u
#define NICODC_MAX_HEIGHT		2160u
#define NICODC_DMA_MAX_DESCS		4096u

#define NICODC_CRA_PCI_IRQ_STATUS	0x0040u
#define NICODC_CRA_PCI_IRQ_ENABLE	0x0050u

enum nicodc_bus_type {
	NICODC_BUS_PCI = 0,
	NICODC_BUS_PLATFORM = 1,
};

enum nicodc_mem_mode {
	NICODC_MEM_LOCAL_VRAM = 0,
	NICODC_MEM_SYS_DIRECT = 1,
};

struct nicodc_pull_dma_desc {
	__le64 src_addr;	/* [47:0] Host DMA byte address (16-byte aligned) */
	__le32 dst_addr;	/* [30:0] Local VRAM byte offset (16-byte aligned) */
	__le32 len_flags;	/* [23:0] Transfer length in bytes (multiple of 16) */
} __packed;

struct nicodc_gem_object {
	struct drm_gem_object base;
	enum nicodc_mem_mode mem_mode;

	/* Local BAR4 VRAM backing (NICODC_MEM_LOCAL_VRAM) */
	struct drm_mm_node vram_node;
	u64 vram_offset;
	void *shadow;		/* Cacheable vmalloc_user() RAM (MS1768 rev<2 shadow mode) */
	void *vram_mirror;	/* Kernel mirror of current BAR4 VRAM contents */
	bool vram_synced;

	/* Direct System Memory / CMA backing (NICODC_MEM_SYS_DIRECT) */
	void *dma_vaddr;	/* Coherent WC kernel virtual address from dma_alloc_wc() */
	dma_addr_t dma_addr;	/* Hardware scanout/WB DMA address (48-bit) */
	bool prime_zero_copy;	/* True if imported PRIME sgt scanned out directly */

	/* Imported PRIME dma-buf tracking */
	struct sg_table *sgt;
	struct iosys_map prime_map;
	bool prime_mapped;
	bool prime_synced;

	struct mutex sync_lock;
};

struct nicodc_plane {
	struct drm_plane base;
	unsigned int hw_idx;
};

struct nicodc_device {
	struct drm_device drm;
	struct device *dev;
	struct pci_dev *pdev;	/* Non-NULL for PCIe devices */
	enum nicodc_bus_type bus_type;

	/* Hardware capabilities & feature detection */
	struct nicodc_hw_caps caps;
	u32 global_id;
	u32 global_version;
	u32 chip_id;
	u32 shell_magic;
	bool is_ics55_asic;
	bool has_shell_csr;
	bool has_cru;
	bool has_chip_sys;
	bool has_mem_route;

	/* MMIO & optional CRA / Local VRAM */
	void __iomem *cra;
	resource_size_t cra_len;

	void __iomem *mmio;
	resource_size_t mmio_len;

	resource_size_t vram_base;
	resource_size_t vram_size;
	void __iomem *vram_vaddr;
	bool vram_available;
	bool direct_vram;
	enum nicodc_mem_mode mem_mode;

	/* Local VRAM allocator & GEM telemetry */
	struct mutex vram_lock;
	struct drm_mm vram_mm;
	u64 vram_used;
	u32 gem_obj_count;
	u32 sys_gem_count;
	u64 prime_import_cnt;
	u64 prime_zerocopy_cnt;
	u64 prime_sync_cnt;
	u64 prime_clip_sync_cnt;
	u32 prime_last_cache_us;
	u32 prime_last_copy_us;

	/* Optional platform clocks & ICS55 CRU PLL state */
	struct clk *clk_core;
	struct clk *clk_pix;
	struct clk *clk_ref;
	u64 ref_clk_hz;
	struct nicodc_cru_pll_cfg last_pll_cfg;
	bool pll_configured;

	/* DPI output & external bridge (of_graph) */
	u32 dpi_mode;
	struct drm_bridge *ext_bridge;
	struct drm_connector *bridge_conn;

	/* PHY I2C / E-DDC adapter (0x1010..0x102C) */
	bool has_ddc_i2c;
	struct i2c_adapter ddc_adap;
	struct mutex i2c_lock;
	struct completion i2c_done;
	u32 i2c_clk_div;
	u64 i2c_xfer_cnt;
	u64 i2c_err_cnt;
	u64 i2c_recover_cnt;

	/* Unified SG DMA (ASIC 0x2100 or MS1768 Shell 0x4040) */
	bool has_pull_dma;
	bool dma_is_asic;
	u32 dma_reg_base;
	struct mutex dma_lock;
	struct completion dma_done;
	struct nicodc_pull_dma_desc *dma_descs;
	dma_addr_t dma_desc_phys;
	u64 dma_sync_cnt;
	u32 dma_last_bytes;
	u32 dma_last_cycles;
	u32 dma_last_us;

	/* DRM/KMS pipeline */
	struct nicodc_plane planes[NICODC_NUM_PLANES];
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_writeback_connector wb_conn;
	bool wb_registered;

	/* Runtime HW state & IRQ */
	struct mutex hw_lock;
	u32 commit_seq;
	u32 crtc_ctrl_shadow;
	bool crtc_enabled;
	bool fallback_forced;

	bool irq_enabled;
	int irq_num;
	bool irq_is_pci_vec;
	struct work_struct hpd_work;
	u64 bus_err_cnt;
	u64 wdog_timeout_cnt;
	u32 last_bus_err_status;

	/* Writeback job state */
	bool wb_pending;
	struct nicodc_gem_object *wb_gobj;
	size_t wb_fb_offset;
	size_t wb_copy_size;
	struct completion wb_done;
};

static inline struct nicodc_device *to_nicodc_dev(struct drm_device *dev)
{
	return container_of(dev, struct nicodc_device, drm);
}

static inline struct nicodc_gem_object *to_nicodc_gem(struct drm_gem_object *obj)
{
	return container_of(obj, struct nicodc_gem_object, base);
}

static inline struct nicodc_plane *to_nicodc_plane(struct drm_plane *plane)
{
	return container_of(plane, struct nicodc_plane, base);
}

static inline u32 nicodc_read32(struct nicodc_device *ndev, u32 reg)
{
	return readl(ndev->mmio + reg);
}

static inline void nicodc_write32(struct nicodc_device *ndev, u32 reg, u32 val)
{
	writel(val, ndev->mmio + reg);
}

/* Module parameters (defined in nicodc_drv.c) */
extern bool nicodc_force_connected;
extern int nicodc_use_irq;
extern bool nicodc_enable_crc;
extern unsigned int nicodc_write_pace_ns;
extern bool nicodc_enable_pull_dma;
extern int nicodc_direct_vram;
extern bool nicodc_enable_clkgate;
extern char *nicodc_mem_mode_param;
extern char *nicodc_dpi_mode_param;
extern unsigned int nicodc_ref_clk_khz;

/* Shared DRM driver descriptor & common probe/remove/IRQ entry points */
extern const struct drm_driver nicodc_drm_driver;

int nicodc_parse_dpi_mode_str(const char *str, u32 *mode_out);
int nicodc_parse_mem_mode_str(const char *str, enum nicodc_mem_mode *mode_out);
void nicodc_apply_mem_route(struct nicodc_device *ndev, enum nicodc_mem_mode mode);
irqreturn_t nicodc_irq_handler(int irq, void *data);
void nicodc_hpd_work_fn(struct work_struct *work);

int nicodc_core_init(struct nicodc_device *ndev);
int nicodc_core_enable_irqs(struct nicodc_device *ndev);
void nicodc_core_disable_irqs(struct nicodc_device *ndev);
int nicodc_core_register(struct nicodc_device *ndev);
void nicodc_core_remove(struct nicodc_device *ndev);
void nicodc_core_shutdown(struct nicodc_device *ndev);

/* Bus drivers (registered from nicodc_drv.c) */
#ifdef CONFIG_PCI
extern struct pci_driver nicodc_pci_driver;
#endif
extern struct platform_driver nicodc_platform_driver;

#endif /* _NICODC_PRIV_H_ */
