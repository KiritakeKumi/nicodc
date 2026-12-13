/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 Kiritake Kumi */
/*
 * nicodc_kms_test.c - Zero-dependency pure-C DRM/KMS test & bringup utility for nicodc
 *
 * Uses only Linux kernel UAPI headers (<drm/drm.h>, <drm/drm_mode.h>, <drm/drm_fourcc.h>)
 * with no libdrm dependency.
 *
 * Features:
 *   - Auto-discovers /dev/dri/card* matching driver "nicodc"
 *   - Modeset for 1080p (1920x1080@60), 720p (1280x720@60), or 1080p30 (1920x1080@30)
 *   - Double-buffered dumb buffers in BAR4 VRAM with crisp gradient/bars/grid/animated box
 *   - ARGB8888 cursor overlay (Plane 3) with smooth motion including negative-edge clipping
 *   - Atomic KMS (DRM_IOCTL_MODE_ATOMIC) or Legacy KMS (SETCRTC + PAGE_FLIP + CURSOR)
 *   - Hardware Writeback capture (--writeback-dump out.ppm) via WRITEBACK_FB_ID + out-fence
 *   - Direct PCIe BAR2 MMIO register diagnostic (--bar2-diag) via sysfs resource2
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <drm/drm.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode.h>

#include "nicodc_regs.h"

#ifndef DRM_PLANE_TYPE_OVERLAY
#define DRM_PLANE_TYPE_OVERLAY 0
#define DRM_PLANE_TYPE_PRIMARY 1
#define DRM_PLANE_TYPE_CURSOR  2
#endif

static volatile sig_atomic_t g_stop = 0;

static void handle_sigint(int sig)
{
	(void)sig;
	g_stop = 1;
}

static int drm_ioctl_retry(int fd, unsigned long req, void *arg)
{
	int ret;

	do {
		ret = ioctl(fd, req, arg);
	} while (ret < 0 && (errno == EINTR || errno == EAGAIN));
	return ret;
}

/* ========================================================================= */
/* BAR2 Direct MMIO Diagnostic (--bar2-diag)                                 */
/* ========================================================================= */

static int read_hex_file(const char *path, uint32_t *out)
{
	FILE *f = fopen(path, "r");
	unsigned int val = 0;

	if (!f)
		return -1;
	if (fscanf(f, "%x", &val) != 1) {
		fclose(f);
		return -1;
	}
	fclose(f);
	*out = val;
	return 0;
}

static int run_bar2_diag(void)
{
	DIR *dir = opendir("/sys/bus/pci/devices");
	struct dirent *de;
	char dev_path[512] = { 0 };
	char path[640];
	int fd;
	volatile uint32_t *mmio;
	uint32_t gid, gver, gcaps, irq_st, irq_en;
	uint32_t smagic, sstat, sctrl, sund, stxf, supt, svram;
	uint32_t cctrl, cstat, cseq, aseq, cund, ccrc, crc_r, crc_g, crc_b;
	uint32_t pstat, pos, pfreq;

	if (!dir) {
		perror("opendir(/sys/bus/pci/devices)");
		return 1;
	}

	while ((de = readdir(dir)) != NULL) {
		uint32_t ven = 0, dev = 0;

		if (de->d_name[0] == '.')
			continue;
		snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/vendor", de->d_name);
		if (read_hex_file(path, &ven) != 0 || ven != NICODC_PCI_VENDOR_ID)
			continue;
		snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/device", de->d_name);
		if (read_hex_file(path, &dev) != 0 || dev != NICODC_PCI_DEVICE_ID)
			continue;
		snprintf(dev_path, sizeof(dev_path), "/sys/bus/pci/devices/%s", de->d_name);
		break;
	}
	closedir(dir);

	if (!dev_path[0]) {
		fprintf(stderr, "nicodc PCIe device %04x:%04x not found in sysfs\n",
			NICODC_PCI_VENDOR_ID, NICODC_PCI_DEVICE_ID);
		return 1;
	}

	snprintf(path, sizeof(path), "%s/resource2", dev_path);
	fd = open(path, O_RDONLY | O_SYNC);
	if (fd < 0) {
		fprintf(stderr, "Failed to open %s: %s (run as root?)\n",
			path, strerror(errno));
		return 1;
	}

	mmio = mmap(NULL, 65536, PROT_READ, MAP_SHARED, fd, 0);
	if (mmio == MAP_FAILED) {
		perror("mmap(resource2)");
		close(fd);
		return 1;
	}

	gid    = mmio[NICODC_GLOBAL_ID >> 2];
	gver   = mmio[NICODC_GLOBAL_VERSION >> 2];
	gcaps  = mmio[NICODC_GLOBAL_CAPS >> 2];
	irq_st = mmio[NICODC_GLOBAL_IRQ_STATUS >> 2];
	irq_en = mmio[NICODC_GLOBAL_IRQ_ENABLE >> 2];

	smagic = mmio[NICODC_SHELL_MAGIC >> 2];
	sstat  = mmio[NICODC_SHELL_STATUS >> 2];
	sctrl  = mmio[NICODC_SHELL_CTRL >> 2];
	sund   = mmio[NICODC_SHELL_UNDERRUN_CNT >> 2];
	stxf   = mmio[NICODC_SHELL_TX_FRAME_CNT >> 2];
	supt   = mmio[NICODC_SHELL_UPTIME_SEC >> 2];
	svram  = mmio[NICODC_SHELL_VRAM_SIZE >> 2];

	cctrl  = mmio[NICODC_CRTC0_CTRL >> 2];
	cstat  = mmio[NICODC_CRTC0_STATUS >> 2];
	cseq   = mmio[NICODC_CRTC0_COMMIT_SEQ >> 2];
	aseq   = mmio[NICODC_CRTC0_ACTIVE_SEQ >> 2];
	cund   = mmio[NICODC_CRTC0_UNDERFLOW_CNT >> 2];
	ccrc   = mmio[NICODC_CRTC0_CRC_CTRL >> 2];
	crc_r  = mmio[NICODC_CRTC0_CRC_R >> 2];
	crc_g  = mmio[NICODC_CRTC0_CRC_G >> 2];
	crc_b  = mmio[NICODC_CRTC0_CRC_B >> 2];

	pstat  = mmio[NICODC_QSFP_HDMI_PHY_PHY_STATUS >> 2];
	pos    = mmio[NICODC_QSFP_HDMI_PHY_OVERSAMPLE_CFG >> 2];
	pfreq  = mmio[NICODC_QSFP_HDMI_PHY_TX_CLK_FREQ_HZ >> 2];

	printf("=== nicodc BAR2 MMIO Diagnostic (%s) ===\n", dev_path);
	printf("GLOBAL_ID          : 0x%08x (%s)\n", gid,
	       gid == NICODC_GLOBAL_ID_RESET ? "OK: NDC0" : "MISMATCH");
	printf("GLOBAL_VERSION     : 0x%08x (%u.%u.%u)\n", gver,
	       (gver >> 16) & 0xFFFFu, (gver >> 8) & 0xFFu, gver & 0xFFu);
	printf("GLOBAL_CAPS        : 0x%08x (crtcs=%u planes=%u ppc=%u t64k=%u yuv_sc=%u wb=%u crc=%u phy=%u)\n",
	       gcaps,
	       gcaps & 0xFu, (gcaps >> 4) & 0xFu, (gcaps >> 8) & 0xFu,
	       !!(gcaps & NICODC_GLOBAL_CAPS_HAS_T64K_MASK),
	       !!(gcaps & NICODC_GLOBAL_CAPS_HAS_YUV_SCALER_MASK),
	       !!(gcaps & NICODC_GLOBAL_CAPS_HAS_WRITEBACK_MASK),
	       !!(gcaps & NICODC_GLOBAL_CAPS_HAS_CRC_MASK),
	       !!(gcaps & NICODC_GLOBAL_CAPS_HAS_QSFP_PHY_MASK));
	printf("GLOBAL_IRQ         : status=0x%02x enable=0x%02x\n", irq_st, irq_en);
	printf("SHELL_MAGIC        : 0x%08x (%s)\n", smagic,
	       smagic == NICODC_SHELL_MAGIC_EXPECTED ? "OK: NDSH" : "MISMATCH");
	printf("SHELL_STATUS       : 0x%08x\n", sstat);
	printf("  ddr4_cal=%u fail=%u iopll=%u fpll=%u tx_ready=0x%x ds250=%u nb7=%u\n",
	       !!(sstat & NICODC_SHELL_STATUS_DDR4_CAL_SUCCESS),
	       !!(sstat & NICODC_SHELL_STATUS_DDR4_CAL_FAIL),
	       !!(sstat & NICODC_SHELL_STATUS_IOPLL_LOCKED),
	       !!(sstat & NICODC_SHELL_STATUS_FPLL_LOCKED),
	       (sstat & NICODC_SHELL_STATUS_TX_READY_MASK) >> NICODC_SHELL_STATUS_TX_READY_SHIFT,
	       !!(sstat & NICODC_SHELL_STATUS_DS250_READY),
	       !!(sstat & NICODC_SHELL_STATUS_NB7_READY));
	printf("  hpd=%u modprsl=%u pcie_dlup=%u ltssm=0x%02x lanes=%u speed=%u scanout=%u\n",
	       !!(sstat & NICODC_SHELL_STATUS_HPD),
	       !!(sstat & NICODC_SHELL_STATUS_MODPRSL),
	       !!(sstat & NICODC_SHELL_STATUS_PCIE_DLUP),
	       (sstat & NICODC_SHELL_STATUS_PCIE_LTSSM_MASK) >> NICODC_SHELL_STATUS_PCIE_LTSSM_SHIFT,
	       (sstat & NICODC_SHELL_STATUS_PCIE_LANE_ACT_MASK) >> NICODC_SHELL_STATUS_PCIE_LANE_ACT_SHIFT,
	       (sstat & NICODC_SHELL_STATUS_PCIE_SPEED_MASK) >> NICODC_SHELL_STATUS_PCIE_SPEED_SHIFT,
	       !!(sstat & NICODC_SHELL_STATUS_DC_SCANOUT_ACTIVE));
	printf("SHELL_CTRL         : 0x%08x\n", sctrl);
	printf("SHELL_UNDERRUN_CNT : %u\n", sund);
	printf("SHELL_TX_FRAME_CNT : %u\n", stxf);
	printf("SHELL_UPTIME_SEC   : %u s\n", supt);
	printf("SHELL_VRAM_SIZE    : 0x%08x (%u MiB)\n", svram, svram >> 20);
	printf("CRTC0_CTRL         : 0x%08x  CRTC0_STATUS: 0x%08x (line=%u)\n",
	       cctrl, cstat, (cstat >> 16) & 0xFFFFu);
	printf("CRTC0_SEQ          : commit=%u active=%u underflow=%u\n",
	       cseq, aseq, cund);
	printf("CRTC0_CRC          : ctrl=0x%02x R=0x%08x G=0x%08x B=0x%08x\n",
	       ccrc, crc_r, crc_g, crc_b);
	printf("QSFP_HDMI_PHY      : status=0x%08x oversample=%ux tx_clk=%u Hz\n",
	       pstat, pos & 0x7u, pfreq);

	munmap((void *)mmio, 65536);
	close(fd);
	return 0;
}

/* ========================================================================= */
/* DRM Helpers: Open, Dumb Buffers, Properties, Atomic Commits               */
/* ========================================================================= */

struct dumb_fb {
	uint32_t width;
	uint32_t height;
	uint32_t pitch;
	uint32_t handle;
	uint32_t fb_id;
	uint64_t size;
	uint8_t *map;
};

static int open_nicodc_device(const char *explicit_dev)
{
	char path[64];
	int i;

	if (explicit_dev) {
		int fd = open(explicit_dev, O_RDWR | O_CLOEXEC);

		if (fd < 0)
			fprintf(stderr, "Failed to open %s: %s\n",
				explicit_dev, strerror(errno));
		return fd;
	}

	for (i = 0; i < 16; i++) {
		char name[32] = { 0 };
		struct drm_version ver;
		int fd;

		snprintf(path, sizeof(path), "/dev/dri/card%d", i);
		fd = open(path, O_RDWR | O_CLOEXEC);
		if (fd < 0)
			continue;

		memset(&ver, 0, sizeof(ver));
		ver.name_len = sizeof(name) - 1;
		ver.name = name;
		if (drm_ioctl_retry(fd, DRM_IOCTL_VERSION, &ver) == 0 &&
		    strcmp(name, "nicodc") == 0) {
			printf("Opened %s (driver=%s %d.%d.%d)\n", path,
			       name, ver.version_major, ver.version_minor,
			       ver.version_patchlevel);
			return fd;
		}
		close(fd);
	}

	fprintf(stderr, "No /dev/dri/card* device found for driver \"nicodc\"\n");
	return -1;
}

static int create_dumb_fb(int fd, uint32_t w, uint32_t h, uint32_t fourcc,
			  struct dumb_fb *out)
{
	struct drm_mode_create_dumb creq;
	struct drm_mode_map_dumb mreq;
	struct drm_mode_fb_cmd2 fbcmd;
	struct drm_mode_destroy_dumb dreq;

	memset(out, 0, sizeof(*out));
	memset(&creq, 0, sizeof(creq));
	creq.width = w;
	creq.height = h;
	creq.bpp = 32;

	if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_CREATE_DUMB, &creq) < 0) {
		perror("DRM_IOCTL_MODE_CREATE_DUMB");
		return -1;
	}

	out->width = w;
	out->height = h;
	out->pitch = creq.pitch;
	out->handle = creq.handle;
	out->size = creq.size;

	memset(&fbcmd, 0, sizeof(fbcmd));
	fbcmd.width = w;
	fbcmd.height = h;
	fbcmd.pixel_format = fourcc;
	fbcmd.handles[0] = creq.handle;
	fbcmd.pitches[0] = creq.pitch;

	if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_ADDFB2, &fbcmd) < 0) {
		perror("DRM_IOCTL_MODE_ADDFB2");
		goto err_destroy;
	}
	out->fb_id = fbcmd.fb_id;

	memset(&mreq, 0, sizeof(mreq));
	mreq.handle = creq.handle;
	if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_MAP_DUMB, &mreq) < 0) {
		perror("DRM_IOCTL_MODE_MAP_DUMB");
		goto err_rmfb;
	}

	out->map = mmap(NULL, creq.size, PROT_READ | PROT_WRITE, MAP_SHARED,
			fd, (off_t)mreq.offset);
	if (out->map == MAP_FAILED) {
		perror("mmap(dumb)");
		out->map = NULL;
		goto err_rmfb;
	}

	return 0;

err_rmfb:
	drm_ioctl_retry(fd, DRM_IOCTL_MODE_RMFB, &out->fb_id);
err_destroy:
	memset(&dreq, 0, sizeof(dreq));
	dreq.handle = creq.handle;
	drm_ioctl_retry(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
	return -1;
}

static void destroy_dumb_fb(int fd, struct dumb_fb *fb)
{
	struct drm_mode_destroy_dumb dreq;

	if (fb->map) {
		munmap(fb->map, fb->size);
		fb->map = NULL;
	}
	if (fb->fb_id) {
		drm_ioctl_retry(fd, DRM_IOCTL_MODE_RMFB, &fb->fb_id);
		fb->fb_id = 0;
	}
	if (fb->handle) {
		memset(&dreq, 0, sizeof(dreq));
		dreq.handle = fb->handle;
		drm_ioctl_retry(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
		fb->handle = 0;
	}
}

static uint32_t find_prop_id(int fd, uint32_t obj_id, uint32_t obj_type,
			     const char *prop_name, uint64_t *cur_val)
{
	struct drm_mode_obj_get_properties props;
	uint32_t ids[64];
	uint64_t vals[64];
	uint32_t i;

	memset(&props, 0, sizeof(props));
	props.obj_id = obj_id;
	props.obj_type = obj_type;
	props.count_props = 64;
	props.props_ptr = (uintptr_t)ids;
	props.prop_values_ptr = (uintptr_t)vals;

	if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &props) < 0)
		return 0;

	if (props.count_props > 64)
		props.count_props = 64;

	for (i = 0; i < props.count_props; i++) {
		struct drm_mode_get_property gp;

		memset(&gp, 0, sizeof(gp));
		gp.prop_id = ids[i];
		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_GETPROPERTY, &gp) < 0)
			continue;
		if (strcmp(gp.name, prop_name) == 0) {
			if (cur_val)
				*cur_val = vals[i];
			return ids[i];
		}
	}
	return 0;
}

/* ========================================================================= */
/* Test Pattern & Cursor Renderers                                           */
/* ========================================================================= */

enum pattern_kind {
	PAT_ANIM = 0,
	PAT_GRADIENT,
	PAT_BARS,
	PAT_GRID,
};

static void draw_background(struct dumb_fb *fb, enum pattern_kind pat)
{
	static const uint32_t bars[8] = {
		0x00FFFFFF, 0x00FFFF00, 0x0000FFFF, 0x0000FF00,
		0x00FF00FF, 0x00FF0000, 0x000000FF, 0x00101010,
	};
	uint32_t y, x;

	for (y = 0; y < fb->height; y++) {
		volatile uint32_t *row = (volatile uint32_t *)(fb->map + (size_t)y * fb->pitch);

		for (x = 0; x < fb->width; x++) {
			uint32_t px = 0;

			if (pat == PAT_BARS) {
				uint32_t b = (x * 8u) / fb->width;
				px = bars[b < 8 ? b : 7];
			} else if (pat == PAT_GRID) {
				bool edge = (x == 0 || y == 0 ||
					     x == fb->width - 1 ||
					     y == fb->height - 1);
				bool line = ((x % 64u) == 0 || (y % 64u) == 0);
				if (edge)
					px = 0x00FF0000;
				else if (line)
					px = 0x00E0E0E0;
				else
					px = 0x00182436;
			} else if (pat == PAT_GRADIENT) {
				uint8_t r = (uint8_t)((x * 255u) / (fb->width - 1));
				uint8_t g = (uint8_t)((y * 255u) / (fb->height - 1));
				uint8_t b = (uint8_t)(255u - r);
				px = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
			} else {
				/* PAT_ANIM: top color-bar strip + smooth RGB gradient + crisp border */
				if (x < 4 || y < 4 || x >= fb->width - 4 || y >= fb->height - 4) {
					px = 0x00FFFFFF;
				} else if (y < fb->height / 6) {
					uint32_t b = (x * 8u) / fb->width;
					px = bars[b < 8 ? b : 7];
				} else {
					uint8_t r = (uint8_t)((x * 255u) / (fb->width - 1));
					uint8_t g = (uint8_t)((y * 255u) / (fb->height - 1));
					uint8_t b = (uint8_t)(((x ^ y) & 0x40) ? 0x50 : 0x20);
					px = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
				}
			}
			row[x] = px;
		}
	}
}

static void draw_bouncing_box(struct dumb_fb *fb, int bx, int by, int bw, int bh,
			      uint32_t color)
{
	int y, x;

	for (y = by; y < by + bh; y++) {
		volatile uint32_t *row;

		if (y < 0 || (uint32_t)y >= fb->height)
			continue;
		row = (volatile uint32_t *)(fb->map + (size_t)y * fb->pitch);
		for (x = bx; x < bx + bw; x++) {
			if (x < 0 || (uint32_t)x >= fb->width)
				continue;
			if (x < bx + 4 || x >= bx + bw - 4 ||
			    y < by + 4 || y >= by + bh - 4)
				row[x] = 0x00FFFFFF;
			else
				row[x] = color;
		}
	}
}

static void draw_argb_cursor(struct dumb_fb *cur)
{
	uint32_t y, x;

	for (y = 0; y < cur->height; y++) {
		volatile uint32_t *row = (volatile uint32_t *)(cur->map + (size_t)y * cur->pitch);

		for (x = 0; x < cur->width; x++) {
			/* Crisp semi-transparent crosshair + arrow pointer (premultiplied ARGB8888) */
			bool arrow = (x <= y && y < 44 && (x < 4 || y - x < 4 || y > 38)) ||
				     (x < y && y < 40);
			bool cross = (x >= 28 && x <= 35 && y < 64) ||
				     (y >= 28 && y <= 35 && x < 64);
			if (arrow) {
				bool border = (x < 3 || y - x < 3 || y >= 39);
				row[x] = border ? 0xFF000000u : 0xFFFFD800u;
			} else if (cross) {
				row[x] = 0x80008080u; /* 50% premultiplied cyan */
			} else {
				row[x] = 0x00000000u;
			}
		}
	}
}

static int write_ppm(const char *path, const struct dumb_fb *fb)
{
	FILE *f = fopen(path, "wb");
	uint8_t *line;
	uint32_t y, x;

	if (!f) {
		fprintf(stderr, "Failed to create %s: %s\n", path, strerror(errno));
		return -1;
	}

	line = malloc((size_t)fb->width * 3u);
	if (!line) {
		fclose(f);
		return -1;
	}

	fprintf(f, "P6\n%u %u\n255\n", fb->width, fb->height);
	for (y = 0; y < fb->height; y++) {
		const volatile uint32_t *src = (const volatile uint32_t *)(fb->map + (size_t)y * fb->pitch);

		for (x = 0; x < fb->width; x++) {
			uint32_t p = src[x];
			line[x * 3u + 0u] = (uint8_t)((p >> 16) & 0xFFu);
			line[x * 3u + 1u] = (uint8_t)((p >> 8) & 0xFFu);
			line[x * 3u + 2u] = (uint8_t)(p & 0xFFu);
		}
		if (fwrite(line, 1, (size_t)fb->width * 3u, f) != (size_t)fb->width * 3u) {
			perror("fwrite(ppm)");
			free(line);
			fclose(f);
			return -1;
		}
	}

	free(line);
	fclose(f);
	return 0;
}

/* ========================================================================= */
/* Atomic Commit Builder                                                     */
/* ========================================================================= */

#define MAX_ATOMIC_OBJS  8
#define MAX_ATOMIC_PROPS 64

struct atomic_req {
	uint32_t obj_ids[MAX_ATOMIC_OBJS];
	uint32_t obj_prop_cnt[MAX_ATOMIC_OBJS];
	uint32_t num_objs;

	uint32_t prop_ids[MAX_ATOMIC_PROPS];
	uint64_t prop_vals[MAX_ATOMIC_PROPS];
	uint32_t num_props;
};

static void atomic_add(struct atomic_req *req, uint32_t obj_id,
		       uint32_t prop_id, uint64_t val)
{
	if (!prop_id || req->num_props >= MAX_ATOMIC_PROPS)
		return;
	if (req->num_objs == 0 || req->obj_ids[req->num_objs - 1] != obj_id) {
		if (req->num_objs >= MAX_ATOMIC_OBJS)
			return;
		req->obj_ids[req->num_objs] = obj_id;
		req->obj_prop_cnt[req->num_objs] = 0;
		req->num_objs++;
	}
	req->prop_ids[req->num_props] = prop_id;
	req->prop_vals[req->num_props] = val;
	req->num_props++;
	req->obj_prop_cnt[req->num_objs - 1]++;
}

static int atomic_commit(int fd, struct atomic_req *req, uint32_t flags)
{
	struct drm_mode_atomic a;

	memset(&a, 0, sizeof(a));
	a.flags = flags;
	a.count_objs = req->num_objs;
	a.objs_ptr = (uintptr_t)req->obj_ids;
	a.count_props_ptr = (uintptr_t)req->obj_prop_cnt;
	a.props_ptr = (uintptr_t)req->prop_ids;
	a.prop_values_ptr = (uintptr_t)req->prop_vals;

	return drm_ioctl_retry(fd, DRM_IOCTL_MODE_ATOMIC, &a);
}

/* ========================================================================= */
/* Main KMS Bringup & Test Flow                                              */
/* ========================================================================= */

static void print_usage(const char *prog)
{
	printf("Usage: %s [options]\n"
	       "  --device /dev/dri/cardN   Explicit DRM device node (default: auto-detect nicodc)\n"
	       "  --mode 1080p|720p|1080p30 Video mode (default: 1080p)\n"
	       "  --pattern anim|gradient|bars|grid  Test pattern (default: anim)\n"
	       "  --frames N                Animation frames (default: 120; 0 = hold until Ctrl+C)\n"
	       "  --no-cursor               Disable ARGB8888 hardware cursor overlay\n"
	       "  --legacy                  Use legacy SETCRTC + PAGE_FLIP + CURSOR ioctls\n"
	       "  --atomic                  Use atomic KMS ioctls (default)\n"
	       "  --writeback-dump out.ppm  Capture live hardware writeback frame to PPM\n"
	       "  --bar2-diag               Dump PCIe BAR2 MMIO registers directly via sysfs\n"
	       "  --help                    Show this help\n",
	       prog);
}

int main(int argc, char **argv)
{
	const char *dev_arg = NULL;
	const char *mode_arg = "1080p";
	const char *wb_path = NULL;
	enum pattern_kind pat = PAT_ANIM;
	int frames = 120;
	bool use_cursor = true;
	bool use_atomic = true;
	bool bar2_diag = false;
	int i, fd = -1, rc = 1;

	uint32_t target_w = 1920, target_h = 1080, target_vrefresh = 60;
	struct drm_mode_card_res res;
	uint32_t crtc_ids[8] = { 0 }, conn_ids[8] = { 0 }, enc_ids[8] = { 0 }, fb_ids[8] = { 0 };
	uint32_t crtc_id = 0, dvid_conn_id = 0, wb_conn_id = 0;
	uint32_t primary_plane_id = 0, cursor_plane_id = 0;
	struct drm_mode_modeinfo chosen_mode;
	bool mode_found = false;

	struct dumb_fb fbs[2];
	struct dumb_fb cur_fb;
	struct dumb_fb wb_fb;
	bool has_fbs = false, has_cur = false, has_wb = false;
	uint32_t mode_blob_id = 0;

	memset(fbs, 0, sizeof(fbs));
	memset(&cur_fb, 0, sizeof(cur_fb));
	memset(&wb_fb, 0, sizeof(wb_fb));
	memset(&chosen_mode, 0, sizeof(chosen_mode));

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--bar2-diag")) {
			bar2_diag = true;
		} else if (!strcmp(argv[i], "--device") && i + 1 < argc) {
			dev_arg = argv[++i];
		} else if (!strcmp(argv[i], "--mode") && i + 1 < argc) {
			mode_arg = argv[++i];
		} else if (!strcmp(argv[i], "--pattern") && i + 1 < argc) {
			const char *p = argv[++i];
			if (!strcmp(p, "anim"))
				pat = PAT_ANIM;
			else if (!strcmp(p, "gradient"))
				pat = PAT_GRADIENT;
			else if (!strcmp(p, "bars"))
				pat = PAT_BARS;
			else if (!strcmp(p, "grid"))
				pat = PAT_GRID;
			else {
				fprintf(stderr, "Unknown pattern: %s\n", p);
				return 1;
			}
		} else if (!strcmp(argv[i], "--frames") && i + 1 < argc) {
			frames = atoi(argv[++i]);
		} else if (!strcmp(argv[i], "--no-cursor")) {
			use_cursor = false;
		} else if (!strcmp(argv[i], "--legacy")) {
			use_atomic = false;
		} else if (!strcmp(argv[i], "--atomic")) {
			use_atomic = true;
		} else if (!strcmp(argv[i], "--writeback-dump") && i + 1 < argc) {
			wb_path = argv[++i];
		} else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
			print_usage(argv[0]);
			return 0;
		} else {
			fprintf(stderr, "Unknown option: %s\n", argv[i]);
			print_usage(argv[0]);
			return 1;
		}
	}

	if (bar2_diag)
		return run_bar2_diag();

	if (!strcmp(mode_arg, "1080p") || !strcmp(mode_arg, "1080p60")) {
		target_w = 1920; target_h = 1080; target_vrefresh = 60;
	} else if (!strcmp(mode_arg, "720p") || !strcmp(mode_arg, "720p60")) {
		target_w = 1280; target_h = 720; target_vrefresh = 60;
	} else if (!strcmp(mode_arg, "1080p30")) {
		target_w = 1920; target_h = 1080; target_vrefresh = 30;
	} else {
		fprintf(stderr, "Unsupported --mode %s (use 1080p, 720p, or 1080p30)\n",
			mode_arg);
		return 1;
	}

	if (wb_path && !use_atomic) {
		printf("Note: --writeback-dump requires atomic KMS; enabling atomic mode.\n");
		use_atomic = true;
	}

	signal(SIGINT, handle_sigint);
	signal(SIGTERM, handle_sigint);

	fd = open_nicodc_device(dev_arg);
	if (fd < 0)
		return 1;

	/* Enable universal planes, atomic, and writeback connectors */
	{
		struct drm_set_client_cap cap;

		cap.capability = DRM_CLIENT_CAP_UNIVERSAL_PLANES;
		cap.value = 1;
		drm_ioctl_retry(fd, DRM_IOCTL_SET_CLIENT_CAP, &cap);

		if (use_atomic) {
			cap.capability = DRM_CLIENT_CAP_ATOMIC;
			cap.value = 1;
			if (drm_ioctl_retry(fd, DRM_IOCTL_SET_CLIENT_CAP, &cap) < 0) {
				perror("DRM_CLIENT_CAP_ATOMIC");
				goto cleanup;
			}
			cap.capability = DRM_CLIENT_CAP_WRITEBACK_CONNECTORS;
			cap.value = 1;
			drm_ioctl_retry(fd, DRM_IOCTL_SET_CLIENT_CAP, &cap);
		}
	}

	/* Query CRTCs and Connectors */
	memset(&res, 0, sizeof(res));
	res.count_crtcs = 8;
	res.count_connectors = 8;
	res.count_encoders = 8;
	res.count_fbs = 8;
	res.crtc_id_ptr = (uintptr_t)crtc_ids;
	res.connector_id_ptr = (uintptr_t)conn_ids;
	res.encoder_id_ptr = (uintptr_t)enc_ids;
	res.fb_id_ptr = (uintptr_t)fb_ids;

	if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0) {
		perror("DRM_IOCTL_MODE_GETRESOURCES");
		goto cleanup;
	}
	if (res.count_crtcs == 0 || res.count_connectors == 0) {
		fprintf(stderr, "No CRTCs or connectors reported\n");
		goto cleanup;
	}
	crtc_id = crtc_ids[0];

	for (uint32_t c = 0; c < res.count_connectors && c < 8; c++) {
		struct drm_mode_get_connector conn;
		struct drm_mode_modeinfo modes[16];
		uint32_t props[32], encs[8];
		uint64_t pvals[32];

		/* Pass 1: count_modes=0 triggers kernel fill_modes() connector probe */
		memset(&conn, 0, sizeof(conn));
		conn.connector_id = conn_ids[c];
		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) < 0)
			continue;

		/* Pass 2: fetch probed modes, properties, and encoders */
		memset(&conn, 0, sizeof(conn));
		conn.connector_id = conn_ids[c];
		conn.count_modes = 16;
		conn.count_props = 32;
		conn.count_encoders = 8;
		conn.modes_ptr = (uintptr_t)modes;
		conn.props_ptr = (uintptr_t)props;
		conn.prop_values_ptr = (uintptr_t)pvals;
		conn.encoders_ptr = (uintptr_t)encs;

		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) < 0)
			continue;

		if (conn.connector_type == DRM_MODE_CONNECTOR_WRITEBACK) {
			wb_conn_id = conn.connector_id;
			printf("Found Writeback connector id=%u\n", wb_conn_id);
			continue;
		}

		if (!dvid_conn_id) {
			dvid_conn_id = conn.connector_id;
			printf("Found Display connector id=%u type=%u modes=%u\n",
			       dvid_conn_id, conn.connector_type, conn.count_modes);
			for (uint32_t m = 0; m < conn.count_modes && m < 16; m++) {
				if (modes[m].hdisplay == target_w &&
				    modes[m].vdisplay == target_h &&
				    modes[m].vrefresh == target_vrefresh) {
					chosen_mode = modes[m];
					mode_found = true;
					break;
				}
			}
			if (!mode_found && conn.count_modes > 0) {
				chosen_mode = modes[0];
				mode_found = true;
			}
		}
	}

	if (!dvid_conn_id || !mode_found) {
		fprintf(stderr, "No usable display connector or mode found\n");
		goto cleanup;
	}

	printf("Selected mode: %ux%u@%uHz (clock=%u kHz, name=%s)\n",
	       chosen_mode.hdisplay, chosen_mode.vdisplay, chosen_mode.vrefresh,
	       chosen_mode.clock, chosen_mode.name);

	/* Discover primary & cursor planes */
	{
		struct drm_mode_get_plane_res pres;
		uint32_t pids[16] = { 0 };

		memset(&pres, 0, sizeof(pres));
		pres.count_planes = 16;
		pres.plane_id_ptr = (uintptr_t)pids;
		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &pres) == 0) {
			for (uint32_t p = 0; p < pres.count_planes && p < 16; p++) {
				uint64_t ptype = 0;

				if (find_prop_id(fd, pids[p], DRM_MODE_OBJECT_PLANE,
						 "type", &ptype)) {
					if (ptype == DRM_PLANE_TYPE_PRIMARY && !primary_plane_id)
						primary_plane_id = pids[p];
					else if (ptype == DRM_PLANE_TYPE_CURSOR && !cursor_plane_id)
						cursor_plane_id = pids[p];
				}
			}
		}
	}
	printf("CRTC=%u PrimaryPlane=%u CursorPlane=%u\n",
	       crtc_id, primary_plane_id, cursor_plane_id);

	/* Allocate double-buffered primary framebuffers in BAR4 VRAM */
	if (create_dumb_fb(fd, chosen_mode.hdisplay, chosen_mode.vdisplay,
			   DRM_FORMAT_XRGB8888, &fbs[0]) < 0 ||
	    create_dumb_fb(fd, chosen_mode.hdisplay, chosen_mode.vdisplay,
			   DRM_FORMAT_XRGB8888, &fbs[1]) < 0)
		goto cleanup;
	has_fbs = true;

	draw_background(&fbs[0], pat);
	draw_background(&fbs[1], pat);

	if (use_cursor && cursor_plane_id) {
		if (create_dumb_fb(fd, 64, 64, DRM_FORMAT_ARGB8888, &cur_fb) == 0) {
			draw_argb_cursor(&cur_fb);
			has_cur = true;
		}
	}

	if (use_atomic) {
		struct drm_mode_create_blob blob;
		struct atomic_req req;
		uint32_t p_conn_crtc = find_prop_id(fd, dvid_conn_id, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", NULL);
		uint32_t p_crtc_active = find_prop_id(fd, crtc_id, DRM_MODE_OBJECT_CRTC, "ACTIVE", NULL);
		uint32_t p_crtc_mode = find_prop_id(fd, crtc_id, DRM_MODE_OBJECT_CRTC, "MODE_ID", NULL);

		uint32_t p0_fb = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "FB_ID", NULL);
		uint32_t p0_crtc = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_ID", NULL);
		uint32_t p0_sx = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_X", NULL);
		uint32_t p0_sy = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_Y", NULL);
		uint32_t p0_sw = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_W", NULL);
		uint32_t p0_sh = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_H", NULL);
		uint32_t p0_cx = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_X", NULL);
		uint32_t p0_cy = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_Y", NULL);
		uint32_t p0_cw = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_W", NULL);
		uint32_t p0_ch = find_prop_id(fd, primary_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_H", NULL);

		uint32_t c_fb = 0, c_crtc = 0, c_sx = 0, c_sy = 0, c_sw = 0, c_sh = 0;
		uint32_t c_cx = 0, c_cy = 0, c_cw = 0, c_ch = 0;

		if (has_cur) {
			c_fb   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "FB_ID", NULL);
			c_crtc = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_ID", NULL);
			c_sx   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_X", NULL);
			c_sy   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_Y", NULL);
			c_sw   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_W", NULL);
			c_sh   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "SRC_H", NULL);
			c_cx   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_X", NULL);
			c_cy   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_Y", NULL);
			c_cw   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_W", NULL);
			c_ch   = find_prop_id(fd, cursor_plane_id, DRM_MODE_OBJECT_PLANE, "CRTC_H", NULL);
		}

		memset(&blob, 0, sizeof(blob));
		blob.data = (uintptr_t)&chosen_mode;
		blob.length = sizeof(chosen_mode);
		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_CREATEPROPBLOB, &blob) < 0) {
			perror("DRM_IOCTL_MODE_CREATEPROPBLOB");
			goto cleanup;
		}
		mode_blob_id = blob.blob_id;

		/* Initial Atomic Modeset */
		memset(&req, 0, sizeof(req));
		atomic_add(&req, dvid_conn_id, p_conn_crtc, crtc_id);
		atomic_add(&req, crtc_id, p_crtc_active, 1);
		atomic_add(&req, crtc_id, p_crtc_mode, mode_blob_id);
		atomic_add(&req, primary_plane_id, p0_fb, fbs[0].fb_id);
		atomic_add(&req, primary_plane_id, p0_crtc, crtc_id);
		atomic_add(&req, primary_plane_id, p0_sx, 0);
		atomic_add(&req, primary_plane_id, p0_sy, 0);
		atomic_add(&req, primary_plane_id, p0_sw, (uint64_t)chosen_mode.hdisplay << 16);
		atomic_add(&req, primary_plane_id, p0_sh, (uint64_t)chosen_mode.vdisplay << 16);
		atomic_add(&req, primary_plane_id, p0_cx, 0);
		atomic_add(&req, primary_plane_id, p0_cy, 0);
		atomic_add(&req, primary_plane_id, p0_cw, chosen_mode.hdisplay);
		atomic_add(&req, primary_plane_id, p0_ch, chosen_mode.vdisplay);
		if (has_cur) {
			atomic_add(&req, cursor_plane_id, c_fb, cur_fb.fb_id);
			atomic_add(&req, cursor_plane_id, c_crtc, crtc_id);
			atomic_add(&req, cursor_plane_id, c_sx, 0);
			atomic_add(&req, cursor_plane_id, c_sy, 0);
			atomic_add(&req, cursor_plane_id, c_sw, 64ULL << 16);
			atomic_add(&req, cursor_plane_id, c_sh, 64ULL << 16);
			atomic_add(&req, cursor_plane_id, c_cx, (uint64_t)(int64_t)(-16));
			atomic_add(&req, cursor_plane_id, c_cy, (uint64_t)(int64_t)(-16));
			atomic_add(&req, cursor_plane_id, c_cw, 64);
			atomic_add(&req, cursor_plane_id, c_ch, 64);
		}

		if (atomic_commit(fd, &req, DRM_MODE_ATOMIC_ALLOW_MODESET) < 0) {
			perror("DRM_IOCTL_MODE_ATOMIC (modeset)");
			goto cleanup;
		}
		printf("Atomic modeset succeeded!\n");
		fflush(stdout);

		/* Optional hardware writeback capture */
		if (wb_path) {
			if (!wb_conn_id) {
				fprintf(stderr, "No writeback connector available\n");
				goto cleanup;
			}
			if (create_dumb_fb(fd, chosen_mode.hdisplay, chosen_mode.vdisplay,
					   DRM_FORMAT_XRGB8888, &wb_fb) < 0)
				goto cleanup;
			has_wb = true;

			int32_t out_fence_fd = -1;
			uint32_t p_wb_crtc = find_prop_id(fd, wb_conn_id, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", NULL);
			uint32_t p_wb_fb = find_prop_id(fd, wb_conn_id, DRM_MODE_OBJECT_CONNECTOR, "WRITEBACK_FB_ID", NULL);
			uint32_t p_wb_fence = find_prop_id(fd, wb_conn_id, DRM_MODE_OBJECT_CONNECTOR, "WRITEBACK_OUT_FENCE_PTR", NULL);

			memset(&req, 0, sizeof(req));
			atomic_add(&req, wb_conn_id, p_wb_crtc, crtc_id);
			atomic_add(&req, wb_conn_id, p_wb_fb, wb_fb.fb_id);
			atomic_add(&req, wb_conn_id, p_wb_fence, (uint64_t)(uintptr_t)&out_fence_fd);

			printf("Submitting atomic writeback commit...\n");
			fflush(stdout);
			if (atomic_commit(fd, &req, DRM_MODE_ATOMIC_ALLOW_MODESET) < 0) {
				perror("DRM_IOCTL_MODE_ATOMIC (writeback)");
				goto cleanup;
			}
			printf("Atomic writeback commit returned (fence=%d), waiting...\n", out_fence_fd);
			fflush(stdout);
			if (out_fence_fd >= 0) {
				struct pollfd pfd = { .fd = out_fence_fd, .events = POLLIN };
				int pret = poll(&pfd, 1, 1000);
				close(out_fence_fd);
				if (pret <= 0) {
					fprintf(stderr, "Writeback fence timeout/error (ret=%d)\n", pret);
					goto cleanup;
				}
			}
			printf("Writeback fence signaled, reading PPM from BAR4...\n");
			fflush(stdout);
			if (write_ppm(wb_path, &wb_fb) == 0) {
				printf("Writeback frame captured to %s (%ux%u)\n",
				       wb_path, wb_fb.width, wb_fb.height);
				fflush(stdout);
			}
		}

		/* Animation loop (bouncing box + moving cursor with negative edge sweep) */
		int bx = 120, by = 240, vx = 7, vy = 5;
		int bw = 180, bh = 120;
		int cx = -24, cy = -24, cvx = 5, cvy = 3;
		int idx = 0;

		for (int f = 0; !g_stop && (frames == 0 || f < frames); f++) {
			idx ^= 1;
			if (pat == PAT_ANIM) {
				draw_background(&fbs[idx], PAT_ANIM);
				draw_bouncing_box(&fbs[idx], bx, by, bw, bh, 0x00E02040);
				bx += vx;
				by += vy;
				if (bx < 16 || bx + bw > (int)chosen_mode.hdisplay - 16)
					vx = -vx;
				if (by < (int)(chosen_mode.vdisplay / 6) + 8 ||
				    by + bh > (int)chosen_mode.vdisplay - 16)
					vy = -vy;
			}

			memset(&req, 0, sizeof(req));
			atomic_add(&req, primary_plane_id, p0_fb, fbs[idx].fb_id);
			if (has_cur) {
				atomic_add(&req, cursor_plane_id, c_cx, (uint64_t)(int64_t)cx);
				atomic_add(&req, cursor_plane_id, c_cy, (uint64_t)(int64_t)cy);
				cx += cvx;
				cy += cvy;
				if (cx < -32 || cx > (int)chosen_mode.hdisplay - 32)
					cvx = -cvx;
				if (cy < -32 || cy > (int)chosen_mode.vdisplay - 32)
					cvy = -cvy;
			}

			if (atomic_commit(fd, &req, 0) < 0) {
				perror("DRM_IOCTL_MODE_ATOMIC (flip)");
				goto cleanup;
			}
			usleep(16667);
		}
	} else {
		/* Legacy KMS path: SETCRTC + PAGE_FLIP + CURSOR */
		struct drm_mode_crtc set_crtc;
		struct drm_mode_cursor cur_cmd;
		int bx = 120, by = 240, vx = 7, vy = 5;
		int bw = 180, bh = 120;
		int cx = -24, cy = -24, cvx = 5, cvy = 3;
		int idx = 0;

		memset(&set_crtc, 0, sizeof(set_crtc));
		set_crtc.crtc_id = crtc_id;
		set_crtc.fb_id = fbs[0].fb_id;
		set_crtc.set_connectors_ptr = (uintptr_t)&dvid_conn_id;
		set_crtc.count_connectors = 1;
		set_crtc.mode = chosen_mode;
		set_crtc.mode_valid = 1;

		if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_SETCRTC, &set_crtc) < 0) {
			perror("DRM_IOCTL_MODE_SETCRTC");
			goto cleanup;
		}
		printf("Legacy modeset succeeded!\n");

		if (has_cur) {
			memset(&cur_cmd, 0, sizeof(cur_cmd));
			cur_cmd.flags = DRM_MODE_CURSOR_BO;
			cur_cmd.crtc_id = crtc_id;
			cur_cmd.width = 64;
			cur_cmd.height = 64;
			cur_cmd.handle = cur_fb.handle;
			drm_ioctl_retry(fd, DRM_IOCTL_MODE_CURSOR, &cur_cmd);
		}

		for (int f = 0; !g_stop && (frames == 0 || f < frames); f++) {
			struct drm_mode_crtc_page_flip flip;

			idx ^= 1;
			if (pat == PAT_ANIM) {
				draw_background(&fbs[idx], PAT_ANIM);
				draw_bouncing_box(&fbs[idx], bx, by, bw, bh, 0x0020C060);
				bx += vx;
				by += vy;
				if (bx < 16 || bx + bw > (int)chosen_mode.hdisplay - 16)
					vx = -vx;
				if (by < (int)(chosen_mode.vdisplay / 6) + 8 ||
				    by + bh > (int)chosen_mode.vdisplay - 16)
					vy = -vy;
			}

			memset(&flip, 0, sizeof(flip));
			flip.crtc_id = crtc_id;
			flip.fb_id = fbs[idx].fb_id;
			if (drm_ioctl_retry(fd, DRM_IOCTL_MODE_PAGE_FLIP, &flip) < 0) {
				perror("DRM_IOCTL_MODE_PAGE_FLIP");
				goto cleanup;
			}

			if (has_cur) {
				memset(&cur_cmd, 0, sizeof(cur_cmd));
				cur_cmd.flags = DRM_MODE_CURSOR_MOVE;
				cur_cmd.crtc_id = crtc_id;
				cur_cmd.x = cx;
				cur_cmd.y = cy;
				drm_ioctl_retry(fd, DRM_IOCTL_MODE_CURSOR, &cur_cmd);
				cx += cvx;
				cy += cvy;
				if (cx < -32 || cx > (int)chosen_mode.hdisplay - 32)
					cvx = -cvx;
				if (cy < -32 || cy > (int)chosen_mode.vdisplay - 32)
					cvy = -cvy;
			}
			usleep(16667);
		}
	}

	rc = 0;

cleanup:
	if (mode_blob_id) {
		struct drm_mode_destroy_blob dblob = { .blob_id = mode_blob_id };
		drm_ioctl_retry(fd, DRM_IOCTL_MODE_DESTROYPROPBLOB, &dblob);
	}
	if (has_wb)
		destroy_dumb_fb(fd, &wb_fb);
	if (has_cur)
		destroy_dumb_fb(fd, &cur_fb);
	if (has_fbs) {
		destroy_dumb_fb(fd, &fbs[0]);
		destroy_dumb_fb(fd, &fbs[1]);
	}
	if (fd >= 0)
		close(fd);
	return rc;
}
