/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* Copyright (c) 2026 Kiritake Kumi */
/*
 * nicodc_ics55_hw.h - Pure-C ICS55 ASIC capability decoder & ECOS PLL calculator
 *
 * Dual-use header shared verbatim between the Linux DRM/KMS driver (nicodc.ko)
 * and userspace/host unit tests (test_cru_calc.c).
 */
#ifndef _NICODC_ICS55_HW_H_
#define _NICODC_ICS55_HW_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#endif

#include "nicodc_regs.h"

/* ICS55 ECOS PLL operating bounds (ICsprout 55nm LL-ULP) */
#define NICODC_ECOS_VCO_MIN_HZ		500000000ULL	/* 500 MHz */
#define NICODC_ECOS_VCO_MAX_HZ		1200000000ULL	/* 1200 MHz */
#define NICODC_ECOS_PFD_MIN_HZ		1000000ULL	/* 1 MHz */
#define NICODC_ECOS_PFD_MAX_HZ		50000000ULL	/* 50 MHz */
#define NICODC_ECOS_REFDIV_MIN		1u
#define NICODC_ECOS_REFDIV_MAX		63u
#define NICODC_ECOS_FBDIV_MIN		8u
#define NICODC_ECOS_FBDIV_MAX		4095u
#define NICODC_ECOS_POSTDIV_MIN		1u
#define NICODC_ECOS_POSTDIV_MAX		255u
#define NICODC_ECOS_FRAC_BITS		24u
#define NICODC_ECOS_FRAC_SCALE		(1ULL << NICODC_ECOS_FRAC_BITS)
#define NICODC_ECOS_DEFAULT_REF_HZ	27000000ULL	/* 27 MHz XTAL */

static inline uint64_t nicodc_div64_rem(uint64_t dividend, uint64_t divisor,
					uint64_t *rem_out)
{
#ifdef __KERNEL__
	u64 rem = 0;
	u64 q = div64_u64_rem(dividend, divisor, &rem);

	if (rem_out)
		*rem_out = rem;
	return q;
#else
	if (rem_out)
		*rem_out = dividend % divisor;
	return dividend / divisor;
#endif
}

static inline uint64_t nicodc_div64(uint64_t dividend, uint64_t divisor)
{
#ifdef __KERNEL__
	return div64_u64(dividend, divisor);
#else
	return dividend / divisor;
#endif
}

/* ========================================================================= */
/* NICODC_GLOBAL_CAPS Hardware Capability Discovery                          */
/* ========================================================================= */

struct nicodc_hw_caps {
	uint32_t raw;
	uint8_t num_crtcs;
	uint8_t num_planes;
	uint8_t ppc;
	uint8_t profile_id;
	bool has_t64k;
	bool has_yuv_scaler;
	bool has_writeback;
	bool has_crc;
	bool has_qsfp_phy;
	bool has_dpi_out;
	bool has_local_vram;
	bool has_sys_direct;
	bool has_plane_lut;
	bool has_t64k_linebuf;
	bool is_legacy_fpga_v01;
};

static inline const char *nicodc_profile_name(uint8_t profile_id)
{
	switch (profile_id) {
	case NICODC_PROFILE_ID_FULL:
		return "FULL";
	case NICODC_PROFILE_ID_MPW_BASIC:
		return "MPW_BASIC";
	default:
		return "UNKNOWN";
	}
}

static inline const char *nicodc_dpi_mode_name(uint32_t dpi_mode)
{
	switch (dpi_mode) {
	case NICODC_DPI_MODE_RGB24_SDR:
		return "rgb24-sdr";
	case NICODC_DPI_MODE_RGB12_DDR:
		return "rgb12-ddr";
	case NICODC_DPI_MODE_YUV422_16_DDR:
		return "yuv422-16-ddr";
	default:
		return "unknown";
	}
}

/*
 * Decode NICODC_GLOBAL_CAPS (0x0008).
 *
 * Legacy MS1768 FPGA v0.1 bitstreams set GLOBAL_CAPS = 0x0000F141 (bits [23:16]
 * reserved 0) and expose SHELL_MAGIC == "NDSH" at 0x4000. When is_legacy_fpga_shell
 * is true and bits [23:16] are all zero, infer MS1768 FPGA capabilities for 100%
 * backward compatibility.
 */
static inline void nicodc_decode_caps(uint32_t raw_caps,
				      bool is_legacy_fpga_shell,
				      struct nicodc_hw_caps *caps)
{
	uint32_t ext_bits = (raw_caps >> 16) & 0xFFu;

	caps->raw = raw_caps;
	caps->num_crtcs = (uint8_t)((raw_caps & NICODC_GLOBAL_CAPS_NUM_CRTCS_MASK) >>
				    NICODC_GLOBAL_CAPS_NUM_CRTCS_SHIFT);
	caps->num_planes = (uint8_t)((raw_caps & NICODC_GLOBAL_CAPS_NUM_PLANES_MASK) >>
				     NICODC_GLOBAL_CAPS_NUM_PLANES_SHIFT);
	caps->ppc = (uint8_t)((raw_caps & NICODC_GLOBAL_CAPS_PPC_MASK) >>
			      NICODC_GLOBAL_CAPS_PPC_SHIFT);

	if (caps->num_crtcs == 0)
		caps->num_crtcs = 1;
	if (caps->num_planes == 0)
		caps->num_planes = 4;
	if (caps->num_planes > NICODC_NUM_PLANES)
		caps->num_planes = NICODC_NUM_PLANES;
	if (caps->ppc == 0)
		caps->ppc = 1;

	caps->has_t64k = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_T64K_MASK);
	caps->has_yuv_scaler = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_YUV_SCALER_MASK);
	caps->has_writeback = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_WRITEBACK_MASK);
	caps->has_crc = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_CRC_MASK);

	if (is_legacy_fpga_shell && ext_bits == 0u) {
		caps->is_legacy_fpga_v01 = true;
		caps->has_qsfp_phy = true;
		caps->has_dpi_out = false;
		caps->has_local_vram = true;
		caps->has_sys_direct = false;
		caps->has_plane_lut = true;
		caps->has_t64k_linebuf = false;
		caps->profile_id = NICODC_PROFILE_ID_FULL;
	} else {
		caps->is_legacy_fpga_v01 = false;
		caps->has_qsfp_phy = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_QSFP_PHY_MASK);
		caps->has_dpi_out = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_DPI_OUT_MASK);
		caps->has_local_vram = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_LOCAL_VRAM_MASK);
		caps->has_sys_direct = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_SYS_DIRECT_MASK);
		caps->has_plane_lut = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_PLANE_LUT_MASK);
		caps->has_t64k_linebuf = !!(raw_caps & NICODC_GLOBAL_CAPS_HAS_T64K_LINEBUF_MASK);
		caps->profile_id = (uint8_t)((raw_caps & NICODC_GLOBAL_CAPS_PROFILE_ID_MASK) >>
					     NICODC_GLOBAL_CAPS_PROFILE_ID_SHIFT);
	}
}

/* ========================================================================= */
/* ICS55 CRU ECOS Pixel PLL Calculator (500-1200 MHz VCO, Integer/Frac-N)    */
/* ========================================================================= */

struct nicodc_cru_pll_cfg {
	uint32_t refdiv;	/* [5:0]  1..63 */
	uint32_t fbdiv;		/* [27:16] 8..4095 */
	uint32_t frac;		/* [23:0] 0..2^24-1 */
	bool frac_en;		/* [31] 0=integer-N, 1=fractional-N */
	uint32_t post_div;	/* [7:0]  1..255 */
	uint64_t pfd_hz;
	uint64_t vco_hz;
	uint64_t actual_pix_hz;
	uint64_t error_hz;
};

static inline uint64_t nicodc_cru_eval_vco_hz(uint64_t ref_hz,
					      uint32_t refdiv,
					      uint32_t fbdiv,
					      uint32_t frac)
{
	uint64_t rem = 0;
	uint64_t int_part;
	uint64_t frac_num, frac_den;

	if (!refdiv)
		return 0;

	int_part = nicodc_div64_rem(ref_hz * fbdiv, refdiv, &rem);
	if (!frac && !rem)
		return int_part;

	frac_num = (rem << NICODC_ECOS_FRAC_BITS) + (ref_hz * (uint64_t)frac);
	frac_den = (uint64_t)refdiv << NICODC_ECOS_FRAC_BITS;
	return int_part + nicodc_div64(frac_num + (frac_den >> 1), frac_den);
}

static inline uint64_t nicodc_cru_eval_pix_hz(uint64_t ref_hz,
					      uint32_t refdiv,
					      uint32_t fbdiv,
					      uint32_t frac,
					      uint32_t post_div)
{
	uint64_t den = (uint64_t)refdiv * (uint64_t)post_div;
	uint64_t rem = 0;
	uint64_t int_part;
	uint64_t frac_num, frac_den;

	if (!den)
		return 0;

	int_part = nicodc_div64_rem(ref_hz * fbdiv, den, &rem);
	if (!frac && !rem)
		return int_part;

	frac_num = (rem << NICODC_ECOS_FRAC_BITS) + (ref_hz * (uint64_t)frac);
	frac_den = den << NICODC_ECOS_FRAC_BITS;
	return int_part + nicodc_div64(frac_num + (frac_den >> 1), frac_den);
}

static inline bool nicodc_cru_candidate_better(const struct nicodc_cru_pll_cfg *cand,
					       const struct nicodc_cru_pll_cfg *best)
{
	/* 1. Strictly smaller frequency error wins */
	if (cand->error_hz != best->error_hz)
		return cand->error_hz < best->error_hz;

	/* 2. Integer-N (lower jitter, no sigma-delta spurs) preferred over Fractional-N */
	if (cand->frac_en != best->frac_en)
		return !cand->frac_en;

	/* 3. Higher PFD frequency (lower refdiv) improves phase noise and lock time */
	if (cand->refdiv != best->refdiv)
		return cand->refdiv < best->refdiv;

	/* 4. Lower VCO within 500-1200 MHz reduces dynamic power (e.g. 594/4 vs 1188/8) */
	if (cand->vco_hz != best->vco_hz)
		return cand->vco_hz < best->vco_hz;

	return cand->post_div < best->post_div;
}

/*
 * Compute ICS55 ECOS Pixel PLL dividers (REFDIV, FBDIV, FRAC/FRAC_EN, POST_DIV)
 * for an arbitrary target pixel clock (Hz) from reference clock ref_hz (Hz).
 *
 * Guarantees VCO in [500 MHz, 1200 MHz] and PFD in [1 MHz, 50 MHz].
 * Returns 0 on success, -EINVAL if no valid PLL configuration exists.
 */
static inline int nicodc_cru_calc_pix_pll(uint64_t ref_hz,
					  uint64_t target_pix_hz,
					  struct nicodc_cru_pll_cfg *out)
{
	struct nicodc_cru_pll_cfg best;
	bool found = false;
	uint32_t post_div, refdiv;

	if (!out || ref_hz < NICODC_ECOS_PFD_MIN_HZ || target_pix_hz == 0)
		return -EINVAL;

	/* Minimum achievable pixel clock is VCO_MIN / POSTDIV_MAX (~1.96 MHz) */
	if (target_pix_hz > NICODC_ECOS_VCO_MAX_HZ)
		return -EINVAL;

	best.error_hz = ~0ULL;
	best.frac_en = true;
	best.pfd_hz = 0;
	best.vco_hz = ~0ULL;
	best.refdiv = NICODC_ECOS_REFDIV_MAX;
	best.post_div = NICODC_ECOS_POSTDIV_MAX;
	best.fbdiv = 0;
	best.frac = 0;
	best.actual_pix_hz = 0;

	for (post_div = NICODC_ECOS_POSTDIV_MIN;
	     post_div <= NICODC_ECOS_POSTDIV_MAX;
	     post_div++) {
		uint64_t target_vco = target_pix_hz * (uint64_t)post_div;

		if (target_vco < NICODC_ECOS_VCO_MIN_HZ)
			continue;
		if (target_vco > NICODC_ECOS_VCO_MAX_HZ)
			break;

		for (refdiv = NICODC_ECOS_REFDIV_MIN;
		     refdiv <= NICODC_ECOS_REFDIV_MAX;
		     refdiv++) {
			uint64_t pfd_hz = nicodc_div64(ref_hz, refdiv);
			uint64_t rem = 0;
			uint64_t fb_floor, frac_val;
			uint64_t fb_int;
			int mode;

			if (pfd_hz < NICODC_ECOS_PFD_MIN_HZ)
				break;
			if (pfd_hz > NICODC_ECOS_PFD_MAX_HZ)
				continue;

			fb_floor = nicodc_div64_rem(target_vco * (uint64_t)refdiv,
						    ref_hz, &rem);

			/* mode 0: integer-N (rounded), mode 1: 24-bit fractional-N */
			for (mode = 0; mode < 2; mode++) {
				struct nicodc_cru_pll_cfg cand;

				if (mode == 0) {
					fb_int = fb_floor + ((rem * 2ULL >= ref_hz) ? 1ULL : 0ULL);
					frac_val = 0;
					cand.frac_en = false;
				} else {
					if (rem == 0)
						continue; /* already exact in integer-N */
					fb_int = fb_floor;
					frac_val = nicodc_div64((rem << NICODC_ECOS_FRAC_BITS) +
								(ref_hz >> 1),
								ref_hz);
					if (frac_val >= NICODC_ECOS_FRAC_SCALE) {
						fb_int++;
						frac_val = 0;
					}
					cand.frac_en = (frac_val != 0);
				}

				if (fb_int < NICODC_ECOS_FBDIV_MIN ||
				    fb_int > NICODC_ECOS_FBDIV_MAX)
					continue;

				cand.refdiv = refdiv;
				cand.fbdiv = (uint32_t)fb_int;
				cand.frac = (uint32_t)frac_val;
				cand.post_div = post_div;
				cand.pfd_hz = pfd_hz;
				cand.vco_hz = nicodc_cru_eval_vco_hz(ref_hz,
								     cand.refdiv,
								     cand.fbdiv,
								     cand.frac);
				if (cand.vco_hz < NICODC_ECOS_VCO_MIN_HZ ||
				    cand.vco_hz > NICODC_ECOS_VCO_MAX_HZ)
					continue;

				cand.actual_pix_hz = nicodc_cru_eval_pix_hz(ref_hz,
									    cand.refdiv,
									    cand.fbdiv,
									    cand.frac,
									    cand.post_div);
				cand.error_hz = (cand.actual_pix_hz >= target_pix_hz) ?
						(cand.actual_pix_hz - target_pix_hz) :
						(target_pix_hz - cand.actual_pix_hz);

				if (!found || nicodc_cru_candidate_better(&cand, &best)) {
					best = cand;
					found = true;
				}
			}
		}
	}

	if (!found)
		return -EINVAL;

	*out = best;
	return 0;
}

static inline uint32_t nicodc_cru_pack_cfg0(const struct nicodc_cru_pll_cfg *cfg)
{
	return ((cfg->refdiv << NICODC_CRU_PIX_PLL_CFG0_REFDIV_SHIFT) &
		NICODC_CRU_PIX_PLL_CFG0_REFDIV_MASK) |
	       ((cfg->fbdiv << NICODC_CRU_PIX_PLL_CFG0_FBDIV_SHIFT) &
		NICODC_CRU_PIX_PLL_CFG0_FBDIV_MASK);
}

static inline uint32_t nicodc_cru_pack_cfg1(const struct nicodc_cru_pll_cfg *cfg)
{
	uint32_t v = (cfg->frac << NICODC_CRU_PIX_PLL_CFG1_FRAC_SHIFT) &
		     NICODC_CRU_PIX_PLL_CFG1_FRAC_MASK;

	if (cfg->frac_en)
		v |= NICODC_CRU_PIX_PLL_CFG1_FRAC_EN_MASK;
	return v;
}

static inline uint32_t nicodc_cru_pack_div_cfg(const struct nicodc_cru_pll_cfg *cfg,
					       bool ddr_half_en)
{
	uint32_t v = (cfg->post_div << NICODC_CRU_PIX_DIV_CFG_POST_DIV_SHIFT) &
		     NICODC_CRU_PIX_DIV_CFG_POST_DIV_MASK;

	if (ddr_half_en)
		v |= NICODC_CRU_PIX_DIV_CFG_DDR_HALF_EN_MASK;
	return v;
}

#endif /* _NICODC_ICS55_HW_H_ */
