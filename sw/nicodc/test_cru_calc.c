/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* Copyright (c) 2026 Kiritake Kumi */
/*
 * test_cru_calc.c - Host userspace unit test for NICOWORKS nicodc ICS55 ASIC
 *                   CRU ECOS Pixel PLL divider calculator and GLOBAL_CAPS decoder.
 *
 * Build & run:
 *   gcc -Wall -Wextra -Werror test_cru_calc.c -o test_cru_calc && ./test_cru_calc
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "nicodc_ics55_hw.h"

struct pll_test_case {
	const char *name;
	uint64_t ref_hz;
	uint64_t target_pix_hz;
	uint64_t max_err_ppm;
	bool expect_int_n; /* true if an exact integer-N solution must exist */
};

static int g_failures = 0;

#define CHECK(cond, fmt, ...)                                                  \
	do {                                                                   \
		if (!(cond)) {                                                 \
			fprintf(stderr, "FAIL [%s:%d]: " fmt "\n",             \
				__FILE__, __LINE__, ##__VA_ARGS__);            \
			g_failures++;                                          \
		}                                                              \
	} while (0)

static void test_regmap_offsets(void)
{
	printf("=== Register Map Contract Check ===\n");
	CHECK(NICODC_GLOBAL_ID == 0x0000u, "GLOBAL_ID offset");
	CHECK(NICODC_GLOBAL_CAPS == 0x0008u, "GLOBAL_CAPS offset");
	CHECK(NICODC_GLOBAL_BUS_ERR_STATUS == 0x0018u, "BUS_ERR_STATUS offset");
	CHECK(NICODC_GLOBAL_CLKGATE_CTRL == 0x001Cu, "CLKGATE_CTRL offset");
	CHECK(NICODC_CRTC0_VRR_CTRL == 0x015Cu, "CRTC0_VRR_CTRL offset");
	CHECK(NICODC_QSFP_HDMI_PHY_I2C_CTRL == 0x1010u, "PHY_I2C_CTRL offset");
	CHECK(NICODC_QSFP_HDMI_PHY_DPI_CTRL == 0x1028u, "PHY_DPI_CTRL offset");
	CHECK(NICODC_QSFP_HDMI_PHY_I2C_EDDC_SEG == 0x102Cu, "PHY_I2C_EDDC_SEG offset");
	CHECK(NICODC_CRU_PLL_CTRL == 0x2000u, "CRU_PLL_CTRL offset");
	CHECK(NICODC_CRU_PLL_STATUS == 0x2004u, "CRU_PLL_STATUS offset");
	CHECK(NICODC_CRU_PIX_PLL_CFG0 == 0x2008u, "CRU_PIX_PLL_CFG0 offset");
	CHECK(NICODC_CRU_PIX_PLL_CFG1 == 0x200Cu, "CRU_PIX_PLL_CFG1 offset");
	CHECK(NICODC_CRU_PIX_DIV_CFG == 0x2010u, "CRU_PIX_DIV_CFG offset");
	CHECK(NICODC_SG_DMA_DMA_ID == 0x2100u, "SG_DMA_ID offset");
	CHECK(NICODC_SG_DMA_MEM_ROUTE_CFG == 0x2120u, "SG_DMA_MEM_ROUTE_CFG offset");
	CHECK(NICODC_CHIP_SYS_CHIP_ID == 0x2200u, "CHIP_SYS_CHIP_ID offset");
	CHECK(NICODC_SHELL_MAGIC == 0x4000u, "SHELL_MAGIC offset");
	CHECK(NICODC_SHELL_DMA_MAGIC == 0x4040u, "SHELL_DMA_MAGIC offset");
	printf("  All register offsets verified.\n\n");
}

static void test_cru_pll_modes(void)
{
	static const struct pll_test_case cases[] = {
		/* Standard 27 MHz XTAL (ICS55 default) */
		{ "1080p60 (27M ref)",         27000000ULL, 148500000ULL,  5, true  },
		{ "720p60 (27M ref)",          27000000ULL,  74250000ULL,  5, true  },
		{ "1080p30 (27M ref)",         27000000ULL,  74250000ULL,  5, true  },
		{ "800x600@60 (27M ref)",      27000000ULL,  40000000ULL,  5, true  },
		{ "640x480@60 (27M ref)",      27000000ULL,  25175000ULL, 10, false },
		{ "1600x900@60 DMT (27M ref)", 27000000ULL, 108000000ULL,  5, true  },
		{ "1600x900@60 RB (27M ref)",  27000000ULL,  97750000ULL,  5, true  },
		{ "1080p59.94 NTSC (27M ref)", 27000000ULL, 148351648ULL,  5, false },
		{ "Panel Frac-N (27M ref)",    27000000ULL, 138651000ULL,  5, false },
		/* Alternate 24 MHz SoC XTAL */
		{ "1080p60 (24M ref)",         24000000ULL, 148500000ULL,  5, true  },
		{ "720p60 (24M ref)",          24000000ULL,  74250000ULL,  5, true  },
		{ "800x600@60 (24M ref)",      24000000ULL,  40000000ULL,  5, true  },
		{ "640x480@60 (24M ref)",      24000000ULL,  25175000ULL, 10, false },
		{ "1600x900@60 DMT (24M ref)", 24000000ULL, 108000000ULL,  5, true  },
		/* Alternate 25 MHz Ethernet/SoC XTAL */
		{ "1080p60 (25M ref)",         25000000ULL, 148500000ULL,  5, false },
		{ "800x600@60 (25M ref)",      25000000ULL,  40000000ULL,  5, true  },
		{ "640x480@60 (25M ref)",      25000000ULL,  25175000ULL, 10, false },
	};
	size_t i;

	printf("=== ICS55 ECOS Pixel PLL Calculator Tests ===\n");
	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const struct pll_test_case *tc = &cases[i];
		struct nicodc_cru_pll_cfg cfg;
		uint32_t cfg0, cfg1, div_cfg;
		uint64_t err_ppm;
		int ret;

		ret = nicodc_cru_calc_pix_pll(tc->ref_hz, tc->target_pix_hz, &cfg);
		CHECK(ret == 0, "%s: calc failed (ret=%d)", tc->name, ret);
		if (ret != 0)
			continue;

		err_ppm = (cfg.error_hz * 1000000ULL) / tc->target_pix_hz;
		cfg0 = nicodc_cru_pack_cfg0(&cfg);
		cfg1 = nicodc_cru_pack_cfg1(&cfg);
		div_cfg = nicodc_cru_pack_div_cfg(&cfg, false);

		printf("  %-26s: VCO=%4" PRIu64 ".%03" PRIu64 " MHz / %-2u = %3" PRIu64 ".%06" PRIu64
		       " MHz (err=%" PRIu64 " Hz, %" PRIu64 " ppm) N=%-2u M=%-3u frac=0x%06x(%s) [CFG0=0x%08x CFG1=0x%08x DIV=0x%03x]\n",
		       tc->name,
		       cfg.vco_hz / 1000000ULL, (cfg.vco_hz % 1000000ULL) / 1000ULL,
		       cfg.post_div,
		       cfg.actual_pix_hz / 1000000ULL, cfg.actual_pix_hz % 1000000ULL,
		       cfg.error_hz, err_ppm,
		       cfg.refdiv, cfg.fbdiv, cfg.frac,
		       cfg.frac_en ? "frac" : "int ",
		       cfg0, cfg1, div_cfg);

		CHECK(cfg.vco_hz >= NICODC_ECOS_VCO_MIN_HZ &&
		      cfg.vco_hz <= NICODC_ECOS_VCO_MAX_HZ,
		      "%s: VCO %" PRIu64 " out of [500, 1200] MHz", tc->name, cfg.vco_hz);
		CHECK(cfg.pfd_hz >= NICODC_ECOS_PFD_MIN_HZ &&
		      cfg.pfd_hz <= NICODC_ECOS_PFD_MAX_HZ,
		      "%s: PFD %" PRIu64 " out of [1, 50] MHz", tc->name, cfg.pfd_hz);
		CHECK(cfg.refdiv >= NICODC_ECOS_REFDIV_MIN &&
		      cfg.refdiv <= NICODC_ECOS_REFDIV_MAX,
		      "%s: refdiv %u out of range", tc->name, cfg.refdiv);
		CHECK(cfg.fbdiv >= NICODC_ECOS_FBDIV_MIN &&
		      cfg.fbdiv <= NICODC_ECOS_FBDIV_MAX,
		      "%s: fbdiv %u out of range", tc->name, cfg.fbdiv);
		CHECK(cfg.post_div >= NICODC_ECOS_POSTDIV_MIN &&
		      cfg.post_div <= NICODC_ECOS_POSTDIV_MAX,
		      "%s: post_div %u out of range", tc->name, cfg.post_div);
		CHECK(err_ppm <= tc->max_err_ppm,
		      "%s: error %" PRIu64 " ppm > %" PRIu64 " ppm",
		      tc->name, err_ppm, tc->max_err_ppm);
		if (tc->expect_int_n)
			CHECK(!cfg.frac_en, "%s: expected integer-N solution", tc->name);

		/* Verify register bitfield round-trip */
		CHECK(((cfg0 & NICODC_CRU_PIX_PLL_CFG0_REFDIV_MASK) >>
		       NICODC_CRU_PIX_PLL_CFG0_REFDIV_SHIFT) == cfg.refdiv,
		      "%s: CFG0 REFDIV round-trip", tc->name);
		CHECK(((cfg0 & NICODC_CRU_PIX_PLL_CFG0_FBDIV_MASK) >>
		       NICODC_CRU_PIX_PLL_CFG0_FBDIV_SHIFT) == cfg.fbdiv,
		      "%s: CFG0 FBDIV round-trip", tc->name);
		CHECK(((cfg1 & NICODC_CRU_PIX_PLL_CFG1_FRAC_MASK) >>
		       NICODC_CRU_PIX_PLL_CFG1_FRAC_SHIFT) == cfg.frac,
		      "%s: CFG1 FRAC round-trip", tc->name);
		CHECK(!!(cfg1 & NICODC_CRU_PIX_PLL_CFG1_FRAC_EN_MASK) == cfg.frac_en,
		      "%s: CFG1 FRAC_EN round-trip", tc->name);
		CHECK((div_cfg & NICODC_CRU_PIX_DIV_CFG_POST_DIV_MASK) == cfg.post_div,
		      "%s: DIV_CFG POST_DIV round-trip", tc->name);
	}

	/* Verify invalid edge cases are cleanly rejected */
	{
		struct nicodc_cru_pll_cfg bad;

		CHECK(nicodc_cru_calc_pix_pll(0, 148500000ULL, &bad) == -EINVAL,
		      "zero ref_hz must fail");
		CHECK(nicodc_cru_calc_pix_pll(27000000ULL, 0, &bad) == -EINVAL,
		      "zero target_pix_hz must fail");
		CHECK(nicodc_cru_calc_pix_pll(27000000ULL, 1500000000ULL, &bad) == -EINVAL,
		      "target > VCO_MAX must fail");
		CHECK(nicodc_cru_calc_pix_pll(27000000ULL, 1000000ULL, &bad) == -EINVAL,
		      "target < VCO_MIN/255 must fail");
	}
	printf("\n");
}

static void test_caps_decoding(void)
{
	struct nicodc_hw_caps caps;
	uint32_t raw_full, raw_mpw;

	printf("=== NICODC_GLOBAL_CAPS Decoding Tests ===\n");

	/* 1. Legacy MS1768 FPGA v0.1 (0x0000F141 + SHELL_MAGIC="NDSH") */
	nicodc_decode_caps(0x0000F141u, true, &caps);
	printf("  Legacy MS1768 FPGA : raw=0x%08x profile=%s planes=%u ppc=%u lut=%u scaler=%u wb=%u qsfp=%u dpi=%u vram=%u sys=%u\n",
	       caps.raw, nicodc_profile_name(caps.profile_id),
	       caps.num_planes, caps.ppc, caps.has_plane_lut, caps.has_yuv_scaler,
	       caps.has_writeback, caps.has_qsfp_phy, caps.has_dpi_out,
	       caps.has_local_vram, caps.has_sys_direct);
	CHECK(caps.is_legacy_fpga_v01, "legacy FPGA flag");
	CHECK(caps.num_crtcs == 1 && caps.num_planes == 4 && caps.ppc == 1, "legacy counts");
	CHECK(caps.has_yuv_scaler && caps.has_writeback && caps.has_crc && caps.has_t64k, "legacy core caps");
	CHECK(caps.has_qsfp_phy && caps.has_local_vram && !caps.has_dpi_out && !caps.has_sys_direct, "legacy inferred caps");

	/* 2. ICS55 FULL Standalone ASIC (PROFILE_ID=0, 4 planes, dual mem, DPI, plane LUT, scaler, WB) */
	raw_full = (1u << NICODC_GLOBAL_CAPS_NUM_CRTCS_SHIFT) |
		   (4u << NICODC_GLOBAL_CAPS_NUM_PLANES_SHIFT) |
		   (1u << NICODC_GLOBAL_CAPS_PPC_SHIFT) |
		   NICODC_GLOBAL_CAPS_HAS_T64K_MASK |
		   NICODC_GLOBAL_CAPS_HAS_YUV_SCALER_MASK |
		   NICODC_GLOBAL_CAPS_HAS_WRITEBACK_MASK |
		   NICODC_GLOBAL_CAPS_HAS_CRC_MASK |
		   NICODC_GLOBAL_CAPS_HAS_DPI_OUT_MASK |
		   NICODC_GLOBAL_CAPS_HAS_LOCAL_VRAM_MASK |
		   NICODC_GLOBAL_CAPS_HAS_SYS_DIRECT_MASK |
		   NICODC_GLOBAL_CAPS_HAS_PLANE_LUT_MASK |
		   NICODC_GLOBAL_CAPS_HAS_T64K_LINEBUF_MASK |
		   (NICODC_PROFILE_ID_FULL << NICODC_GLOBAL_CAPS_PROFILE_ID_SHIFT);
	nicodc_decode_caps(raw_full, false, &caps);
	printf("  ICS55 FULL ASIC    : raw=0x%08x profile=%s planes=%u ppc=%u lut=%u scaler=%u wb=%u qsfp=%u dpi=%u vram=%u sys=%u t64k_lb=%u\n",
	       caps.raw, nicodc_profile_name(caps.profile_id),
	       caps.num_planes, caps.ppc, caps.has_plane_lut, caps.has_yuv_scaler,
	       caps.has_writeback, caps.has_qsfp_phy, caps.has_dpi_out,
	       caps.has_local_vram, caps.has_sys_direct, caps.has_t64k_linebuf);
	CHECK(!caps.is_legacy_fpga_v01, "ICS55 FULL not legacy");
	CHECK(caps.profile_id == NICODC_PROFILE_ID_FULL, "ICS55 FULL profile_id");
	CHECK(caps.num_planes == 4, "ICS55 FULL 4 planes");
	CHECK(caps.has_plane_lut && caps.has_yuv_scaler && caps.has_writeback, "ICS55 FULL features");
	CHECK(caps.has_dpi_out && caps.has_local_vram && caps.has_sys_direct && caps.has_t64k_linebuf,
	      "ICS55 FULL dual-mem & DPI");
	CHECK(!caps.has_qsfp_phy, "ICS55 FULL no QSFP");

	/* 3. ICS55 MPW_BASIC SoC Macro (PROFILE_ID=1, 2 planes, no plane LUT, no scaler, DPI, sys-direct only) */
	raw_mpw = (1u << NICODC_GLOBAL_CAPS_NUM_CRTCS_SHIFT) |
		  (2u << NICODC_GLOBAL_CAPS_NUM_PLANES_SHIFT) |
		  (1u << NICODC_GLOBAL_CAPS_PPC_SHIFT) |
		  NICODC_GLOBAL_CAPS_HAS_WRITEBACK_MASK |
		  NICODC_GLOBAL_CAPS_HAS_CRC_MASK |
		  NICODC_GLOBAL_CAPS_HAS_DPI_OUT_MASK |
		  NICODC_GLOBAL_CAPS_HAS_SYS_DIRECT_MASK |
		  (NICODC_PROFILE_ID_MPW_BASIC << NICODC_GLOBAL_CAPS_PROFILE_ID_SHIFT);
	nicodc_decode_caps(raw_mpw, false, &caps);
	printf("  ICS55 MPW_BASIC SoC: raw=0x%08x profile=%s planes=%u ppc=%u lut=%u scaler=%u wb=%u qsfp=%u dpi=%u vram=%u sys=%u\n",
	       caps.raw, nicodc_profile_name(caps.profile_id),
	       caps.num_planes, caps.ppc, caps.has_plane_lut, caps.has_yuv_scaler,
	       caps.has_writeback, caps.has_qsfp_phy, caps.has_dpi_out,
	       caps.has_local_vram, caps.has_sys_direct);
	CHECK(!caps.is_legacy_fpga_v01, "ICS55 MPW not legacy");
	CHECK(caps.profile_id == NICODC_PROFILE_ID_MPW_BASIC, "ICS55 MPW profile_id");
	CHECK(caps.num_planes == 2, "ICS55 MPW 2 planes");
	CHECK(!caps.has_plane_lut && !caps.has_yuv_scaler && !caps.has_local_vram,
	      "ICS55 MPW trimmed features");
	CHECK(caps.has_dpi_out && caps.has_sys_direct && caps.has_writeback && caps.has_crc,
	      "ICS55 MPW enabled features");
	printf("\n");
}

int main(void)
{
	test_regmap_offsets();
	test_cru_pll_modes();
	test_caps_decoding();

	if (g_failures == 0) {
		printf("PASS: All ICS55 CRU PLL & GLOBAL_CAPS unit tests succeeded!\n");
		return 0;
	}
	fprintf(stderr, "FAILED: %d assertion(s) failed.\n", g_failures);
	return 1;
}
