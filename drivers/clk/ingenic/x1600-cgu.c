// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Ingenic X1600 SoC CGU driver
 *
 * Copyright (c) 2013-2015 Imagination Technologies
 * Author: Paul Burton <paul.burton@mips.com>
 * Copyright (c) 2020 周琰杰 (Zhou Yanjie) <zhouyanjie@wanyeetech.com>
 * Copyright (c) 2023, 2024 Paul Boddie <paul@boddie.org.uk>
 */

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/iopoll.h>
#include <linux/rational.h>
#include <linux/of.h>

#include <dt-bindings/clock/ingenic,x1600-cgu.h>

#include "cgu.h"
#include "pm.h"

/* CGU register offsets */
#define CGU_REG_CLOCKCONTROL	0x00
#define CGU_REG_LCR		0x04
#define CGU_REG_CPPCR		0x0c
#define CGU_REG_APLL		0x10
#define CGU_REG_MPLL		0x14
#define CGU_REG_EPLL		0x18
#define CGU_REG_CLKGR0		0x20
#define CGU_REG_OPCR		0x24
#define CGU_REG_CLKGR1		0x28
#define CGU_REG_DDRCDR		0x2c
#define CGU_REG_CPSPR		0x34
#define CGU_REG_CPSPPR		0x38
#define CGU_REG_USBPCR		0x3c
#define CGU_REG_USBRDT		0x40
#define CGU_REG_USBVBFIL	0x44
#define CGU_REG_USBPCR1		0x48
#define CGU_REG_MACCDR		0x54
#define CGU_REG_SSICDR		0x5c
#define CGU_REG_I2S0CDR		0x60
#define CGU_REG_LPCDR		0x64
#define CGU_REG_MSC0CDR		0x68
#define CGU_REG_PWMCDR		0x6c
#define CGU_REG_I2S0CDR1	0x70
#define CGU_REG_SFCCDR		0x74
#define CGU_REG_CIMCDR		0x78
#define CGU_REG_I2S1CDR		0x7c
#define CGU_REG_I2S1CDR1	0x80
#define CGU_REG_APLLFRAC	0x84
#define CGU_REG_MPLLFRAC	0x88
#define CGU_REG_EPLLFRAC	0x8c
#define CGU_REG_CAN0CDR		0xa0
#define CGU_REG_MSC1CDR		0xa4
#define CGU_REG_CAN1CDR		0xa8
#define CGU_REG_CDBUSCDR	0xac
#define CGU_REG_CMP_INTR	0xb0
#define CGU_REG_CMP_INTRE	0xb4
#define CGU_REG_CMP_SFTINT	0xbc
#define CGU_REG_DRCG		0xd0
#define CGU_REG_CLOCKSTATUS	0xd4
#define CGU_REG_MPHY0C		0xe4

/* bits within the OPCR register */
#define OPCR_SPENDN0		BIT(7)
#define OPCR_GATEUSBPHYCLK	BIT(23)

static int x1600_otg_phy_enable(struct clk_hw *hw)
{
	struct ingenic_cgu *cgu = to_ingenic_clk(hw)->cgu;
	void __iomem *reg_opcr = cgu->base + CGU_REG_OPCR;
	unsigned long flags;

	spin_lock_irqsave(&cgu->lock, flags);
	writel((readl(reg_opcr) & ~OPCR_GATEUSBPHYCLK) | OPCR_SPENDN0, reg_opcr);
	spin_unlock_irqrestore(&cgu->lock, flags);

	return 0;
}

static void x1600_otg_phy_disable(struct clk_hw *hw)
{
	struct ingenic_cgu *cgu = to_ingenic_clk(hw)->cgu;
	void __iomem *reg_opcr = cgu->base + CGU_REG_OPCR;
	unsigned long flags;

	spin_lock_irqsave(&cgu->lock, flags);
	writel((readl(reg_opcr) & ~OPCR_SPENDN0) | OPCR_GATEUSBPHYCLK, reg_opcr);
	spin_unlock_irqrestore(&cgu->lock, flags);
}

static int x1600_otg_phy_is_enabled(struct clk_hw *hw)
{
	struct ingenic_cgu *cgu = to_ingenic_clk(hw)->cgu;
	void __iomem *reg_opcr = cgu->base + CGU_REG_OPCR;

	return (readl(reg_opcr) & (OPCR_SPENDN0 | OPCR_GATEUSBPHYCLK)) == OPCR_SPENDN0;
}

static u8 x1600_otg_phy_get_parent(struct clk_hw *hw)
{
	return 0;
}

static const struct clk_ops x1600_otg_phy_ops = {
	.enable		= x1600_otg_phy_enable,
	.disable	= x1600_otg_phy_disable,
	.is_enabled	= x1600_otg_phy_is_enabled,
	.get_parent	= x1600_otg_phy_get_parent,
};

static void
x1600_pll_calc_m_n_od(const struct ingenic_cgu_pll_info *pll_info,
		      unsigned long rate, unsigned long parent_rate,
		      unsigned int *pm, unsigned int *pn, unsigned int *pod,
		      unsigned int *pod1)
{
	const unsigned int od_max = pll_info->od_max;
	const unsigned int od1_max = pll_info->od1_max;
	const unsigned int m_max = GENMASK(pll_info->m_bits - 1, 0);
	const unsigned int n_max = GENMASK(pll_info->n_bits - 1, 0);
	const unsigned long fvco_min = 600000000, fvco_max = 2400000000UL;
	unsigned int product, min_product, max_product, od, od1;
	unsigned long m, n, fvco;

	if (!rate || !parent_rate)
		return;

	min_product = (fvco_min - 1) / rate + 1;
	max_product = min_t(unsigned long, fvco_max / rate, od_max * od1_max);

	for (product = min_product; product <= max_product; product++) {
		for (od = min_t(unsigned int, int_sqrt(product), od_max); od; od--) {
			if (product % od)
				continue;
			od1 = product / od;
			if (od1 > od1_max)
				continue;

			/* The product bound keeps rate * product within FVCO. */
			fvco = rate * product;
			rational_best_approximation(fvco, parent_rate, m_max,
						    n_max, &m, &n);
			if (!m || !n)
				continue;
			fvco = div_u64((u64)parent_rate * m, n);
			if (fvco < fvco_min || fvco > fvco_max)
				continue;

			*pm = m;
			*pn = n;
			*pod = od;
			*pod1 = od1;
			return;
		}
	}
}

static const struct ingenic_cgu_clk_info x1600_cgu_clocks[] = {
	/* External clocks */

	[X1600_CLK_EXCLK] = { "ext", CGU_CLK_EXT },
	[X1600_CLK_RTCLK] = { "rtc", CGU_CLK_EXT },
	[X1600_CLK_12M] = { "clk12m", CGU_CLK_EXT },

	/* PLLs */

#define DEF_PLL(name, bp) { \
	.reg = CGU_REG_ ## name, \
	.rate_multiplier = 1, \
	.m_shift = 20, \
	.m_bits = 12, \
	.m_offset = 0, \
	.n_shift = 14, \
	.n_bits = 6, \
	.n_offset = 0, \
	.od_shift = 8, \
	.od_bits = 3, \
	.od_max = 7, \
	.od1_shift = 11, \
	.od1_bits = 3, \
	.od1_max = 7, \
	.od_encoding = NULL, \
	.stable_bit = 2, \
	.enable_bit = 0, \
	.bypass_reg = CGU_REG_CPPCR, \
	.bypass_bit = bp, \
	.calc_m_n_od = x1600_pll_calc_m_n_od, \
}

	[X1600_CLK_APLL] = {
		"apll", CGU_CLK_PLL,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.pll = DEF_PLL(APLL, 30),
	},

	[X1600_CLK_MPLL] = {
		"mpll", CGU_CLK_PLL,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.pll = DEF_PLL(MPLL, 28),
	},

	[X1600_CLK_EPLL] = {
		"epll", CGU_CLK_PLL,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.pll = DEF_PLL(EPLL, 26),
	},

#undef DEF_PLL

	/* Muxes & dividers */

	[X1600_CLK_SCLKA] = {
		"sclk_a", CGU_CLK_MUX,
		.parents = { -1, X1600_CLK_EXCLK, X1600_CLK_APLL, -1 },
		.mux = { CGU_REG_CLOCKCONTROL, 30, 2 },
	},

	[X1600_CLK_CPUMUX] = {
		"cpumux", CGU_CLK_MUX,
		.parents = { -1, X1600_CLK_SCLKA, X1600_CLK_MPLL, -1 },
		.mux = { CGU_REG_CLOCKCONTROL, 28, 2 },
	},

	[X1600_CLK_CPU] = {
		"cpu", CGU_CLK_DIV,
		/*
		 * Disabling the CPU clock or any parent clocks will hang the
		 * system; mark it critical.
		 */
		.flags = CLK_IS_CRITICAL,
		.parents = { X1600_CLK_CPUMUX, -1, -1, -1 },
		.div = { CGU_REG_CLOCKCONTROL, 0, 1, 4, 22, -1, -1 },
	},

	[X1600_CLK_L2CACHE] = {
		"l2cache", CGU_CLK_DIV,
		/*
		 * The L2 cache clock is critical if caches are enabled and
		 * disabling it or any parent clocks will hang the system.
		 */
		.flags = CLK_IS_CRITICAL,
		.parents = { X1600_CLK_CPUMUX, -1, -1, -1 },
		.div = { CGU_REG_CLOCKCONTROL, 4, 1, 4, -1, -1, -1 },
	},

	[X1600_CLK_AHB0] = {
		"ahb0", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { -1, X1600_CLK_SCLKA, X1600_CLK_MPLL, -1 },
		.mux = { CGU_REG_CLOCKCONTROL, 26, 2 },
		.div = { CGU_REG_CLOCKCONTROL, 8, 1, 4, 21, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 29 },
	},

	[X1600_CLK_AHB2PMUX] = {
		"ahb2_apb_mux", CGU_CLK_MUX,
		.parents = { -1, X1600_CLK_SCLKA, X1600_CLK_MPLL, -1 },
		.mux = { CGU_REG_CLOCKCONTROL, 24, 2 },
	},

	[X1600_CLK_AHB2] = {
		"ahb2", CGU_CLK_DIV,
		.parents = { X1600_CLK_AHB2PMUX, -1, -1, -1 },
		.div = { CGU_REG_CLOCKCONTROL, 12, 1, 4, 20, -1, -1 },
	},

	[X1600_CLK_PCLK] = {
		"pclk", CGU_CLK_DIV,
		.parents = { X1600_CLK_AHB2PMUX, -1, -1, -1 },
		.div = { CGU_REG_CLOCKCONTROL, 16, 1, 4, 20, -1, -1 },
	},

	[X1600_CLK_DDR] = {
		"ddr", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		/*
		 * Disabling DDR clock or its parents will render DRAM
		 * inaccessible; mark it critical.
		 */
		.flags = CLK_IS_CRITICAL,
		.parents = { -1, X1600_CLK_SCLKA, X1600_CLK_MPLL, -1 },
		.mux = { CGU_REG_DDRCDR, 30, 2 },
		.div = { CGU_REG_DDRCDR, 0, 1, 4, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 31 },
	},

	/* I2S0 is RX (0x60); I2S1 is TX (0x7c). */
	[X1600_CLK_I2S0] = {
		"i2s0", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_EPLL, -1, -1 },
		.mux = { CGU_REG_I2S0CDR, 30, 1 },
		.div = { CGU_REG_I2S0CDR, 0, 1, 20, -1, -1, -1 },
		.mdiv = { 20, 9 },
		.nddiv = { CGU_REG_I2S0CDR1, 31, 30 },
		.gate = { CGU_REG_I2S0CDR, 29, true },
	},

	[X1600_CLK_I2S1] = {
		"i2s1", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_EPLL, -1, -1 },
		.mux = { CGU_REG_I2S1CDR, 30, 1 },
		.div = { CGU_REG_I2S1CDR, 0, 1, 20, -1, -1, -1 },
		.mdiv = { 20, 9 },
		.nddiv = { CGU_REG_I2S1CDR1, 31, 30 },
		.gate = { CGU_REG_I2S1CDR, 29, true },
	},

	[X1600_CLK_LCDPIXCLK] = {
		"lcd0pixclk", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_LPCDR, 30, 2 },
		.div = { CGU_REG_LPCDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 23 },
	},

	[X1600_CLK_MAC] = {
		"mac", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_MACCDR, 30, 2 },
		.div = { CGU_REG_MACCDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 23 },
	},

	[X1600_CLK_MSC0] = {
		"msc0", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_MSC0CDR, 30, 2 },
		.div = { CGU_REG_MSC0CDR, 0, 2, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 4 },
	},

	[X1600_CLK_MSC1] = {
		"msc1", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_MSC1CDR, 30, 2 },
		.div = { CGU_REG_MSC1CDR, 0, 2, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 5 },
	},

	[X1600_CLK_SSI0] = {
		"ssi", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_SSICDR, 30, 2 },
		.div = { CGU_REG_SSICDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 19 },
	},

	[X1600_CLK_CIMMCLK] = {
		"cim_mclk", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_CIMCDR, 30, 2 },
		.div = { CGU_REG_CIMCDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 22 },
	},

	[X1600_CLK_EXCLK_DIV512] = {
		"exclk_div512", CGU_CLK_FIXDIV,
		.parents = { X1600_CLK_EXCLK },
		.fixdiv = { 512 },
	},

	[X1600_CLK_RTC] = {
		"rtc_ercs", CGU_CLK_MUX | CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK_DIV512, X1600_CLK_RTCLK },
		.mux = { CGU_REG_OPCR, 2, 1},
		.gate = { CGU_REG_CLKGR0, 27 },
	},

	[X1600_CLK_SFC] = {
		"sfc", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_SFCCDR, 30, 2 },
		.div = { CGU_REG_SFCCDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 2 },
	},

	[X1600_CLK_CDBUS] = {
		"cdbus", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_CDBUSCDR, 30, 2 },
		.div = { CGU_REG_CDBUSCDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 2 },
	},

	[X1600_CLK_CAN0] = {
		"can0", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, X1600_CLK_EXCLK },
		.mux = { CGU_REG_CAN0CDR, 30, 2 },
		.div = { CGU_REG_CAN0CDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 0 },
	},

	[X1600_CLK_CAN1] = {
		"can1", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, X1600_CLK_EXCLK },
		.mux = { CGU_REG_CAN1CDR, 30, 2 },
		.div = { CGU_REG_CAN1CDR, 0, 1, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 1 },
	},

	[X1600_CLK_PWM] = {
		"pwm", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { X1600_CLK_SCLKA, X1600_CLK_MPLL,
			     X1600_CLK_EPLL, -1 },
		.mux = { CGU_REG_PWMCDR, 30, 2 },
		.div = { CGU_REG_PWMCDR, 0, 1, 4, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 5 },
	},

	/* Custom (SoC-specific) OTG PHY */

	[X1600_CLK_OTGPHY] = {
		"otg_phy", CGU_CLK_CUSTOM,
		.parents = { X1600_CLK_12M, -1, -1, -1 },
		.custom = { &x1600_otg_phy_ops },
	},

	/* Gate-only clocks */

	[X1600_CLK_NEMC] = {
		"nemc", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 0 },
	},

	[X1600_CLK_EFUSE] = {
		"efuse", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 1 },
	},

	[X1600_CLK_OTG0] = {
		"otg0", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 3 },
	},

	[X1600_CLK_SMB0] = {
		"smb0", CGU_CLK_GATE,
		.parents = { X1600_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 7 },
	},

	[X1600_CLK_SMB1] = {
		"smb1", CGU_CLK_GATE,
		.parents = { X1600_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 8 },
	},

	[X1600_CLK_SSI_SLV] = {
		"ssi_slv", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 10 },
	},

	[X1600_CLK_AIC] = {
		"aic", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 11 },
	},

	[X1600_CLK_SADC] = {
		"sadc", CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 13 },
	},

	[X1600_CLK_UART0] = {
		"uart0", CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 14 },
	},

	[X1600_CLK_UART1] = {
		"uart1", CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 15 },
	},

	[X1600_CLK_UART2] = {
		"uart2", CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 16 },
	},

	[X1600_CLK_DTRNG] = {
		"dtrng", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 17 },
	},

	[X1600_CLK_TCU] = {
		"tcu", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 18 },
	},

	[X1600_CLK_OST] = {
		"ost", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 20 },
	},

	[X1600_CLK_PDMA] = {
		"pdma", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 21 },
	},

	[X1600_CLK_AES] = {
		"aes", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 24 },
	},

	[X1600_CLK_APB0] = {
		"apb0", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 28 },
	},

	[X1600_CLK_HASH] = {
		"hash", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 6 },
	},

	[X1600_CLK_I2S0_RX] = {
		"i2s0_rx", CGU_CLK_GATE,
		.parents = { X1600_CLK_I2S0, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 8 },
	},

	[X1600_CLK_I2S0_TX] = {
		"i2s0_tx", CGU_CLK_GATE,
		.parents = { X1600_CLK_I2S1, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 9 },
	},

	[X1600_CLK_UART3] = {
		"uart3", CGU_CLK_GATE,
		.parents = { X1600_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 16 },
	},

	[X1600_CLK_INTC] = {
		"intc", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 26 },
	},

	[X1600_CLK_MIPI_CSI] = {
		"mipi_csi", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 28 },
	},

	[X1600_CLK_ARB] = {
		"arb", CGU_CLK_GATE,
		.parents = { X1600_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 30 },
	},

};

static void __init x1600_cgu_init(struct device_node *np)
{
	struct ingenic_cgu *cgu;
	int retval;

	cgu = ingenic_cgu_new(x1600_cgu_clocks,
			      ARRAY_SIZE(x1600_cgu_clocks), np);
	if (!cgu) {
		pr_err("%s: failed to initialise CGU\n", __func__);
		return;
	}

	retval = ingenic_cgu_register_clocks(cgu);
	if (retval) {
		pr_err("%s: failed to register CGU Clocks\n", __func__);
		return;
	}

	ingenic_cgu_register_syscore(cgu);
}

CLK_OF_DECLARE_DRIVER(x1600_cgu, "ingenic,x1600-cgu", x1600_cgu_init);
