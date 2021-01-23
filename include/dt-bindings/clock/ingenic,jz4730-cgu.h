/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * This header provides clock numbers for the ingenic,jz4730-cgu DT binding.
 *
 * They are roughly ordered as:
 *   - external clocks
 *   - PLLs
 *   - muxes/dividers
 *   - gates in order of their bit in the MSCR* registers
 */

#ifndef __DT_BINDINGS_CLOCK_JZ4730_CGU_H__
#define __DT_BINDINGS_CLOCK_JZ4730_CGU_H__

#define JZ4730_CLK_EXT		0
#define JZ4730_CLK_RTC		1
#define JZ4730_CLK_USB_EXT	2
#define JZ4730_CLK_PLL		3
#define JZ4730_CLK_UHC_IN	4
#define JZ4730_CLK_USB48M	5
#define JZ4730_CLK_MSC16M	6
#define JZ4730_CLK_MSC24M	7
#define JZ4730_CLK_PLL_HALF	8
#define JZ4730_CLK_CCLK_PLL	9
#define JZ4730_CLK_CCLK		10
#define JZ4730_CLK_HCLK_PLL	11
#define JZ4730_CLK_HCLK		12
#define JZ4730_CLK_PCLK_PLL	13
#define JZ4730_CLK_PCLK		14
#define JZ4730_CLK_MCLK_PLL	15
#define JZ4730_CLK_MCLK		16
#define JZ4730_CLK_LCD_PLL	17
#define JZ4730_CLK_LCD		18
#define JZ4730_CLK_LCD_PCLK	19
#define JZ4730_CLK_I2S		20
#define JZ4730_CLK_SPI		21
#define JZ4730_CLK_DMA		22
#define JZ4730_CLK_MMC		23
#define JZ4730_CLK_UHC		24
#define JZ4730_CLK_UART0	25
#define JZ4730_CLK_UART1	26
#define JZ4730_CLK_UART2	27
#define JZ4730_CLK_UART3	28
#define JZ4730_CLK_I2C		29
#define JZ4730_CLK_TCU		30
#define JZ4730_CLK_EXT_128	31
#define JZ4730_CLK_WDT		32
#define JZ4730_CLK_AIC		33

#endif /* __DT_BINDINGS_CLOCK_JZ4730_CGU_H__ */
