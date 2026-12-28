// SPDX-License-Identifier: GPL-2.0+
/*
 * (C) Copyright 2022 Broadcom Ltd.
 */

#include <fdtdec.h>
#include <init.h>
#include <stdio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>

#ifdef CONFIG_BCM6856
#include "bcm685xx_recovery.h"

void bcm6856_set_pinmux(unsigned int pin, unsigned int func)
{
	writel(0, (void __iomem *)BCM6856_PINMUX_TEST);
	writel((pin & 0xfffU) | ((func & 0xfU) << 12),
	       (void __iomem *)BCM6856_PINMUX_DATA);
	writel(BCM6856_PINMUX_LOAD_CMD, (void __iomem *)BCM6856_PINMUX_CTRL);
	(void)readl((void __iomem *)BCM6856_PINMUX_CTRL);
}

static void bcm6856_gpio_init_output(unsigned int pin, bool high)
{
	unsigned int bank = pin / 32;
	u32 bit = BIT(pin % 32);

	if (high)
		setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	else
		clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}

static void bcm6856_gpio_init_input(unsigned int pin)
{
	unsigned int bank = pin / 32;
	u32 bit = BIT(pin % 32);

	clrbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
void hg5382a3_bca_leds_init(void)
{
	static const unsigned int per_led_pins[] = {
		48, 49, 50, 52, 53, 56, 57, 59
	};
	static const unsigned int bits[] = { 3, 4, 5, 7, 8, 11, 12, 14 };
	unsigned int i;
	u32 mask = 0;

	for (i = 0; i < ARRAY_SIZE(per_led_pins); i++)
		bcm6856_set_pinmux(per_led_pins[i], BCM6856_PINMUX_PER_LED_FUNC);

	for (i = 0; i < ARRAY_SIZE(bits); i++) {
		unsigned int b = bits[i];
		u32 sh = (b & 7U) * 4U;
		u32 v;

		mask |= BIT(b);
		/* Flash rate = 0 (solid / timer-controlled) */
		v = readl((void __iomem *)(BCM6856_LED_FLASH_RATE1 + (b >> 3) * 4));
		writel(v & ~(0xfU << sh),
		       (void __iomem *)(BCM6856_LED_FLASH_RATE1 + (b >> 3) * 4));
		/* Full brightness = 9 */
		v = readl((void __iomem *)(BCM6856_LED_BRIGHT1 + (b >> 3) * 4));
		writel((v & ~(0xfU << sh)) | (9U << sh),
		       (void __iomem *)(BCM6856_LED_BRIGHT1 + (b >> 3) * 4));
	}

	/* Software mode (HW_LED_EN=0), active-low polarity (bit=0), all off. */
	writel(0x0aU, (void __iomem *)BCM6856_LED_GLB_CTRL);
	writel(0, (void __iomem *)BCM6856_LED_HW_EN);
	writel(0, (void __iomem *)BCM6856_LED_SER_POL);
	clrbits_32((void __iomem *)BCM6856_LED_MASK, mask);
	clrbits_32((void __iomem *)BCM6856_LED_PAR_POL, mask);
	clrbits_32((void __iomem *)BCM6856_LED_SW_DATA, mask);
}
#endif
#endif

int board_init(void)
{
#ifdef CONFIG_BCM6856
	static const unsigned int tewa_gpio_pins[] = {
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		TEWA_GPIO_LED_POWER,
		TEWA_GPIO_LED_USB2,
		TEWA_GPIO_YT8821_RST,
		TEWA_GPIO_BTN_RESET,
#else
		TEWA_GPIO_LED_VOIP1,
		TEWA_GPIO_LED_LOS,
		TEWA_GPIO_LED_LAN5,
		TEWA_GPIO_LED_WAN,
		TEWA_GPIO_LED_POWER,
		TEWA_GPIO_LED_PON,
		TEWA_GPIO_YT8821_RST,
		TEWA_GPIO_BTN_RESET,
#endif
	};
	int i;

	/* External MDIO5 bus for the 2.5G PHY (MDC=60, MDIO=61, func 3). */
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDC, BCM6856_PINMUX_MDIO5_FUNC);
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDIO, BCM6856_PINMUX_MDIO5_FUNC);

	for (i = 0; i < ARRAY_SIZE(tewa_gpio_pins); i++)
		bcm6856_set_pinmux(tewa_gpio_pins[i], BCM6856_PINMUX_GPIO_FUNC);

	/* Front-panel LEDs are active LOW: Power ON (0), others OFF (1). */
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* Release the 2.5G RTL8221B from reset: GPIO 13 active-LOW output HIGH. */
	bcm6856_gpio_init_output(TEWA_GPIO_YT8821_RST, true);
#endif
	bcm6856_gpio_init_output(TEWA_GPIO_LED_POWER, false);
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	bcm6856_gpio_init_output(TEWA_GPIO_LED_USB2, true);
	hg5382a3_bca_leds_init();
#else
	bcm6856_gpio_init_output(TEWA_GPIO_LED_PON, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LOS, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_WAN, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LAN5, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_VOIP1, true);
#endif

	/* Reset button (GPIO 82) is an active-LOW input; allow pad settle. */
	bcm6856_gpio_init_input(TEWA_GPIO_BTN_RESET);
	udelay(50);
	tewa_reset_button_poll();

	/* Quick 1-pass marquee sweep while continuously sampling Reset button. */
	tewa_led_boot_sweep();
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* Keep a smooth left-to-right marquee running during bootdelay. */
	tewa_led_apply(TEWA_LED_IDLE);
#endif
#endif
	return 0;
}

int dram_init(void)
{
	if (fdtdec_setup_mem_size_base() != 0)
		puts("fdtdec_setup_mem_size_base() has failed\n");

	return 0;
}

int dram_init_banksize(void)
{
	fdtdec_setup_memory_banksize();
	return 0;
}

int print_cpuinfo(void)
{
	return 0;
}

__weak void reset_cpu(void)
{
}
