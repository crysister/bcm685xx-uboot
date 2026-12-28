// SPDX-License-Identifier: GPL-2.0+
/*
 * BCM6856 / TEWA-1108V Ethernet HAL: XRDP host-channel + SBPM/BBH.
 *
 * This is a port of the vendor U-Boot 2019.07 bcmbca_xrdp driver logic
 * (FUN_010618c0 init, FUN_01062694 access-log replay, FUN_010621e4 TX,
 * FUN_0106253c RX) using the GPL BCM6856 register documentation for the
 * PMC/BPCM, MDIO, EGPHY and UNIMAC side.  See:
 *   uboot-lab/ethernet/vendor-re/REPORT.md
 *   uboot-lab/ethernet/gpl/REPORT.md
 *
 * All accesses below are physical identity mappings; the MMU table must map
 *   0x82000000/1M, 0x82100000/1M Device
 *   0x82600000/2M Normal-NC (SBPM packet SRAM)
 *   0x82c00000/1M Normal-NC (BBH/RNR host rings)
 *   0x82d00000/2M Device-nGnRnE (XRDP/SBPM/UNIMAC/EGPHY/SGMII)
 *   0xffb00000/1M Device (BPCM registers 0xffb20100..)
 */

#include <vsprintf.h>
#include <env.h>
#include <cpu_func.h>
#include <time.h>
#include <asm/barriers.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <phy.h>

#include "bcm685xx_eth_hw.h"
#include "bcm685xx_xrdp_log.h"

__weak void tewa_led_poll(void)
{
}

__weak bool tewa_reset_button_poll(void)
{
	return false;
}

#define REG32(a)		(*(volatile u32 *)(uintptr_t)(a))
#define REG16(a)		(*(volatile u16 *)(uintptr_t)(a))
#define REG8(a)			(*(volatile u8 *)(uintptr_t)(a))

#define TEWA_BBH_BASE		0x82c00000UL
#define TEWA_BBH_TX_HDR		(TEWA_BBH_BASE + 0x50)
#define TEWA_BBH_TX_EGRESS	(TEWA_BBH_BASE + 0xdc)
#define TEWA_BBH_TX_SEQ		0x82c00180UL
#define TEWA_BBH_RX_RING	(TEWA_BBH_BASE + 0x800)
#define TEWA_SBPM_BASE		0x82600000UL
#define TEWA_SBPM_BLK_SIZE	0x80UL
#define TEWA_SBPM_BN_MASK	0x3fffU
#define TEWA_SBPM_NULL		0x3fffU
#define TEWA_QM_DOORBELL	0x82d00004UL
#define TEWA_SBPM_ALLOC		0x82d99004UL
#define TEWA_SBPM_ALLOC_STAT	0x82d99008UL
#define TEWA_SBPM_LINK		0x82d9901cUL
#define TEWA_SBPM_LINK_STAT	0x82d99020UL
#define TEWA_SBPM_NEXT		0x82d99024UL
#define TEWA_SBPM_NEXT_STAT	0x82d99028UL
#define TEWA_SBPM_FREE		0x82d99038UL
#define TEWA_SBPM_FREE_STAT	0x82d9903cUL
#define TEWA_UNIMAC_CONF	0x82da0000UL
#define TEWA_UNIMAC_TOP		0x82daa000UL
#define TEWA_UNIMAC_TOP_STRIDE	0x400UL
#define TEWA_QEGPHY_CTRL	0x82db2208UL
#define TEWA_SGMII_CTRL		0x82db2284UL
#define TEWA_SGMII_STAT		0x82db2288UL
#define TEWA_SGMII_STAT_LOCK	BIT(5)
#define TEWA_SGMII_MDIO_ADDR	6U
#define TEWA_YT8821_MDIO_ADDR	7U
#define TEWA_YT8821_OUI1	0x4f51U
#define TEWA_YT8821_OUI2	0xea19U
#define TEWA_YT8821_RST_GPIO	23U
#define TEWA_GPIO_BASE		0xff800500UL
#define TEWA_GPIO_DIR(b)	(TEWA_GPIO_BASE + 0x00UL + 4UL * (b))
#define TEWA_GPIO_DATA(b)	(TEWA_GPIO_BASE + 0x20UL + 4UL * (b))
#define TEWA_PINMUX_TEST	(TEWA_GPIO_BASE + 0x54UL)
#define TEWA_PINMUX_DATA	(TEWA_GPIO_BASE + 0x58UL)
#define TEWA_PINMUX_CTRL	(TEWA_GPIO_BASE + 0x5cUL)
#define TEWA_MDIO_CMD		0xff802060UL
#define TEWA_MDIO_CFG		0xff802064UL
#define TEWA_MDIO_MASTER	0xff85a068UL
#define TEWA_BPCM_CFG		0xffb20100UL
#define TEWA_BPCM_CTRL		0xffb20110UL
#define TEWA_BPCM_DATA		0xffb20114UL
#define TEWA_BPCM_READ_DATA	0xffb2011cUL
#define TEWA_BPCM_WAN_SGMII	0x1013U

#define TEWA_MAX_PORTS		6U
#define TEWA_PORT_2P5G		5U
#define TEWA_XRDP_RX_BUF_SIZE	0x42000U
#define TEWA_XRDP_TX_BUF_SIZE	2048U
#define TEWA_XRDP_RX_RING_SIZE	64U
#define TEWA_MAX_FRAME		0x7ffU

static const u32 tewa_active_ports[] = { 5U, 2U, 1U, 0U };

static u8 tewa_tx_stage[TEWA_XRDP_TX_BUF_SIZE] __attribute__((aligned(64)));
static u8 tewa_rx_stage[TEWA_XRDP_RX_BUF_SIZE] __attribute__((aligned(64)));

static u32 tewa_tx_seq[TEWA_MAX_PORTS];
static u8 tewa_rx_idx;

static bool tewa_wan_inited;
static bool tewa_sgmii_ready;
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
static bool rtl8221b_present;
#else
static bool tewa_yt8821_present;
#endif
static int tewa_last_sgmii_speed;
static u32 tewa_port_link_mask;
static u8 tewa_port_link[TEWA_MAX_PORTS];
static int tewa_port_speed[TEWA_MAX_PORTS];
static int tewa_port_duplex[TEWA_MAX_PORTS];
static ulong tewa_link_poll_ts;
static u8 tewa_saved_mac[6];
static bool tewa_saved_mac_valid;
static bool tewa_saved_promisc;

static bool tewa_port_is_valid(u32 port)
{
	return port <= 2U || port == TEWA_PORT_2P5G;
}

static const char *tewa_port_label(u32 port)
{
	switch (port) {
	case 5:
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		return "eth0 2.5G RTL8221B";
#else
		return "eth0 2.5G YT8821C";
#endif
	case 2:
		return "eth1 1G EGPHY3";
	case 1:
		return "eth2 1G EGPHY2";
	case 0:
		return "eth3 1G EGPHY1";
	default:
		return "unknown";
	}
}

static void tewa_pinmux_set(u32 pin, u32 func)
{
	REG32(TEWA_PINMUX_TEST) = 0;
	REG32(TEWA_PINMUX_DATA) = (pin & 0xfffU) | ((func & 0xfU) << 12);
	REG32(TEWA_PINMUX_CTRL) = 0x21U;
	(void)REG32(TEWA_PINMUX_CTRL);
}

static inline u32 tewa_b32(u32 v)
{
	return __builtin_bswap32(v);
}

static inline u16 tewa_b16(u16 v)
{
	return __builtin_bswap16(v);
}

/*
 * BPCM master at 0xffb20000.  Request format and polling follow vendor
 * FUN_010042e0 (read) and FUN_01004344 (write).  Returns 0 or negative errno.
 */
static int tewa_bpcm_wait(void)
{
	u32 v;
	int i;

	for (i = 0; i < 100000; i++) {
		v = REG32(TEWA_BPCM_CTRL);
		if (!(v & (1u << 28)))
			return (v & (1u << 30)) ? -EIO : 0;
	}
	return -ETIMEDOUT;
}

static int tewa_bpcm_read(u32 dev, u32 word, u32 *out)
{
	u32 req, v;
	int ret;

	v = REG32(TEWA_BPCM_CFG);
	req = ((v >> 20) & 0x3ff) * (dev & 0xff);
	req |= 0x80000000U | (((dev >> 12) & 3) << 20) | (word & 0xfffffff);
	REG32(TEWA_BPCM_CTRL) = req;
	ret = tewa_bpcm_wait();
	if (ret)
		return ret;
	*out = REG32(TEWA_BPCM_READ_DATA);
	return 0;
}

static int tewa_bpcm_write(u32 dev, u32 word, u32 value)
{
	u32 req, v;

	v = REG32(TEWA_BPCM_CFG);
	req = ((v >> 20) & 0x3ff) * (dev & 0xff);
	req |= 0x81000000U | (((dev >> 12) & 3) << 20) | (word & 0xfffffff);
	REG32(TEWA_BPCM_DATA) = value;
	REG32(TEWA_BPCM_CTRL) = req;
	return tewa_bpcm_wait();
}

static void tewa_power_on_zone(u32 dev, int index)
{
	u32 word = ((index + 4) * 8) & ~7U;
	u32 val;
	int ret;

	ret = tewa_bpcm_read(dev, word, &val);
	if (ret)
		return;
	/* Zone enable bit is bit 26; force power control to 0x1d in byte 1. */
	if ((((val >> 24) >> 2) & 1) == 0) {
		val = (val & 0xffffe0ffU) | 0x1d00U;
		tewa_bpcm_write(dev, word, val);
	}
}

static void tewa_power_on_device(u32 dev)
{
	u32 caps = 0;
	int i, n, ret;

	ret = tewa_bpcm_read(dev, 1, &caps);
	if (ret)
		return;
	n = caps & 0xff;
	if (n > 32)
		n = 32;
	for (i = 0; i < n; i++)
		tewa_power_on_zone(dev, i);
}

/* Vendor FUN_010051ec: XRDP + RC0..RC8 power/reset (two toggle passes). */
static int tewa_xrdp_power_reset(void)
{
	static const u32 devs_all[] = {
		0x100a, 0x100b, 0x100c, 0x100d, 0x100e,
		0x100f, 0x1010, 0x1011, 0x1012
	};
	static const u32 devs_second[] = {
		0x100a, 0x100b, 0x100c, 0x100d, 0x100e, 0x100f, 0x1010
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(devs_all); i++)
		tewa_power_on_device(devs_all[i]);
	udelay(100);

	printf("Toggle reset of XRDP core...\n");
	for (i = 0; i < ARRAY_SIZE(devs_all); i++) {
		u32 val = (devs_all[i] == 0x100a) ? 0x7U : 0U;
		ret = tewa_bpcm_write(devs_all[i], 5, val);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(devs_all); i++) {
		ret = tewa_bpcm_write(devs_all[i], 5, 0x0fffffffU);
		if (ret)
			return ret;
	}
	tewa_power_on_device(0x1013);
	udelay(100);

	printf("Toggle reset of XRDP core...\n");
	for (i = 0; i < ARRAY_SIZE(devs_second); i++) {
		u32 val = (devs_second[i] == 0x100a) ? 0x7U : 0U;
		ret = tewa_bpcm_write(devs_second[i], 5, val);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(devs_second); i++) {
		ret = tewa_bpcm_write(devs_second[i], 5, 0x0fffffffU);
		if (ret)
			return ret;
	}
	return 0;
}

/* Replay the vendor access-log table (FUN_01062694 semantics). */
static int tewa_xrdp_replay_log(void)
{
	const u32 *p = tewa_xrdp_access_log;
	const u32 *end = tewa_xrdp_access_log + ARRAY_SIZE(tewa_xrdp_access_log);

	while (p + 2 <= end) {
		u32 w0 = *p++;
		u32 op = (w0 >> 24) & 0xf;
		u32 width = w0 >> 28;

		if (op == 0 || op == 1 || op == 8) {
			u32 w1 = *p++;
			u32 addr = (op == 8) ? (w0 & 0xffffff) :
					       (0x82000000U + (w0 & 0xffffff));

			if (width == 4)
				REG32(addr) = w1;
			else if (width == 2)
				REG16(addr) = (u16)w1;
			else if (width == 1)
				REG8(addr) = (u8)w1;
			else {
				printf("xrdp log: bad width %u op %u\n", width, op);
				return -EINVAL;
			}
		} else if (op == 2) {
			u32 len = p[0], dst = p[1], val = p[2];

			p += 3;
			memset((void *)(uintptr_t)dst, val & 0xff, len);
		} else if (op == 3) {
			u32 count = p[0], dst = p[1], val = tewa_b32(p[2]);

			p += 3;
			while (count--) {
				REG32(dst) = val;
				dst += 4;
			}
		} else if (op == 4) {
			u32 us = p[0];

			p += 1;
			udelay(us);
		} else if (op == 5) {
			u32 idx = p[0];

			p += 1;
			if (idx == 0) {
				/* bbh table pointer; value is B + 0x82000000. */
				if (0x82000000U + (w0 & 0xffffff) != TEWA_BBH_BASE)
					printf("xrdp log: bbh base %08x\n",
					       0x82000000U + (w0 & 0xffffff));
			}
		} else if (op == 7) {
			u32 count = p[0], dst = p[1], sv = p[2];
			u32 step = sv >> 16;
			u32 val = sv & 0xffff;

			p += 3;
			while (count--) {
				REG32(dst) = val;
				dst += 4;
				val += step;
			}
		} else if (op == 6) {
			return 0;
		} else {
			printf("xrdp log: unknown op %u at word %td\n", op,
			       (p - tewa_xrdp_access_log) - 1);
			return -EINVAL;
		}
	}
	return -EINVAL;
}

/*
 * MDIO5 controller setup.  c22 = true selects Clause-22 framing (BIT(0) of
 * MDIO_CFG), false clears it for Clause-45 address/data cycles.
 *
 * Verified live on both boards: MdioMasterSelect(0xff85a068)=0 serves the
 * internal EGPHY 1..3, SGMIIPLUS2 (6) and the external 2.5G PHY at addr 7
 * (YT8821C on TEWA-1108V, RTL8221B on HG5382A3).
 */
static void tewa_mdio_cfg(u32 phy, bool c22)
{
	u32 v = REG32(TEWA_MDIO_CFG);
	u32 lo = (v & 0xd00eU) | 0x20c0U;

	if (c22)
		lo |= 1U;
	(void)phy;
	REG32(TEWA_MDIO_MASTER) = 0;
	(void)REG32(TEWA_MDIO_MASTER);
	REG32(TEWA_MDIO_CFG) = (v & 0xffff0000U) | lo;
}

static int tewa_mdio_wait(bool check_read_fail)
{
	int i;

	for (i = 0; i < 2000; i++) {
		u32 v = REG32(TEWA_MDIO_CMD);

		if (!(v & (1u << 29))) {
			if (check_read_fail && (v & (1u << 28))) {
				REG32(TEWA_MDIO_CMD) = 0;
				return -EIO;
			}
			return 0;
		}
		udelay(10);
	}
	return -ETIMEDOUT;
}

static int tewa_mdio_wr(u32 phy, u32 reg, u16 val)
{
	u32 cmd = 0x2400U | (reg & 0x1f) | ((phy & 0x1f) << 5);

	tewa_mdio_cfg(phy, true);
	REG32(TEWA_MDIO_CMD) = (cmd << 16) | val;
	return tewa_mdio_wait(false);
}

static int tewa_mdio_rd(u32 phy, u32 reg, u16 *val)
{
	u32 cmd = 0x2800U | (reg & 0x1f) | ((phy & 0x1f) << 5);
	int ret;

	tewa_mdio_cfg(phy, true);
	REG32(TEWA_MDIO_CMD) = (cmd << 16);
	ret = tewa_mdio_wait(true);
	if (ret)
		return ret;
	*val = REG32(TEWA_MDIO_CMD) & 0xffff;
	return 0;
}

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
/*
 * Clause-45 MDIO5 helpers (BCM6856 MDIO5 controller @ 0xff802060).
 *
 *   CMD = START_BUSY(29) | READ_FAIL(28) | OP[27:26] | PHY[25:21] |
 *         DEVAD[20:16] | DATA/REG[15:0]
 *   OP 0 = C45 address cycle  (DEVAD + 16-bit reg)
 *   OP 1 = write              (DEVAD + data)
 *   OP 2 = C22 read
 *   OP 3 = C45 read           (DEVAD, data returned in [15:0])
 */
static int tewa_mdio_wr_c45(u32 phy, u32 devad, u32 reg, u16 val)
{
	tewa_mdio_cfg(phy, false);
	REG32(TEWA_MDIO_CMD) = (1u << 29) | (0u << 26) |
			       ((phy & 0x1fU) << 21) |
			       ((devad & 0x1fU) << 16) | (reg & 0xffffU);
	if (tewa_mdio_wait(false))
		return -EIO;

	tewa_mdio_cfg(phy, false);
	REG32(TEWA_MDIO_CMD) = (1u << 29) | (1u << 26) |
			       ((phy & 0x1fU) << 21) |
			       ((devad & 0x1fU) << 16) | (val & 0xffffU);
	return tewa_mdio_wait(false);
}

static int tewa_mdio_rd_c45(u32 phy, u32 devad, u32 reg, u16 *val)
{
	int ret;

	tewa_mdio_cfg(phy, false);
	REG32(TEWA_MDIO_CMD) = (1u << 29) | (0u << 26) |
			       ((phy & 0x1fU) << 21) |
			       ((devad & 0x1fU) << 16) | (reg & 0xffffU);
	if (tewa_mdio_wait(false))
		return -EIO;

	tewa_mdio_cfg(phy, false);
	REG32(TEWA_MDIO_CMD) = (1u << 29) | (3u << 26) |
			       ((phy & 0x1fU) << 21) |
			       ((devad & 0x1fU) << 16);
	ret = tewa_mdio_wait(true);
	if (ret)
		return ret;
	*val = REG32(TEWA_MDIO_CMD) & 0xffffU;
	return 0;
}

#endif /* CONFIG_TARGET_FIBERHOME_HG5382A3 */

static void tewa_egphy_power_init(void)
{
	u32 v = REG32(TEWA_QEGPHY_CTRL);

	/* GPL phy_drv_6846_egphy.c _phy_cfg(port_map=0x7) */
	v |= (1u << 8);			/* PHY_RESET */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
	v |= (1u << 21);		/* PLL_CLK125_250_SEL=250MHz */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
	v &= ~((1u << 0) | (1u << 6));	/* clear IDDQ_BIAS/GLOBAL_PWR */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
	v &= ~0x1eU;
	v |= (u32)((~0x7U) & 0xfU) << 1;	/* EXT_PWR_DOWN = ~port_map */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
	v &= ~(1u << 21);		/* 125MHz */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
	v &= ~(1u << 8);		/* release reset */
	REG32(TEWA_QEGPHY_CTRL) = v;
	udelay(1000);
}

/*
 * Broadcom EGPHY extended "RDB" write, GPL phy_drv_brcm.c brcm_egphy_write():
 *   enter RDB via reg 0x17/0x15, write address reg 0x1e / value reg 0x1f,
 *   then leave RDB by writing 0x87/0x8000.  Vendor FUN_010694dc passes
 *   0xffff80xx arguments whose low 16 bits are RDB_ACCESS|register.
 */
static int tewa_egphy_rdb_write(u32 phy, u16 reg, u16 val)
{
	int ret;

	ret = tewa_mdio_wr(phy, 0x17, 0x0f7e);
	if (!ret)
		ret = tewa_mdio_wr(phy, 0x15, 0x0000);
	if (!ret)
		ret = tewa_mdio_wr(phy, 0x1e, reg);
	if (!ret)
		ret = tewa_mdio_wr(phy, 0x1f, val);
	if (!ret)
		ret = tewa_mdio_wr(phy, 0x1e, 0x87);
	if (!ret)
		ret = tewa_mdio_wr(phy, 0x1f, 0x8000);
	return ret;
}

static int tewa_egphy_init(u32 phy)
{
	/* Vendor FUN_010694dc RDB register/value pairs (low16: 0x80xx). */
	static const u16 seq[][2] = {
		{ 0x028, 0x0c30 }, { 0x1e5, 0x0000 }, { 0x1ea, 0x0bcc },
		{ 0x1e4, 0x233f }, { 0x1ec, 0xad40 }, { 0x125, 0x091b },
		{ 0x152, 0x87f6 }, { 0x156, 0x017d }, { 0x166, 0x0015 },
		{ 0x0b0, 0x0010 }, { 0x0b0, 0x0000 }
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = tewa_egphy_rdb_write(phy, seq[i][0], seq[i][1]);
		if (ret) {
			printf("EGPHY RDB write reg %x failed: %d\n",
			       seq[i][0], ret);
			return ret;
		}
	}
	/* Restart auto-negotiation, advertising the defaults set by EGPHY. */
	return tewa_mdio_wr(phy, 0, 0x1340);
}

static void tewa_mdelay_poll_led(unsigned int ms)
{
	while (ms > 0) {
		unsigned int chunk = (ms > 20U) ? 20U : ms;

		mdelay(chunk);
		tewa_led_poll();
		ms -= chunk;
	}
}

struct tewa_sgmii_pair {
	u8 reg;
	u16 val;
};

static int tewa_sgmii_write_pairs(const struct tewa_sgmii_pair *pairs,
				  size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = tewa_mdio_wr(TEWA_SGMII_MDIO_ADDR, pairs[i].reg,
				   pairs[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int tewa_sgmii_wait_pll_lock(void)
{
	int i;

	for (i = 0; i < 20; i++) {
		if (REG32(TEWA_SGMII_STAT) & TEWA_SGMII_STAT_LOCK)
			return 0;
		udelay(1000);
	}
	return -ETIMEDOUT;
}

static int tewa_sgmii_init(void)
{
	u32 val = 0, ctrl;
	int ret;

	tewa_power_on_device(TEWA_BPCM_WAN_SGMII);
	udelay(150);

	ret = tewa_bpcm_read(TEWA_BPCM_WAN_SGMII, 0x10U, &val);
	if (ret) {
		printf("TEWA SGMII: BPCM 0x1013 reg 0x10 read failed (%d)\n",
		       ret);
		return ret;
	}
	if (!(val & BIT(5))) {
		ret = tewa_bpcm_write(TEWA_BPCM_WAN_SGMII, 0x10U,
				      val | BIT(5));
		if (ret)
			return ret;
		udelay(1200);
	}

	ctrl = (TEWA_SGMII_MDIO_ADDR << 8);
	REG32(TEWA_SGMII_CTRL) = ctrl;
	udelay(1200);

	ctrl = (ctrl & ~0x3bU) | (BIT(3) | BIT(4) | BIT(5));
	REG32(TEWA_SGMII_CTRL) = ctrl;
	udelay(1200);

	ctrl &= ~(BIT(3) | BIT(4) | BIT(5));
	REG32(TEWA_SGMII_CTRL) = ctrl;
	udelay(1200);

	ret = tewa_sgmii_wait_pll_lock();
	tewa_sgmii_ready = (ret == 0);
	tewa_last_sgmii_speed = 0;
	if (ret)
		printf("TEWA SGMII: PLL lock timeout (ctrl=0x%08x stat=0x%08x)\n",
		       REG32(TEWA_SGMII_CTRL), REG32(TEWA_SGMII_STAT));
	return ret;
}

static int tewa_sgmii_set_speed(int speed)
{
	static const struct tewa_sgmii_pair disable_pll[] = {
		{ 0x1f, 0x8000 }, { 0x10, 0x0c2f },
	};
	static const struct tewa_sgmii_pair refclk50m_vco6p25g[] = {
		{ 0x1f, 0x8300 }, { 0x18, 0xc000 },
		{ 0x1f, 0x8050 }, { 0x10, 0x5740 },
		{ 0x11, 0x01d0 }, { 0x12, 0x19f0 },
		{ 0x13, 0xaab0 }, { 0x14, 0x8821 },
		{ 0x15, 0x0044 }, { 0x16, 0x8000 },
		{ 0x17, 0x0872 }, { 0x18, 0x0000 },
		{ 0x1f, 0x8000 },
	};
	static const struct tewa_sgmii_pair toggle_pll75[] = {
		{ 0x1f, 0x8100 }, { 0x16, 0x0020 },
		{ 0x1f, 0x8050 }, { 0x14, 0x8021 },
		{ 0x14, 0x8821 }, { 0x1f, 0x8000 },
	};
	static const struct tewa_sgmii_pair disable_afe[] = {
		{ 0x1f, 0x8480 }, { 0x12, 0x83f8 },
		{ 0x1f, 0x8000 },
	};
	static const struct tewa_sgmii_pair speed_2500[] = {
		{ 0x1f, 0x8300 }, { 0x10, 0x0101 },
		{ 0x18, 0xc010 }, { 0x1f, 0x8340 },
		{ 0x1a, 0x0001 }, { 0x1f, 0x8000 },
	};
	static const struct tewa_sgmii_pair speed_sgmii_os5[] = {
		{ 0x1f, 0x8300 }, { 0x10, 0x0100 },
		{ 0x1f, 0x8470 }, { 0x13, 0x1251 },
		{ 0x1f, 0x8340 }, { 0x1a, 0x0003 },
		{ 0x1f, 0x8000 },
	};
	static const struct tewa_sgmii_pair enable_pll[] = {
		{ 0x1f, 0x8000 }, { 0x10, 0x2c2f },
	};
	u16 bmcr;
	int ret;

	if (!tewa_sgmii_ready && tewa_sgmii_init())
		return -EIO;

	ret = tewa_mdio_wr(TEWA_SGMII_MDIO_ADDR, 0x00, 0x8000U);
	if (ret)
		return ret;
	mdelay(10);

	ret = tewa_sgmii_write_pairs(disable_pll, ARRAY_SIZE(disable_pll));
	if (!ret)
		ret = tewa_sgmii_write_pairs(refclk50m_vco6p25g,
					     ARRAY_SIZE(refclk50m_vco6p25g));
	if (!ret)
		ret = tewa_sgmii_write_pairs(toggle_pll75,
					     ARRAY_SIZE(toggle_pll75));
	if (!ret)
		ret = tewa_sgmii_write_pairs(disable_afe,
					     ARRAY_SIZE(disable_afe));
	if (ret)
		return ret;

	if (speed == 2500) {
		ret = tewa_sgmii_write_pairs(speed_2500,
					     ARRAY_SIZE(speed_2500));
		bmcr = 0x0140U;
	} else {
		ret = tewa_sgmii_write_pairs(speed_sgmii_os5,
					     ARRAY_SIZE(speed_sgmii_os5));
		if (speed == 1000)
			bmcr = 0x0140U;
		else if (speed == 100)
			bmcr = 0x2100U;
		else
			bmcr = 0x0100U;
	}
	if (ret)
		return ret;

	ret = tewa_mdio_wr(TEWA_SGMII_MDIO_ADDR, 0x00, bmcr);
	if (!ret)
		ret = tewa_sgmii_write_pairs(enable_pll,
					     ARRAY_SIZE(enable_pll));
	if (ret)
		return ret;

	tewa_mdelay_poll_led(20);
	ret = tewa_sgmii_wait_pll_lock();
	if (!ret)
		tewa_last_sgmii_speed = speed;
	else
		printf("TEWA SGMII: PLL lock failed at %d Mbps (stat=0x%08x)\n",
		       speed, REG32(TEWA_SGMII_STAT));
	return ret;
}

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
/*
 * FiberHome HG5382A3: Realtek RTL8221B-VB-CG (PHY ID 0x001cc849) on MDIO5
 * address 7, active-low reset on GPIO 13.  Host MAC is UNIMAC5 over
 * SGMIIPLUS2 running 2500BASE-X (matches bcm6856_sgmii_set_speed(2500) in
 * Linux and board DT phy-mode = "2500base-x").
 *
 * Live OEM log: "phyid[1cc849], phy_type[0], is_c45_type[1]" -> Clause-45
 * access.  Register sequence follows Linux 6.18 drivers/net/phy/realtek/
 * realtek_main.c for entry "RTL8221B-VB-CG 2.5Gbps PHY":
 *   .soft_reset  = rtl822x_c45_soft_reset
 *   .config_init = rtl822xb_config_init (rtl822x_set_serdes_option_mode false)
 *   .config_aneg = rtl822x_c45_config_aneg
 *   .read_status = rtl822xb_c45_read_status (vendor PHYSR)
 */
#define RTL8221B_MDIO_ADDR		7U
#define RTL8221B_OUI1			0x001cU	/* C22 PHYID1 */
#define RTL8221B_OUI2_MASK		0xff00U
#define RTL8221B_OUI2			0xc800U	/* 0x001cc849 VB-CG */
#define RTL8221B_RST_GPIO		13U

#define RTL8221B_MMD_PMAPMD		1U
#define RTL8221B_MMD_AN			7U
#define RTL8221B_MMD_VEND1		30U
#define RTL8221B_MMD_VEND2		31U

/* Standard Clause-45 registers */
#define RTL8221B_MDIO_CTRL1		0x0000U
#define RTL8221B_MDIO_STAT1		0x0001U
#define RTL8221B_CTRL1_RESET		0x8000U
#define RTL8221B_CTRL1_LPOWER		0x0800U
#define RTL8221B_STAT1_LINK		0x0004U
#define RTL8221B_AN_ADVERTISE		0x0010U
#define RTL8221B_AN_CTRL1		0x0000U
#define RTL8221B_AN_CTRL1_RESTART	0x0200U
#define RTL8221B_AN_CTRL1_ENABLE	0x1000U

/* Linux genphy_c45_an_config_aneg: ADVERTISE_ALL (0x3e0) | PAUSE_CAP (0x400) |
 * PAUSE_ASYM (0x800) = 0x1fe0 */
#define RTL8221B_AN_ADV_MASK		0x1fe0U
#define RTL8221B_AN_ADV_VAL		0x1fe0U

/* MDIO_AN_10GBT_CTRL in MMD 7 (AN) register 32 */
#define RTL8221B_AN_10GBT_CTRL_MMD7	32U
#define RTL8221B_AN_10GBT_ADV_MASK	0x1180U	/* ADV2_5G|ADV5G|ADV10G */
#define RTL8221B_AN_10GBT_ADV2_5G	0x0080U

/* VEND2 1000BaseT advertisement (0xa400 + 2*9 = 0xa412, ADVERTISE_1000FULL=0x0200) */
#define RTL8221B_VND2_1000_CTRL		(0xa400U + 2U * 9U)
#define RTL8221B_VND2_1000_ADV		0x0200U

/* SerDes option mode (Linux rtl822x_set_serdes_option_mode, gen1=false) */
#define RTL8221B_VND1_SERDES_OPTION	0x697aU
#define RTL8221B_VND1_SERDES_OPTION_MASK 0x003fU
#define RTL8221B_VND1_SERDES_OPT_2500X	0x0002U
#define RTL8221B_VND1_SERDES_CTRL3	0x7580U
#define RTL8221B_VND1_SERDES_CTRL3_MASK	0x003fU
#define RTL8221B_VND1_SERDES_CTRL3_2500X 0x0016U

/* VEND2 registers (direct 16-bit addresses in Clause-45) */
#define RTL8221B_VND2_PHYCR1		0xa430U
#define RTL8221B_PHYCR1_ALDPS_EN	(1U << 2)
#define RTL8221B_PHYCR1_ALDPS_XTAL_OFF	(1U << 12)
#define RTL8221B_PHYCR1_PHYAD_0_EN	(1U << 13)
#define RTL8221B_VND2_PHYSR		(0xa400U + 2U * 0x1aU) /* 0xa434 */
#define RTL8221B_PHYSR_SPEED_MASK	0x0630U

/* SerDes indirect command window in VEND1 (Linux rtl822x_serdes_*) */
#define RTL8221B_VND1_SERDES_CMD	0x7587U
#define RTL8221B_VND1_SERDES_CMD_WRITE	0x0002U
#define RTL8221B_VND1_SERDES_CMD_BUSY	0x0001U
#define RTL8221B_VND1_SERDES_ADDR	0x7588U
#define RTL8221B_VND1_SERDES_DATA	0x7589U
#define RTL8221B_SERDES_ADDR_AUTONEG	0x0002U
#define RTL8221B_SERDES_INBAND_DISABLE	0x71d0U

static int rtl8221b_c45_wr(u32 devad, u32 reg, u16 val)
{
	return tewa_mdio_wr_c45(RTL8221B_MDIO_ADDR, devad, reg, val);
}

static int rtl8221b_c45_rd(u32 devad, u32 reg, u16 *val)
{
	return tewa_mdio_rd_c45(RTL8221B_MDIO_ADDR, devad, reg, val);
}

static int rtl8221b_vend2_rd(u32 reg, u16 *val)
{
	return rtl8221b_c45_rd(RTL8221B_MMD_VEND2, reg, val);
}

static int rtl8221b_vend2_wr(u32 reg, u16 val)
{
	return rtl8221b_c45_wr(RTL8221B_MMD_VEND2, reg, val);
}

static int rtl8221b_serdes_wait(void)
{
	u16 v = 0;
	int i, ret;

	for (i = 0; i < 200; i++) {
		ret = rtl8221b_c45_rd(RTL8221B_MMD_VEND1,
				      RTL8221B_VND1_SERDES_CMD, &v);
		if (ret)
			return ret;
		if (!(v & RTL8221B_VND1_SERDES_CMD_BUSY))
			return 0;
		udelay(500);
	}
	return -ETIMEDOUT;
}

/* Linux rtl822x_serdes_write(): SERDES_ADDR + SERDES_DATA + SERDES_CMD */
static int rtl8221b_serdes_write(u16 reg, u16 val)
{
	int ret;

	ret = rtl8221b_c45_wr(RTL8221B_MMD_VEND1,
			      RTL8221B_VND1_SERDES_ADDR, reg);
	if (ret)
		return ret;
	ret = rtl8221b_c45_wr(RTL8221B_MMD_VEND1,
			      RTL8221B_VND1_SERDES_DATA, val);
	if (ret)
		return ret;
	ret = rtl8221b_c45_wr(RTL8221B_MMD_VEND1, RTL8221B_VND1_SERDES_CMD,
			      RTL8221B_VND1_SERDES_CMD_WRITE |
			      RTL8221B_VND1_SERDES_CMD_BUSY);
	if (ret)
		return ret;
	return rtl8221b_serdes_wait();
}

static int rtl8221b_soft_reset(void)
{
	u16 v;
	int i, ret;

	ret = rtl8221b_c45_rd(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_CTRL1, &v);
	if (ret)
		return ret;
	v |= RTL8221B_CTRL1_RESET;
	ret = rtl8221b_c45_wr(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_CTRL1, v);
	if (ret)
		return ret;
	for (i = 0; i < 20; i++) {
		udelay(5000);
		if (rtl8221b_c45_rd(RTL8221B_MMD_PMAPMD,
				    RTL8221B_MDIO_CTRL1, &v))
			continue;
		if (!(v & RTL8221B_CTRL1_RESET))
			return 0;
	}
	return -ETIMEDOUT;
}

static int rtl8221b_config_aneg_c45(void)
{
	u16 v;
	int changed = 0;

	/* 1. Clear low-power on PMAPMD (Linux rtlgen_c45_resume). */
	if (rtl8221b_c45_rd(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_CTRL1, &v) == 0) {
		v &= ~RTL8221B_CTRL1_LPOWER;
		(void)rtl8221b_c45_wr(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_CTRL1, v);
		udelay(20000);
	}

	/* 2. MMD 7 base-page advertise 10/100 full-duplex + pause (Linux genphy_c45_an_config_aneg). */
	if (rtl8221b_c45_rd(RTL8221B_MMD_AN, RTL8221B_AN_ADVERTISE, &v) == 0) {
		u16 nv = (v & ~RTL8221B_AN_ADV_MASK) | RTL8221B_AN_ADV_VAL;

		if (nv != v) {
			changed = 1;
			(void)rtl8221b_c45_wr(RTL8221B_MMD_AN,
					      RTL8221B_AN_ADVERTISE, nv);
		}
	}

	/* 3. MMD 7 reg 32 (MDIO_AN_10GBT_CTRL): advertise 2.5GBASE-T. */
	if (rtl8221b_c45_rd(RTL8221B_MMD_AN, RTL8221B_AN_10GBT_CTRL_MMD7, &v) == 0) {
		u16 nv = (v & ~RTL8221B_AN_10GBT_ADV_MASK) |
			 RTL8221B_AN_10GBT_ADV2_5G;

		if (nv != v) {
			changed = 1;
			(void)rtl8221b_c45_wr(RTL8221B_MMD_AN,
					      RTL8221B_AN_10GBT_CTRL_MMD7, nv);
		}
	}

	/* 4. VEND2 0xa412 (0xa400 + 2*MII_CTRL1000): advertise 1000BASE-T full. */
	if (rtl8221b_vend2_rd(RTL8221B_VND2_1000_CTRL, &v) == 0) {
		u16 nv = v | RTL8221B_VND2_1000_ADV;

		if (nv != v) {
			changed = 1;
			(void)rtl8221b_vend2_wr(RTL8221B_VND2_1000_CTRL, nv);
		}
	}

	/* 5. Enable AN; restart it if enabled before and we changed anything. */
	if (rtl8221b_c45_rd(RTL8221B_MMD_AN, RTL8221B_AN_CTRL1, &v))
		return -EIO;
	if (!(v & RTL8221B_AN_CTRL1_ENABLE) || changed)
		return rtl8221b_c45_wr(RTL8221B_MMD_AN, RTL8221B_AN_CTRL1,
				       v | RTL8221B_AN_CTRL1_ENABLE |
				       RTL8221B_AN_CTRL1_RESTART);
	return 0;
}

static int rtl8221b_init(void)
{
	u16 id1 = 0, id2 = 0, v = 0;
	u32 bit = BIT(RTL8221B_RST_GPIO);
	int i, ret;

	tewa_pinmux_set(60U, 3U);	/* MDIO5 MDC */
	tewa_pinmux_set(61U, 3U);	/* MDIO5 MDIO */
	tewa_pinmux_set(RTL8221B_RST_GPIO, 4U);

	/* GPIO 13 output HIGH (PHY out of reset, active-low). */
	REG32(TEWA_GPIO_DATA(0)) |= bit;
	REG32(TEWA_GPIO_DIR(0)) |= bit;
	udelay(10000);

	/* C22 PHYID probe on MDIO addr 7; pulse reset if unreadable. */
	ret = tewa_mdio_rd(RTL8221B_MDIO_ADDR, 2U, &id1);
	(void)tewa_mdio_rd(RTL8221B_MDIO_ADDR, 3U, &id2);
	if (ret || id1 != RTL8221B_OUI1 ||
	    (id2 & RTL8221B_OUI2_MASK) != RTL8221B_OUI2) {
		REG32(TEWA_GPIO_DATA(0)) &= ~bit;
		tewa_mdelay_poll_led(100);
		REG32(TEWA_GPIO_DATA(0)) |= bit;
		tewa_mdelay_poll_led(60);
		ret = tewa_mdio_rd(RTL8221B_MDIO_ADDR, 2U, &id1);
		(void)tewa_mdio_rd(RTL8221B_MDIO_ADDR, 3U, &id2);
	}

	if (ret || id1 != RTL8221B_OUI1 ||
	    (id2 & RTL8221B_OUI2_MASK) != RTL8221B_OUI2) {
		printf("HG5382A3 RTL8221B: not detected on MDIO 7 (id=%04x:%04x)\n",
		       id1, id2);
		rtl8221b_present = false;
		return -ENODEV;
	}
	rtl8221b_present = true;

	/* Clause-45 soft reset (Linux rtl822x_c45_soft_reset). */
	ret = rtl8221b_soft_reset();
	if (ret)
		printf("HG5382A3 RTL8221B: soft reset timeout (%d), continuing\n", ret);

	/*
	 * Linux rtl822x_set_serdes_option_mode(phydev, false) with
	 * phy-mode = "2500base-x" (mode = 2, RATE_MATCH_PAUSE):
	 *   0x75f3 = 0, 0x697a[5:0] = 2,
	 *   0x6a04 = 0x0503, 0x6f10 = 0xd455, 0x6f11 = 0x8020
	 *   PHYCR1 (0xa430): clear ALDPS_EN / ALDPS_XTAL_OFF_EN / PHYAD_0_EN
	 */
	(void)rtl8221b_c45_wr(RTL8221B_MMD_VEND1, 0x75f3U, 0x0000U);
	(void)rtl8221b_c45_rd(RTL8221B_MMD_VEND1,
			      RTL8221B_VND1_SERDES_OPTION, &v);
	v = (v & ~RTL8221B_VND1_SERDES_OPTION_MASK) |
	    RTL8221B_VND1_SERDES_OPT_2500X;
	ret = rtl8221b_c45_wr(RTL8221B_MMD_VEND1,
			      RTL8221B_VND1_SERDES_OPTION, v);
	if (ret)
		return ret;
	(void)rtl8221b_c45_wr(RTL8221B_MMD_VEND1, 0x6a04U, 0x0503U);
	(void)rtl8221b_c45_wr(RTL8221B_MMD_VEND1, 0x6f10U, 0xd455U);
	(void)rtl8221b_c45_wr(RTL8221B_MMD_VEND1, 0x6f11U, 0x8020U);

	if (rtl8221b_vend2_rd(RTL8221B_VND2_PHYCR1, &v) == 0)
		(void)rtl8221b_vend2_wr(RTL8221B_VND2_PHYCR1,
					v & ~(RTL8221B_PHYCR1_ALDPS_EN |
					      RTL8221B_PHYCR1_ALDPS_XTAL_OFF |
					      RTL8221B_PHYCR1_PHYAD_0_EN));

	/*
	 * phy-mode is "2500base-x": rtl822x_inband_caps() only offers
	 * LINK_INBAND_DISABLE for it, so Linux config_inband() disables SerDes
	 * inband AN via the SerDes indirect command window.
	 */
	(void)rtl8221b_serdes_write(RTL8221B_SERDES_ADDR_AUTONEG,
				    RTL8221B_SERDES_INBAND_DISABLE);

	/* Wait briefly for PHY SerDes mode (VND1 0x7580) to settle to 0x16. */
	for (i = 0; i < 50; i++) {
		if (!rtl8221b_c45_rd(RTL8221B_MMD_VEND1,
				     RTL8221B_VND1_SERDES_CTRL3, &v) &&
		    (v & RTL8221B_VND1_SERDES_CTRL3_MASK) ==
		    RTL8221B_VND1_SERDES_CTRL3_2500X)
			break;
		udelay(20000);
	}

	/* Standard MMD 7 AN setup and restart. */
	ret = rtl8221b_config_aneg_c45();
	if (ret)
		printf("HG5382A3 RTL8221B: AN config failed (%d)\n", ret);

	/* Front-panel LAN1 LED is PHY LED0: show 10/100/1G/2.5G link + activity. */
	(void)rtl8221b_vend2_wr(0xd032U, 0x00a7U);
	(void)rtl8221b_vend2_rd(0xd040U, &v);
	(void)rtl8221b_vend2_wr(0xd040U, (v & ~BIT(5)) | BIT(0));
	(void)rtl8221b_vend2_rd(0xd044U, &v);
	(void)rtl8221b_vend2_wr(0xd044U, (v & ~BIT(0)) | BIT(4));

	printf("HG5382A3 RTL8221B: 2.5G PHY ready on MDIO 7 (id=%04x:%04x)\n",
	       id1, id2);
	return 0;
}

static int rtl8221b_read_link(int *speed_out, int *duplex_out)
{
	u16 stat = 0, physr = 0;

	if (!rtl8221b_present)
		return 0;

	/* C45 PMAPMD status (MDIO_STAT1 = reg 1): read twice to latch. */
	if (rtl8221b_c45_rd(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_STAT1, &stat))
		return 0;
	if (rtl8221b_c45_rd(RTL8221B_MMD_PMAPMD, RTL8221B_MDIO_STAT1, &stat))
		return 0;
	if (!(stat & RTL8221B_STAT1_LINK))
		return 0;

	/* Read actual negotiated speed from vendor PHYSR (VEND2 0xa434). */
	if (rtl8221b_vend2_rd(RTL8221B_VND2_PHYSR, &physr)) {
		*speed_out = 1000;
		*duplex_out = DUPLEX_FULL;
		return 1;
	}

	*duplex_out = (physr & BIT(3)) ? DUPLEX_FULL : DUPLEX_HALF;
	switch (physr & RTL8221B_PHYSR_SPEED_MASK) {
	case 0x0210U:
		*speed_out = 2500;
		break;
	case 0x0220U:
	case 0x0200U:
		/* 5G/10G cannot pass a 2.5G host SerDes: cap at 2500 (SGMII unbound). */
		*speed_out = 2500;
		break;
	case 0x0020U:
		*speed_out = 1000;
		break;
	case 0x0010U:
		*speed_out = 100;
		break;
	default:
		*speed_out = 10;
		break;
	}
	return 1;
}

#else /* TEWA-1108V: Motorcomm YT8821C */

static int tewa_yt8821_ext_rd(u16 reg, u16 *val)
{
	int ret;

	ret = tewa_mdio_wr(TEWA_YT8821_MDIO_ADDR, 0x1e, reg);
	if (ret)
		return ret;
	return tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 0x1f, val);
}

static int tewa_yt8821_ext_wr(u16 reg, u16 val)
{
	int ret;

	ret = tewa_mdio_wr(TEWA_YT8821_MDIO_ADDR, 0x1e, reg);
	if (ret)
		return ret;
	return tewa_mdio_wr(TEWA_YT8821_MDIO_ADDR, 0x1f, val);
}

static int tewa_yt8821_init(void)
{
	static const u16 utp_afe[][2] = {
		{ 0x034eU, 0x8008U },
		{ 0x04d2U, 0x5200U },
		{ 0x04d3U, 0x5200U },
		{ 0x0372U, 0x5a3cU },
		{ 0x0336U, 0xaa0aU },
		{ 0x0340U, 0x3022U },
		{ 0xa001U, 0x0000U },	/* AUTO_BX2500_SGMII */
	};
	u32 bit = BIT(TEWA_YT8821_RST_GPIO);
	u16 id1 = 0, id2 = 0, v = 0;
	int i, ret;

	tewa_pinmux_set(60U, 3U);	/* MDIO5 MDC */
	tewa_pinmux_set(61U, 3U);	/* MDIO5 MDIO */
#if !defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* TEWA YT8821C reset = GPIO 23. On HG5382A3 GPIO 23 is left untouched;
	 * its 2.5G PHY reset is GPIO 13 (driven in rtl8221b_init). */
	tewa_pinmux_set(TEWA_YT8821_RST_GPIO, 4U);
#endif

	/* Check if YT8821C already responds; if not, hardware reset via GPIO 23. */
	if (tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 2, &id1) ||
	    tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 3, &id2) ||
	    id1 != TEWA_YT8821_OUI1) {
		REG32(TEWA_GPIO_DATA(0)) &= ~bit;
		REG32(TEWA_GPIO_DIR(0)) |= bit;
		tewa_mdelay_poll_led(100);
		REG32(TEWA_GPIO_DATA(0)) |= bit;
		tewa_mdelay_poll_led(50);

		if (tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 2, &id1) ||
		    tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 3, &id2) ||
		    id1 != TEWA_YT8821_OUI1) {
			printf("TEWA YT8821C: not detected on MDIO 7 (id=%04x:%04x)\n",
			       id1, id2);
			tewa_yt8821_present = false;
			return -ENODEV;
		}
	}

	tewa_yt8821_present = true;

	/* Disable broadcast MDIO address 0 (ext 0xa005 bit 6). */
	if (!tewa_yt8821_ext_rd(0xa005U, &v))
		(void)tewa_yt8821_ext_wr(0xa005U, v & ~BIT(6));

	/* UTP space + TEWA-1108V AFE overrides + AUTO_BX2500_SGMII. */
	ret = tewa_yt8821_ext_wr(0xa000U, 0x0000U);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(utp_afe); i++) {
		ret = tewa_yt8821_ext_wr(utp_afe[i][0], utp_afe[i][1]);
		if (ret)
			return ret;
	}

	/* Fiber/SerDes space: disable SerDes AN and configure VCO LDO. */
	ret = tewa_yt8821_ext_wr(0xa000U, BIT(1));
	if (ret)
		return ret;
	if (!tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 0x00, &v))
		(void)tewa_mdio_wr(TEWA_YT8821_MDIO_ADDR, 0x00, v & ~BIT(12));
	if (!tewa_yt8821_ext_rd(0x0023U, &v))
		(void)tewa_yt8821_ext_wr(0x0023U,
					 (v & ~BIT(8)) | BIT(15));

	/* Back to UTP space: disable auto-sleep and ensure AN is enabled. */
	ret = tewa_yt8821_ext_wr(0xa000U, 0x0000U);
	if (ret)
		return ret;
	if (!tewa_yt8821_ext_rd(0x0027U, &v))
		(void)tewa_yt8821_ext_wr(0x0027U, v & ~BIT(15));
	if (!tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 0x00, &v) &&
	    ((v & BIT(11)) || !(v & BIT(12))))
		(void)tewa_mdio_wr(TEWA_YT8821_MDIO_ADDR, 0x00, 0x1340U);

	printf("TEWA YT8821C: 2.5G PHY ready on MDIO 7 (id=%04x:%04x)\n",
	       id1, id2);
	return 0;
}

static int tewa_yt8821_read_link(int *speed_out, int *duplex_out)
{
	u16 ssr = 0;

	if (!tewa_yt8821_present)
		return 0;
	if (tewa_yt8821_ext_wr(0xa000U, 0x0000U))
		return 0;
	if (tewa_mdio_rd(TEWA_YT8821_MDIO_ADDR, 0x11, &ssr))
		return 0;
	if (!(ssr & BIT(10)))
		return 0;

	*duplex_out = (ssr & BIT(13)) ? DUPLEX_FULL : DUPLEX_HALF;
	switch (ssr & ((0x3U << 14) | BIT(9))) {
	case ((0x0U << 14) | BIT(9)):
		*speed_out = 2500;
		break;
	case (0x2U << 14):
		*speed_out = 1000;
		break;
	case (0x1U << 14):
		*speed_out = 100;
		break;
	default:
		*speed_out = 10;
		break;
	}
	return 1;
}

#endif /* CONFIG_TARGET_FIBERHOME_HG5382A3 */

static int tewa_egphy_read_link(u32 phy, int *speed_out, int *duplex_out)
{
	u16 bmsr = 0, aux = 0;

	/* Read BMSR twice to clear latched link-down status. */
	if (tewa_mdio_rd(phy, 1, &bmsr))
		return 0;
	if (tewa_mdio_rd(phy, 1, &bmsr))
		return 0;
	if (!(bmsr & 0x0004U))
		return 0;

	if (tewa_mdio_rd(phy, 0x19, &aux)) {
		*speed_out = 1000;
		*duplex_out = DUPLEX_FULL;
		return 1;
	}

	switch ((aux >> 8) & 0x7U) {
	case 1:
		*speed_out = 10;
		*duplex_out = DUPLEX_HALF;
		break;
	case 2:
		*speed_out = 10;
		*duplex_out = DUPLEX_FULL;
		break;
	case 3:
		*speed_out = 100;
		*duplex_out = DUPLEX_HALF;
		break;
	case 5:
		*speed_out = 100;
		*duplex_out = DUPLEX_FULL;
		break;
	case 6:
		*speed_out = 1000;
		*duplex_out = DUPLEX_HALF;
		break;
	case 7:
	default:
		*speed_out = 1000;
		*duplex_out = DUPLEX_FULL;
		break;
	}
	return 1;
}

static void tewa_unimac_init(u32 port)
{
	u32 conf = TEWA_UNIMAC_CONF + port * 0x1000U;
	u32 top = TEWA_UNIMAC_TOP + port * TEWA_UNIMAC_TOP_STRIDE;
	u32 v;

	v = REG32(conf + 0x08);
	v = (v & 0xe03f7c00U) | 0x018000d8U;
	v &= ~((1u << 0) | (1u << 1));
	REG32(conf + 0x08) = v;
	REG32(conf + 0x14) = 0xffffU;
	REG32(top + 0x00) = REG32(top + 0x00) | 1U;	/* gmii_direct */
	REG32(top + 0x04) = (REG32(top + 0x04) & ~0x3fffU) | 0x600U;
	REG32(conf + 0x608) = (REG32(conf + 0x608) & ~0x3fffU) | 0x600U;
	dmb();
}

static void tewa_unimac_disable(u32 port)
{
	u32 conf = TEWA_UNIMAC_CONF + port * 0x1000U;

	REG32(conf + 0x08) &= ~((1u << 0) | (1u << 1));
	dmb();
}

static void tewa_unimac_apply_mac(u32 port, const u8 *enetaddr)
{
	u32 conf = TEWA_UNIMAC_CONF + port * 0x1000U;
	u32 lo = (u32)enetaddr[0] | ((u32)enetaddr[1] << 8) |
		 ((u32)enetaddr[2] << 16) | ((u32)enetaddr[3] << 24);
	u32 hi = (u32)enetaddr[4] | ((u32)enetaddr[5] << 8);

	REG32(conf + 0x0c) = lo;
	REG32(conf + 0x10) = hi;
	dmb();
}

static void tewa_unimac_config_link(u32 port, int speed, int duplex)
{
	u32 conf = TEWA_UNIMAC_CONF + port * 0x1000U;
	u32 sp_val, ipg_val, ipg, cmd;

	switch (speed) {
	case 2500:
		sp_val = 3U;
		ipg_val = 0x05U;
		break;
	case 1000:
		sp_val = 2U;
		ipg_val = 0x05U;
		break;
	case 100:
		sp_val = 1U;
		ipg_val = 0x0aU;
		break;
	default:
		sp_val = 0U;
		ipg_val = 0x0aU;
		break;
	}

	cmd = REG32(conf + 0x08);
	cmd |= (1u << 13);	/* SW_RESET */
	REG32(conf + 0x08) = cmd;
	dmb();

	ipg = REG32(conf + 0x04);
	ipg &= ~((0x1fU << 2) | 1U);
	ipg |= (ipg_val << 2);
	REG32(conf + 0x04) = ipg;

	cmd &= ~(3u << 2);
	cmd |= (sp_val << 2);
	if (duplex == DUPLEX_FULL)
		cmd &= ~(1u << 10);
	else
		cmd |= (1u << 10);
	if (tewa_saved_promisc)
		cmd |= (1u << 4);
	cmd |= (1u << 8) | (1u << 28);	/* RX/TX pause ignore */
	cmd |= (1u << 0) | (1u << 1);	/* TX_ENA | RX_ENA */
	REG32(conf + 0x08) = cmd;
	dmb();

	if (speed == 10)
		udelay(1000);

	cmd &= ~(1u << 13);	/* release SW_RESET */
	REG32(conf + 0x08) = cmd;
	dmb();
}

static void tewa_hw_poll_links(struct tewa_hw *hw, bool force)
{
	size_t i;

	if (!force && get_timer(tewa_link_poll_ts) < 250)
		return;
	tewa_link_poll_ts = get_timer(0);

	for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++) {
		u32 port = tewa_active_ports[i];
		int speed = 0, duplex = DUPLEX_FULL;
		int up;

		if (port == TEWA_PORT_2P5G)
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
			up = rtl8221b_read_link(&speed, &duplex);
#else
			up = tewa_yt8821_read_link(&speed, &duplex);
#endif
		else
			up = tewa_egphy_read_link(port + 1U, &speed, &duplex);

		if (up) {
			bool changed = !tewa_port_link[port] ||
				       tewa_port_speed[port] != speed ||
				       tewa_port_duplex[port] != duplex;

			tewa_port_link_mask |= BIT(port);
			if (changed) {
				if (port == TEWA_PORT_2P5G &&
				    (tewa_last_sgmii_speed != speed ||
				     !tewa_sgmii_ready))
					(void)tewa_sgmii_set_speed(speed);
				if (tewa_saved_mac_valid)
					tewa_unimac_apply_mac(port,
							      tewa_saved_mac);
				tewa_unimac_config_link(port, speed, duplex);
				tewa_port_link[port] = 1;
				tewa_port_speed[port] = speed;
				tewa_port_duplex[port] = duplex;
				printf("TEWA XRDP: port %u (%s) link up, %d Mbps %s duplex\n",
				       port, tewa_port_label(port), speed,
				       duplex == DUPLEX_FULL ? "full" : "half");
			}
		} else if (tewa_port_link[port]) {
			tewa_port_link[port] = 0;
			tewa_port_speed[port] = 0;
			tewa_port_link_mask &= ~BIT(port);
			tewa_unimac_disable(port);
			printf("TEWA XRDP: port %u (%s) link down\n",
			       port, tewa_port_label(port));
		}
	}

	if (!(tewa_port_link_mask & BIT(hw->port)) && tewa_port_link_mask) {
		for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++) {
			u32 port = tewa_active_ports[i];

			if (tewa_port_link_mask & BIT(port)) {
				hw->port = port;
				hw->phy_addr = (port == TEWA_PORT_2P5G) ?
					       TEWA_YT8821_MDIO_ADDR :
					       (port + 1U);
				break;
			}
		}
	}
}

static int tewa_sbpm_free(u16 bn);

static int tewa_sbpm_alloc_single(u32 len, u32 offset, const u8 *src, u16 *bn_out)
{
	u32 v = 0, n;
	int i;

	dmb();
	REG32(TEWA_SBPM_ALLOC) = 0x78000U;
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(TEWA_SBPM_ALLOC_STAT);
		if ((v & 0x80000001U) == 0x80000001U)
			break;
		if (i >= 200)
			udelay(1);
	}
	if (i == 2000) {
		printf("SBPM alloc timeout stat=%08x free_stat=%08x bac=%08x isr=%08x\n",
		       v, REG32(TEWA_SBPM_FREE_STAT), REG32(0x82d99098UL),
		       REG32(0x82d99200UL));
		*bn_out = TEWA_SBPM_NULL;
		return -EFAULT;
	}
	*bn_out = (v >> 1) & TEWA_SBPM_BN_MASK;
	n = len;
	if (n > TEWA_SBPM_BLK_SIZE - offset)
		n = TEWA_SBPM_BLK_SIZE - offset;
	memcpy((void *)(uintptr_t)(TEWA_SBPM_BASE + ((u32)*bn_out << 7) + offset),
	       src, n);
	dmb();
	return 0;
}

static int tewa_sbpm_alloc_chain(u32 len, u32 offset, const u8 *src,
				 u16 *first_out, u16 *last_out, u8 *nblk_out)
{
	u16 first, prev, nb;
	u8 nblk = 1;
	u32 rem, chunk;
	int ret;

	chunk = TEWA_SBPM_BLK_SIZE - offset;
	ret = tewa_sbpm_alloc_single(len, offset, src, &first);
	if (ret)
		return ret;
	prev = first;
	if (len <= chunk) {
		*first_out = first;
		*last_out = first;
		*nblk_out = 1;
		return 0;
	}
	rem = len - chunk;
	src += chunk;
	while (rem > 0) {
		u32 v = 0;
		int i;

		ret = tewa_sbpm_alloc_single(rem, 0, src, &nb);
		if (ret) {
			tewa_sbpm_free(first);
			return ret;
		}
		dmb();
		REG32(TEWA_SBPM_LINK) = ((u32)prev & TEWA_SBPM_BN_MASK) |
					0x4000U | ((u32)nb << 16);
		dsb();
		for (i = 0; i < 2000; i++) {
			v = REG32(TEWA_SBPM_LINK_STAT);
			if ((v & 0x80000001U) == 0x80000001U)
				break;
			if (i >= 200)
				udelay(1);
		}
		if (i == 2000) {
			printf("SBPM link timeout prev=%u nb=%u stat=%08x\n",
			       prev, nb, v);
			tewa_sbpm_free(nb);
			tewa_sbpm_free(first);
			return -EFAULT;
		}
		prev = nb;
		nblk++;
		if (rem > TEWA_SBPM_BLK_SIZE)
			rem -= TEWA_SBPM_BLK_SIZE;
		else
			rem = 0;
		src += TEWA_SBPM_BLK_SIZE;
	}
	*first_out = first;
	*last_out = prev;
	*nblk_out = nblk;
	return 0;
}

static int tewa_sbpm_free(u16 bn)
{
	u32 v = 0;
	int i;

	dmb();
	REG32(TEWA_SBPM_FREE) = 0x80048000U | (bn & TEWA_SBPM_BN_MASK);
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(TEWA_SBPM_FREE_STAT);
		if (v & 0x80000000U) {
			if (v & 1U)
				return 0;
			printf("SBPM free NACK bn=%04x stat=%08x\n", bn, v);
			return -EFAULT;
		}
		if (i >= 200)
			udelay(1);
	}
	printf("SBPM free timeout bn=%04x stat=%08x bac=%08x isr=%08x\n",
	       bn, v, REG32(0x82d99098UL), REG32(0x82d99200UL));
	return -ETIMEDOUT;
}

static u16 tewa_sbpm_next_bn(u16 bn)
{
	u32 v = 0;
	int i;

	dmb();
	REG32(TEWA_SBPM_NEXT) = bn & TEWA_SBPM_BN_MASK;
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(TEWA_SBPM_NEXT_STAT);
		if ((v & 0x80000000U) && !(v & 0x40000000U))
			break;
		if (i >= 200)
			udelay(1);
	}
	if (i == 2000)
		return TEWA_SBPM_NULL;
	/*
	 * Vendor FUN_01062b20: next BN is valid when bit0==1 and bit15==0;
	 * bit15==1 means end-of-chain (0x3fff).
	 */
	if (!(v & 1U) || (v & 0x8000U))
		return TEWA_SBPM_NULL;
	return (v >> 1) & TEWA_SBPM_BN_MASK;
}

static int tewa_sbpm_copy_chain(u16 first_bn, u8 *dst)
{
	u16 bn = first_bn;
	u32 off;
	int blocks;

	memcpy(dst, (void *)(uintptr_t)(TEWA_SBPM_BASE + ((u32)bn << 7) + 0x12),
	       0x6e);
	off = 0x6e;
	for (blocks = 0; blocks < 0x800; blocks++) {
		bn = tewa_sbpm_next_bn(bn);
		if (bn == TEWA_SBPM_NULL)
			return 0;
		if (off + TEWA_SBPM_BLK_SIZE > TEWA_XRDP_RX_BUF_SIZE)
			return -EMSGSIZE;
		memcpy(dst + off, (void *)(uintptr_t)(TEWA_SBPM_BASE + ((u32)bn << 7)),
		       TEWA_SBPM_BLK_SIZE);
		off += TEWA_SBPM_BLK_SIZE;
	}
	return -EMSGSIZE;
}

static void tewa_rx_ring_flush(void)
{
	int tries;

	for (tries = 0; tries < TEWA_XRDP_RX_RING_SIZE; tries++) {
		u32 e = TEWA_BBH_RX_RING + ((u32)tries << 4);
		u32 w0, w1, first_bn;

		w1 = tewa_b32(REG32(e + 4));
		if (w1 == 0)
			continue;
		w0 = tewa_b32(REG32(e));
		REG32(e + 0x0c) = 0;
		REG32(e + 0x08) = 0;
		REG32(e + 0x00) = 0;
		REG32(e + 0x04) = 0;
		dmb();
		first_bn = (w0 >> 14) & 0xffff;
		if (first_bn < TEWA_SBPM_BN_MASK)
			tewa_sbpm_free(first_bn);
	}
	tewa_rx_idx = 0;
}

int tewa_hw_init(struct tewa_hw *hw)
{
	size_t i;
	int ret;

	memset(tewa_tx_seq, 0, sizeof(tewa_tx_seq));
	memset(tewa_port_link, 0, sizeof(tewa_port_link));
	memset(tewa_port_speed, 0, sizeof(tewa_port_speed));
	memset(tewa_port_duplex, 0, sizeof(tewa_port_duplex));
	tewa_port_link_mask = 0;
	tewa_rx_idx = 0;
	tewa_wan_inited = false;
	tewa_sgmii_ready = false;
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	rtl8221b_present = false;
#else
	tewa_yt8821_present = false;
#endif
	tewa_last_sgmii_speed = 0;

	tewa_reset_button_poll();

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	printf("HG5382A3 XRDP init: power/reset\n");
#else
	printf("TEWA-1108V XRDP init: power/reset\n");
#endif
	ret = tewa_xrdp_power_reset();
	if (ret) {
		printf("XRDP power/reset failed: %d\n", ret);
		return ret;
	}
	printf("XRDP access-log replay (%zu words)\n",
	       ARRAY_SIZE(tewa_xrdp_access_log));
	ret = tewa_xrdp_replay_log();
	if (ret) {
		printf("XRDP access-log replay failed: %d\n", ret);
		return ret;
	}

	tewa_pinmux_set(60U, 3U);	/* MDIO5 MDC */
	tewa_pinmux_set(61U, 3U);	/* MDIO5 MDIO */
	tewa_pinmux_set(TEWA_YT8821_RST_GPIO, 4U);

	tewa_egphy_power_init();
	ret = tewa_egphy_init(1);
	if (ret)
		return ret;
	(void)tewa_egphy_init(2);
	(void)tewa_egphy_init(3);

	/* Prepare all 4 UNIMACs (ports 5, 2, 1, 0); link bringup happens in start(). */
	for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++)
		tewa_unimac_init(tewa_active_ports[i]);

	tewa_reset_button_poll();

	hw->qm_doorbell = (void *)(uintptr_t)TEWA_QM_DOORBELL;
	hw->tx_ring = (void *)(uintptr_t)TEWA_BBH_TX_HDR;
	hw->tx_egress = (void *)(uintptr_t)TEWA_BBH_TX_EGRESS;
	hw->rx_ring = (void *)(uintptr_t)TEWA_BBH_RX_RING;
	return 0;
}

int tewa_hw_start(struct tewa_hw *hw)
{
	int i;

	/*
	 * Synchronise software tx_seq with BBH hardware completion counters
	 * for all 6 port slots (0..5) and flush any stale RX descriptors.
	 */
	for (i = 0; i < TEWA_MAX_PORTS; i++)
		tewa_tx_seq[i] = REG8(TEWA_BBH_TX_SEQ + i);
	tewa_rx_ring_flush();

	/* Bring up 2.5G SGMIIPLUS2 (MDIO 6) + the 2.5G PHY (MDIO 7) once. */
	if (!tewa_wan_inited) {
		(void)tewa_sgmii_init();
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		(void)rtl8221b_init();
#else
		(void)tewa_yt8821_init();
#endif
		tewa_wan_inited = true;
	}

	/* Reset software link cache so every linked port re-applies UNIMAC/SGMII cleanly. */
	memset(tewa_port_link, 0, sizeof(tewa_port_link));
	memset(tewa_port_speed, 0, sizeof(tewa_port_speed));
	memset(tewa_port_duplex, 0, sizeof(tewa_port_duplex));
	tewa_port_link_mask = 0;

	/*
	 * Wait briefly (up to 2.5s) for any of the 4 RJ45 ports (2.5G eth0 or
	 * 1G eth1..3) to link up, keeping the recovery LED chase alive.
	 * Never fail if no cable is plugged in yet: Web Recovery stays alive
	 * and hot-plug polling activates whichever port is connected later.
	 */
	for (i = 0; i < 50; i++) {
		tewa_hw_poll_links(hw, true);
		if (tewa_port_link_mask)
			break;
		tewa_mdelay_poll_led(50);
	}

	if (!tewa_port_link_mask)
		puts("TEWA XRDP: no link yet on 2.5G/1G ports (hot-plug active)\n");

	dmb();
	return 0;
}

void tewa_hw_stop(struct tewa_hw *hw)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++)
		tewa_unimac_disable(tewa_active_ports[i]);
	memset(tewa_port_link, 0, sizeof(tewa_port_link));
	tewa_port_link_mask = 0;
	dmb();
}

int tewa_hw_send(struct tewa_hw *hw, void *packet, int length)
{
	u32 len = length;
	u16 first_bn = 0, last_bn = 0;
	u8 nblk = 0;
	u32 egress_port = hw->port;
	u16 hdr16;
	int i, ret;
	u8 *src = packet;
	const char *ov;

	if (!src || length <= 0 || length > TEWA_MAX_FRAME)
		return -EMSGSIZE;
	ov = env_get("hg5382a3_egress_port");
	if (ov)
		egress_port = simple_strtoul(ov, NULL, 0);
	if (!tewa_port_is_valid(egress_port))
		egress_port = 0;

	/* If selected port is down, pick any linked port; drop cleanly if all down. */
	if (!ov && !(tewa_port_link_mask & BIT(egress_port))) {
		size_t k;

		if (!tewa_port_link_mask)
			return 0;
		for (k = 0; k < ARRAY_SIZE(tewa_active_ports); k++) {
			u32 cand = tewa_active_ports[k];

			if (tewa_port_link_mask & BIT(cand)) {
				egress_port = cand;
				hw->port = cand;
				break;
			}
		}
	}

	if (len < 60) {
		memset(tewa_tx_stage, 0, 60);
		memcpy(tewa_tx_stage, src, len);
		src = tewa_tx_stage;
		len = 60;
	}

	for (i = 0; i < 50; i++) {
		u8 outstanding;

		hdr16 = tewa_b16(REG16(TEWA_BBH_TX_HDR + 6)) & 0x3fff;
		outstanding = (u8)(tewa_tx_seq[egress_port] -
				   REG8(TEWA_BBH_TX_SEQ + egress_port));
		if (hdr16 == 0 && outstanding <= 7)
			break;
		udelay(100);
	}
	if (i == 50) {
		printf("XRDP TX busy (port %u): len=%u out=%u\n", egress_port,
		       hdr16,
		       (u8)(tewa_tx_seq[egress_port] -
			    REG8(TEWA_BBH_TX_SEQ + egress_port)));
		return -EBUSY;
	}

	ret = tewa_sbpm_alloc_chain(len, 0, src, &first_bn, &last_bn, &nblk);
	if (ret) {
		printf("XRDP SBPM alloc failed: %d\n", ret);
		return ret;
	}

	/*
	 * Clear the 32B BBH TX descriptor with explicit 32-bit MMIO writes
	 * (never memset on Device-nGnRnE memory), populate BN/egress first,
	 * and commit the non-zero length in word1 last before doorbell.
	 */
	for (i = 0; i < 32; i += 4)
		REG32(TEWA_BBH_TX_HDR + i) = 0;
	dmb();
	REG32(TEWA_BBH_TX_HDR + 0x0c) = tewa_b32(0x40000000U | first_bn);
	REG32(TEWA_BBH_TX_HDR + 0x08) = tewa_b32(0x40000000U | last_bn);
	REG32(TEWA_BBH_TX_EGRESS) = tewa_b32(0x20U + (egress_port << 6));
	dmb();
	REG32(TEWA_BBH_TX_HDR + 0x04) = tewa_b32(0x80000000U |
						 ((u32)nblk << 14) |
						 (len & 0x3fff));
	if (env_get("hg5382a3_debug"))
		printf("XRDP TX len=%u nblk=%u first=%04x last=%04x egress=%u\n",
		       len, nblk, first_bn, last_bn, egress_port);
	tewa_tx_seq[egress_port]++;
	dsb();
	REG32(TEWA_QM_DOORBELL) = 1;
	dsb();
	return 0;
}

int tewa_hw_recv(struct tewa_hw *hw, uchar **packetp)
{
	u32 start = tewa_rx_idx & 0xff;
	int tries;

	tewa_hw_poll_links(hw, false);

	for (tries = 0; tries < TEWA_XRDP_RX_RING_SIZE; tries++) {
		u32 idx = (start + tries * 4) & 0xff;
		/* idx is a dword index (0..0xfc, step 4); byte offset is idx*4. */
		u32 e = TEWA_BBH_RX_RING + (idx << 2);
		u32 w0, w1, w2, len, first_bn, src_port;
		int ret;

		w1 = tewa_b32(REG32(e + 4));
		if (w1 == 0)
			continue;
		w0 = tewa_b32(REG32(e));
		w2 = tewa_b32(REG32(e + 8));
		REG32(e + 0x0c) = 0;
		REG32(e + 0x08) = 0;
		REG32(e + 0x00) = 0;
		REG32(e + 0x04) = 0;
		dmb();
		tewa_rx_idx = (idx + 4) & 0xff;

		first_bn = (w0 >> 14) & 0xffff;
		len = (w1 >> 2) & 0x3fff;
		src_port = (w2 >> 25) & 0x1f;
		if (!len || first_bn >= TEWA_SBPM_BN_MASK) {
			if (first_bn < TEWA_SBPM_BN_MASK)
				tewa_sbpm_free(first_bn);
			continue;
		}
		ret = tewa_sbpm_copy_chain(first_bn, tewa_rx_stage);
		if (ret) {
			tewa_sbpm_free(first_bn);
			continue;
		}
		tewa_sbpm_free(first_bn);
		if (len > TEWA_XRDP_RX_BUF_SIZE)
			continue;

		/* Follow ingress port so TX replies always exit the peer's active port. */
		if (tewa_port_is_valid(src_port) &&
		    (tewa_port_link_mask & BIT(src_port))) {
			hw->port = src_port;
			hw->phy_addr = (src_port == TEWA_PORT_2P5G) ?
				       TEWA_YT8821_MDIO_ADDR : (src_port + 1U);
		}

		if (env_get("hg5382a3_debug"))
			printf("XRDP RX len=%u bn=%04x src_port=%u\n", len,
			       first_bn, src_port);
		*packetp = tewa_rx_stage;
		return len;
	}
	return -EAGAIN;
}

int tewa_hw_free_pkt(struct tewa_hw *hw, uchar *packet, int length)
{
	return 0;
}

int tewa_hw_set_mac(struct tewa_hw *hw, const u8 *enetaddr)
{
	size_t i;

	memcpy(tewa_saved_mac, enetaddr, sizeof(tewa_saved_mac));
	tewa_saved_mac_valid = true;
	for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++)
		tewa_unimac_apply_mac(tewa_active_ports[i], enetaddr);
	return 0;
}

int tewa_hw_get_mac(struct tewa_hw *hw, u8 *enetaddr)
{
	return -ENOSYS;
}

int tewa_hw_adjust_link(struct tewa_hw *hw, int speed, int duplex)
{
	if (!tewa_port_is_valid(hw->port))
		return -EINVAL;
	if (hw->port == TEWA_PORT_2P5G && tewa_last_sgmii_speed != speed)
		(void)tewa_sgmii_set_speed(speed);
	tewa_unimac_config_link(hw->port, speed, duplex);
	return 0;
}

int tewa_hw_mdio_read(struct tewa_hw *hw, int phy, int reg)
{
	u16 val = 0xffff;
	int ret;

	ret = tewa_mdio_rd(phy, reg, &val);
	return ret ? ret : (int)val;
}

int tewa_hw_mdio_write(struct tewa_hw *hw, int phy, int reg, u16 value)
{
	return tewa_mdio_wr(phy, reg, value);
}

int tewa_hw_set_promisc(struct tewa_hw *hw, bool enable)
{
	size_t i;

	tewa_saved_promisc = enable;
	for (i = 0; i < ARRAY_SIZE(tewa_active_ports); i++) {
		u32 conf = TEWA_UNIMAC_CONF + tewa_active_ports[i] * 0x1000U;
		u32 v = REG32(conf + 0x08);

		if (enable)
			v |= (1u << 4);
		else
			v &= ~(1u << 4);
		REG32(conf + 0x08) = v;
	}
	dmb();
	return 0;
}

void tewa_hw_remove(struct tewa_hw *hw)
{
	tewa_hw_stop(hw);
}
