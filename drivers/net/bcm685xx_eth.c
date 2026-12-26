// SPDX-License-Identifier: GPL-2.0+
/*
 * Minimal polled DM_ETH driver for the Broadcom BCM6856 (TEWA-1108V).
 *
 * This file is the U-Boot 2026.07 driver-model glue only:
 *   - DT parsing / MMIO base remapping
 *   - mii_dev registration and generic PHY (phy_connect/phy_config/phy_startup)
 *   - struct eth_ops callbacks (start/stop/send/recv/free_pkt/write_hwaddr/
 *     read_rom_hwaddr/set_promisc)
 *
 * All UNIMAC/EGPHY/MDIO5/Runner-switch register programming, DMA descriptor
 * formats, ring management and cache maintenance live behind the tewa_hw_*()
 * HAL in bcm6856_tewa_eth_hw.h / bcm6856_tewa_eth_hw.c.  See REPORT.md.
 *
 * U-Boot 2026.07 notes that shaped this driver:
 *   - struct eth_ops is in include/net-common.h; there is no eth_register()
 *     API left in this release (net/Makefile only builds eth-uclass.o).
 *   - recv() must return -EAGAIN (not 0) when the ring is empty, because
 *     both eth_rx() and net_lwip_rx() call free_pkt() with an uninitialised
 *     packet pointer when recv() returns 0.
 *   - lwIP's net_lwip_tx() hands us a pbuf payload with no guaranteed
 *     tailroom/alignment; the HAL copies TX frames into a private aligned
 *     bounce buffer and pads short frames there.
 */

#include <dm.h>
#include <dm/device_compat.h>
#include <fdtdec.h>
#include <log.h>
#include <malloc.h>
#include <miiphy.h>
#include <net.h>
#include <phy.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "bcm685xx_eth_hw.h"

struct bcm6856_tewa_eth_priv {
	struct tewa_hw hw;
	struct mii_dev *bus;
	struct phy_device *phydev;
	bool hw_initialised;
	bool started;
};

/*
 * Keep in sync with enum tewa_hw_reg and the DT node's reg-names property.
 */
static const char *const tewa_eth_reg_names[TEWA_HW_REG_COUNT] = {
	[TEWA_HW_REG_XRDP]		= "xrdp",
	[TEWA_HW_REG_BBH]		= "bbh",
	[TEWA_HW_REG_SBPM_BUF]		= "sbpm-buf",
	[TEWA_HW_REG_UNIMAC]		= "unimac",
	[TEWA_HW_REG_UNIMAC_MIB]	= "unimac-mib",
	[TEWA_HW_REG_UNIMAC_TOP]	= "unimac-top",
	[TEWA_HW_REG_EGPHY]		= "egphy",
	[TEWA_HW_REG_SGMII]		= "sgmii",
	[TEWA_HW_REG_MDIO5]		= "mdio5",
	[TEWA_HW_REG_MDIO5_AUX]		= "mdio5-aux",
};

static bool tewa_eth_reg_required(enum tewa_hw_reg reg)
{
	switch (reg) {
	case TEWA_HW_REG_XRDP:
	case TEWA_HW_REG_BBH:
	case TEWA_HW_REG_SBPM_BUF:
	case TEWA_HW_REG_UNIMAC:
	case TEWA_HW_REG_EGPHY:
	case TEWA_HW_REG_MDIO5:
		return true;
	default:
		return false;
	}
}

static int tewa_eth_of_to_plat(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);
	struct ofnode_phandle_args phy_args;
	fdt_addr_t addr;
	u32 phy_addr = 0xffffffffU;
	int ret;

	/* First reg window: UNIMAC top block (for pdata->iobase diagnostics). */
	addr = dev_read_addr(dev);
	if (addr == FDT_ADDR_T_NONE) {
		dev_err(dev, "missing reg property\n");
		return -EINVAL;
	}
	pdata->iobase = (phys_addr_t)addr;

	pdata->phy_interface = dev_read_phy_mode(dev);
	if (pdata->phy_interface == PHY_INTERFACE_MODE_NA) {
		dev_err(dev, "missing or invalid phy-mode (expected \"gmii\")\n");
		return -EINVAL;
	}

	pdata->max_speed = dev_read_u32_default(dev, "max-speed", 0);

	priv->hw.port = dev_read_u32_default(dev, "brcm,port", 0);
	if (priv->hw.port > 5 || priv->hw.port == 3 || priv->hw.port == 4) {
		dev_err(dev, "invalid brcm,port %u (valid ports: 0..2, 5)\n",
			priv->hw.port);
		return -EINVAL;
	}

	/*
	 * Preferred binding: phy-handle = <&egphy1> where the PHY node's reg
	 * is the MDIO address.  Fallback: brcm,phy-id = <1>.
	 */
	ret = dev_read_phandle_with_args(dev, "phy-handle", NULL, 0, 0,
					 &phy_args);
	if (!ret) {
		phy_addr = ofnode_read_u32_default(phy_args.node, "reg",
						   0xffffffffU);
		if (phy_addr == 0xffffffffU) {
			dev_err(dev, "phy-handle target has no reg property\n");
			return -EINVAL;
		}
	} else {
		phy_addr = dev_read_u32_default(dev, "brcm,phy-id",
						0xffffffffU);
	}
	if (phy_addr == 0xffffffffU || phy_addr >= PHY_MAX_ADDR) {
		dev_err(dev, "no valid PHY address (use phy-handle/reg or brcm,phy-id)\n");
		return -EINVAL;
	}
	priv->hw.phy_addr = phy_addr;

	return 0;
}

static int tewa_mdio_read(struct mii_dev *bus, int addr, int devad, int reg)
{
	struct bcm6856_tewa_eth_priv *priv = bus->priv;

	if (devad != MDIO_DEVAD_NONE)
		return -EOPNOTSUPP;

	return tewa_hw_mdio_read(&priv->hw, addr, reg);
}

static int tewa_mdio_write(struct mii_dev *bus, int addr, int devad, int reg,
			   u16 val)
{
	struct bcm6856_tewa_eth_priv *priv = bus->priv;

	if (devad != MDIO_DEVAD_NONE)
		return -EOPNOTSUPP;

	return tewa_hw_mdio_write(&priv->hw, addr, reg, val);
}

static int tewa_eth_probe(struct udevice *dev)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);
	struct mii_dev *bus;
	int i, ret;

	/* Resolve every MMIO window named in the DT node. */
	for (i = 0; i < TEWA_HW_REG_COUNT; i++) {
		priv->hw.regs[i] = dev_remap_addr_name(dev,
						      tewa_eth_reg_names[i]);
		if (!priv->hw.regs[i]) {
			if (tewa_eth_reg_required(i)) {
				dev_err(dev, "missing required reg-names entry '%s'\n",
					tewa_eth_reg_names[i]);
				return -EINVAL;
			}
			dev_dbg(dev, "optional reg '%s' not described\n",
				tewa_eth_reg_names[i]);
		}
	}

	/* Clocks/pinmux/reset/switch bring-up + backend state allocation. */
	ret = tewa_hw_init(&priv->hw);
	if (ret) {
		dev_err(dev, "hardware backend init failed: %d\n", ret);
		return ret;
	}
	priv->hw_initialised = true;

	bus = mdio_alloc();
	if (!bus) {
		ret = -ENOMEM;
		goto err_hw_remove;
	}
	snprintf(bus->name, sizeof(bus->name), "%s", dev->name);
	bus->read = tewa_mdio_read;
	bus->write = tewa_mdio_write;
	bus->priv = priv;

	ret = mdio_register(bus);
	if (ret) {
		dev_err(dev, "mdio_register failed: %d\n", ret);
		goto err_mdio_free;
	}
	priv->bus = bus;
	priv->phydev = NULL;

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	printf("%s: multi-port XRDP ready (port 5 2.5G RTL8221B + ports 0..2 1G EGPHY)\n",
	       dev->name);
#else
	printf("%s: multi-port XRDP ready (port 5 2.5G YT8821C + ports 0..2 1G EGPHY)\n",
	       dev->name);
#endif
	return 0;

err_mdio_free:
	mdio_free(bus);
err_hw_remove:
	tewa_hw_remove(&priv->hw);
	priv->hw_initialised = false;
	return ret;
}

static int tewa_eth_remove(struct udevice *dev)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	if (priv->started) {
		tewa_hw_stop(&priv->hw);
		priv->started = false;
	}

	if (priv->bus) {
		mdio_unregister(priv->bus);
		mdio_free(priv->bus);
		priv->bus = NULL;
	}
	priv->phydev = NULL;

	if (priv->hw_initialised) {
		tewa_hw_remove(&priv->hw);
		priv->hw_initialised = false;
	}

	return 0;
}

static int tewa_eth_start(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);
	int ret;

	if (priv->started)
		return 0;

	if (is_valid_ethaddr(pdata->enetaddr))
		(void)tewa_hw_set_mac(&priv->hw, pdata->enetaddr);

	ret = tewa_hw_start(&priv->hw);
	if (ret) {
		dev_err(dev, "hw start failed: %d\n", ret);
		return ret;
	}

	priv->started = true;
	return 0;
}

static void tewa_eth_stop(struct udevice *dev)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	/* Idempotent by HAL contract; eth_pre_remove() calls this. */
	tewa_hw_stop(&priv->hw);
	priv->started = false;

	if (priv->phydev)
		phy_shutdown(priv->phydev);
}

static int tewa_eth_send(struct udevice *dev, void *packet, int length)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	if (!priv->started)
		return -EIO;
	if (!packet || length <= 0)
		return -EINVAL;
	if (length > PKTSIZE)
		return -EMSGSIZE;

	/*
	 * No in-place padding here: lwIP pbuf payloads need not have tailroom.
	 * tewa_hw_send() copies into its own aligned TX buffer and pads there.
	 */
	return tewa_hw_send(&priv->hw, packet, length);
}

static int tewa_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);
	int ret;

	if (!priv->started)
		return -EIO;

	/*
	 * Polled driver: flags (ETH_RECV_CHECK_DEVICE on the first call of a
	 * batch) is just a hint; always check the RX ring.
	 */
	ret = tewa_hw_recv(&priv->hw, packetp);
	if (ret == 0)
		return -EAGAIN;	/* never let free_pkt() run with garbage */

	return ret;
}

static int tewa_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	if (!priv->started || !packet || length <= 0)
		return 0;

	return tewa_hw_free_pkt(&priv->hw, packet, length);
}

static int tewa_eth_write_hwaddr(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	if (!is_valid_ethaddr(pdata->enetaddr))
		return -EINVAL;

	return tewa_hw_set_mac(&priv->hw, pdata->enetaddr);
}

static int tewa_eth_read_rom_hwaddr(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);
	int ret;

	ret = tewa_hw_get_mac(&priv->hw, pdata->enetaddr);
	if (ret)
		return ret;

	return is_valid_ethaddr(pdata->enetaddr) ? 0 : -ENOENT;
}

static int tewa_eth_set_promisc(struct udevice *dev, bool enable)
{
	struct bcm6856_tewa_eth_priv *priv = dev_get_priv(dev);

	return tewa_hw_set_promisc(&priv->hw, enable);
}

static const struct eth_ops tewa_eth_ops = {
	.start			= tewa_eth_start,
	.stop			= tewa_eth_stop,
	.send			= tewa_eth_send,
	.recv			= tewa_eth_recv,
	.free_pkt		= tewa_eth_free_pkt,
	.write_hwaddr		= tewa_eth_write_hwaddr,
	.read_rom_hwaddr	= tewa_eth_read_rom_hwaddr,
	.set_promisc		= tewa_eth_set_promisc,
};

static const struct udevice_id tewa_eth_ids[] = {
	{ .compatible = "brcm,bcm685xx-eth" },
	{ .compatible = "brcm,bcm6856-tewa-eth" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(bcm685xx_eth) = {
	.name		= "bcm685xx_eth",
	.id		= UCLASS_ETH,
	.of_match	= tewa_eth_ids,
	.of_to_plat	= tewa_eth_of_to_plat,
	.probe		= tewa_eth_probe,
	.remove		= tewa_eth_remove,
	.ops		= &tewa_eth_ops,
	.priv_auto	= sizeof(struct bcm6856_tewa_eth_priv),
	.plat_auto	= sizeof(struct eth_pdata),
	.flags		= DM_FLAG_ALLOC_PRIV_DMA,
};
