/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * BCM6856 / TEWA-1108V Ethernet hardware abstraction layer (HAL).
 *
 * The DM_ETH glue in bcm6856_tewa_eth.c deliberately contains no register
 * programming.  Everything that depends on Broadcom's UNIMAC/EGPHY/MDIO5/
 * Runner-switch/XRDP programming lives behind the tewa_hw_*() hooks declared
 * below and is implemented in bcm6856_tewa_eth_hw.c.
 *
 * ---------------------------------------------------------------------------
 * What the hardware actually looks like (updated 2026-12-22 from
 * vendor-net-re task-1 interim findings -- see uboot-lab/ethernet/vendor-re/):
 *
 * The vendor U-Boot 2019.07 network driver is NOT a conventional UNIMAC DMA
 * NIC with DRAM TX/RX descriptor rings.  It is Broadcom bcmbca_xrdp
 * ("XRDP Ethernet driver initialize" @0x10618c0):
 *   - TX: pkt copied/padded to 60B -> SBPM buffer allocation
 *         (SBPM regs 0x82d99004/08/1c/20, packet SRAM at 0x82600000,
 *          128B buffer-numbers) -> 32B BBH header written at
 *         0x82c00000+0x50 -> doorbell 0x82d00004 = 1.
 *   - RX: polls a BBH ring around 0x82c00800/0x82c00c00, then copies the
 *         frame out of the SBPM SRAM (0x82600000 + 0x80*BN).
 *   - UNIMAC is programmed as the port MAC (conf base 0x82da0000 +
 *     port*0x1000, MIB base 0x82da8000, TOP base 0x82daa000); active LAN
 *     port 0 = UNIMAC:0x0 + EGPHY MDIO addr 1, gmii-direct.
 *   - Default MAC is read from env `ethaddr` / factory NVMEM ("Using MAC Address ...").
 *
 * Therefore the backend's send/recv/free_pkt hooks are expected to implement
 * the XRDP/SBPM/BBH host-channel protocol, not a classic descriptor ring.
 * The abstract tewa_hw_* API below is unchanged by that choice.
 *
 * Physical bases transcribed from the OEM Linux device tree
 * (extracted/dtb/fdt_68560NWVEYTDL2.dts) and vendor-net-re evidence:
 *   unimac: reg[0]=0x82da0000 len 0x6000 (conf = base + port*0x1000),
 *           reg[1]=0x82da8000 len 0x1800 (MIB stride 0x400),
 *           reg[2]=0x82daa000 len 0x1800 (TOP stride 0x400)
 *   egphy:  0x82db2200 len 0x10
 *   sgmii:  0x82db2280 len 0x14
 *   mdio5:  0xff802060 len 0x10, 0xff85a068 len 0x04
 *   xrdp/switch/SBPM regs: 0x82d00000.. (access-log blocks 0x82d00000,
 *           0x82d80000, SBPM 0x82d99000)
 *   BBH/RNR host ring space: 0x82c00000.. (Normal-NC)
 *           vendor U-Boot final (vendor-re/REPORT.md §3/§4):
 *             TX 32B BBH header at 0x82c00050, egress selector 0x82c000dc,
 *             per-port hw completion counter 0x82c00180+port,
 *             RX ring 0x82c00800..0x82c00bff (64 x 16B entries),
 *             TX doorbell 0x82d00004 (inside XRDP window).
 *           GPL CFE alternative (different layout, do NOT mix):
 *             RNR_MEM cores 0x82c00000/0x82c20000/0x82c40000,
 *             CPU tx_ring 0x82c40780, rx_ring 0x82c23000, feed_ring 0x82c207e0.
 *   SBPM packet SRAM (PSRAM): 0x82600000.. (2 MiB, 128B/BN, Normal-NC;
 *           first RX block payload starts at +0x12 (0x6e bytes), next blocks +0)
 *   switch0 ports (vendor "brcm,enet", sw-type "RUNNER_SW"):
 *     port0 -> EGPHY @ MDIO 1, gmii-direct, label "eth3" (vendor active port)
 *     port1 -> EGPHY @ MDIO 2, gmii-direct, label "eth2"
 *     port2 -> EGPHY @ MDIO 3, gmii-direct, label "eth1"
 *     port5 -> HSGMII/SGMII -> EXT_YT8821 (WAN, not needed for LAN recovery)
 *
 * NOTE: 0x82600000 (SBPM SRAM) is CPU-read/written packet memory -> must be
 * mapped Normal non-cacheable in arch/arm/mach-bcmbca/bcm6856/mmu_table.c,
 * while 0x82c00000..0x82e00000 (BBH/XRDP/UNIMAC/EGPHY registers) must be
 * mapped Device-nGnRnE.  See patches/0001-bcm6856-mmu-map-net-blocks.patch.
 * Exact SRAM size/attributes still need confirmation from vendor-re/gpl.
 * ---------------------------------------------------------------------------
 */

#ifndef __BCM6856_TEWA_ETH_HW_H__
#define __BCM6856_TEWA_ETH_HW_H__

#include <linux/types.h>
#include <linux/errno.h>

/*
 * Legacy DMA-ring sizing for a classic descriptor backend.  With the XRDP /
 * SBPM / BBH host-channel path these are not used directly; the backend
 * instead derives its SBPM buffer count/size from vendor register data.
 */
#define TEWA_TX_RING_SIZE	8
#define TEWA_RX_RING_SIZE	16
#define TEWA_RX_BUF_SIZE	2048
#define TEWA_TX_BUF_SIZE	2048

/*
 * Index order must match the "reg"/"reg-names" list of the tewa_eth DT node
 * and tewa_eth_reg_names[] in bcm6856_tewa_eth.c.
 */
enum tewa_hw_reg {
	TEWA_HW_REG_XRDP = 0,	/* 0x82d00000, len 0x100000: XRDP/switch/SBPM/
				 * UNIMAC/EGPHY/... north-star block window
				 */
	TEWA_HW_REG_BBH,	/* 0x82c00000, len 0x80000 (Normal-NC): BBH/RNR */
	TEWA_HW_REG_SBPM_BUF,	/* 0x82600000, len 0x200000: SBPM packet SRAM */
	TEWA_HW_REG_UNIMAC,	/* 0x82da0000, len 0x6000: UNIMAC conf */
	TEWA_HW_REG_UNIMAC_MIB,	/* 0x82da8000, len 0x1800: UNIMAC MIB */
	TEWA_HW_REG_UNIMAC_TOP,	/* 0x82daa000, len 0x1800: UNIMAC TOP */
	TEWA_HW_REG_EGPHY,	/* 0x82db2200, len 0x10 */
	TEWA_HW_REG_SGMII,	/* 0x82db2280, len 0x14 (WAN/serdes only) */
	TEWA_HW_REG_MDIO5,	/* 0xff802060, len 0x10 */
	TEWA_HW_REG_MDIO5_AUX,	/* 0xff85a068, len 0x04 */
	TEWA_HW_REG_COUNT,
};

/**
 * struct tewa_hw - per-port hardware context handed to the HAL backend
 * @regs: identity-mapped MMIO bases in enum tewa_hw_reg order
 * @port: active switch/UNIMAC port index (0..2 = 1G EGPHY, 5 = 2.5G YT8821C)
 * @phy_addr: MDIO address of the active PHY (1..3 = EGPHY, 7 = YT8821C)
 * @priv: backend-private allocation (SBPM/BBH state, buffers, etc.)
 */
struct tewa_hw {
	void __iomem *regs[TEWA_HW_REG_COUNT];
	u32 port;
	u32 phy_addr;
	void *priv;
	/*
	 * XRDP host-channel anchors, populated by the backend during
	 * tewa_hw_init().  Vendor U-Boot final values (vendor-re/REPORT.md):
	 *   qm_doorbell = 0x82d00004 (write 1 to kick TX)
	 *   tx_ring     = 0x82c00050 (32B BBH TX header)
	 *   tx_egress   = 0x82c000dc (egress word BE32(0x20+(port<<6)))
	 *   rx_ring     = 0x82c00800 (64 x 16B entries, ..0x82c00bff)
	 *   feed_ring   = unused by vendor path; GPL CFE alternative 0x82c207e0
	 *                 (its tx_ring/rx_ring are 0x82c40780/0x82c23000; do not
	 *                  mix GPL CFE ring offsets with vendor U-Boot offsets).
	 */
	void __iomem *qm_doorbell;
	void __iomem *tx_ring;
	void __iomem *tx_egress;
	void __iomem *rx_ring;
	void __iomem *feed_ring;
};

/*
 * HAL contract (implement in bcm6856_tewa_eth_hw.c; current file is a
 * compile-only stub returning -ENOSYS until vendor/gpl register data lands):
 *
 * tewa_hw_init():
 *   Called once from probe(), before any MDIO/PHY access and before the
 *   uclass reads the MAC address.  Enable clocks/pinmux/resets, restore the
 *   XRDP/SBPM/switch hardware configuration required by vendor (vendor
 *   access-log restore table, 1127 writes decoded by vendor-net-re), bring
 *   the selected UNIMAC/EGPHY out of reset, allocate backend state in
 *   @hw->priv.  Do NOT start TX/RX rings here.
 *
 * tewa_hw_start():
 *   Called from ops->start().  (Re)initialise XRDP/SBPM/BBH rings and
 *   descriptors, program MAC basics, enable DMA / MAC RX/TX / host channel.
 *   Must be safe after a previous stop() (reset ring indices and ownership
 *   each time).
 *
 * tewa_hw_stop():
 *   Called from ops->stop() and on error paths.  Disable MAC RX/TX / host
 *   channel, leave rings safe for re-init.  Must be idempotent and safe even
 *   if tewa_hw_start() was never called.
 *
 * tewa_hw_send():
 *   Called from ops->send() with a frame without FCS, length 1..1522
 *   (vendor rejects > 0x7ff).  Vendor path (vendor-re/REPORT.md §4.1/4.2):
 *   pad to 60B, SBPM chain-alloc (regs 0x82d99000 block, PSRAM 0x82600000),
 *   fill 32B BE BBH at 0x82c00050:
 *     BE32[+0]=0,
 *     BE32[+4]=0x80000000|(nblk<<14)|len,
 *     BE32[+8]=0x40000000|last_bn,
 *     BE32[+12]=0x40000000|first_bn,
 *     BE32 at 0x82c000dc = 0x20+(port<<6),
 *   wait until BE16(0x82c00054)&0x3fff==0 and
 *   (u8)(tx_seq[port]-hw_cnt[port])<=7, then write 0x82d00004=1.
 *   Copy from caller's buffer and handle cache maintenance for any cached
 *   staging buffer.  Return 0 on success, negative errno on timeout/error.
 *
 * tewa_hw_recv():
 *   Called from ops->recv().  Vendor path (vendor-re/REPORT.md §4.3): poll
 *   RX ring entry at 0x82c00800 + idx (idx dword 0..0xfc step 4, 64 entries)
 *   without sleeping.  BE32[+4]==0 -> -EAGAIN.  Otherwise read
 *   first_bn=(BE32[+0]>>14)&0xffff, len=(BE32[+4]>>2)&0x3fff,
 *   port=(BE32[+4]>>25)&0x1f; zero the 4 entry words, idx=(idx+4)&0xff;
 *   copy SBPM chain: first block 0x82600000+0x80*bn+0x12 length 0x6e,
 *   following blocks +0 length 0x80; release first BN (0x82d99038); return
 *   >0 length and set *packetp.  Return -EAGAIN when empty.  NEVER return 0
 *   for "empty": eth-uclass and lwIP call free_pkt(packet, 0) for ret >= 0
 *   with an uninitialised packet pointer.
 *
 * tewa_hw_free_pkt():
 *   Called once for every positive recv() result, after the stack copied or
 *   consumed the frame.  Vendor recv already releases the SBPM chain, so
 *   free_pkt just recycles the backend's stable packet buffer (no-op for the
 *   vendor path); for a CFE-style ring backend it would return feed buffers
 *   and advance the data-ring read_idx instead.
 *
 * tewa_hw_set_mac():
 *   Program the 6-byte unicast MAC into the hardware filter (vendor
 *   bcmbca_xrdp set_mac @0x1061af4 stores it in driver state; UNIMAC filter
 *   writes @0x1063c5c/0x1066a28 to be confirmed).  Called from
 *   ops->write_hwaddr() (possibly before start()).
 *
 * tewa_hw_get_mac():
 *   Optional factory MAC source for ops->read_rom_hwaddr().  Return 0 and
 *   fill @mac[6] if a valid factory MAC is available; -ENOSYS otherwise so
 *   the uclass falls back to env ethaddr / random MAC.
 *
 * tewa_hw_adjust_link():
 *   Called after phy_startup() succeeded with resolved speed (10/100/1000)
 *   and duplex (DUPLEX_HALF/DUPLEX_FULL).  Program the UNIMAC port control
 *   for that speed & duplex.
 *
 * tewa_hw_mdio_read() / tewa_hw_mdio_write():
 *   Clause-22 MDIO access through MDIO5 (reg[0]=0xff802060, reg[1]=0xff85a068).
 *   Vendor-net-re control word: cmd<<16 | data; write 0x2400|(reg&0x1f)|
 *   ((phy&0x1f)<<5); read 0x2800/0x2000|...; poll busy bit29, read data in
 *   low 16 bits.  Must be usable after tewa_hw_init() because probe() calls
 *   phy_connect() which scans MII_PHYSID1/2.  EGPHY extended/indirect
 *   registers may need a vendor workaround instead of plain genphy.
 *
 * tewa_hw_set_promisc():
 *   Enable/disable RX promiscuous mode if supported; return -ENOSYS if not.
 *
 * tewa_hw_remove():
 *   Undo tewa_hw_init(): stop hardware if still running and free @hw->priv.
 *   May be called after probe() failed part-way.
 */
int tewa_hw_init(struct tewa_hw *hw);
int tewa_hw_start(struct tewa_hw *hw);
void tewa_hw_stop(struct tewa_hw *hw);
int tewa_hw_send(struct tewa_hw *hw, void *packet, int length);
int tewa_hw_recv(struct tewa_hw *hw, uchar **packetp);
int tewa_hw_free_pkt(struct tewa_hw *hw, uchar *packet, int length);
int tewa_hw_set_mac(struct tewa_hw *hw, const u8 *enetaddr);
int tewa_hw_get_mac(struct tewa_hw *hw, u8 *enetaddr);
int tewa_hw_adjust_link(struct tewa_hw *hw, int speed, int duplex);
int tewa_hw_mdio_read(struct tewa_hw *hw, int phy, int reg);
int tewa_hw_mdio_write(struct tewa_hw *hw, int phy, int reg, u16 value);
int tewa_hw_set_promisc(struct tewa_hw *hw, bool enable);
void tewa_hw_remove(struct tewa_hw *hw);
const char *tewa_hw_ext_phy_name(void);

#endif
