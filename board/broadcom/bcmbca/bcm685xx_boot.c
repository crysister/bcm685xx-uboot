// SPDX-License-Identifier: GPL-2.0+
/*
 * TEWA-1108V (Broadcom BCM68560_B1) GPIO/LED control, UBI boot mode,
 * dual-boot dispatcher (OpenWrt / Stock / Web Recovery), and serial commands.
 */

#include <autoboot.h>
#include <command.h>
#include <env.h>
#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <net.h>
#include <net/httpd.h>
#include <stdio.h>
#include <time.h>
#include <u-boot/crc.h>
#include <ubi_uboot.h>
#include <asm/byteorder.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"

DECLARE_GLOBAL_DATA_PTR;

/*
 * Core FLD bootloader chain & custom U-Boot persistence volumes:
 * NEVER deleted or overwritten, even during UBI rebuild.
 */
static const char *const tewa_core_locked_vols[] = {
	"metadata1",
	"metadata2",
	"bootfs1",
	"bootfs2",
	TEWA_VOL_UBOOT,
	TEWA_VOL_MODE,
	TEWA_VOL_ENV,
	TEWA_VOL_ENV_R,
};

/*
 * Removable stock OS volumes (protected from accidental casual UBI removal,
 * cleanly removed by `ubi-rebuild` and restorable to original vol_id via
 * `restore-stock-vol`).
 */
static const struct {
	const char *name;
	int vol_id;
	bool dynamic;
} tewa_stock_os_vols[] = {
	{ "apps",    0,  true },
	{ "rootfs1", 4,  true },
	{ "rootfs2", 6,  true },
	{ "data",    10, true },
	{ "bob",     13, true },
	{ "frwk1",   17, true },
	{ "frwk2",   18, true },
};

/*
 * Front-panel LEDs used for the chasing marquee (all active LOW).
 * TEWA-1108V has six gpio0 pins; HG5382A3 has POWER (GPIO51) and USB2 (GPIO55)
 * as plain GPIOs plus BCA parallel-LED controller outputs for the rest.
 */
static const unsigned int tewa_chase_leds[] = {
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* Left-to-right physical order on the front panel:
	 * POWER -> PON -> LOS -> LAN4 -> LAN3 -> LAN2 -> (LAN1 PHY) -> USB1 -> USB2
	 */
	TEWA_GPIO_LED_POWER,
	HG5382A3_LED_PON,
	HG5382A3_LED_LOS,
	HG5382A3_LED_LAN4,
	HG5382A3_LED_LAN3,
	HG5382A3_LED_LAN2,
	HG5382A3_LED_USB1,
	TEWA_GPIO_LED_USB2,
#else
	TEWA_GPIO_LED_POWER,
	TEWA_GPIO_LED_PON,
	TEWA_GPIO_LED_LOS,
	TEWA_GPIO_LED_WAN,
	TEWA_GPIO_LED_VOIP1,
	TEWA_GPIO_LED_LAN5,
#endif
};

static enum tewa_led_state tewa_led_cur = TEWA_LED_OFF;
static ulong tewa_led_ts;
static bool tewa_led_phase;
static int tewa_chase_pos;
static int tewa_chase_dir = 1;

static bool tewa_reset_pin_ready;
static bool tewa_reset_latched;
static bool tewa_reset_timing;
static ulong tewa_reset_press_ts;

bool tewa_is_core_locked_vol(const char *name)
{
	int i;

	if (!name || !*name)
		return false;

	for (i = 0; i < ARRAY_SIZE(tewa_core_locked_vols); i++) {
		if (!strcmp(name, tewa_core_locked_vols[i]))
			return true;
	}

	return false;
}

int tewa_stock_vol_spec(const char *name, int *vol_id_out, bool *dynamic_out)
{
	int i;

	if (!name || !*name)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(tewa_stock_os_vols); i++) {
		if (!strcmp(name, tewa_stock_os_vols[i].name)) {
			if (vol_id_out)
				*vol_id_out = tewa_stock_os_vols[i].vol_id;
			if (dynamic_out)
				*dynamic_out = tewa_stock_os_vols[i].dynamic;
			return 0;
		}
	}

	return -ENOENT;
}

bool tewa_is_protected_vol(const char *name)
{
	if (!name || !*name)
		return false;
	if (tewa_is_core_locked_vol(name))
		return true;
	if (!tewa_stock_vol_spec(name, NULL, NULL))
		return true;
	if (!strcmp(name, TEWA_VOL_FACTORY))
		return true;

	return false;
}

static void tewa_reset_button_ensure_init(void)
{
	unsigned int bank = TEWA_GPIO_BTN_RESET / 32;
	u32 bit = BIT(TEWA_GPIO_BTN_RESET % 32);

	if (!tewa_reset_pin_ready ||
	    (readl((void __iomem *)BCM6856_GPIO_DIR(bank)) & bit)) {
		bcm6856_set_pinmux(TEWA_GPIO_BTN_RESET,
				   BCM6856_PINMUX_GPIO_FUNC);
		clrbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
		udelay(20);
		tewa_reset_pin_ready = true;
	}
}

u32 tewa_reset_button_raw(void)
{
	unsigned int bank = TEWA_GPIO_BTN_RESET / 32;

	tewa_reset_button_ensure_init();
	return readl((void __iomem *)BCM6856_GPIO_DATA(bank));
}

bool tewa_reset_button_pressed(void)
{
	u32 bit = BIT(TEWA_GPIO_BTN_RESET % 32);

	/* Active LOW: 0 = pressed, 1 = released */
	return !(tewa_reset_button_raw() & bit);
}

bool tewa_reset_button_poll(void)
{
	if (tewa_reset_latched)
		return true;

	if (tewa_reset_button_pressed()) {
		if (!tewa_reset_timing) {
			tewa_reset_timing = true;
			tewa_reset_press_ts = get_timer(0);
		} else if (get_timer(tewa_reset_press_ts) >= 120) {
			tewa_reset_latched = true;
			return true;
		}
	} else {
		tewa_reset_timing = false;
	}

	return false;
}

bool tewa_reset_button_latched(void)
{
	return tewa_reset_latched;
}

void tewa_reset_button_clear_latch(void)
{
	tewa_reset_latched = false;
	tewa_reset_timing = false;
}

bool board_autoboot_skip_delay(void)
{
	return tewa_reset_button_poll();
}

static bool tewa_reset_button_held(void)
{
	int i;

	if (tewa_reset_latched)
		return true;

	/* Sample 5 times x 30ms (150ms debounce) if pressed at dispatch time. */
	for (i = 0; i < 5; i++) {
		if (!tewa_reset_button_pressed())
			return false;
		mdelay(30);
	}

	return true;
}

void tewa_led_set(unsigned int gpio, bool on)
{
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	if (TEWA_IS_BCLED(gpio)) {
		unsigned int b = TEWA_BCLED_BIT(gpio);
		u32 bit = BIT(b);

		if (on) {
			/* Ensure flash rate = 0 and full brightness before lighting. */
			u32 v = readl((void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						       (b >> 3) * 4));
			writel(v & ~(0xfU << ((b & 7U) * 4U)),
			       (void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						(b >> 3) * 4));
			v = readl((void __iomem *)(BCM6856_LED_BRIGHT1 +
						   (b >> 3) * 4));
			writel((v & ~(0xfU << ((b & 7U) * 4U))) |
				  (9U << ((b & 7U) * 4U)),
				  (void __iomem *)(BCM6856_LED_BRIGHT1 +
						   (b >> 3) * 4));
			setbits_32((void __iomem *)BCM6856_LED_SW_DATA, bit);
		} else {
			clrbits_32((void __iomem *)BCM6856_LED_SW_DATA, bit);
		}
		clrbits_32((void __iomem *)BCM6856_LED_PAR_POL, bit);
		clrbits_32((void __iomem *)BCM6856_LED_MASK, bit);
		return;
	}
#endif
	{
		unsigned int bank = gpio / 32;
		u32 bit = BIT(gpio % 32);

		/* All front-panel LEDs are active LOW: 0 = ON, 1 = OFF. */
		if (on)
			clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
		else
			setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
		setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
	}
}

static void tewa_led_set_all(bool on)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++)
		tewa_led_set(tewa_chase_leds[i], on);
}

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
/* Direct MDIO5 Clause-22 link poll (independent of network stack state). */
static int hg5382a3_phy_link_up(u32 phy)
{
	u32 v = 0;
	int i;

	writel(0, (void __iomem *)0xff85a068UL);	/* MDIO master 0 */
	(void)readl((void __iomem *)0xff85a068UL);
	v = readl((void __iomem *)0xff802064UL);
	writel((v & 0xffff0000U) | 0x20c1U,
	       (void __iomem *)0xff802064UL);

	/* Read BMSR (reg 1) twice to clear latched link-down. */
	for (i = 0; i < 2; i++) {
		int t;

		writel((0x2801U | (phy << 5)) << 16, (void __iomem *)0xff802060UL);
		for (t = 0; t < 2000; t++) {
			u32 c = readl((void __iomem *)0xff802060UL);

			if (!(c & BIT(29))) {
				if (i == 1)
					v = c & 0xffff;
				break;
			}
			udelay(10);
		}
	}
	return !!(v & BIT(2));
}

static int hg5382a3_led_phy(u32 id)
{
	switch (id) {
	case HG5382A3_LED_LAN2:		return 3;	/* port 2 / eth1 / MDIO3 */
	case HG5382A3_LED_LAN3:		return 2;	/* port 1 / eth2 / MDIO2 */
	case HG5382A3_LED_LAN4:		return 1;	/* port 0 / eth3 / MDIO1 */
	default:			return -1;
	}
}
#endif

static void tewa_led_show_index(int active_idx)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++) {
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		int phy = hg5382a3_led_phy(tewa_chase_leds[i]);

		/* Cable plugged into a LAN port: hold its LED solid on. */
		if (phy >= 0 && hg5382a3_phy_link_up(phy)) {
			tewa_led_set(tewa_chase_leds[i], true);
			continue;
		}
#endif
		tewa_led_set(tewa_chase_leds[i], i == active_idx);
	}
}

void tewa_led_boot_sweep(void)
{
	int i, step;

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++) {
		tewa_led_show_index(i);
		for (step = 0; step < 3; step++) {
			mdelay(15);
			tewa_reset_button_poll();
		}
	}

	if (tewa_reset_button_latched()) {
		/* Immediate visual confirmation: all 6 LEDs ON briefly before recovery chase. */
		tewa_led_set_all(true);
		mdelay(120);
		tewa_led_apply(TEWA_LED_IDLE);
		return;
	}

	tewa_led_set_all(false);
	tewa_led_set(TEWA_GPIO_LED_POWER, true);
}

void tewa_led_apply(enum tewa_led_state state)
{
	tewa_led_cur = state;
	tewa_led_ts = get_timer(0);
	tewa_led_phase = true;

	switch (state) {
	case TEWA_LED_OFF:
		tewa_led_set_all(false);
		tewa_led_set(TEWA_GPIO_LED_POWER, true);
		break;
	case TEWA_LED_IDLE:
		/* Recovery idle: 6-LED back-and-forth chasing marquee. */
		tewa_chase_pos = 0;
		tewa_chase_dir = 1;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_BUSY:
		/* Flashing/busy: fast one-way 6-LED chase. */
		tewa_chase_pos = 0;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_DONE:
		/* Operation done: all 6 LEDs solid ON briefly, then resume idle chase. */
		tewa_led_set_all(true);
		break;
	case TEWA_LED_FAILED:
		/* Error: rapid blink on the LOS/error LED only. */
		tewa_led_set_all(false);
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		tewa_led_set(HG5382A3_LED_LOS, true);
#else
		tewa_led_set(TEWA_GPIO_LED_LOS, true);
#endif
		break;
	}
}

void tewa_led_busy(size_t done, size_t total)
{
	(void)done;
	(void)total;

	if (tewa_led_cur != TEWA_LED_BUSY) {
		tewa_led_apply(TEWA_LED_BUSY);
		return;
	}

	tewa_led_poll();
}

void tewa_led_poll(void)
{
	int n = ARRAY_SIZE(tewa_chase_leds);

	switch (tewa_led_cur) {
	case TEWA_LED_IDLE:
		if (get_timer(tewa_led_ts) < 120)
			return;
		tewa_led_ts = get_timer(0);
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		/* Smooth left-to-right wrap-around marquee (no ping-pong). */
		tewa_chase_pos = (tewa_chase_pos + 1) % n;
#else
		tewa_chase_pos += tewa_chase_dir;
		if (tewa_chase_pos >= n - 1) {
			tewa_chase_pos = n - 1;
			tewa_chase_dir = -1;
		} else if (tewa_chase_pos <= 0) {
			tewa_chase_pos = 0;
			tewa_chase_dir = 1;
		}
#endif
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_BUSY:
		if (get_timer(tewa_led_ts) < 65)
			return;
		tewa_led_ts = get_timer(0);
		tewa_chase_pos = (tewa_chase_pos + 1) % n;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_DONE:
		if (get_timer(tewa_led_ts) < 2000)
			return;
		tewa_led_apply(TEWA_LED_IDLE);
		break;
	case TEWA_LED_FAILED:
		if (get_timer(tewa_led_ts) < 150)
			return;
		tewa_led_ts = get_timer(0);
		tewa_led_phase = !tewa_led_phase;
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		tewa_led_set(HG5382A3_LED_LOS, tewa_led_phase);
#else
		tewa_led_set(TEWA_GPIO_LED_LOS, tewa_led_phase);
#endif
		break;
	default:
		return;
	}
}

#if IS_ENABLED(CONFIG_CMD_UBI)
static int tewa_ubi_norm_err(int ret)
{
	if (!ret)
		return 0;

	return ret > 0 ? -ret : ret;
}

int tewa_ubi_attach_image(void)
{
	int ret;

	if (ubi_devices[0] && ubi_devices[0]->mtd &&
	    !strcmp(ubi_devices[0]->mtd->name, TEWA_UBI_PART))
		return 0;

	ret = ubi_part((char *)TEWA_UBI_PART, NULL);
	if (ret || !ubi_devices[0])
		return ret < 0 ? ret : -ENODEV;

	return 0;
}

static int tewa_ensure_custom_vol(const char *name, int preferred_id,
				  int64_t size, bool dynamic, bool *created)
{
	struct ubi_device *ubi = ubi_devices[0];
	int vol_id = preferred_id;
	int ret;

	if (created)
		*created = false;

	if (!ubi)
		return -ENODEV;

	if (ubi_volume_exists(name))
		return 0;

	if (ubi->ro_mode)
		return -EROFS;

	if (vol_id < TEWA_UBI_MIN_CUSTOM_VOL_ID ||
	    vol_id >= ubi->vtbl_slots || ubi->volumes[vol_id]) {
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0)
			return -ENOSPC;
	}

	ret = ubi_volume_create_id(name, size, dynamic, vol_id);
	if (ret)
		return tewa_ubi_norm_err(ret);

	if (created)
		*created = true;

	return 0;
}

int tewa_mode_read(u32 *mode_out)
{
	__le32 raw = 0;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_volume_exists(TEWA_VOL_MODE))
		return -ENOENT;

	ret = ubi_volume_read_quiet((char *)TEWA_VOL_MODE, (char *)&raw, 0,
				    sizeof(raw));
	if (ret)
		return tewa_ubi_norm_err(ret);

	if (mode_out)
		*mode_out = le32_to_cpu(raw);

	return 0;
}

int tewa_mode_write(u32 mode)
{
	__le32 raw = cpu_to_le32(mode);
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	ret = tewa_ensure_custom_vol(TEWA_VOL_MODE, TEWA_VOL_MODE_ID,
				     (int64_t)ubi_devices[0]->leb_size,
				     true, NULL);
	if (ret)
		return ret;

	ret = ubi_volume_write((char *)TEWA_VOL_MODE, &raw, 0, sizeof(raw));
	return tewa_ubi_norm_err(ret);
}

int tewa_init_persist_vols(void)
{
	bool mode_created = false, env_created = false, env_r_created = false;
	int64_t one_leb;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	one_leb = (int64_t)ubi_devices[0]->leb_size;

	ret = tewa_ensure_custom_vol(TEWA_VOL_MODE, TEWA_VOL_MODE_ID,
				     one_leb, true, &mode_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", TEWA_VOL_MODE, ret);
		return ret;
	}
	if (mode_created) {
		ret = tewa_mode_write(TEWA_MODE_CUSTOM);
		if (ret) {
			printf("Failed to initialize '%s' (%d).\n",
			       TEWA_VOL_MODE, ret);
			return ret;
		}
	}

	ret = tewa_ensure_custom_vol(TEWA_VOL_ENV, TEWA_VOL_ENV_ID,
				     one_leb, true, &env_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", TEWA_VOL_ENV, ret);
		return ret;
	}

	ret = tewa_ensure_custom_vol(TEWA_VOL_ENV_R, TEWA_VOL_ENV_R_ID,
				     one_leb, true, &env_r_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", TEWA_VOL_ENV_R, ret);
		return ret;
	}

	if (!env_get("httpd_dhcp"))
		env_set("httpd_dhcp", "1");
	if (!env_get(TEWA_ENV_BOOT_DEFAULT))
		env_set(TEWA_ENV_BOOT_DEFAULT, "recovery");

	if (env_save()) {
		puts("Failed to save persistent UBI environment.\n");
		return -EIO;
	}
	/* Populate redundant slot too when freshly created. */
	if (env_r_created)
		(void)env_save();

	printf("Persistent volumes ready: %s (vol %d), %s (vol %d), %s (vol %d).\n",
	       TEWA_VOL_MODE, TEWA_VOL_MODE_ID,
	       TEWA_VOL_ENV, TEWA_VOL_ENV_ID,
	       TEWA_VOL_ENV_R, TEWA_VOL_ENV_R_ID);

	return 0;
}

static void tewa_fac_copy_ascii(const u8 *src, size_t max_len, char *dst,
				size_t dst_size)
{
	size_t i, n;
	bool all_ff = true;

	if (!dst || !dst_size)
		return;
	dst[0] = '\0';

	for (i = 0; i < max_len; i++) {
		if (src[i] != 0xff) {
			all_ff = false;
			break;
		}
	}
	if (all_ff)
		return;

	n = min(max_len, dst_size - 1);
	for (i = 0; i < n && src[i] != '\0'; i++) {
		if (src[i] < 0x20 || src[i] >= 0x7f)
			break;
		dst[i] = (char)src[i];
	}
	dst[i] = '\0';
}

int tewa_factory_validate(const void *buf, size_t size,
			  struct tewa_factory_info *out)
{
	const u8 *raw = buf;
	u8 hdr_copy[TEWA_FACTORY_HEADER_SIZE];
	u32 version, img_size, payload_crc, header_crc;
	u32 calc_hcrc, calc_pcrc;

	if (out)
		memset(out, 0, sizeof(*out));

	if (!raw || size != TEWA_FACTORY_IMAGE_SIZE)
		return -EINVAL;

	if (memcmp(raw + TEWA_FAC_HDR_MAGIC, TEWA_FACTORY_MAGIC,
		   TEWA_FACTORY_MAGIC_LEN))
		return -EINVAL;

	version = get_unaligned_le32(raw + TEWA_FAC_HDR_VERSION);
	img_size = get_unaligned_le32(raw + TEWA_FAC_HDR_IMAGE_SIZE);
	payload_crc = get_unaligned_le32(raw + TEWA_FAC_HDR_PAYLOAD_CRC);
	header_crc = get_unaligned_le32(raw + TEWA_FAC_HDR_HEADER_CRC);

	if (version != TEWA_FACTORY_VERSION || img_size != TEWA_FACTORY_IMAGE_SIZE)
		return -EINVAL;

	memcpy(hdr_copy, raw, sizeof(hdr_copy));
	memset(hdr_copy + TEWA_FAC_HDR_HEADER_CRC, 0, 4);
	calc_hcrc = crc32_no_comp(0xffffffffU, hdr_copy, sizeof(hdr_copy)) ^
		    0xffffffffU;
	if (calc_hcrc != header_crc)
		return -EBADMSG;

	calc_pcrc = crc32_no_comp(0xffffffffU, raw + TEWA_FACTORY_PAYLOAD_OFF,
				  TEWA_FACTORY_IMAGE_SIZE - TEWA_FACTORY_PAYLOAD_OFF) ^
		    0xffffffffU;
	if (calc_pcrc != payload_crc)
		return -EBADMSG;

	if (out) {
		out->present = true;
		out->valid = true;
		out->size = size;
		out->flags = get_unaligned_le32(raw + TEWA_FAC_HDR_FLAGS);
		out->payload_crc32 = payload_crc;
		out->mac_count = get_unaligned_le32(raw + TEWA_FAC_OFF_MAC_COUNT);
		out->bosa_cal_len = get_unaligned_le32(raw + TEWA_FAC_HDR_BOSA_CAL_LEN);
		out->bosa_bak_len = get_unaligned_le32(raw + TEWA_FAC_HDR_BOSA_BAK_LEN);
		out->scratchpad_len = get_unaligned_le32(raw + TEWA_FAC_HDR_SCRATCHPAD_LEN);
		out->license_a_len = get_unaligned_le32(raw + TEWA_FAC_HDR_LIC_A_LEN);
		out->license_b_len = get_unaligned_le32(raw + TEWA_FAC_HDR_LIC_B_LEN);

		memcpy(out->base_mac, raw + TEWA_FAC_OFF_BASE_MAC, 6);
		if (is_valid_ethaddr(out->base_mac)) {
			out->has_mac = true;
			snprintf(out->mac_str, sizeof(out->mac_str),
				 "%02x:%02x:%02x:%02x:%02x:%02x",
				 out->base_mac[0], out->base_mac[1],
				 out->base_mac[2], out->base_mac[3],
				 out->base_mac[4], out->base_mac[5]);
		}
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_GPON_SN, 16,
				    out->gpon_sn, sizeof(out->gpon_sn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_SN, 32,
				    out->device_sn, sizeof(out->device_sn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOARD_ID, 32,
				    out->board_id, sizeof(out->board_id));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_MODEL, 16,
				    out->device_model, sizeof(out->device_model));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_CHIPTYPE, 16,
				    out->bob_chiptype, sizeof(out->bob_chiptype));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_FCSN, 32,
				    out->bob_fcsn, sizeof(out->bob_fcsn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_MFG_DATE, 16,
				    out->mfg_date, sizeof(out->mfg_date));
	}

	return 0;
}

int tewa_factory_read_info(struct tewa_factory_info *out)
{
	size_t used_size = 0;
	u8 *buf;
	int ret;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_volume_exists(TEWA_VOL_FACTORY))
		return -ENOENT;

	out->present = true;
	if (ubi_volume_get_size(TEWA_VOL_FACTORY, &used_size, NULL))
		return 0;
	out->size = used_size;
	if (used_size != TEWA_FACTORY_IMAGE_SIZE)
		return 0;

	buf = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!buf)
		return -ENOMEM;

	ret = ubi_volume_read_quiet((char *)TEWA_VOL_FACTORY, (char *)buf, 0,
				    TEWA_FACTORY_IMAGE_SIZE);
	if (!ret)
		(void)tewa_factory_validate(buf, TEWA_FACTORY_IMAGE_SIZE, out);
	out->present = true;
	out->size = used_size;
	free(buf);

	return 0;
}

int tewa_factory_apply_mac(void)
{
	struct tewa_factory_info info;
	const char *cur = env_get("ethaddr");

	if (cur && *cur)
		return 0;

	if (tewa_factory_read_info(&info) || !info.valid || !info.has_mac)
		return -ENOENT;

	env_set("ethaddr", info.mac_str);
	printf("Applied factory base MAC %s from '%s' volume.\n",
	       info.mac_str, TEWA_VOL_FACTORY);
	return 0;
}

int tewa_factory_flash(const void *data, size_t size, void (*service)(void))
{
	static const char stage_name[] = "factory.new";
	struct tewa_factory_info info;
	struct ubi_device *ubi;
	u8 *verify;
	int vol_id, ret;

	ret = tewa_factory_validate(data, size, &info);
	if (ret) {
		printf("Invalid factory image (expected 65536 B with valid TEWA1108VFAC header & CRC32, err=%d).\n",
		       ret);
		return ret;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (ubi_volume_exists(stage_name)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(stage_name));
		if (ret)
			return ret;
	}

	vol_id = TEWA_VOL_FACTORY_ID;
	if (vol_id >= ubi->vtbl_slots || ubi->volumes[vol_id]) {
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0)
			return -ENOSPC;
	}

	ret = tewa_ubi_norm_err(ubi_volume_create_id(stage_name,
						     TEWA_FACTORY_IMAGE_SIZE,
						     false, vol_id));
	if (ret) {
		printf("Failed to create staging volume '%s' (%d).\n",
		       stage_name, ret);
		return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)stage_name,
						 (void *)data, 0, size));
	if (ret) {
		ubi_volume_remove(stage_name);
		printf("Failed to write '%s' (%d).\n", stage_name, ret);
		return ret;
	}

	verify = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!verify) {
		ubi_volume_remove(stage_name);
		return -ENOMEM;
	}
	ret = tewa_ubi_norm_err(ubi_volume_read_quiet((char *)stage_name,
						      (char *)verify, 0, size));
	if (ret || memcmp(verify, data, size)) {
		free(verify);
		ubi_volume_remove(stage_name);
		puts("Factory volume readback verification failed.\n");
		return -EIO;
	}
	free(verify);

	if (ubi_volume_exists(TEWA_VOL_FACTORY)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_FACTORY));
		if (ret) {
			ubi_volume_remove(stage_name);
			return ret;
		}
	}
	ret = tewa_ubi_norm_err(ubi_volume_rename(stage_name, TEWA_VOL_FACTORY));
	if (ret)
		return ret;

	if (info.has_mac && !env_get("ethaddr")) {
		env_set("ethaddr", info.mac_str);
		if (ubi_volume_exists(TEWA_VOL_ENV) &&
		    ubi_volume_exists(TEWA_VOL_ENV_R))
			(void)env_save();
	}

	printf("Flashed '%s' static volume (vol_id=%d, 65536 B, verified): MAC=%s GPON_SN=%s BOB=%s\n",
	       TEWA_VOL_FACTORY, vol_id,
	       info.has_mac ? info.mac_str : "(unset)",
	       info.gpon_sn[0] ? info.gpon_sn : "-",
	       info.bob_chiptype[0] ? info.bob_chiptype : "-");

	return 0;
}

int tewa_rebuild_ubi(void (*service)(void))
{
	struct ubi_device *ubi;
	char name_copy[64];
	bool factory_existed;
	int i, removed = 0, ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi)
		return -ENODEV;
	if (ubi->ro_mode)
		return -EROFS;

	/*
	 * FLD Secure safety precondition: never rebuild unless the mandatory
	 * TPL boot chain and persisted custom U-Boot are intact.
	 */
	if (!ubi_volume_exists("metadata1") || !ubi_volume_exists("metadata2") ||
	    !ubi_volume_exists("bootfs2") || !ubi_volume_exists(TEWA_VOL_UBOOT)) {
		printf("Refusing UBI rebuild: core FLD boot volumes (metadata1/2, bootfs2) or %s missing.\n", TEWA_VOL_UBOOT);
		return -EPERM;
	}

	printf("Starting %s FLD-safe UBI rebuild...\n", TEWA_BOARD_DISPLAY_NAME);
	printf("Preserving core locked volumes: metadata1, metadata2, bootfs1, bootfs2, %s, %s, %s, %s.\n", TEWA_VOL_UBOOT, TEWA_VOL_MODE, TEWA_VOL_ENV, TEWA_VOL_ENV_R);

	for (i = 0; i < ubi->vtbl_slots; i++) {
		if (!ubi->volumes[i])
			continue;
		strlcpy(name_copy, ubi->volumes[i]->name, sizeof(name_copy));

		if (tewa_is_core_locked_vol(name_copy) ||
		    !strcmp(name_copy, TEWA_VOL_FACTORY)) {
			printf("  [KEEP] %s (vol_id=%d, %d PEBs)\n",
			       name_copy, ubi->volumes[i]->vol_id,
			       ubi->volumes[i]->reserved_pebs);
			continue;
		}

		printf("  [REMOVE] %s (vol_id=%d, %d PEBs)\n",
		       name_copy, ubi->volumes[i]->vol_id,
		       ubi->volumes[i]->reserved_pebs);
		ret = tewa_ubi_norm_err(ubi_volume_remove(name_copy));
		if (ret) {
			printf("Failed to remove '%s' (%d).\n", name_copy, ret);
			return ret;
		}
		removed++;
		if (service)
			service();
	}

	factory_existed = ubi_volume_exists(TEWA_VOL_FACTORY);
	if (!factory_existed) {
		ret = tewa_ensure_custom_vol(TEWA_VOL_FACTORY,
					     TEWA_VOL_FACTORY_ID,
					     TEWA_FACTORY_IMAGE_SIZE,
					     false, NULL);
		if (ret) {
			printf("Failed to create empty '%s' volume (%d).\n",
			       TEWA_VOL_FACTORY, ret);
			return ret;
		}
		printf("Created empty static 'factory' volume (64 KiB); import factory.bin next.\n");
	} else {
		puts("Preserved existing 'factory' volume.\n");
	}

	/* Ensure boot mode targets custom U-Boot recovery/OpenWrt, not removed stock OS. */
	if (ubi_volume_exists(TEWA_VOL_MODE))
		(void)tewa_mode_write(TEWA_MODE_CUSTOM);
	if (env_get(TEWA_ENV_BOOT_DEFAULT) &&
	    !strcmp(env_get(TEWA_ENV_BOOT_DEFAULT), "stock")) {
		env_set(TEWA_ENV_BOOT_DEFAULT, "recovery");
		if (ubi_volume_exists(TEWA_VOL_ENV) &&
		    ubi_volume_exists(TEWA_VOL_ENV_R))
			(void)env_save();
	}

	printf("UBI rebuild complete: removed %d volume(s), available space = %llu bytes (~%llu MiB, %d PEBs).\n",
	       removed,
	       (unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size,
	       ((unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size) >> 20,
	       ubi->avail_pebs);

	return 0;
}

int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void))
{
	struct ubi_device *ubi;
	int vol_id = -1;
	bool dynamic = true;
	u64 avail_bytes, need_bytes;
	int ret;

	if (!name || !data || !size)
		return -EINVAL;
	if (tewa_is_core_locked_vol(name)) {
		printf("Refusing to modify core locked volume '%s'.\n", name);
		return -EPERM;
	}
	if (tewa_stock_vol_spec(name, &vol_id, &dynamic)) {
		printf("Unknown restorable stock volume '%s'.\n", name);
		return -EINVAL;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (vol_id >= ubi->vtbl_slots)
		return -EINVAL;
	if (ubi->volumes[vol_id] && strcmp(ubi->volumes[vol_id]->name, name)) {
		printf("Stock vol_id %d is currently occupied by '%s'; remove it first.\n",
		       vol_id, ubi->volumes[vol_id]->name);
		return -EEXIST;
	}

	avail_bytes = (u64)ubi->avail_pebs * (u64)ubi->leb_size;
	if (ubi_volume_exists(name))
		avail_bytes += (u64)ubi->volumes[vol_id]->reserved_pebs *
			       (u64)ubi->leb_size;
	need_bytes = ((u64)size + (u64)ubi->leb_size - 1ULL) /
		     (u64)ubi->leb_size * (u64)ubi->leb_size;
	if (need_bytes > avail_bytes) {
		printf("Insufficient UBI space for '%s': need %llu B, available %llu B.\n",
		       name, (unsigned long long)need_bytes,
		       (unsigned long long)avail_bytes);
		return -ENOSPC;
	}

	if (ubi_volume_exists(name)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(name));
		if (ret)
			return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_create_id(name, (int64_t)need_bytes,
						     dynamic, vol_id));
	if (ret) {
		printf("Failed to recreate stock volume '%s' (vol_id=%d, err=%d).\n",
		       name, vol_id, ret);
		return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)name, (void *)data,
						 0, size));
	if (ret) {
		printf("Failed to write stock volume '%s' (%d).\n", name, ret);
		return ret;
	}

	printf("Restored stock volume '%s' (vol_id=%d, %zu bytes written, reserved %llu bytes).\n",
	       name, vol_id, size, (unsigned long long)need_bytes);
	return 0;
}
#else
int tewa_ubi_attach_image(void)
{
	return -ENOSYS;
}

int tewa_mode_read(u32 *mode_out)
{
	return -ENOSYS;
}

int tewa_mode_write(u32 mode)
{
	return -ENOSYS;
}

int tewa_init_persist_vols(void)
{
	return -ENOSYS;
}

int tewa_factory_validate(const void *buf, size_t size,
			  struct tewa_factory_info *out)
{
	return -ENOSYS;
}

int tewa_factory_read_info(struct tewa_factory_info *out)
{
	return -ENOSYS;
}

int tewa_factory_flash(const void *data, size_t size, void (*service)(void))
{
	return -ENOSYS;
}

int tewa_factory_apply_mac(void)
{
	return -ENOSYS;
}

int tewa_rebuild_ubi(void (*service)(void))
{
	return -ENOSYS;
}

int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void))
{
	return -ENOSYS;
}
#endif /* CONFIG_CMD_UBI */

int tewa_boot_openwrt(void)
{
#if IS_ENABLED(CONFIG_CMD_UBI) && IS_ENABLED(CONFIG_FIT)
	ulong addr = env_get_ulong("loadaddr", 16, TEWA_DEFAULT_LOADADDR);
	phys_addr_t safe_end = min_t(phys_addr_t,
				     gd->ram_base + gd->ram_size,
				     gd->start_addr_sp);
	size_t used_bytes = 0;
	void *buf;
	int ret;

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* Always stage FIT in a dedicated RAM window away from U-Boot itself
	 * (running at 0x06000000..0x06200000) and the decompressed kernel (0x02000000).
	 * Never use an env-supplied loadaddr that could alias U-Boot text. */
	env_set("loadaddr", "0x0a000000");
#endif

	ret = tewa_ubi_attach_image();
	if (ret) {
		printf("UBI attach '%s' failed (%d).\n", TEWA_UBI_PART, ret);
		return ret;
	}

	if (!ubi_volume_exists(TEWA_VOL_OWRT)) {
		printf("OpenWrt volume '%s' does not exist.\n", TEWA_VOL_OWRT);
		return -ENOENT;
	}

	ret = ubi_volume_get_size(TEWA_VOL_OWRT, &used_bytes, NULL);
	if (ret || !used_bytes) {
		printf("Cannot determine size of volume '%s' (%d).\n",
		       TEWA_VOL_OWRT, ret);
		return ret ? tewa_ubi_norm_err(ret) : -ENOENT;
	}

	if (addr < TEWA_UPLOAD_MIN_ADDR ||
	    (phys_addr_t)addr + used_bytes < (phys_addr_t)addr ||
	    (phys_addr_t)addr + used_bytes > safe_end) {
		printf("Volume '%s' (%zu bytes) does not fit at loadaddr 0x%lx.\n",
		       TEWA_VOL_OWRT, used_bytes, addr);
		return -ENOMEM;
	}

	buf = map_sysmem(addr, used_bytes);
	ret = ubi_volume_read((char *)TEWA_VOL_OWRT, (char *)buf, 0,
			      used_bytes);
	if (ret) {
		unmap_sysmem(buf);
		printf("Failed to read '%s' (%d).\n", TEWA_VOL_OWRT, ret);
		return tewa_ubi_norm_err(ret);
	}

	ret = fit_check_format(buf, used_bytes);
	unmap_sysmem(buf);
	if (ret) {
		printf("Volume '%s' is not a valid FIT image (%d).\n",
		       TEWA_VOL_OWRT, ret);
		return -EINVAL;
	}

	tewa_led_apply(TEWA_LED_OFF);
#if IS_ENABLED(CONFIG_DM_ETH) || IS_ENABLED(CONFIG_NET)
	eth_halt();
#endif
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/* External-rootfs FIT: let fitblk bind to the "owrt" UBI volume via
	 * /chosen/rootdisk and mount /dev/fit0 as root. */
	env_set("bootargs",
		"earlycon=bcm63xx_uart,mmio,0xff800640,115200n8 "
		"console=ttyS0,115200n8 root=/dev/fit0 rootwait "
		"ubi.mtd=image ubi.block=0,owrt");
#endif
	printf("Booting OpenWrt FIT from '%s' at 0x%lx (%zu bytes)...\n",
	       TEWA_VOL_OWRT, addr, used_bytes);
	ret = run_commandf("bootm 0x%lx", addr);
	return ret ? -EIO : 0;
#else
	return -ENOSYS;
#endif
}

int tewa_boot_stock(bool permanent)
{
	u32 mode = permanent ? TEWA_MODE_STOCK_PERM : TEWA_MODE_STOCK_ONCE;
	int ret;

#if IS_ENABLED(CONFIG_CMD_UBI)
	if (!tewa_ubi_attach_image() && !ubi_volume_exists("rootfs2") &&
	    !ubi_volume_exists("rootfs1")) {
		puts("Stock rootfs1/rootfs2 volumes are absent.\n");
		return -ENOENT;
	}
#endif

	ret = tewa_mode_write(mode);
	if (ret) {
		printf("Failed to write '%s' mode 0x%08x (%d).\n",
		       TEWA_VOL_MODE, mode, ret);
		return ret;
	}

	printf("TEWA mode written: %s (0x%08x); resetting into stock firmware...\n",
	       permanent ? "stock-perm (STOK)" : "stock-once (ONCE)", mode);
	tewa_led_apply(TEWA_LED_OFF);
#if IS_ENABLED(CONFIG_DM_ETH) || IS_ENABLED(CONFIG_NET)
	eth_halt();
#endif
	flush();
	mdelay(100);
	do_reset(NULL, 0, 0, NULL);

	return 0;
}

int tewa_run_recovery(void)
{
	(void)tewa_factory_apply_mac();
#if IS_ENABLED(CONFIG_CMD_HTTPD)
	return uboot_httpd_start(env_get_yesno("httpd_dhcp") != 0);
#else
	puts("This U-Boot was built without the HTTP recovery service.\n");
	return -ENOSYS;
#endif
}

void board_autoboot_fail(void)
{
	puts("Autoboot failed -> entering TEWA Web Recovery\n");
	tewa_run_recovery();
}

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
static u32 tewa_trial_mode_cache;
#endif

static int do_tewa_boot(struct cmd_tbl *cmdtp, int flag, int argc,
			char *const argv[])
{
	const char *once;
	char target[32];
	int ret;

	/* 1. Physical Reset button (GPIO 82, latched from board_init/bootdelay or held now). */
	if (tewa_reset_button_latched() || tewa_reset_button_held()) {
		bool was_latched = tewa_reset_button_latched();
		u32 raw = tewa_reset_button_raw();

		tewa_reset_button_clear_latch();
		printf("Reset button detected (GPIO82=%d, raw=0x%08x, latched=%d) -> entering TEWA Web Recovery\n",
		       (raw & BIT(TEWA_GPIO_BTN_RESET % 32)) ? 1 : 0,
		       raw, was_latched ? 1 : 0);
		tewa_led_apply(TEWA_LED_IDLE);
		return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}
	printf("TEWA Reset button (GPIO82): released (raw=0x%08x)\n",
	       tewa_reset_button_raw());

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	/*
	 * One-shot OpenWrt trial safety guard (for boards without serial access):
	 * Stock U-Boot's uEnv chain jumps here when `tewa_mode` != STOK.  If the
	 * persistent `tewa_mode` UBI value is ONCE (0x4f4e4345, written by
	 * `migtool --boot-once-hg`), consume it back to STOK *before* bootm so
	 * that a subsequent power-cycle (e.g. kernel panic) always boots stock
	 * Linux instead of looping into a broken image.
	 */
	if (tewa_mode_read((u32 *)&tewa_trial_mode_cache) == 0 &&
	    tewa_trial_mode_cache == TEWA_MODE_STOCK_ONCE) {
		printf("One-shot trial mode ONCE detected: re-arming STOK guard before boot...\n");
		(void)tewa_mode_write(TEWA_MODE_STOCK_PERM);
	}
#endif

	/* 2. Consume one-shot boot override if set. */
	once = env_get(TEWA_ENV_BOOT_ONCE);
	if (once && *once) {
		strlcpy(target, once, sizeof(target));
		env_set(TEWA_ENV_BOOT_ONCE, NULL);
#if IS_ENABLED(CONFIG_CMD_UBI)
		if (!tewa_ubi_attach_image() &&
		    ubi_volume_exists(TEWA_VOL_ENV) &&
		    ubi_volume_exists(TEWA_VOL_ENV_R))
			(void)env_save();
#endif
		printf("TEWA one-shot boot target: %s\n", target);
	} else {
		const char *def = env_get(TEWA_ENV_BOOT_DEFAULT);

#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
		/* Default to booting OpenWrt ("owrt" FIT volume); if absent or
		 * unbootable, dispatch below falls back to Web Recovery. */
		strlcpy(target, (def && *def) ? def : "openwrt",
			sizeof(target));
#else
		strlcpy(target, (def && *def) ? def : "recovery",
			sizeof(target));
#endif
	}

	/* 3. Dispatch target with automatic fallback to Web Recovery. */
	if (!strcmp(target, "openwrt")) {
		ret = tewa_boot_openwrt();
		if (ret) {
			printf("OpenWrt boot failed (%d) -> entering TEWA Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(target, "stock")) {
		ret = tewa_boot_stock(false);
		if (ret) {
			printf("Stock boot handoff failed (%d) -> entering TEWA Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

/*
 * Register the dispatcher command with a board-specific name taken from
 * CONFIG_BCM685XX_NAME_PREFIX.  U_BOOT_CMD() needs a literal identifier for
 * its linker-list symbol, so build the table entry manually with a fixed
 * symbol name and the configured runtime name.
 */
ll_entry_declare(struct cmd_tbl, bcm685xx_boot, cmd) = {
	.name		= TEWA_CMD_BOOT,
	.maxargs	= 1,
	.cmd_rep	= cmd_never_repeatable,
	.cmd		= do_tewa_boot,
	.usage		= TEWA_BOARD_DISPLAY_NAME " dual-boot dispatcher (OpenWrt / stock / Web Recovery)",
#ifdef CONFIG_SYS_LONGHELP
	.help		= "",
#endif
};

static int do_tewa_recovery(struct cmd_tbl *cmdtp, int flag, int argc,
			    char *const argv[])
{
	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

ll_entry_declare(struct cmd_tbl, bcm685xx_recovery, cmd) = {
	.name		= TEWA_CMD_RECOVERY,
	.maxargs	= 1,
	.cmd_rep	= cmd_never_repeatable,
	.cmd		= do_tewa_recovery,
	.usage		= "start " TEWA_BOARD_DISPLAY_NAME " HTTP recovery service",
#ifdef CONFIG_SYS_LONGHELP
	.help		= "",
#endif
};

static int do_dhcpd(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
#if IS_ENABLED(CONFIG_CMD_HTTPD)
	return uboot_httpd_start(true) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
#else
	puts("This U-Boot was built without the HTTP recovery service.\n");
	return CMD_RET_FAILURE;
#endif
}

U_BOOT_CMD(dhcpd, 1, 0, do_dhcpd,
	   "start HTTP recovery service with DHCP enabled", "");
