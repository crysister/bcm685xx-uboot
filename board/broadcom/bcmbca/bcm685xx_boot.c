// SPDX-License-Identifier: GPL-2.0+
/*
 * TEWA-1108V (Broadcom BCM68560_B1) GPIO/LED control, UBI boot mode,
 * dual-boot dispatcher (OpenWrt / Stock / Web Recovery), and serial commands.
 */

#include <autoboot.h>
#include <command.h>
#include <env.h>
#include <fdt_support.h>
#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <memalign.h>
#include <mtd.h>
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
#include <linux/libfdt.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/partitions.h>
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"
#include "bcm685xx_stock_restore.h"

DECLARE_GLOBAL_DATA_PTR;

/*
 * Core FLD bootloader chain & custom U-Boot persistence volumes:
 * NEVER deleted or overwritten, even during UBI rebuild.
 * Includes both unified board-agnostic names (`uboot`/`uboot_mode`/`uboot_env`*)
 * and legacy board-prefixed names (`tewa_*`, `hg5382a3_*`) for zero-breakage upgrades.
 */
static const char *const tewa_core_locked_vols[] = {
	"metadata1",
	"metadata2",
	"bootfs1",
	"bootfs2",
	BCM_VOL_UBOOT,
	BCM_VOL_MODE,
	BCM_VOL_ENV,
	BCM_VOL_ENV_R,
	BCM_LEGACY_TEWA_UBOOT,
	BCM_LEGACY_TEWA_MODE,
	BCM_LEGACY_TEWA_ENV,
	BCM_LEGACY_TEWA_ENV_R,
	BCM_LEGACY_HG_UBOOT,
	BCM_LEGACY_HG_MODE,
	BCM_LEGACY_HG_ENV,
	BCM_LEGACY_HG_ENV_R,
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
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	{ "rootfs1", 4,  true },
	{ "rootfs2", 6,  true },
	{ "felix1",  7,  true },
	{ "felix2",  8,  true },
#else
	{ "apps",    0,  true },
	{ "rootfs1", 4,  true },
	{ "rootfs2", 6,  true },
	{ "data",    10, true },
	{ "bob",     13, true },
	{ "frwk1",   17, true },
	{ "frwk2",   18, true },
#endif
};

/* Front-panel active-LOW LED order for chasing marquee. */
static const unsigned int tewa_chase_leds[] = {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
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

/*
 * Runtime volume-name resolution:
 * Prefer unified board-agnostic names (`uboot`/`uboot_mode`/`uboot_env`/`uboot_env_r`),
 * seamlessly falling back to legacy `tewa_*` or `hg5382a3_*` volumes when an
 * already-migrated flash layout is detected.
 */
static const char *bcm_resolve_vol(const char *canonical,
				   const char *legacy_tewa,
				   const char *legacy_hg)
{
#if IS_ENABLED(CONFIG_CMD_UBI)
	if (ubi_devices[0]) {
		if (ubi_volume_exists(canonical))
			return canonical;
		if (legacy_tewa && ubi_volume_exists(legacy_tewa))
			return legacy_tewa;
		if (legacy_hg && ubi_volume_exists(legacy_hg))
			return legacy_hg;
	}
#endif
	return canonical;
}

const char *bcm_vol_uboot(void)
{
	return bcm_resolve_vol(BCM_VOL_UBOOT, BCM_LEGACY_TEWA_UBOOT,
			       BCM_LEGACY_HG_UBOOT);
}

const char *bcm_vol_mode(void)
{
	return bcm_resolve_vol(BCM_VOL_MODE, BCM_LEGACY_TEWA_MODE,
			       BCM_LEGACY_HG_MODE);
}

const char *bcm_vol_env(void)
{
	return bcm_resolve_vol(BCM_VOL_ENV, BCM_LEGACY_TEWA_ENV,
			       BCM_LEGACY_HG_ENV);
}

const char *bcm_vol_env_r(void)
{
	return bcm_resolve_vol(BCM_VOL_ENV_R, BCM_LEGACY_TEWA_ENV_R,
			       BCM_LEGACY_HG_ENV_R);
}

const char *env_ubi_get_vol_name(void)
{
	return bcm_vol_env();
}

const char *env_ubi_get_vol_name_redund(void)
{
	return bcm_vol_env_r();
}

const char *bcm_env_get_boot_default(void)
{
	const char *v = env_get("boot_default");

	if (v && *v)
		return v;
	v = env_get("tewa_boot_default");
	if (v && *v)
		return v;
	v = env_get("hg5382a3_boot_default");
	if (v && *v)
		return v;
	return NULL;
}

const char *bcm_env_get_boot_once(void)
{
	const char *v = env_get("boot_once");

	if (v && *v)
		return v;
	v = env_get("tewa_boot_once");
	if (v && *v)
		return v;
	v = env_get("hg5382a3_boot_once");
	if (v && *v)
		return v;
	return NULL;
}

void bcm_env_set_boot_default(const char *val)
{
	env_set("boot_default", val);
	env_set("tewa_boot_default", NULL);
	env_set("hg5382a3_boot_default", NULL);
}

void bcm_env_set_boot_once(const char *val)
{
	env_set("boot_once", val);
	env_set("tewa_boot_once", NULL);
	env_set("hg5382a3_boot_once", NULL);
}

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
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (TEWA_IS_BCLED(gpio)) {
		unsigned int b = TEWA_BCLED_BIT(gpio);
		u32 bit = BIT(b);

		if (on) {
			u32 sh = (b & 7U) * 4U;
			u32 v = readl((void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						       (b >> 3) * 4));
			writel(v & ~(0xfU << sh),
			       (void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						(b >> 3) * 4));
			v = readl((void __iomem *)(BCM6856_LED_BRIGHT1 +
						   (b >> 3) * 4));
			writel((v & ~(0xfU << sh)) | (9U << sh),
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

		/* Plain GPIO front-panel LEDs are active LOW: 0 = ON, 1 = OFF. */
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

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
extern u32 tewa_hw_get_port_link_mask(void);

static int hg5382a3_led_to_switch_port(unsigned int led_id)
{
	switch (led_id) {
	case HG5382A3_LED_LAN2:
		return 2;	/* UNIMAC2 / eth1 / EGPHY3 */
	case HG5382A3_LED_LAN3:
		return 1;	/* UNIMAC1 / eth2 / EGPHY2 */
	case HG5382A3_LED_LAN4:
		return 0;	/* UNIMAC0 / eth3 / EGPHY1 */
	default:
		return -1;
	}
}
#endif

static void tewa_led_show_index(int active_idx)
{
	int i;
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	u32 link_mask = tewa_hw_get_port_link_mask();
#endif

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++) {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		int port = hg5382a3_led_to_switch_port(tewa_chase_leds[i]);

		/* Lock-free cached link state from Ethernet driver: zero MDIO race. */
		if (port >= 0 && (link_mask & BIT(port))) {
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
		/* Error: red LOS rapid blink only. */
		tewa_led_set_all(false);
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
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
		if (get_timer(tewa_led_ts) < 160)
			return;
		tewa_led_ts = get_timer(0);
		tewa_chase_pos += tewa_chase_dir;
		if (tewa_chase_pos >= n - 1) {
			tewa_chase_pos = n - 1;
			tewa_chase_dir = -1;
		} else if (tewa_chase_pos <= 0) {
			tewa_chase_pos = 0;
			tewa_chase_dir = 1;
		}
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
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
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
	const char *mode_vol;
	__le32 raw = 0;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	mode_vol = bcm_vol_mode();
	if (!ubi_volume_exists(mode_vol))
		return -ENOENT;

	ret = ubi_volume_read_quiet((char *)mode_vol, (char *)&raw, 0,
				    sizeof(raw));
	if (ret)
		return tewa_ubi_norm_err(ret);

	if (mode_out)
		*mode_out = le32_to_cpu(raw);

	return 0;
}

int tewa_mode_write(u32 mode)
{
	const char *mode_vol;
	__le32 raw = cpu_to_le32(mode);
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	mode_vol = bcm_vol_mode();
	ret = tewa_ensure_custom_vol(mode_vol, TEWA_VOL_MODE_ID,
				     (int64_t)ubi_devices[0]->leb_size,
				     true, NULL);
	if (ret)
		return ret;

	ret = ubi_volume_write((char *)mode_vol, &raw, 0, sizeof(raw));
	return tewa_ubi_norm_err(ret);
}

int tewa_init_persist_vols(void)
{
	const char *mode_vol, *env_vol, *env_r_vol;
	bool mode_created = false, env_created = false, env_r_created = false;
	int64_t one_leb;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	one_leb = (int64_t)ubi_devices[0]->leb_size;
	mode_vol = bcm_vol_mode();
	env_vol = bcm_vol_env();
	env_r_vol = bcm_vol_env_r();

	ret = tewa_ensure_custom_vol(mode_vol, TEWA_VOL_MODE_ID,
				     one_leb, true, &mode_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", mode_vol, ret);
		return ret;
	}
	if (mode_created) {
		ret = tewa_mode_write(TEWA_MODE_CUSTOM);
		if (ret) {
			printf("Failed to initialize '%s' (%d).\n",
			       mode_vol, ret);
			return ret;
		}
	}

	ret = tewa_ensure_custom_vol(env_vol, TEWA_VOL_ENV_ID,
				     one_leb, true, &env_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", env_vol, ret);
		return ret;
	}

	ret = tewa_ensure_custom_vol(env_r_vol, TEWA_VOL_ENV_R_ID,
				     one_leb, true, &env_r_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", env_r_vol, ret);
		return ret;
	}

	if (!env_get("httpd_dhcp"))
		env_set("httpd_dhcp", "1");
	if (!bcm_env_get_boot_default())
		bcm_env_set_boot_default("recovery");

	if (env_save()) {
		puts("Failed to save persistent UBI environment.\n");
		return -EIO;
	}
	/* Populate redundant slot too when freshly created. */
	if (env_r_created)
		(void)env_save();

	printf("Persistent volumes ready: %s (vol %d), %s (vol %d), %s (vol %d).\n",
	       mode_vol, TEWA_VOL_MODE_ID,
	       env_vol, TEWA_VOL_ENV_ID,
	       env_r_vol, TEWA_VOL_ENV_R_ID);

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
		   TEWA_FACTORY_MAGIC_LEN) &&
	    memcmp(raw + TEWA_FAC_HDR_MAGIC, "BCM685XXFAC", 11))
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

static bool tewa_ethaddr_needs_factory(const char *cur)
{
	if (!cur || !*cur)
		return true;
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	/* FiberHome stock loader uEnv ships with this placeholder MAC on every unit. */
	if (!strcasecmp(cur, "6c:9e:7c:00:00:01"))
		return true;
#endif
	return false;
}

int tewa_factory_apply_mac(void)
{
	struct tewa_factory_info info;
	const char *cur = env_get("ethaddr");

	if (!tewa_ethaddr_needs_factory(cur))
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
		printf("Invalid BCM685xx factory image (expected 65536 B with valid TEWA1108VFAC header & CRC32, err=%d).\n",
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
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		if (ret == -ENOSPC && !hg5382a3_is_expanded())
			puts("Hint: run 'UBI Rebuild' first (preserves raw 'factory' MTD until factory.bin is imported), then re-upload factory.bin.\n");
#endif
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

	if (info.has_mac && tewa_ethaddr_needs_factory(env_get("ethaddr"))) {
		env_set("ethaddr", info.mac_str);
		if (ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
	}

	printf("Flashed '%s' static volume (vol_id=%d, 65536 B, verified): MAC=%s GPON_SN=%s BOB=%s\n",
	       TEWA_VOL_FACTORY, vol_id,
	       info.has_mac ? info.mac_str : "(unset)",
	       info.gpon_sn[0] ? info.gpon_sn : "-",
	       info.bob_chiptype[0] ? info.bob_chiptype : "-");

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (!hg5382a3_is_expanded())
		puts("HG5382A3: factory verified! Run 'UBI Rebuild' next to erase stock ipg/factory and expand image from 164 MiB to full 253 MiB.\n");
#endif

	return 0;
}

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
/*
 * FiberHome HG5382A3 auto-adaptive 164 MiB (stock 4-part) <-> 253 MiB (3-part)
 * NAND layout engine.
 *
 * Stock HG5382A3 splits 256 MiB NAND into loader(2M) + image(164M, ubi0) +
 * ipg(87M, ubi1 with a DIFFERENT UBI image_seq!) + factory(2M, JFFS2) + BBT(1M).
 * If custom U-Boot or Linux maps 253 MiB before ipg is erased, UBI attach fails
 * with "bad image sequence number" on PEB 1312. Conversely, if rootfs_data grows
 * past 1312 PEBs while loader still holds stock 164 MiB mtdparts, OEM U-Boot
 * hits "vtbl_check: too large reserved_pebs" on the next reboot.
 *
 * Solution: read live loader PEB 2 (fallback PEB 5) uEnv `mtdparts`:
 *   - Stock 4-part (164 MiB): expose loader/image(164M)/ipg(RO)/factory(RO) in
 *     both U-Boot and Linux FDT (ft_board_setup).
 *   - Expanded 3-part (253 MiB, 2 commas so OEM U-Boot 0x100a2d4 preserves it):
 *     expose unified loader(2M) + image(253M..full NAND - 3M) in U-Boot & Linux.
 */
#define HG_NAND_LOADER_SIZE		0x00200000ULL
#define HG_NAND_IMAGE_OFF		0x00200000ULL
#define HG_NAND_IMAGE_STOCK_SIZE	0x0a400000ULL	/* 164 MiB (1312 PEBs) */
#define HG_NAND_IMAGE_MIN_EXP_SIZE	0x0fd00000ULL	/* 253 MiB (2024 PEBs) */
#define HG_NAND_IPG_OFF			0x0a600000ULL
#define HG_NAND_IPG_SIZE		0x05700000ULL	/* 87 MiB (696 PEBs) */
#define HG_NAND_FACTORY_OFF		0x0fd00000ULL
#define HG_NAND_FACTORY_SIZE		0x00200000ULL	/* 2 MiB (16 PEBs) */
#define HG_NAND_TAIL_BBT_SIZE		0x00100000ULL	/* 1 MiB (8 PEBs) */

#define HG_PEB_SIZE			0x00020000U
#define HG_PAGE_SIZE			0x00000800U
#define HG_UENV_MAGIC			0x75456e76U	/* "uEnv" */
#define HG_UENV_ENV_SIZE		0x00004000U
#define HG_UENV_DATA_SIZE		(HG_UENV_ENV_SIZE - 4U)
#define HG_UENV_RECORD_SIZE		(12U + HG_UENV_DATA_SIZE)
#define HG_UENV_MAX_ACTIVE		8184U
#define HG_PEB2_OFF			0x00040000U
#define HG_PEB5_OFF			0x000a0000U
#define HG_UENV0_OFF			0x00040000U
#define HG_UENV1_OFF			0x000b5000U
#define HG_UENV1_REL_PEB5		(HG_UENV1_OFF - HG_PEB5_OFF)

#define HG_SPL1_OFF			0x00000000U
#define HG_MCB1_OFF			0x00045000U
#define HG_SPL2_OFF			0x0004a000U
#define HG_MCB2_OFF			0x000b0000U
#define HG_MCB3_OFF			0x000ba000U
#define HG_SPL3_OFF			0x000bf000U
#define HG_MCB_MAGIC			0x00cb00cbU
#define HG_SPL_MAGIC			0x0002ce92U

static int hg_expanded_cache = -1;

static bool hg_uenv_record_crc_ok(const u8 *rec)
{
	u32 magic = get_unaligned_le32(rec);
	u32 esize = get_unaligned_le32(rec + 4U);
	u32 stored = get_unaligned_le32(rec + 8U);
	u32 calc;

	if (magic != HG_UENV_MAGIC || esize != HG_UENV_ENV_SIZE)
		return false;

	calc = crc32_no_comp(0xffffffffU, rec + 12U, HG_UENV_DATA_SIZE) ^
	       0xffffffffU;
	return calc == stored;
}

static bool hg_mtdparts_val_is_expanded(const char *val)
{
	const char *p, *img_tag, *num_start;
	unsigned int commas = 0;
	unsigned long long img_sz;

	if (!val || !*val)
		return false;

	/* OEM U-Boot 0x100a2d4 preserves mtdparts only when comma count > 1 (>= 2). */
	for (p = val; *p; p++) {
		if (*p == ',')
			commas++;
	}
	if (commas < 2U)
		return false;

	img_tag = strstr(val, "@2097152(image)");
	if (!img_tag)
		return false;

	num_start = img_tag;
	while (num_start > val && num_start[-1] >= '0' && num_start[-1] <= '9')
		num_start--;
	if (num_start == img_tag)
		return false;

	img_sz = simple_strtoull(num_start, NULL, 10);
	return img_sz >= HG_NAND_IMAGE_MIN_EXP_SIZE;
}

static bool hg_uenv_record_is_expanded(const u8 *rec)
{
	const char *payload = (const char *)(rec + 12U);
	size_t pos = 0;

	if (!hg_uenv_record_crc_ok(rec))
		return false;

	while (pos < HG_UENV_DATA_SIZE && payload[pos] != '\0') {
		size_t len = strnlen(payload + pos, HG_UENV_DATA_SIZE - pos);

		if (len == HG_UENV_DATA_SIZE - pos)
			break;
		if (!strncmp(payload + pos, "mtdparts=", 9))
			return hg_mtdparts_val_is_expanded(payload + pos + 9);
		pos += len + 1U;
	}

	return false;
}

static bool hg5382a3_loader_is_expanded_mtd(struct mtd_info *master)
{
	static const u64 offs[2] = { HG_UENV0_OFF, HG_UENV1_OFF };
	u8 *buf;
	int i;

	if (hg_expanded_cache >= 0)
		return hg_expanded_cache == 1;

	if (!master || master->type != MTD_NANDFLASH ||
	    master->size < HG_NAND_LOADER_SIZE)
		return false;

	buf = malloc_cache_aligned(HG_UENV_RECORD_SIZE);
	if (!buf)
		return false;

	for (i = 0; i < 2; i++) {
		size_t retlen = 0;
		int ret = mtd_read(master, offs[i], HG_UENV_RECORD_SIZE,
				   &retlen, buf);

		if (ret == -EUCLEAN && retlen == HG_UENV_RECORD_SIZE)
			ret = 0;
		if (!ret && retlen == HG_UENV_RECORD_SIZE &&
		    hg_uenv_record_crc_ok(buf)) {
			bool exp = hg_uenv_record_is_expanded(buf);

			hg_expanded_cache = exp ? 1 : 0;
			free(buf);
			return exp;
		}
	}

	free(buf);
	hg_expanded_cache = 0;
	return false;
}

void hg5382a3_invalidate_layout_cache(void)
{
	hg_expanded_cache = -1;
}

bool hg5382a3_is_expanded(void)
{
	struct mtd_info *master;
	bool exp;

	if (hg_expanded_cache >= 0)
		return hg_expanded_cache == 1;

	master = bcm_whole_nand_mtd();
	if (IS_ERR(master))
		return false;

	exp = hg5382a3_loader_is_expanded_mtd(master);
	put_mtd_device(master);
	return exp;
}

void board_mtd_fixup_of_part(struct mtd_info *master,
			     struct mtd_partition *part)
{
	if (!master || !part || !part->name)
		return;
	if (master->type != MTD_NANDFLASH)
		return;
	if (master->size <= HG_NAND_IMAGE_OFF + HG_NAND_TAIL_BBT_SIZE)
		return;

	if (!hg5382a3_loader_is_expanded_mtd(master))
		return;

	if (!strcmp(part->name, TEWA_UBI_PART) &&
	    part->offset == HG_NAND_IMAGE_OFF) {
		part->size = master->size - HG_NAND_IMAGE_OFF -
			     HG_NAND_TAIL_BBT_SIZE;
	} else if (!strcmp(part->name, "ipg") ||
		   !strcmp(part->name, "factory")) {
		part->size = 0;
	}
}

static int hg_verify_loader_siblings(const u8 *loader)
{
	static const struct {
		const char *name;
		u32 off;
		u32 magic;
	} checks[] = {
		{ "SPL1", HG_SPL1_OFF, HG_SPL_MAGIC },
		{ "MCB1", HG_MCB1_OFF, HG_MCB_MAGIC },
		{ "SPL2", HG_SPL2_OFF, HG_SPL_MAGIC },
		{ "MCB2", HG_MCB2_OFF, HG_MCB_MAGIC },
		{ "MCB3", HG_MCB3_OFF, HG_MCB_MAGIC },
		{ "SPL3", HG_SPL3_OFF, HG_SPL_MAGIC },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(checks); i++) {
		u32 got = get_unaligned_le32(loader + checks[i].off);

		if (got != checks[i].magic) {
			printf("Loader sibling check failed: %s@0x%06x=0x%08x (expected 0x%08x).\n",
			       checks[i].name, checks[i].off, got,
			       checks[i].magic);
			return -EINVAL;
		}
	}
	return 0;
}

static int hg_uenv_build_expanded(const u8 *old_rec, u64 flash_size,
				  u8 *new_rec, u32 *new_crc_out)
{
	const char *src = (const char *)(old_rec + 12U);
	char mtdparts_kv[160];
	static const char mtdids_kv[] = "mtdids=nand0=brcmnand.0";
	u8 *dst;
	size_t src_pos = 0, dst_pos = 0;
	u64 img_sz, rsvd_off;
	u32 crc;

	if (!hg_uenv_record_crc_ok(old_rec))
		return -EINVAL;
	if (flash_size <= HG_NAND_IMAGE_OFF + HG_NAND_TAIL_BBT_SIZE)
		return -EINVAL;

	img_sz = flash_size - HG_NAND_IMAGE_OFF - HG_NAND_TAIL_BBT_SIZE;
	rsvd_off = flash_size - HG_NAND_TAIL_BBT_SIZE;
	snprintf(mtdparts_kv, sizeof(mtdparts_kv),
		 "mtdparts=brcmnand.0:2097152(loader),%llu@2097152(image),%llu@%llu(rsvd)",
		 (unsigned long long)img_sz,
		 (unsigned long long)HG_NAND_TAIL_BBT_SIZE,
		 (unsigned long long)rsvd_off);

	memset(new_rec, 0, HG_UENV_RECORD_SIZE);
	dst = new_rec + 12U;

	while (src_pos < HG_UENV_DATA_SIZE && src[src_pos] != '\0') {
		size_t len = strnlen(src + src_pos, HG_UENV_DATA_SIZE - src_pos);

		if (len == HG_UENV_DATA_SIZE - src_pos)
			return -EINVAL;

		if (strncmp(src + src_pos, "mtdids=", 7) &&
		    strncmp(src + src_pos, "mtdparts=", 9)) {
			if (dst_pos + len + 2U >= HG_UENV_MAX_ACTIVE)
				return -ENOSPC;
			memcpy(dst + dst_pos, src + src_pos, len + 1U);
			dst_pos += len + 1U;
		}
		src_pos += len + 1U;
	}

	if (dst_pos + sizeof(mtdids_kv) + strlen(mtdparts_kv) + 2U >=
	    HG_UENV_MAX_ACTIVE)
		return -ENOSPC;

	memcpy(dst + dst_pos, mtdids_kv, sizeof(mtdids_kv));
	dst_pos += sizeof(mtdids_kv);
	memcpy(dst + dst_pos, mtdparts_kv, strlen(mtdparts_kv) + 1U);
	dst_pos += strlen(mtdparts_kv) + 1U;
	dst[dst_pos] = '\0';

	crc = crc32_no_comp(0xffffffffU, dst, HG_UENV_DATA_SIZE) ^ 0xffffffffU;
	put_unaligned_le32(HG_UENV_MAGIC, new_rec);
	put_unaligned_le32(HG_UENV_ENV_SIZE, new_rec + 4U);
	put_unaligned_le32(crc, new_rec + 8U);

	if (!hg_uenv_record_is_expanded(new_rec))
		return -EINVAL;
	if (new_crc_out)
		*new_crc_out = crc;
	return 0;
}

int hg5382a3_expand_to_253m(void (*service)(void))
{
	struct tewa_factory_info fac;
	struct mtd_info *master;
	u8 *loader = NULL, *peb5 = NULL, *peb2 = NULL;
	u8 *new_rec = NULL, *verify = NULL;
	u64 erase_end, off;
	u32 old_crc, new_crc = 0;
	unsigned int erased = 0, bad_skipped = 0;
	size_t retlen;
	int ret;

	if (hg5382a3_is_expanded())
		return 0;

	if (tewa_factory_read_info(&fac) || !fac.valid) {
		puts("Refusing 253 MiB expansion: valid static 'factory' UBI volume is required before erasing raw factory MTD.\n");
		return -EPERM;
	}

	master = bcm_whole_nand_mtd();
	if (IS_ERR(master))
		return PTR_ERR(master);

	if (master->erasesize != HG_PEB_SIZE ||
	    master->writesize != HG_PAGE_SIZE ||
	    master->size < HG_NAND_IMAGE_OFF + HG_NAND_IMAGE_MIN_EXP_SIZE +
			   HG_NAND_TAIL_BBT_SIZE) {
		puts("Unsupported NAND geometry for HG5382A3 253 MiB expansion.\n");
		ret = -EINVAL;
		goto out_put;
	}

	if (mtd_block_isbad(master, HG_PEB5_OFF) > 0 ||
	    mtd_block_isbad(master, HG_PEB2_OFF) > 0) {
		puts("Refusing 253 MiB expansion: loader PEB 2 or PEB 5 is marked bad.\n");
		ret = -EIO;
		goto out_put;
	}

	loader = malloc_cache_aligned(HG_NAND_LOADER_SIZE);
	peb5 = malloc_cache_aligned(HG_PEB_SIZE);
	peb2 = malloc_cache_aligned(HG_PEB_SIZE);
	new_rec = malloc_cache_aligned(HG_UENV_RECORD_SIZE);
	verify = malloc_cache_aligned(HG_PEB_SIZE);
	if (!loader || !peb5 || !peb2 || !new_rec || !verify) {
		ret = -ENOMEM;
		goto out_free;
	}

	for (off = 0; off < HG_NAND_LOADER_SIZE; off += master->erasesize) {
		if (service)
			service();
		if (mtd_block_isbad(master, off) > 0) {
			ret = -EIO;
			goto out_free;
		}
		retlen = 0;
		ret = mtd_read(master, off, master->erasesize, &retlen,
			       loader + off);
		if (ret == -EUCLEAN && retlen == master->erasesize)
			ret = 0;
		if (ret || retlen != master->erasesize) {
			ret = ret ? ret : -EIO;
			goto out_free;
		}
	}

	ret = hg_verify_loader_siblings(loader);
	if (ret)
		goto out_free;
	if (!hg_uenv_record_crc_ok(loader + HG_UENV0_OFF) ||
	    !hg_uenv_record_crc_ok(loader + HG_UENV1_OFF)) {
		puts("Loader uEnv copy 0 or copy 1 CRC invalid; aborting expansion.\n");
		ret = -EINVAL;
		goto out_free;
	}

	old_crc = get_unaligned_le32(loader + HG_UENV0_OFF + 8U);
	ret = hg_uenv_build_expanded(loader + HG_UENV0_OFF, master->size,
				     new_rec, &new_crc);
	if (ret) {
		printf("Failed to build expanded 3-part uEnv (%d).\n", ret);
		goto out_free;
	}

	memcpy(peb5, loader + HG_PEB5_OFF, HG_PEB_SIZE);
	memcpy(peb5 + HG_UENV1_REL_PEB5, new_rec, HG_UENV_RECORD_SIZE);
	memcpy(peb2, loader + HG_PEB2_OFF, HG_PEB_SIZE);
	memcpy(peb2, new_rec, HG_UENV_RECORD_SIZE);

	/* Strict RAM self-check: SPL/MCB bytes outside uEnv must stay identical. */
	if (memcmp(peb2 + HG_UENV_RECORD_SIZE,
		   loader + HG_PEB2_OFF + HG_UENV_RECORD_SIZE,
		   HG_PEB_SIZE - HG_UENV_RECORD_SIZE) ||
	    memcmp(peb5, loader + HG_PEB5_OFF, HG_UENV1_REL_PEB5) ||
	    memcmp(peb5 + HG_UENV1_REL_PEB5 + HG_UENV_RECORD_SIZE,
		   loader + HG_PEB5_OFF + HG_UENV1_REL_PEB5 + HG_UENV_RECORD_SIZE,
		   HG_PEB_SIZE - HG_UENV1_REL_PEB5 - HG_UENV_RECORD_SIZE)) {
		puts("Internal error: PEB 2/5 sibling region mismatch.\n");
		ret = -EINVAL;
		goto out_free;
	}

	/*
	 * Power-cut safe sequence:
	 *   1. Detach ubi0.
	 *   2. Erase stock ipg + raw factory [0x0a600000 .. flash_size - 1 MiB)
	 *      FIRST (while loader still says 164M, so an interruption boots cleanly).
	 *   3. Atomically update loader PEB 5 -> verify -> PEB 2 -> verify.
	 *   4. Refresh live MTD partitions to 253 MiB and re-attach ubi0.
	 */
	if (ubi_devices[0]) {
		ret = tewa_ubi_norm_err(ubi_detach());
		if (ret) {
			printf("Failed to detach UBI before expansion (%d).\n", ret);
			goto out_free;
		}
	}

	erase_end = master->size - HG_NAND_TAIL_BBT_SIZE;
	printf("Erasing stock ipg + raw factory [0x%llx..0x%llx) (%llu MiB)...\n",
	       (unsigned long long)HG_NAND_IPG_OFF,
	       (unsigned long long)erase_end,
	       (unsigned long long)((erase_end - HG_NAND_IPG_OFF) >> 20));

	for (off = HG_NAND_IPG_OFF; off < erase_end; off += master->erasesize) {
		struct erase_info ei;

		if (service)
			service();
		ret = mtd_block_isbad(master, off);
		if (ret < 0)
			goto out_reattach;
		if (ret > 0) {
			bad_skipped++;
			continue;
		}
		memset(&ei, 0, sizeof(ei));
		ei.mtd = master;
		ei.addr = off;
		ei.len = master->erasesize;
		ret = mtd_erase(master, &ei);
		if (ret) {
			printf("Erase failed at 0x%llx (%d); loader untouched.\n",
			       (unsigned long long)off, ret);
			goto out_reattach;
		}
		erased++;
		tewa_led_busy((size_t)(off - HG_NAND_IPG_OFF),
			      (size_t)(erase_end - HG_NAND_IPG_OFF));
	}
	printf("Erased %u PEBs (skipped %u bad blocks); committing 3-part 253 MiB mtdparts to loader PEB 5 -> PEB 2...\n",
	       erased, bad_skipped);

	ret = bcm_mtd_write_verify_peb(master, HG_PEB5_OFF, peb5, verify,
				       service);
	if (ret) {
		puts("Failed writing loader PEB 5; PEB 2 untouched.\n");
		goto out_reattach;
	}
	ret = bcm_mtd_write_verify_peb(master, HG_PEB2_OFF, peb2, verify,
				       service);
	if (ret) {
		puts("Failed writing loader PEB 2.\n");
		goto out_reattach;
	}

	printf("Loader uEnv expanded to 3-part 253 MiB mtdparts (CRC 0x%08x -> 0x%08x, PEB 5 & PEB 2 verified)!\n",
	       old_crc, new_crc);

	hg_expanded_cache = -1;
	ret = del_mtd_partitions(master);
	if (ret) {
		printf("Warning: del_mtd_partitions failed (%d); reboot to activate 253 MiB table.\n",
		       ret);
		ret = 0;
		goto out_reattach;
	}
	ret = add_mtd_partitions_of(master);
	if (ret) {
		printf("Warning: add_mtd_partitions_of failed (%d).\n", ret);
		goto out_free;
	}

out_reattach:
	put_mtd_device(master);
	master = NULL;
	if (!ret)
		ret = tewa_ubi_attach_image();
	else
		(void)tewa_ubi_attach_image();

out_free:
	free(verify);
	free(new_rec);
	free(peb2);
	free(peb5);
	free(loader);
out_put:
	if (master)
		put_mtd_device(master);
	return ret;
}

#ifdef CONFIG_OF_BOARD_SETUP
static int hg_fdt_ensure_ro_part(void *blob, int parts_node,
				 const char *node_name, const char *label,
				 u32 off, u32 sz)
{
	int child;
	fdt32_t reg[2] = { cpu_to_fdt32(off), cpu_to_fdt32(sz) };

	child = fdt_subnode_offset(blob, parts_node, node_name);
	if (child < 0) {
		child = fdt_add_subnode(blob, parts_node, node_name);
		if (child < 0)
			return child;
	}
	(void)fdt_setprop_string(blob, child, "label", label);
	(void)fdt_setprop(blob, child, "reg", reg, sizeof(reg));
	(void)fdt_setprop(blob, child, "read-only", NULL, 0);
	return 0;
}

int ft_board_setup(void *blob, struct bd_info *bd)
{
	struct mtd_info *master;
	u64 nand_size = 0x10000000ULL;
	bool expanded;
	int nand_node, parts_node, child;

	(void)bd;
	expanded = hg5382a3_is_expanded();
	master = bcm_whole_nand_mtd();
	if (!IS_ERR(master)) {
		if (master->size > HG_NAND_IMAGE_OFF + HG_NAND_TAIL_BBT_SIZE)
			nand_size = master->size;
		put_mtd_device(master);
	}

	if (!expanded)
		(void)fdt_increase_size(blob, 512);

	nand_node = fdt_node_offset_by_compatible(blob, -1, "brcm,nandcs");
	parts_node = (nand_node >= 0) ?
		     fdt_subnode_offset(blob, nand_node, "partitions") : -1;
	if (parts_node < 0)
		return 0;

	if (expanded) {
		u32 img_sz = (u32)(nand_size - HG_NAND_IMAGE_OFF -
				   HG_NAND_TAIL_BBT_SIZE);
		fdt32_t reg[2] = {
			cpu_to_fdt32((u32)HG_NAND_IMAGE_OFF),
			cpu_to_fdt32(img_sz),
		};

		fdt_for_each_subnode(child, blob, parts_node) {
			const char *lbl = fdt_getprop(blob, child, "label", NULL);

			if (lbl && !strcmp(lbl, TEWA_UBI_PART)) {
				(void)fdt_setprop(blob, child, "reg",
						  reg, sizeof(reg));
				break;
			}
		}
		printf("HG5382A3 FDT fixup: expanded %u MiB unified image (loader 3-part mtdparts verified)\n",
		       img_sz >> 20);
	} else {
		fdt32_t reg[2] = {
			cpu_to_fdt32((u32)HG_NAND_IMAGE_OFF),
			cpu_to_fdt32((u32)HG_NAND_IMAGE_STOCK_SIZE),
		};

		fdt_for_each_subnode(child, blob, parts_node) {
			const char *lbl = fdt_getprop(blob, child, "label", NULL);

			if (lbl && !strcmp(lbl, TEWA_UBI_PART)) {
				(void)fdt_setprop(blob, child, "reg",
						  reg, sizeof(reg));
				break;
			}
		}
		(void)hg_fdt_ensure_ro_part(blob, parts_node,
					    "partition@a600000", "ipg",
					    (u32)HG_NAND_IPG_OFF,
					    (u32)HG_NAND_IPG_SIZE);
		(void)hg_fdt_ensure_ro_part(blob, parts_node,
					    "partition@fd00000", "factory",
					    (u32)HG_NAND_FACTORY_OFF,
					    (u32)HG_NAND_FACTORY_SIZE);
		printf("HG5382A3 FDT fixup: stock-safe 164 MiB image + ipg + factory (loader 4-part mtdparts)\n");
	}

	return 0;
}
#endif /* CONFIG_OF_BOARD_SETUP */
#endif /* CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3 */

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
	    (!ubi_volume_exists("bootfs1") && !ubi_volume_exists("bootfs2"))
#ifndef CONFIG_BCM685XX_BOOTFS_DIRECT
	    || !ubi_volume_exists(bcm_vol_uboot())
#endif
	    ) {
#ifndef CONFIG_BCM685XX_BOOTFS_DIRECT
		printf("Refusing UBI rebuild: core FLD boot volumes (metadata1/2, bootfs1/2) or %s missing.\n",
		       bcm_vol_uboot());
#else
		puts("Refusing UBI rebuild: core FLD boot volumes (metadata1/2, bootfs1/2) missing.\n");
#endif
		return -EPERM;
	}

	puts("Starting BCM68560 FLD-safe UBI rebuild...\n");
	printf("Preserving core locked volumes: metadata1, metadata2, bootfs1, bootfs2, %s, %s, %s, %s.\n",
	       bcm_vol_uboot(), bcm_vol_mode(), bcm_vol_env(), bcm_vol_env_r());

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
		puts("Created empty static 'factory' volume (64 KiB); import factory.bin next.\n");
	} else {
		puts("Preserved existing 'factory' volume.\n");
	}

	/* Ensure boot mode targets custom U-Boot recovery/OpenWrt, not removed stock OS. */
	if (ubi_volume_exists(bcm_vol_mode()))
		(void)tewa_mode_write(TEWA_MODE_CUSTOM);
	if (bcm_env_get_boot_default() &&
	    !strcmp(bcm_env_get_boot_default(), "stock")) {
		bcm_env_set_boot_default("recovery");
		if (ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
	}

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (!hg5382a3_is_expanded()) {
		struct tewa_factory_info fac;

		if (!tewa_factory_read_info(&fac) && fac.valid) {
			puts("Valid 'factory' UBI volume present: expanding HG5382A3 image from 164 MiB to full 253 MiB...\n");
			ret = hg5382a3_expand_to_253m(service);
			if (ret) {
				printf("Warning: 253 MiB expansion failed (%d); router remains safely in 164 MiB mode.\n",
				       ret);
				return ret;
			}
			ubi = ubi_devices[0];
		} else {
			puts("HG5382A3: 'factory' UBI volume is not populated yet; keeping stock-safe 164 MiB layout so raw 'factory' MTD stays intact.\n");
			puts("Import 64 KiB factory.bin, then run UBI Rebuild again to expand to full 253 MiB.\n");
		}
	}
#endif

	printf("UBI rebuild complete: removed %d volume(s), available space = %llu bytes (~%llu MiB, %d PEBs).\n",
	       removed,
	       ubi ? (unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size : 0ULL,
	       ubi ? (((unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size) >> 20) : 0ULL,
	       ubi ? ubi->avail_pebs : 0);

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
	ulong addr = env_get_ulong("loadaddr", 16, BCM_DEFAULT_LOADADDR);
	phys_addr_t safe_end = min_t(phys_addr_t,
				     gd->ram_base + gd->ram_size,
				     gd->start_addr_sp);
	size_t used_bytes = 0;
	void *buf;
	int ret;

	/*
	 * Legacy migration seeds wrote loadaddr=0x01000000 (which overlaps
	 * KERNEL_LOADADDR=0x02000000 / PMC@0x04000000 for FIT > 16 MiB).
	 * Clamp FIT staging to BCM_DEFAULT_LOADADDR (0x08000000) when below
	 * the safe staging boundary.
	 */
	if (addr < BCM_MIN_SAFE_FIT_ADDR)
		addr = BCM_DEFAULT_LOADADDR;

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

#ifdef CONFIG_BCM685XX_BOOTFS_DIRECT
	/*
	 * Our U-Boot *is* the bootfs1 U-Boot now: there is no stock OEM U-Boot
	 * left to chain into (`sdk boot_img`), so returning to stock by cookie
	 * is impossible.  The user must restore the stock bootfs1 FIT and the
	 * stock rootfs volumes (whole-flash restore / per-volume restore).
	 */
	puts("Direct-bootfs1 build: OEM U-Boot is gone, so STOK handoff is unavailable.\n");
	puts("Restore the stock bootfs1 FIT + stock rootfs volumes (whole-flash or per-volume restore) instead.\n");
	return -EOPNOTSUPP;
#endif

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (!permanent) {
		puts("One-shot stock boot (ONCE) is not supported by HG5382A3 stock U-Boot (lacks mw); use stock-direct (STOK) instead.\n");
		return -EOPNOTSUPP;
	}
#endif

#if IS_ENABLED(CONFIG_CMD_UBI)
	if (!tewa_ubi_attach_image() &&
	    !ubi_volume_exists("rootfs1") && !ubi_volume_exists("rootfs2")) {
		puts("Stock rootfs1/rootfs2 volumes are absent (rebuilt UBI layout). Restore stock volumes before booting stock OS.\n");
		return -ENOENT;
	}
#endif

	ret = tewa_mode_write(mode);
	if (ret) {
		printf("Failed to write '%s' mode 0x%08x (%d).\n",
		       bcm_vol_mode(), mode, ret);
		return ret;
	}

	printf("Boot mode written to '%s': %s (0x%08x); resetting into stock firmware...\n",
	       bcm_vol_mode(),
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
	puts("Autoboot failed -> entering BCM685xx Web Recovery\n");
	tewa_run_recovery();
}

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
		printf("Reset button detected (GPIO82=%d, raw=0x%08x, latched=%d) -> entering BCM685xx Web Recovery\n",
		       (raw & BIT(TEWA_GPIO_BTN_RESET % 32)) ? 1 : 0,
		       raw, was_latched ? 1 : 0);
		tewa_led_apply(TEWA_LED_IDLE);
		return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}
	printf("Reset button (GPIO82): released (raw=0x%08x)\n",
	       tewa_reset_button_raw());

	/*
	 * 1b. Unified one-shot custom/OpenWrt trial guard (`TRY1` = 0x54525931):
	 * Distinct from `ONCE` (0x4f4e4345 = one-shot stock!). When set, re-arm
	 * `STOK` BEFORE booting OpenWrt so any crash/power-cycle returns safely
	 * to stock firmware without needing a serial console.
	 */
	{
		u32 trial_mode = 0;

		if (tewa_mode_read(&trial_mode) == 0 &&
		    trial_mode == BCM_MODE_TRIAL_ONCE) {
			printf("One-shot trial cookie TRY1 detected in '%s': re-arming STOK guard before boot...\n",
			       bcm_vol_mode());
			(void)tewa_mode_write(BCM_MODE_STOCK_PERM);
		}
	}

	/* 2. Consume one-shot boot override if set. */
	once = bcm_env_get_boot_once();
	if (once && *once) {
		strlcpy(target, once, sizeof(target));
		bcm_env_set_boot_once(NULL);
#if IS_ENABLED(CONFIG_CMD_UBI)
		if (!tewa_ubi_attach_image() &&
		    ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
#endif
		printf("One-shot boot target: %s\n", target);
	} else {
		const char *def = bcm_env_get_boot_default();

		strlcpy(target, (def && *def) ? def : "recovery",
			sizeof(target));
	}

	/* 3. Dispatch target with automatic fallback to Web Recovery. */
	if (!strcmp(target, "openwrt")) {
		ret = tewa_boot_openwrt();
		if (ret) {
			printf("OpenWrt boot failed (%d) -> entering Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(target, "stock")) {
		ret = tewa_boot_stock(false);
		if (ret) {
			printf("Stock boot handoff failed (%d) -> entering Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_boot, 1, 0, do_tewa_boot,
	   "BCM685xx OpenWrt / Web Recovery boot dispatcher",
	   "");

U_BOOT_CMD(tewa_boot, 1, 0, do_tewa_boot,
	   "alias for bcm_boot (legacy TEWA-1108V bootcmd compatibility)",
	   "");

static int do_tewa_recovery(struct cmd_tbl *cmdtp, int flag, int argc,
			    char *const argv[])
{
	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_recovery, 1, 0, do_tewa_recovery,
	   "start BCM685xx HTTP recovery service", "");

U_BOOT_CMD(tewa_recovery, 1, 0, do_tewa_recovery,
	   "alias for bcm_recovery (legacy compatibility)", "");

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
