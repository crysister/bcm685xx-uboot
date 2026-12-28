/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * TEWA-1108V (Broadcom BCM68560_B1) recovery, dual-boot, GPIO & UBI layout.
 */
#ifndef __TEWA_RECOVERY_H
#define __TEWA_RECOVERY_H

#include <linux/types.h>
#include <stdbool.h>
#include <stddef.h>

/* BCM6856 GPIO & Pinmux MMIO (0xff800500, mapped Device-nGnRnE) */
#define BCM6856_GPIO_BASE		0xff800500UL
#define BCM6856_GPIO_DIR(bank)		(BCM6856_GPIO_BASE + 0x00UL + 4UL * (bank))
#define BCM6856_GPIO_DATA(bank)		(BCM6856_GPIO_BASE + 0x20UL + 4UL * (bank))
#define BCM6856_PINMUX_TEST		(BCM6856_GPIO_BASE + 0x54UL)
#define BCM6856_PINMUX_DATA		(BCM6856_GPIO_BASE + 0x58UL)
#define BCM6856_PINMUX_CTRL		(BCM6856_GPIO_BASE + 0x5cUL)
#define BCM6856_PINMUX_MDIO5_FUNC	3U
#define BCM6856_PINMUX_GPIO_FUNC	4U
#define BCM6856_PINMUX_LOAD_CMD		0x21U

/*
 * Board-specific front-panel GPIOs.  Both supported boards are Broadcom
 * BCM68560_B1 / BCM6856 based and share MDIO5 (pins 60/61) and the Reset
 * button on GPIO 82 (gpio2 bit 18), but their front-panel LEDs differ.
 */
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
/* FiberHome HG5382A3: POWER=GPIO51, USB2=GPIO55; the rest are LED-controller bits */
#define TEWA_GPIO_LED_POWER		51U
#define TEWA_GPIO_LED_USB2		55U
#define TEWA_GPIO_YT8821_RST		13U	/* 2.5G RTL8221B reset */

/*
 * BCA LED controller @ 0xff800800 (BCM63138-compatible parallel LEDs).
 * Encoded in the tewa_led_*() "pin" namespace with TEWA_BCLED(bit).
 */
#define BCM6856_LED_BASE		0xff800800UL
#define BCM6856_LED_GLB_CTRL		(BCM6856_LED_BASE + 0x00UL)
#define BCM6856_LED_MASK		(BCM6856_LED_BASE + 0x04UL)
#define BCM6856_LED_HW_EN		(BCM6856_LED_BASE + 0x08UL)
#define BCM6856_LED_FLASH_RATE1		(BCM6856_LED_BASE + 0x10UL)
#define BCM6856_LED_BRIGHT1		(BCM6856_LED_BASE + 0x20UL)
#define BCM6856_LED_PAR_POL		(BCM6856_LED_BASE + 0xc0UL)
#define BCM6856_LED_SW_DATA		(BCM6856_LED_BASE + 0xb8UL)
#define BCM6856_LED_SER_POL		(BCM6856_LED_BASE + 0xc4UL)

#define TEWA_BCLED_SHIFT		16U
#define TEWA_BCLED(bit)			((1U << TEWA_BCLED_SHIFT) | (bit))
#define TEWA_IS_BCLED(id)			(((id) >> TEWA_BCLED_SHIFT) & 1U)
#define TEWA_BCLED_BIT(id)			((id) & 31U)

#define BCM6856_PINMUX_PER_LED_FUNC	2U

/* Front-panel parallel LEDs (active-low) */
#define HG5382A3_LED_LAN4		TEWA_BCLED(3)	/* pin 48 */
#define HG5382A3_LED_USB1		TEWA_BCLED(4)	/* pin 49 */
#define HG5382A3_LED_LAN3		TEWA_BCLED(5)	/* pin 50 */
#define HG5382A3_LED_LAN2		TEWA_BCLED(7)	/* pin 52 */
#define HG5382A3_LED_VOIP		TEWA_BCLED(8)	/* pin 53 */
#define HG5382A3_LED_LOS		TEWA_BCLED(11)	/* pin 56 (red) */
#define HG5382A3_LED_PON		TEWA_BCLED(12)	/* pin 57 */
#define HG5382A3_LED_WAN		TEWA_BCLED(14)	/* pin 59 INTERNET */

void hg5382a3_bca_leds_init(void);
#define TEWA_PIN_MDIO5_MDC		60U
#define TEWA_PIN_MDIO5_MDIO		61U
#define TEWA_GPIO_BTN_RESET		82U
#else
/* Verified TEWA-1108V front-panel LEDs (&gpio0), YT8821C RST, MDIO5, and Reset button (&gpio2 bit 18) */
#define TEWA_GPIO_LED_VOIP1		2U
#define TEWA_GPIO_LED_LOS		13U
#define TEWA_GPIO_LED_LAN5		14U
#define TEWA_GPIO_LED_WAN		15U
#define TEWA_GPIO_LED_POWER		16U
#define TEWA_GPIO_LED_PON		17U
#define TEWA_GPIO_YT8821_RST		23U
#define TEWA_PIN_MDIO5_MDC		60U
#define TEWA_PIN_MDIO5_MDIO		61U
#define TEWA_GPIO_BTN_RESET		82U
#endif

/*
 * UBI partition & custom volume conventions.
 *
 * Stock firmware occupies vol_id 0..18 ("apps", "metadata1/2", "bootfs1/2",
 * "rootfs1/2", "data", "bob", "frwk1/2"). Every custom volume MUST use
 * vol_id >= 20 so TPL ubispl and stock Linux gluebi MTD indices stay intact.
 *
 * The volume names are board-specific: the shared code base historically
 * used "tewa_*" names for the Tianyi TEWA-1108V.  For the FiberHome
 * HG5382A3 build the same volumes use "hg5382a3_*" names so that a unit
 * never mixes metadata with a TEWA-1108V image.
 */
#define TEWA_UBI_PART			"image"
#define TEWA_UBI_MIN_CUSTOM_VOL_ID	20

/* Board identity strings come from Kconfig so a board port only needs to
 * override a handful of string config symbols (see board/broadcom/bcmbca/Kconfig):
 *   CONFIG_BCM685XX_BOARD_NAME   - display name (banners/Web UI/JSON)
 *   CONFIG_BCM685XX_BOARD_PORTS  - port description
 *   CONFIG_BCM685XX_NAME_PREFIX  - prefix of volume/env/command names
 * The UBI volume IDs are fixed so the layout stays compatible.
 */
#define TEWA_VOL_UBOOT			CONFIG_BCM685XX_NAME_PREFIX "_uboot"
#define TEWA_VOL_UBOOT_ID		20
#define TEWA_VOL_MODE			CONFIG_BCM685XX_NAME_PREFIX "_mode"
#define TEWA_VOL_MODE_ID		21
#define TEWA_VOL_ENV			CONFIG_BCM685XX_NAME_PREFIX "_env"
#define TEWA_VOL_ENV_ID			22
#define TEWA_VOL_ENV_R			CONFIG_BCM685XX_NAME_PREFIX "_env_r"
#define TEWA_VOL_ENV_R_ID		23
#define TEWA_ENV_BOOT_DEFAULT		CONFIG_BCM685XX_NAME_PREFIX "_boot_default"
#define TEWA_ENV_BOOT_ONCE		CONFIG_BCM685XX_NAME_PREFIX "_boot_once"
#define TEWA_CMD_BOOT			CONFIG_BCM685XX_NAME_PREFIX "_boot"
#define TEWA_CMD_RECOVERY		CONFIG_BCM685XX_NAME_PREFIX "_recovery"
#define TEWA_BOARD_DISPLAY_NAME		CONFIG_BCM685XX_BOARD_NAME
#define TEWA_BOARD_PORTS_DESC		CONFIG_BCM685XX_BOARD_PORTS
#define TEWA_JSON_PREFIX		CONFIG_BCM685XX_NAME_PREFIX
#define TEWA_VOL_OWRT			"owrt"
#define TEWA_VOL_OWRT_ID		24
#define TEWA_VOL_ROOTFS_DATA		"rootfs_data"
#define TEWA_VOL_ROOTFS_DATA_ID		25
#define TEWA_ROOTFS_DATA_MIN_PEBS	8
#define TEWA_VOL_FACTORY		"factory"
#define TEWA_VOL_FACTORY_ID		26

/* 4-byte LE boot mode cookie stored at offset 0 of "tewa_mode" */
#define TEWA_MODE_CUSTOM		0x00000000U
#define TEWA_MODE_STOCK_ONCE		0x4f4e4345U	/* "ONCE" */
#define TEWA_MODE_STOCK_PERM		0x53544f4bU	/* "STOK" */

/* RAM upload & validation bounds */
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
/* HG5382A3 chain-loads this U-Boot at 0x06000000 from the stock U-Boot
 * (which itself runs at 0x01000000); keep FIT staging at 0x09000000 and
 * out of the way of OEM kernel/FIT/FDT areas. */
#define TEWA_DEFAULT_LOADADDR		0x0a000000UL
#else
#define TEWA_DEFAULT_LOADADDR		0x08000000UL
#endif
#define TEWA_UPLOAD_MIN_ADDR		0x01000000UL
#define TEWA_UPLOAD_MAX_SIZE		(128U * 1024U * 1024U)
#define TEWA_UBOOT_MIN_SIZE		(64U * 1024U)
#define TEWA_UBOOT_MAX_SIZE		1200000U

enum tewa_led_state {
	TEWA_LED_OFF = 0,
	TEWA_LED_IDLE,
	TEWA_LED_BUSY,
	TEWA_LED_DONE,
	TEWA_LED_FAILED,
};

/* Pinmux & GPIO/LED helpers */
void bcm6856_set_pinmux(unsigned int pin, unsigned int func);
void tewa_led_set(unsigned int gpio, bool on);
void tewa_led_boot_sweep(void);
void tewa_led_apply(enum tewa_led_state state);
void tewa_led_busy(size_t done, size_t total);
void tewa_led_poll(void);
u32 tewa_reset_button_raw(void);
bool tewa_reset_button_pressed(void);
bool tewa_reset_button_poll(void);
bool tewa_reset_button_latched(void);
void tewa_reset_button_clear_latch(void);

struct tewa_factory_info;

/* UBI protection, factory data, rebuild, boot mode & dual-boot operations */
bool tewa_is_core_locked_vol(const char *name);
bool tewa_is_protected_vol(const char *name);
int tewa_stock_vol_spec(const char *name, int *vol_id_out, bool *dynamic_out);
int tewa_ubi_attach_image(void);
int tewa_mode_read(u32 *mode_out);
int tewa_mode_write(u32 mode);
int tewa_init_persist_vols(void);
int tewa_factory_validate(const void *buf, size_t size,
			  struct tewa_factory_info *out);
int tewa_factory_read_info(struct tewa_factory_info *out);
int tewa_factory_flash(const void *data, size_t size, void (*service)(void));
int tewa_factory_apply_mac(void);
int tewa_rebuild_ubi(void (*service)(void));
int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void));
int tewa_boot_openwrt(void);
int tewa_boot_stock(bool permanent);
int tewa_run_recovery(void);

#endif /* __TEWA_RECOVERY_H */
