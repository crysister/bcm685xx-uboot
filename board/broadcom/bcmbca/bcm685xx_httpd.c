// SPDX-License-Identifier: GPL-2.0+
/*
 * TEWA-1108V board hooks for the lwIP HTTP management and recovery service.
 */

#include <command.h>
#include <env.h>
#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <memalign.h>
#include <net.h>
#include <net/httpd-board.h>
#include <stdio.h>
#include <ubi_uboot.h>
#include <version_string.h>
#include <asm/global_data.h>
#include <asm/unaligned.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"

DECLARE_GLOBAL_DATA_PTR;

#define TEWA_ARM64_IMAGE_MAGIC		0x644d5241U	/* "ARM\x64" */
#define TEWA_ARM64_B_MASK		0xfc000000U
#define TEWA_ARM64_B_OPCODE		0x14000000U
#define TEWA_VERIFY_CHUNK		0x10000U	/* 64 KiB */
#define TEWA_UBOOT_MIN_LEBS		10

static char tewa_job_op[32];
static char tewa_job_mode[24];
static char tewa_job_target[64];

static int tewa_ubi_norm_err(int ret)
{
	if (!ret)
		return 0;

	return ret > 0 ? -ret : ret;
}

static void tewa_http_led(enum httpd_led_state state)
{
	switch (state) {
	case HTTPD_LED_OFF:
		tewa_led_apply(TEWA_LED_OFF);
		break;
	case HTTPD_LED_BUSY:
		tewa_led_apply(TEWA_LED_BUSY);
		break;
	case HTTPD_LED_DONE:
		tewa_led_apply(TEWA_LED_DONE);
		break;
	case HTTPD_LED_FAILED:
		tewa_led_apply(TEWA_LED_FAILED);
		break;
	case HTTPD_LED_IDLE:
	default:
		tewa_led_apply(TEWA_LED_IDLE);
		break;
	}
}

static void tewa_http_led_busy(size_t done, size_t total)
{
	tewa_led_busy(done, total);
}

static void tewa_http_poll(void)
{
	tewa_led_poll();
}

static const char *tewa_mode_string(bool ubi_ready)
{
	u32 mode = 0;

	if (!ubi_ready || !ubi_volume_exists(TEWA_VOL_MODE))
		return "none";

	if (tewa_mode_read(&mode))
		return "none";

	if (mode == TEWA_MODE_STOCK_ONCE)
		return "stock-once";
	if (mode == TEWA_MODE_STOCK_PERM)
		return "stock-perm";

	return "custom";
}

static void tewa_http_info(struct http_json *json)
{
	struct ubi_device *ubi = ubi_devices[0];
	bool ubi_ready = ubi && ubi->mtd && !strcmp(ubi->mtd->name, TEWA_UBI_PART);
	u64 free_bytes = 0;
	bool owrt_present = false;
	size_t owrt_size = 0;
	bool rootfs_data_present = false;
	size_t rootfs_data_size = 0;
	bool uboot_present = false;
	size_t uboot_size = 0;
	bool env_present = false;
	bool stock_rootfs_present = false;
	bool stock_apps_present = false;
	bool stock_bob_present = false;
	bool stock_data_present = false;
	struct tewa_factory_info fac;
	const char *boot_default = env_get(TEWA_ENV_BOOT_DEFAULT);
	const char *boot_once = env_get(TEWA_ENV_BOOT_ONCE);

	memset(&fac, 0, sizeof(fac));

	if (ubi_ready) {
		if (ubi->avail_pebs > 0)
			free_bytes = (u64)ubi->avail_pebs * (u64)ubi->leb_size;

		if (ubi_volume_exists(TEWA_VOL_OWRT)) {
			owrt_present = true;
			if (ubi_volume_get_size(TEWA_VOL_OWRT, &owrt_size, NULL))
				owrt_size = 0;
		}
		if (ubi_volume_exists(TEWA_VOL_ROOTFS_DATA)) {
			rootfs_data_present = true;
			if (ubi_volume_get_size(TEWA_VOL_ROOTFS_DATA, NULL,
						&rootfs_data_size))
				rootfs_data_size = 0;
		}
		if (ubi_volume_exists(TEWA_VOL_UBOOT)) {
			uboot_present = true;
			if (ubi_volume_get_size(TEWA_VOL_UBOOT, &uboot_size, NULL))
				uboot_size = 0;
		}
		env_present = ubi_volume_exists(TEWA_VOL_ENV) &&
			      ubi_volume_exists(TEWA_VOL_ENV_R);
		stock_rootfs_present = ubi_volume_exists("rootfs2");
		stock_apps_present = ubi_volume_exists("apps");
		stock_bob_present = ubi_volume_exists("bob");
		stock_data_present = ubi_volume_exists("data");
		(void)tewa_factory_read_info(&fac);
	}

	json_printf(json, ",\"project_version\":");
	json_string(json, TEWA_BOARD_DISPLAY_NAME " U-Boot 2026.07");
	json_printf(json, ",\"build_commit\":");
	json_string(json, version_string);
	json_printf(json, ",\"ports\":");
	json_string(json, TEWA_BOARD_PORTS_DESC);
	json_printf(json, ",\"name_prefix\":");
	json_string(json, CONFIG_BCM685XX_NAME_PREFIX);
	json_printf(json, ",\"ubi_part\":");
	json_string(json, TEWA_UBI_PART);
	json_printf(json, ",\"ubi_free_bytes\":%llu",
		    (unsigned long long)free_bytes);
	json_printf(json, ",\"owrt_present\":%s,\"owrt_size\":%zu",
		    owrt_present ? "true" : "false", owrt_size);
	json_printf(json, ",\"rootfs_data_present\":%s,\"rootfs_data_size\":%zu",
		    rootfs_data_present ? "true" : "false", rootfs_data_size);
	json_printf(json, ",\"" TEWA_JSON_PREFIX "_uboot_present\":%s,\"" TEWA_JSON_PREFIX "_uboot_size\":%zu",
		    uboot_present ? "true" : "false", uboot_size);
	json_printf(json, ",\"" TEWA_JSON_PREFIX "_env_present\":%s",
		    env_present ? "true" : "false");
	json_printf(json, ",\"stock_rootfs_present\":%s,\"stock_apps_present\":%s",
		    stock_rootfs_present ? "true" : "false",
		    stock_apps_present ? "true" : "false");
	json_printf(json, ",\"stock_bob_present\":%s,\"stock_data_present\":%s",
		    stock_bob_present ? "true" : "false",
		    stock_data_present ? "true" : "false");
	json_printf(json, ",\"factory_present\":%s,\"factory_valid\":%s,\"factory_size\":%zu",
		    fac.present ? "true" : "false",
		    fac.valid ? "true" : "false", fac.size);
	json_printf(json, ",\"factory_mac\":");
	json_string(json, fac.has_mac ? fac.mac_str : "");
	json_printf(json, ",\"factory_gpon_sn\":");
	json_string(json, fac.gpon_sn);
	json_printf(json, ",\"factory_device_sn\":");
	json_string(json, fac.device_sn);
	json_printf(json, ",\"factory_board_id\":");
	json_string(json, fac.board_id);
	json_printf(json, ",\"factory_bob_chip\":");
	json_string(json, fac.bob_chiptype);
	json_printf(json, ",\"factory_bob_fcsn\":");
	json_string(json, fac.bob_fcsn);
	json_printf(json, ",\"factory_bosa_cal_len\":%u,\"factory_scratchpad_len\":%u",
		    fac.bosa_cal_len, fac.scratchpad_len);
	json_printf(json, ",\"" TEWA_JSON_PREFIX "_mode\":");
	json_string(json, tewa_mode_string(ubi_ready));
	json_printf(json, ",\"boot_default\":");
	json_string(json, (boot_default && *boot_default) ? boot_default : "recovery");
	json_printf(json, ",\"boot_once\":");
	json_string(json, boot_once ? boot_once : "");
}

static bool tewa_http_upload_allowed(const char *uri, int content_len)
{
	if (!strcmp(uri, "/api/upload-all-flash"))
		return false;
	if (!strcmp(uri, "/api/upload"))
		return content_len > 0 && content_len <= TEWA_UPLOAD_MAX_SIZE;

	return true;
}

static bool tewa_http_upload_safe(ulong addr, size_t size)
{
	phys_addr_t ram_end = gd->ram_base + gd->ram_size;
	phys_addr_t safe_end = min_t(phys_addr_t, ram_end, gd->start_addr_sp);
	phys_addr_t end = (phys_addr_t)addr + size;

	if (!size || end <= (phys_addr_t)addr)
		return false;

	return addr >= TEWA_UPLOAD_MIN_ADDR && end <= safe_end;
}

static int tewa_http_boot_upload(ulong addr, size_t size)
{
	const u8 *buf;
	ulong fdt;
	size_t n, i;

	if (!size || !tewa_http_upload_safe(addr, size))
		return -EINVAL;

	buf = map_sysmem(addr, size);
	if (fit_check_format(buf, size) == 0) {
		unmap_sysmem(buf);
		tewa_led_apply(TEWA_LED_OFF);
		eth_halt();
		return run_commandf("bootm 0x%lx", addr);
	}

	if (size >= 64 &&
	    get_unaligned_le32(buf + 0x38) == TEWA_ARM64_IMAGE_MAGIC) {
		unmap_sysmem(buf);
		fdt = env_get_ulong("fdtaddr", 16, 0);
		if (!fdt)
			fdt = env_get_ulong("fdtcontroladdr", 16, 0);
		if (!fdt && gd->fdt_blob)
			fdt = (ulong)map_to_sysmem(gd->fdt_blob);
		if (!fdt) {
			puts("No FDT address available for ARM64 booti.\n");
			return -EINVAL;
		}
		tewa_led_apply(TEWA_LED_OFF);
		eth_halt();
		return run_commandf("booti 0x%lx - 0x%lx", addr, fdt);
	}

	n = min_t(size_t, size, 16);
	printf("Uploaded image (%zu bytes) is not a FIT or ARM64 Image.\nFirst %zu bytes:",
	       size, n);
	for (i = 0; i < n; i++)
		printf(" %02x", buf[i]);
	printf("\n");
	unmap_sysmem(buf);

	return -EINVAL;
}

static int tewa_volume_verify(const char *name, const void *data, size_t length,
			      void (*service)(void))
{
	unsigned char *check = malloc_cache_aligned(TEWA_VERIFY_CHUNK);
	const unsigned char *input = data;
	size_t off, chunk;
	int ret = 0;

	if (!check)
		return -ENOMEM;

	for (off = 0; off < length; off += chunk) {
		chunk = min_t(size_t, TEWA_VERIFY_CHUNK, length - off);
		ret = ubi_volume_read_quiet((char *)name, (char *)check,
					    off, chunk);
		if (ret) {
			ret = tewa_ubi_norm_err(ret);
			break;
		}
		if (memcmp(check, input + off, chunk)) {
			ret = -EIO;
			break;
		}
		tewa_led_busy(off + chunk, length);
		if (service)
			service();
	}

	free(check);
	return ret;
}

static int tewa_ensure_rootfs_data(struct ubi_device *ubi)
{
	int vol_id, pebs, ret;
	int64_t bytes;

	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (ubi_volume_exists(TEWA_VOL_ROOTFS_DATA)) {
		size_t rsvd = 0;

		(void)ubi_volume_get_size(TEWA_VOL_ROOTFS_DATA, NULL, &rsvd);
		printf("Preserved existing '%s' overlay volume (%zu bytes).\n",
		       TEWA_VOL_ROOTFS_DATA, rsvd);
		return 0;
	}

	pebs = ubi->avail_pebs;
	if (pebs < TEWA_ROOTFS_DATA_MIN_PEBS) {
		printf("Warning: only %d free PEB(s) left; skipping auto-creation of '%s' (need >= %d).\n",
		       pebs, TEWA_VOL_ROOTFS_DATA, TEWA_ROOTFS_DATA_MIN_PEBS);
		return 0;
	}

	if (TEWA_VOL_ROOTFS_DATA_ID < ubi->vtbl_slots &&
	    !ubi->volumes[TEWA_VOL_ROOTFS_DATA_ID]) {
		vol_id = TEWA_VOL_ROOTFS_DATA_ID;
	} else {
		vol_id = ubi_find_free_vol_id(TEWA_VOL_ROOTFS_DATA_ID);
		if (vol_id < 0)
			vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0)
			return -ENOSPC;
	}

	bytes = (int64_t)pebs * (int64_t)ubi->leb_size;
	ret = tewa_ubi_norm_err(ubi_volume_create_id(TEWA_VOL_ROOTFS_DATA,
						     bytes, true, vol_id));
	if (ret) {
		printf("Warning: failed to create '%s' overlay volume (%d).\n",
		       TEWA_VOL_ROOTFS_DATA, ret);
		return ret;
	}

	printf("Created dynamic '%s' overlay volume (vol_id=%d, %lld bytes, ~%lld MiB, %d PEBs).\n",
	       TEWA_VOL_ROOTFS_DATA, vol_id, (long long)bytes,
	       (long long)(bytes >> 20), pebs);
	return 0;
}

static int tewa_http_install_system(ulong addr, size_t size,
				    void (*service)(void))
{
	static const char staging[] = TEWA_VOL_OWRT ".new";
	struct ubi_device *ubi;
	const void *data;
	size_t old_rsvd_bytes = 0, data_rsvd_bytes = 0;
	int need_pebs, old_pebs = 0, data_pebs = 0, vol_id, ret;

	if (!size || !tewa_http_upload_safe(addr, size))
		return -EINVAL;

	data = map_sysmem(addr, size);
	if (fit_check_format(data, size)) {
		puts("Uploaded image is not a valid FIT firmware.\n");
		unmap_sysmem(data);
		return -EINVAL;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		goto out_unmap;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode) {
		ret = -EROFS;
		goto out_unmap;
	}

	if (ubi_volume_exists(staging)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(staging));
		if (ret)
			goto out_unmap;
	}

	need_pebs = DIV_ROUND_UP(size, (size_t)ubi->leb_size);
	if (ubi_volume_exists(TEWA_VOL_OWRT) &&
	    !ubi_volume_get_size(TEWA_VOL_OWRT, NULL, &old_rsvd_bytes))
		old_pebs = DIV_ROUND_UP(old_rsvd_bytes, (size_t)ubi->leb_size);
	if (ubi_volume_exists(TEWA_VOL_ROOTFS_DATA) &&
	    !ubi_volume_get_size(TEWA_VOL_ROOTFS_DATA, NULL, &data_rsvd_bytes))
		data_pebs = DIV_ROUND_UP(data_rsvd_bytes, (size_t)ubi->leb_size);

	if (ubi->avail_pebs < need_pebs) {
		if (ubi->avail_pebs + old_pebs >= need_pebs) {
			printf("Removing existing '%s' first to free %d PEBs...\n",
			       TEWA_VOL_OWRT, old_pebs);
			ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_OWRT));
			if (ret)
				goto out_unmap;
		} else if (data_pebs > 0 &&
			   ubi->avail_pebs + old_pebs + data_pebs >=
			   need_pebs + TEWA_ROOTFS_DATA_MIN_PEBS) {
			printf("Removing existing '%s' (%d PEBs) to fit larger firmware (%d PEBs); "
			       "'%s' will be recreated automatically with remaining space.\n",
			       TEWA_VOL_ROOTFS_DATA, data_pebs, need_pebs,
			       TEWA_VOL_ROOTFS_DATA);
			ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_ROOTFS_DATA));
			if (ret)
				goto out_unmap;
			if (ubi->avail_pebs < need_pebs && old_pebs > 0) {
				printf("Removing existing '%s' first to free %d PEBs...\n",
				       TEWA_VOL_OWRT, old_pebs);
				ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_OWRT));
				if (ret)
					goto out_unmap;
			}
		} else {
			printf("Insufficient UBI space: need %d PEBs (%zu bytes), "
			       "have %d free (+%d in '%s', +%d in '%s').\n",
			       need_pebs, size, ubi->avail_pebs, old_pebs,
			       TEWA_VOL_OWRT, data_pebs, TEWA_VOL_ROOTFS_DATA);
			ret = -ENOSPC;
			goto out_unmap;
		}
		if (ubi->avail_pebs < need_pebs) {
			ret = -ENOSPC;
			goto out_unmap;
		}
	}

	vol_id = ubi_find_free_vol_id(TEWA_VOL_OWRT_ID);
	if (vol_id < 0)
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
	if (vol_id < 0) {
		ret = -ENOSPC;
		goto out_unmap;
	}

	ret = tewa_ubi_norm_err(ubi_volume_create_id(staging, (int64_t)size,
						     true, vol_id));
	if (ret)
		goto out_unmap;

	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)staging, (void *)data,
						 0, size));
	if (ret) {
		printf("Writing '%s' failed (%d).\n", staging, ret);
		ubi_volume_remove(staging);
		goto out_unmap;
	}

	if (service)
		service();

	ret = tewa_volume_verify(staging, data, size, service);
	if (ret) {
		printf("Readback verification of '%s' failed (%d).\n",
		       staging, ret);
		ubi_volume_remove(staging);
		goto out_unmap;
	}

	if (ubi_volume_exists(TEWA_VOL_OWRT)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_OWRT));
		if (ret) {
			printf("Removing old '%s' failed (%d); verified image stays in '%s'.\n",
			       TEWA_VOL_OWRT, ret, staging);
			goto out_unmap;
		}
	}

	ret = tewa_ubi_norm_err(ubi_volume_rename(staging, TEWA_VOL_OWRT));
	if (ret) {
		printf("Renaming '%s' to '%s' failed (%d); verified image stays in '%s'.\n",
		       staging, TEWA_VOL_OWRT, ret, staging);
		goto out_unmap;
	}

	printf("Installed OpenWrt FIT to '%s' (vol_id=%d, %zu bytes, verified).\n",
	       TEWA_VOL_OWRT, vol_id, size);

	/* Ensure dynamic 'rootfs_data' exists so OpenWrt mounts persistent UBIFS /overlay on first boot. */
	(void)tewa_ensure_rootfs_data(ubi);

out_unmap:
	unmap_sysmem(data);
	return ret;
}

static bool tewa_mem_contains(const u8 *haystack, size_t hlen,
			      const char *needle)
{
	size_t nlen = strlen(needle);
	size_t i;

	if (!nlen || nlen > hlen)
		return false;

	for (i = 0; i <= hlen - nlen; i++) {
		if (haystack[i] == (u8)needle[0] &&
		    !memcmp(haystack + i, needle, nlen))
			return true;
	}

	return false;
}

static int tewa_http_install_loader(ulong addr, size_t size, bool bl2,
				    void (*service)(void))
{
	static const char staging[] = TEWA_VOL_UBOOT ".new";
	struct ubi_device *ubi;
	const u8 *data;
	size_t old_rsvd_bytes = 0;
	int64_t vol_size;
	int need_pebs, old_pebs = 0, vol_id, ret;
	u32 insn0;

	if (bl2) {
		puts("Primary loader / BL2 update is prohibited on FLD-secure " TEWA_BOARD_DISPLAY_NAME ".\n");
		return -EPERM;
	}

	if (size < TEWA_UBOOT_MIN_SIZE || size > TEWA_UBOOT_MAX_SIZE ||
	    !tewa_http_upload_safe(addr, size)) {
		printf("Invalid u-boot.bin size (%zu bytes; expected %u..%u).\n",
		       size, TEWA_UBOOT_MIN_SIZE, TEWA_UBOOT_MAX_SIZE);
		return -EINVAL;
	}

	data = map_sysmem(addr, size);
	insn0 = get_unaligned_le32(data);
	if ((insn0 & TEWA_ARM64_B_MASK) != TEWA_ARM64_B_OPCODE) {
		printf("Invalid u-boot.bin: first word 0x%08x is not an ARM64 B instruction.\n",
		       insn0);
		ret = -EINVAL;
		goto out_unmap;
	}

	if (!tewa_mem_contains(data, size, "U-Boot ")) {
		puts("Invalid u-boot.bin: missing \"U-Boot \" banner string.\n");
		ret = -EINVAL;
		goto out_unmap;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		goto out_unmap;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode) {
		ret = -EROFS;
		goto out_unmap;
	}

	if (ubi_volume_exists(staging)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(staging));
		if (ret)
			goto out_unmap;
	}

	need_pebs = DIV_ROUND_UP(size, (size_t)ubi->leb_size);
	if (ubi_volume_exists(TEWA_VOL_UBOOT) &&
	    !ubi_volume_get_size(TEWA_VOL_UBOOT, NULL, &old_rsvd_bytes))
		old_pebs = DIV_ROUND_UP(old_rsvd_bytes, (size_t)ubi->leb_size);

	if (ubi->avail_pebs < need_pebs) {
		if (ubi->avail_pebs + old_pebs < need_pebs) {
			printf("Insufficient UBI space for '%s': need %d PEBs, have %d free.\n",
			       TEWA_VOL_UBOOT, need_pebs, ubi->avail_pebs);
			ret = -ENOSPC;
			goto out_unmap;
		}
		ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_UBOOT));
		if (ret)
			goto out_unmap;
		if (ubi->avail_pebs < need_pebs) {
			ret = -ENOSPC;
			goto out_unmap;
		}
	}

	/* Prefer fixed vol_id 20 when free; otherwise allocate >= 25 (always >= 20). */
	if (TEWA_VOL_UBOOT_ID < ubi->vtbl_slots &&
	    !ubi->volumes[TEWA_VOL_UBOOT_ID]) {
		vol_id = TEWA_VOL_UBOOT_ID;
	} else {
		vol_id = ubi_find_free_vol_id(25);
		if (vol_id < 0)
			vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0) {
			ret = -ENOSPC;
			goto out_unmap;
		}
	}

	vol_size = (int64_t)size;
	if (ubi->avail_pebs >= TEWA_UBOOT_MIN_LEBS &&
	    (int64_t)TEWA_UBOOT_MIN_LEBS * ubi->leb_size > vol_size)
		vol_size = (int64_t)TEWA_UBOOT_MIN_LEBS * ubi->leb_size;

	/* Static UBI volume: exact used_bytes + automatic UBI CRC32 check. */
	ret = tewa_ubi_norm_err(ubi_volume_create_id(staging, vol_size,
						     false, vol_id));
	if (ret)
		goto out_unmap;

	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)staging, (void *)data,
						 0, size));
	if (ret) {
		printf("Writing '%s' failed (%d).\n", staging, ret);
		ubi_volume_remove(staging);
		goto out_unmap;
	}

	if (service)
		service();

	ret = tewa_volume_verify(staging, data, size, service);
	if (ret) {
		printf("Readback verification of '%s' failed (%d).\n",
		       staging, ret);
		ubi_volume_remove(staging);
		goto out_unmap;
	}

	if (ubi_volume_exists(TEWA_VOL_UBOOT)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_UBOOT));
		if (ret) {
			printf("Removing old '%s' failed (%d); verified loader stays in '%s'.\n",
			       TEWA_VOL_UBOOT, ret, staging);
			goto out_unmap;
		}
	}

	ret = tewa_ubi_norm_err(ubi_volume_rename(staging, TEWA_VOL_UBOOT));
	if (ret) {
		printf("Renaming '%s' to '%s' failed (%d); verified loader stays in '%s'.\n",
		       staging, TEWA_VOL_UBOOT, ret, staging);
		goto out_unmap;
	}

	printf("Updated '%s' static volume (vol_id=%d, %zu bytes, verified).\n",
	       TEWA_VOL_UBOOT, vol_id, size);

out_unmap:
	unmap_sysmem(data);
	return ret;
}

static bool tewa_boot_mode_valid(const char *mode, bool allow_direct,
				 bool allow_empty)
{
	if (!mode)
		return false;
	if (!*mode)
		return allow_empty;
	if (!strcmp(mode, "openwrt") || !strcmp(mode, "stock") ||
	    !strcmp(mode, "recovery"))
		return true;
	if (allow_direct && !strcmp(mode, "stock-direct"))
		return true;

	return false;
}

static int tewa_http_job_parse(struct http_json_request *request,
			       const char *operation, bool upload_ready)
{
	char kind[16], target[64];

	(void)upload_ready;

	/* Block whole-chip destructive operations that could harm FLD loader. */
	if (!strcmp(operation, "nand-scrub") ||
	    !strcmp(operation, "flash-all"))
		return -EPERM;

	/* Guard raw storage writes against stock UBI volumes and loader MTD. */
	if (!strcmp(operation, "write")) {
		if (!json_text(request, "kind", kind, sizeof(kind)) &&
		    !json_text(request, "target", target, sizeof(target))) {
			if (!strcmp(kind, "ubi") &&
			    tewa_is_protected_vol(target))
				return -EPERM;
			if (!strcmp(kind, "mtd") && !strcmp(target, "loader"))
				return -EPERM;
		}
		return 1;
	}

	if (!strcmp(operation, "boot-openwrt") ||
	    !strcmp(operation, "boot-production") ||
	    !strcmp(operation, "boot-stock-once") ||
	    !strcmp(operation, "init-persist-vols")) {
		strlcpy(tewa_job_op, operation, sizeof(tewa_job_op));
		tewa_job_mode[0] = '\0';
		return 0;
	}

	if (!strcmp(operation, "set-boot-mode")) {
		if (json_text(request, "mode", tewa_job_mode,
			      sizeof(tewa_job_mode)) ||
		    !tewa_boot_mode_valid(tewa_job_mode, true, false))
			return -EINVAL;
		strlcpy(tewa_job_op, operation, sizeof(tewa_job_op));
		return 0;
	}

	if (!strcmp(operation, "set-boot-once")) {
		if (json_text(request, "mode", tewa_job_mode,
			      sizeof(tewa_job_mode)) ||
		    !tewa_boot_mode_valid(tewa_job_mode, false, true))
			return -EINVAL;
		strlcpy(tewa_job_op, operation, sizeof(tewa_job_op));
		return 0;
	}

	if (!strcmp(operation, "flash-factory")) {
		if (!upload_ready)
			return -EINVAL;
		strlcpy(tewa_job_op, operation, sizeof(tewa_job_op));
		tewa_job_target[0] = '\0';
		return 0;
	}

	if (!strcmp(operation, "restore-stock-vol")) {
		if (!upload_ready)
			return -EINVAL;
		if (json_text(request, "target", tewa_job_target,
			      sizeof(tewa_job_target)) ||
		    tewa_stock_vol_spec(tewa_job_target, NULL, NULL))
			return -EINVAL;
		strlcpy(tewa_job_op, operation, sizeof(tewa_job_op));
		return 0;
	}

	return 1;
}

static int tewa_http_job_run(ulong addr, size_t size, void (*service)(void))
{
	int ret = -EINVAL;

	if (!strcmp(tewa_job_op, "flash-factory")) {
		void *data;

		if (!size || !tewa_http_upload_safe(addr, size))
			return -EINVAL;
		tewa_led_apply(TEWA_LED_BUSY);
		data = map_sysmem(addr, size);
		ret = tewa_factory_flash(data, size, service);
		unmap_sysmem(data);
		tewa_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(tewa_job_op, "restore-stock-vol")) {
		void *data;

		if (!size || !tewa_http_upload_safe(addr, size))
			return -EINVAL;
		tewa_led_apply(TEWA_LED_BUSY);
		data = map_sysmem(addr, size);
		ret = tewa_restore_stock_vol(tewa_job_target, data, size,
					     service);
		unmap_sysmem(data);
		tewa_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(tewa_job_op, "boot-openwrt") ||
	    !strcmp(tewa_job_op, "boot-production")) {
		ret = tewa_boot_openwrt();
		if (ret)
			tewa_led_apply(TEWA_LED_FAILED);
		return ret;
	}

	if (!strcmp(tewa_job_op, "boot-stock-once")) {
		tewa_led_apply(TEWA_LED_BUSY);
		ret = tewa_boot_stock(false);
		if (ret)
			tewa_led_apply(TEWA_LED_FAILED);
		return ret;
	}

	if (!strcmp(tewa_job_op, "init-persist-vols")) {
		tewa_led_apply(TEWA_LED_BUSY);
		ret = tewa_init_persist_vols();
		tewa_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(tewa_job_op, "set-boot-mode")) {
		tewa_led_apply(TEWA_LED_BUSY);
		if (!strcmp(tewa_job_mode, "stock-direct")) {
			ret = tewa_mode_write(TEWA_MODE_STOCK_PERM);
			if (!ret) {
				env_set(TEWA_ENV_BOOT_DEFAULT, "stock");
				if (ubi_volume_exists(TEWA_VOL_ENV) &&
				    ubi_volume_exists(TEWA_VOL_ENV_R))
					(void)env_save();
				printf("Boot mode set to stock-direct (%s=STOK, %s=stock).\n", TEWA_VOL_MODE, TEWA_ENV_BOOT_DEFAULT);
			}
		} else {
			if (!tewa_ubi_attach_image() &&
			    ubi_volume_exists(TEWA_VOL_MODE)) {
				ret = tewa_mode_write(TEWA_MODE_CUSTOM);
				if (ret) {
					tewa_led_apply(TEWA_LED_FAILED);
					return ret;
				}
			}
			env_set(TEWA_ENV_BOOT_DEFAULT, tewa_job_mode);
			if (!tewa_ubi_attach_image() &&
			    ubi_volume_exists(TEWA_VOL_ENV) &&
			    ubi_volume_exists(TEWA_VOL_ENV_R)) {
				if (env_save()) {
					printf("Failed to save %s to UBI env.\n", TEWA_ENV_BOOT_DEFAULT);
					ret = -EIO;
				} else {
					printf("Default boot mode saved: %s (%s=custom).\n",
					       tewa_job_mode, TEWA_VOL_MODE);
					ret = 0;
				}
			} else {
				printf("Default boot mode set to '%s' in RAM; initialize persistent volumes to save across reboot.\n",
				       tewa_job_mode);
				ret = -ENOENT;
			}
		}
		tewa_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(tewa_job_op, "set-boot-once")) {
		tewa_led_apply(TEWA_LED_BUSY);
		env_set(TEWA_ENV_BOOT_ONCE,
			tewa_job_mode[0] ? tewa_job_mode : NULL);
		if (!tewa_ubi_attach_image() &&
		    ubi_volume_exists(TEWA_VOL_ENV) &&
		    ubi_volume_exists(TEWA_VOL_ENV_R)) {
			if (env_save()) {
				printf("Failed to save %s to UBI env.\n", TEWA_ENV_BOOT_ONCE);
				ret = -EIO;
			} else {
				printf("One-shot boot override saved: %s.\n",
				       tewa_job_mode[0] ? tewa_job_mode : "(cleared)");
				ret = 0;
			}
		} else {
			printf("One-shot boot override set in RAM (%s); initialize persistent volumes to save across reboot.\n",
			       tewa_job_mode[0] ? tewa_job_mode : "(cleared)");
			ret = -ENOENT;
		}
		tewa_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	return -EINVAL;
}

static int tewa_http_set_bootcmd(void)
{
	env_set("bootcmd", TEWA_CMD_BOOT);
	env_set("ipaddr", "192.168.1.1");
	env_set("netmask", "255.255.255.0");
	env_set("httpd_dhcp", "1");
#if defined(CONFIG_TARGET_FIBERHOME_HG5382A3)
	env_set("loadaddr", "0x09000000");
#else
	env_set("loadaddr", "0x08000000");
#endif

	if (!tewa_ubi_attach_image() &&
	    ubi_volume_exists(TEWA_VOL_ENV) &&
	    ubi_volume_exists(TEWA_VOL_ENV_R)) {
		if (env_save()) {
			puts("Warning: failed to save environment to UBI.\n");
			return -EIO;
		}
		puts("Default bootcmd and recovery settings saved to UBI.\n");
	} else {
		puts("Default bootcmd and recovery settings applied in RAM (env volume not initialized yet).\n");
	}

	return 0;
}

static bool tewa_ubi_name_ok(const char *name)
{
	return name && name[0] && strlen(name) < 32;
}

static int tewa_http_ubi_create(const char *name, u64 size, bool dynamic)
{
	struct ubi_device *ubi = ubi_devices[0];
	int vol_id = -1;

	if (!tewa_ubi_name_ok(name))
		return -EINVAL;
	if (tewa_is_protected_vol(name)) {
		printf("Refusing to create protected stock volume name '%s'.\n",
		       name);
		return -EPERM;
	}
	if (!ubi)
		return -ENODEV;
	if (ubi->ro_mode)
		return -EROFS;
	if (ubi_volume_exists(name))
		return -EEXIST;

	if (!strcmp(name, TEWA_VOL_UBOOT))
		vol_id = TEWA_VOL_UBOOT_ID;
	else if (!strcmp(name, TEWA_VOL_MODE))
		vol_id = TEWA_VOL_MODE_ID;
	else if (!strcmp(name, TEWA_VOL_ENV))
		vol_id = TEWA_VOL_ENV_ID;
	else if (!strcmp(name, TEWA_VOL_ENV_R))
		vol_id = TEWA_VOL_ENV_R_ID;
	else if (!strcmp(name, TEWA_VOL_OWRT))
		vol_id = TEWA_VOL_OWRT_ID;
	else if (!strcmp(name, TEWA_VOL_ROOTFS_DATA))
		vol_id = TEWA_VOL_ROOTFS_DATA_ID;
	else if (!strcmp(name, TEWA_VOL_FACTORY))
		vol_id = TEWA_VOL_FACTORY_ID;

	if (vol_id < TEWA_UBI_MIN_CUSTOM_VOL_ID ||
	    vol_id >= ubi->vtbl_slots || ubi->volumes[vol_id])
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
	if (vol_id < 0)
		return -ENOSPC;

	return tewa_ubi_norm_err(ubi_volume_create_id(name, (int64_t)size,
						      dynamic, vol_id));
}

static int tewa_http_ubi_remove(const char *name)
{
	if (!tewa_ubi_name_ok(name))
		return -EINVAL;
	if (tewa_is_protected_vol(name)) {
		printf("Refusing to remove protected stock UBI volume '%s'.\n",
		       name);
		return -EPERM;
	}
	if (!ubi_devices[0])
		return -ENODEV;
	if (!ubi_volume_exists(name))
		return -ENOENT;

	return tewa_ubi_norm_err(ubi_volume_remove(name));
}

static int tewa_http_ubi_rename(const char *old_name, const char *new_name)
{
	if (!tewa_ubi_name_ok(old_name) || !tewa_ubi_name_ok(new_name))
		return -EINVAL;
	if (tewa_is_protected_vol(old_name) ||
	    tewa_is_protected_vol(new_name)) {
		puts("Refusing to rename protected stock UBI volume.\n");
		return -EPERM;
	}
	if (!ubi_devices[0])
		return -ENODEV;
	if (!ubi_volume_exists(old_name))
		return -ENOENT;
	if (ubi_volume_exists(new_name))
		return -EEXIST;

	return tewa_ubi_norm_err(ubi_volume_rename(old_name, new_name));
}

static int tewa_http_ubi_attach(const char *mtd_name)
{
	if (!mtd_name || strcmp(mtd_name, TEWA_UBI_PART)) {
		printf("Only MTD partition '%s' may be attached as UBI.\n",
		       TEWA_UBI_PART);
		return -EPERM;
	}

	return tewa_ubi_attach_image();
}

static int tewa_http_ubi_detach(void)
{
	return tewa_ubi_norm_err(ubi_detach());
}

const struct httpd_board_ops *httpd_board_ops(void)
{
	static const struct httpd_board_ops ops = {
		.ubi_partition	= TEWA_UBI_PART,
		.led		= tewa_http_led,
		.led_busy	= tewa_http_led_busy,
		.poll		= tewa_http_poll,
		.info		= tewa_http_info,
		.upload_allowed	= tewa_http_upload_allowed,
		.upload_safe	= tewa_http_upload_safe,
		.job_parse	= tewa_http_job_parse,
		.job_run	= tewa_http_job_run,
		.boot_upload	= tewa_http_boot_upload,
		.install_loader	= tewa_http_install_loader,
		.install_system	= tewa_http_install_system,
		.rebuild_ubi	= tewa_rebuild_ubi,
		.set_bootcmd	= tewa_http_set_bootcmd,
		.ubi_create	= tewa_http_ubi_create,
		.ubi_remove	= tewa_http_ubi_remove,
		.ubi_rename	= tewa_http_ubi_rename,
		.ubi_attach	= tewa_http_ubi_attach,
		.ubi_detach	= tewa_http_ubi_detach,
	};

	/* Silence -Wunused-function for header-defined helper in httpd-json.h */
	(void)json_uint;

	return &ops;
}
