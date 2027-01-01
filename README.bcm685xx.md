<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
> 🌐 Language: **English** | [简体中文](README.bcm685xx.zh-CN.md)

# bcm685xx-uboot — U-Boot 2026.07 for Broadcom BCM685xx

Custom second-stage U-Boot 2026.07 tree for **Broadcom BCM685xx** optical
gateways with unified single-OS big-partition OpenWrt layout, Web Recovery
(`192.168.1.1`), and **return-to-stock via backup restore** (without wasting
scarce NAND space on dual-boot stock images).

## Supported Boards

| Board | SoC | Defconfig(s) | DTS | Load Address / Mode | Ethernet Backend |
|---|---|---|---|---|---|
| **Tianyi TEWA-1108V** | `BCM68560_B1` | `tewa_1108v_defconfig` | `tewa-1108v.dts` | ARM64 PIE (`TEXT_BASE=0x06000000`, also runs at legacy `0x01000000`) | `bcm685xx_eth_hw.c` (UNIMAC + runtime-detected 2.5G `YT8821C`/`RTL8221B` + 3×1G EGPHY) |
| **FiberHome HG5382A3** (`968560REF`) | `BCM68560_B1` | `fiberhome_hg5382a3_defconfig` | `hg5382a3.dts` | ARM64 PIE (`TEXT_BASE=0x06000000`) | `bcm685xx_eth_hw.c` (UNIMAC + 2.5G `RTL8221B` w/ GPIO 13 reset & PHY LED0 + 3×1G EGPHY) |
| **Sony NSD-G3000T** (`968580XREF`) | `BCM68580_B0` | `sony_g3000t_defconfig` (`0x01000000` `cferam`), `sony_g3000t_vmlinux_defconfig` (`0x00080000` CFE `vmlinux.lz`) | `sony-g3000t.dts` | Fixed (`0x01000000` / `0x00080000`) | **100% pure-source zero-blob** `bcm6858_eth_hw.c` (LPORT/XLMAC/QEGPHY `eth0..eth2` + warm-detect 10G `BCM84891L` `eth3` + clean-room GEN4 Runner Core 0 microcode) |

## Unified Partition, UBI & Boot Layout

All three boards share the same board-agnostic naming and memory conventions
(with automatic runtime fallback to legacy `tewa_*` / `hg5382a3_*` / `g3000t_*`
volumes and commands for zero-breakage upgrades):

- **UBI MTD partition**: `image`
- **UBI volumes**:
  - `uboot` (vol 20 on BCM68560, static): second-stage custom PIE U-Boot
  - `uboot_mode` (vol 21 / vol 3 on G3000T, dynamic, 1 LEB): 4-byte LE boot cookie
    - `0x00000000` (`custom`): normal boot into custom U-Boot
    - `0x54525931` (`TRY1`): one-shot first-boot trial guard (re-arms `STOK` before `bootm`)
    - `0x53544f4b` (`STOK`): return-to-stock direct handoff (used after restoring stock backup volumes)
  - `uboot_env` / `uboot_env_r` (vol 22/23 or vol 1/2, redundant 16 KiB dynamic): persistent U-Boot env
  - `owrt` (vol 24 / vol 0, dynamic): OpenWrt FIT image (`.itb`)
  - `rootfs_data` (vol 25 / vol 5, dynamic): persistent UBIFS overlay spanning remaining space (reserving 2 PEBs for Fastmap)
  - `factory` (vol 26 / vol 4, 64 KiB static): hardware identity & optical calibration NVMEM
- **Unified RAM load address**: `loadaddr=0x08000000` (above kernel `0x02000000`, PMC `0x04000000`, and PIE U-Boot `0x06000000`)
- **Unified U-Boot commands & env keys**: `bcm_boot`, `bcm_recovery`, `boot_default` (`openwrt` / `recovery`), `boot_once`, `bcm_debug`, `bcm_egress_port`
- **Return to Stock via Web Recovery**: Instead of keeping stock OS images permanently on flash, users can reclaim ~220+ MiB via **UBI Rebuild** and return to stock anytime via Web Recovery (`备份与回原厂`) using either:
  - **Unified Chunked Whole-Flash Stock Restore** (all 3 boards): stream a full 256 MiB NAND backup (`mtd0-brcmnand-full.bin` / `nand0-main.bin`) in 4 MiB chunks with strict 2 MiB identity pre-verification, page-by-page skipping of all-`0xFF` empty pages (preventing `brcmnand` UBIFS/JFFS2 `-74 ECC error`), full PEB readback verification, permanent protection of SPL/`cferom` & tail BBT, and atomic PEB 5 → PEB 2 `loader` uEnv commit; or
  - **Per-Volume Stock Restore** (BCM68560): restore individual stock UBI volumes by original `vol_id` + `STOK` handoff.

## Build

Each board compiles to its own dedicated binary (`output/<board>/u-boot.bin`)
from the shared engine via the unified build script:

```sh
export CROSS_COMPILE=/path/to/aarch64-openwrt-linux-

# Build a single board:
./scripts/build-bcm685xx.sh tewa-1108v
./scripts/build-bcm685xx.sh fiberhome-hg5382a3
./scripts/build-bcm685xx.sh fiberhome-hg5382a3-bootfs   # replaces stock bootfs1 U-Boot
./scripts/build-bcm685xx.sh sony-g3000t
./scripts/build-bcm685xx.sh sony-g3000t-vmlinux

# Or build all boards at once:
./scripts/build-bcm685xx.sh all
```

Output binaries and checksums: `output/<board>/{u-boot.bin,u-boot.dtb,SHA256SUMS}`.

## FiberHome HG5382A3: direct bootfs1 replacement (optional)

`fiberhome_hg5382a3_bootfs_defconfig` (`-bootfs` build target) enables
`CONFIG_BCM685XX_BOOTFS_DIRECT=y`: the PIE U-Boot is packed into the `bootfs1`
FIT itself (next to the stock ATF) and loaded by TPL/ATF at `0x01000000`, so
the stock OEM U-Boot never runs.  The `uboot` UBI volume (vol 20) is no longer
required; Web Recovery writes a replacement `bootfs1` FIT in place; `STOK`
return-to-stock handoff and the OEM UDP 13456 rescue channel are unavailable
(restore the stock `bootfs1` FIT + stock rootfs to go back).  The 164 -> 253
MiB expansion is the same one-click Web Recovery UBI rebuild as the default
build (`tewa_rebuild_ubi()` -> `hg5382a3_expand_to_253m()`).

```sh
./scripts/build-bcm685xx.sh fiberhome-hg5382a3-bootfs
./scripts/mk-bcm685xx-bootfs.sh mtd7_bootfs1.bin \
    output/fiberhome-hg5382a3-bootfs/u-boot.bin bootfs1.fit
```

The packer reuses `atf`, `fdt_uboot` and `fdt_968560REF` from the stock
`bootfs1` backup and puts our U-Boot at `load/entry = 0x01000000`.  Write it
with `ubiupdatevol /dev/ubi0_3 bootfs1.fit` or the Web Recovery "update custom
U-Boot" page.  Keep the stock `bootfs2` and your `mtd7_bootfs1.bin` backup.

## License

Licensed under the **GNU General Public License v2.0 or later** (`GPL-2.0-or-later`). See [LICENSE](LICENSE) and [COPYING](COPYING).
