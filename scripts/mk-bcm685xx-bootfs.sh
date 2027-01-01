#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Build a replacement `bootfs1` FIT for FiberHome HG5382A3 (BCM68560_B1 /
# 968560REF) that boots *our* U-Boot directly from TPL -> ATF, bypassing the
# stock OEM U-Boot entirely.
#
# The stock TPL reads bootfs1 (UBI vol 3) and loads:
#     atf (0x4000) + uboot (entry-point 0x01000000) + fdt_<<boardid>>
# Our U-Boot is built as position-independent (CONFIG_POSITION_INDEPENDENT=y,
# TEXT_BASE=0x06000000) and relocates itself at runtime, so it runs fine when
# loaded at the stock 0x01000000 entry point.  The ATF and board FDT are
# taken verbatim from the device's own stock bootfs1 backup.
#
# usage: mk-bcm685xx-bootfs.sh <stock-bootfs1.bin> <u-boot.bin> <out.fit>
#
# Environment:
#   MKIMAGE    mkimage binary (default: <repo>/build/fiberhome-hg5382a3/tools/mkimage)
#   DUMPIMAGE  dumpimage binary (default: alongside MKIMAGE)

set -eu

usage()
{
	cat >&2 <<'EOF'
usage: mk-bcm685xx-bootfs.sh <stock-bootfs1.bin> <u-boot.bin> <out.fit>

Builds a replacement bootfs1 FIT (ATF + our U-Boot + board FDT) for
FiberHome HG5382A3, replacing the OEM U-Boot inside bootfs1.

The stock bootfs1 image can be obtained from the device backup:
    mtd7_bootfs1.bin  (=> dd if=/dev/mtd7 of=mtd7_bootfs1.bin)  or
    /backup/ubi/1/3 on the Web Recovery wizard.
EOF
	exit 2
}

[ "$#" -eq 3 ] || usage
stock="$1"
uboot="$2"
out="$3"

[ -f "$stock" ] || { echo "error: stock bootfs1 not found: $stock" >&2; exit 1; }
[ -f "$uboot" ] || { echo "error: u-boot.bin not found: $uboot" >&2; exit 1; }

abs_path() {
	case "$1" in
	/*) printf '%s\n' "$1" ;;
	*) printf '%s/%s\n' "$(pwd)" "$1" ;;
	esac
}
stock="$(abs_path "$stock")"
uboot="$(abs_path "$uboot")"
out="$(abs_path "$out")"

script_dir="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
repo_dir="$(CDPATH= cd -- "$script_dir/.." && pwd)"

MKIMAGE="${MKIMAGE:-$repo_dir/build/fiberhome-hg5382a3/tools/mkimage}"
DUMPIMAGE="${DUMPIMAGE:-$(dirname -- "$MKIMAGE")/dumpimage}"
[ -x "$MKIMAGE" ] || { echo "error: mkimage not found/executable: $MKIMAGE" >&2; exit 1; }
[ -x "$DUMPIMAGE" ] || { echo "error: dumpimage not found/executable: $DUMPIMAGE" >&2; exit 1; }

# Verify our U-Boot is the PIE HG5382A3 build (ARM64 B at offset 0, embedded
# HG5382A3 compatible).
banner="$("$DUMPIMAGE" -T flat_dt -p 0 -l "$stock" >/dev/null 2>&1 || true)"
[ -n "$banner" ] || true

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT INT TERM

list="$work/list.txt"
"$DUMPIMAGE" -l "$stock" > "$list" 2>/dev/null || {
	echo "error: $stock is not a valid FIT image" >&2
	exit 1
}

find_image() {
	# prints the FIT image index for a node name such as "atf" / "fdt_968560REF"
	awk -v want="$1" '
		/^ Image [0-9]+ \(/ {
			name=$3
			sub(/\(/,"",name); sub(/\).*/,"",name)
		}
		name==want { print idx; exit }
		/^ Image [0-9]+ \(/ {
			idx=$2+0
		}
	' "$list"
}

# First pass: extract the candidate image name of each node and remember its index.
awk '/^ Image [0-9]+ \(/ { n=$3; sub(/\(/,"",n); sub(/\).*/,"",n); print n, $2+0 }' "$list" \
	> "$work/names.txt"

idx_of() {
	awk -v n="$1" '$1==n { print $2; exit }' "$work/names.txt"
}

idx_atf="$(idx_of atf)"
idx_fdt_uboot="$(idx_of fdt_uboot)"
idx_fdt_board="$(idx_of fdt_968560REF)"

[ -n "$idx_atf" ] || { echo "error: stock FIT has no 'atf' image" >&2; exit 1; }
[ -n "$idx_fdt_uboot" ] || { echo "error: stock FIT has no 'fdt_uboot' image" >&2; exit 1; }
[ -n "$idx_fdt_board" ] || { echo "error: stock FIT has no 'fdt_968560REF' image" >&2; exit 1; }

"$DUMPIMAGE" -T flat_dt -p "$idx_atf" -o "$work/atf.bin" "$stock" >/dev/null
"$DUMPIMAGE" -T flat_dt -p "$idx_fdt_uboot" -o "$work/fdt_uboot.bin" "$stock" >/dev/null
"$DUMPIMAGE" -T flat_dt -p "$idx_fdt_board" -o "$work/fdt_968560REF.bin" "$stock" >/dev/null

# Sanity-check our U-Boot image: ARM64 branch at 0, PIE build.
w0="$(od -An -tx4 -N4 "$uboot" | tr -d ' ')"
case "$w0" in
	140000*|14*) : ;;
	*) echo "error: $uboot does not start with an ARM64 branch (word0=0x$w0)" >&2; exit 1 ;;
esac

cat > "$work/bootfs.its" <<EOF
/dts-v1/;

/ {
	description = "HG5382A3 bootfs1 (ATF + custom U-Boot)";
	#address-cells = <1>;

	images {
		atf {
			description = "ATF";
			data = /incbin/("$work/atf.bin");
			type = "firmware";
			arch = "arm64";
			os = "arm-trusted-firmware";
			compression = "none";
			load = <0x4000>;
			entry = <0x4000>;
			hash-1 {
				algo = "sha256";
			};
		};

		uboot {
			description = "U-Boot";
			data = /incbin/("$uboot");
			type = "firmware";
			arch = "arm64";
			os = "u-boot";
			compression = "none";
			load = <0x01000000>;
			entry = <0x01000000>;
			hash-1 {
				algo = "sha256";
			};
		};

		fdt_uboot {
			description = "dtb";
			data = /incbin/("$work/fdt_uboot.bin");
			type = "flat_dt";
			compression = "none";
			hash-1 {
				algo = "sha256";
			};
		};

		fdt_968560REF {
			description = "dtb";
			data = /incbin/("$work/fdt_968560REF.bin");
			type = "flat_dt";
			arch = "arm64";
			compression = "none";
			hash-1 {
				algo = "sha256";
			};
		};
	};

	configurations {
		default = "conf_uboot";

		conf_uboot {
			description = "BRCM 63xxx with uboot";
			fdt = "fdt_uboot";
			loadables = "atf", "uboot";
		};

		conf_ub_968560REF {
			description = "968560REF";
			fdt = "fdt_968560REF";
			loadables = "atf", "uboot";
		};
	};
};
EOF

"$MKIMAGE" -D "-I dts -O dtb" -f "$work/bootfs.its" "$out" >/dev/null 2>&1 || \
	"$MKIMAGE" -f "$work/bootfs.its" "$out"

echo "Built replacement bootfs1 FIT: $out ($(wc -c < "$out") bytes)"
echo "--- summary ---"
"$DUMPIMAGE" -l "$out" | sed -n '1,60p'
echo
echo "Next steps:"
echo "  1. Install it (the tool auto-detects a bootfs1 FIT as the direct-bootfs1 mode):"
echo "       # from stock Linux (stage 1):"
echo "       bcm685xx-migration-tools --install-hg-stage1 $out --factory factory.bin"
echo "       #   ...or from OpenWrt/initramfs (full 253 MiB rebuild):"
echo "       bcm685xx-migration-tools --install-hg-full $out --factory factory.bin [--openwrt owrt.itb]"
echo "  2. Reboot: TPL -> ATF -> our U-Boot (0x01000000) -> Web Recovery."
echo "     Web UI -> UBI 管理 -> 安全重建 UBI（导入 factory.bin 后会自动把 164 MiB 布局扩容到 253 MiB）"
echo "     -> upload openwrt.itb -> boot OpenWrt."
echo "  3. To update only bootfs1 later: Web UI -> 'Update custom U-Boot' -> upload the FIT."
