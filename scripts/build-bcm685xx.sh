#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Per-board U-Boot build script for Broadcom BCM685xx (pbs05-style layout).
# Builds isolated per-board binaries under output/<board>/u-boot.bin from the
# shared U-Boot engine and unified core UBI / Web Recovery layout.

set -eu

usage()
{
	cat >&2 <<'EOF'
usage: build-bcm685xx.sh <tewa-1108v|fiberhome-hg5382a3|fiberhome-hg5382a3-bootfs|sony-g3000t|sony-g3000t-vmlinux|all>

Environment:
  CROSS_COMPILE   AArch64 toolchain prefix (e.g. aarch64-openwrt-linux-)
  BUILD_ROOT      Intermediate build directory (default: <repo>/build)
  OUTPUT_ROOT     Output artifact directory (default: <repo>/output)
  BUILD_JOBS      Parallel make jobs (default: nproc)
EOF
	exit 2
}

[ "$#" -eq 1 ] || usage
target="$1"

script_dir="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
repo_dir="$(CDPATH= cd -- "$script_dir/.." && pwd)"
build_root="${BUILD_ROOT:-$repo_dir/build}"
output_root="${OUTPUT_ROOT:-$repo_dir/output}"
jobs="${BUILD_JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 1)}"

: "${CROSS_COMPILE:?CROSS_COMPILE is required (e.g. aarch64-openwrt-linux-)}"

build_one()
{
	board="$1"
	case "$board" in
	tewa-1108v)
		defconfig="tewa_1108v_defconfig"
		;;
	fiberhome-hg5382a3|hg5382a3)
		board="fiberhome-hg5382a3"
		defconfig="fiberhome_hg5382a3_defconfig"
		;;
	fiberhome-hg5382a3-bootfs|hg5382a3-bootfs)
		board="fiberhome-hg5382a3-bootfs"
		defconfig="fiberhome_hg5382a3_bootfs_defconfig"
		;;
	sony-g3000t)
		defconfig="sony_g3000t_defconfig"
		;;
	sony-g3000t-vmlinux)
		defconfig="sony_g3000t_vmlinux_defconfig"
		;;
	*)
		usage
		;;
	esac

	bdir="$build_root/$board"
	odir="$output_root/$board"
	mkdir -p "$bdir" "$odir"

	echo "=== Building $board ($defconfig) ==="
	make -C "$repo_dir" O="$bdir" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" "$defconfig"
	make -C "$repo_dir" O="$bdir" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" -j"$jobs"

	cp "$bdir/u-boot.bin" "$odir/u-boot.bin"
	if [ -f "$bdir/u-boot.dtb" ]; then
		cp "$bdir/u-boot.dtb" "$odir/u-boot.dtb"
		(cd "$odir" && sha256sum u-boot.bin u-boot.dtb > SHA256SUMS)
	else
		(cd "$odir" && sha256sum u-boot.bin > SHA256SUMS)
	fi
	echo "Built: $odir/u-boot.bin ($(wc -c < "$odir/u-boot.bin") bytes)"
}

if [ "$target" = "all" ]; then
	for b in tewa-1108v fiberhome-hg5382a3 fiberhome-hg5382a3-bootfs sony-g3000t sony-g3000t-vmlinux; do
		build_one "$b"
	done
else
	build_one "$target"
fi
