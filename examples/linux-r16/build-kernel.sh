#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Build the unpatched long-term kernel and the board's device tree. Run on a
# Linux host with make, gcc, flex, bison, bc, xz, curl and an ARM cross
# compiler (Debian: gcc-arm-linux-gnueabihf).
#
#   build-kernel.sh WORKDIR
#
# WORKDIR receives Image, zImage, board.dtb and config. The kernel is GPL-2.0
# software from kernel.org; SweeperSim does not ship it.
set -eu
version=6.18.70
sha256=92226180b2aebb92a50e71842f84d94d032ac5bbca38adbb9fd975ddeba4c31c
here=$(cd "$(dirname "$0")" && pwd)
[ $# -eq 1 ] || { echo "usage: $0 WORKDIR" >&2; exit 2; }
mkdir -p "$1"
work=$(cd "$1" && pwd)
tarball=$work/linux-$version.tar.xz
[ -f "$tarball" ] || curl -fL -o "$tarball" "https://cdn.kernel.org/pub/linux/kernel/v6.x/linux-$version.tar.xz"
echo "$sha256  $tarball" | sha256sum -c -
# Kbuild refuses paths with spaces; build somewhere without them.
tree=${KERNEL_TREE:-$HOME/sweepersim-kernel}
mkdir -p "$tree"
[ -d "$tree/linux-$version" ] || tar -C "$tree" -xf "$tarball"
cp "$here/kernel.config" "$tree/fragment.config"
cp "$here/board.dts" "$tree/board.dts"
export ARCH=arm CROSS_COMPILE="${CROSS_COMPILE:-arm-linux-gnueabihf-}"
export KBUILD_BUILD_TIMESTAMP='1970-01-01 00:00:00 UTC' KBUILD_BUILD_USER=sweepersim KBUILD_BUILD_HOST=sweepersim
kmake() { make -C "$tree/linux-$version" O="$tree/build" "$@"; }
kmake KCONFIG_ALLCONFIG="$tree/fragment.config" allnoconfig
# Every requested option must have survived its dependencies.
grep '=' "$tree/fragment.config" | grep -v '^#' | while read -r line; do
    grep -qx "$line" "$tree/build/.config" || { echo "kernel option lost: $line" >&2; exit 1; }
done
kmake -j"$(nproc)" Image zImage scripts_dtc
"$tree/build/scripts/dtc/dtc" -I dts -O dtb -o "$work/board.dtb" "$tree/board.dts"
cp "$tree/build/arch/arm/boot/Image" "$tree/build/arch/arm/boot/zImage" "$work/"
cp "$tree/build/.config" "$work/config"
ls -l "$work/Image" "$work/zImage" "$work/board.dtb"
