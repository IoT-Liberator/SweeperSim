#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Build the unpatched long-term kernel for the virtualised ARM64 board. Run on
# a Linux host with make (4 or newer), gcc, flex, bison, bc, xz, curl and, on a
# host that is not ARM64, gcc-aarch64-linux-gnu.
#
#   build-kernel.sh WORKDIR
#
# WORKDIR receives Image and config. The kernel is GPL-2.0 software from
# kernel.org; SweeperSim does not ship it. No device tree: sweepersim-hypervisor-worker builds
# its own.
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
cp "$here/kernel.config" "$tree/fragment-arm64.config"
export ARCH=arm64
[ "$(uname -m)" = aarch64 ] || export CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}"
export KBUILD_BUILD_TIMESTAMP='1970-01-01 00:00:00 UTC' KBUILD_BUILD_USER=sweepersim KBUILD_BUILD_HOST=sweepersim
kmake() { make -C "$tree/linux-$version" O="$tree/build-arm64" "$@"; }
kmake KCONFIG_ALLCONFIG="$tree/fragment-arm64.config" allnoconfig
# Every requested option must have survived its dependencies.
grep '=' "$tree/fragment-arm64.config" | grep -v '^#' | while read -r line; do
    grep -qx "$line" "$tree/build-arm64/.config" || { echo "kernel option lost: $line" >&2; exit 1; }
done
kmake -j"$(nproc)" Image
cp "$tree/build-arm64/arch/arm64/boot/Image" "$work/"
cp "$tree/build-arm64/.config" "$work/config"
ls -l "$work/Image"
