#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Lay out a `linux_boot` artifact directory.
#
#   package.sh INIT BOARD_DTB OUTDIR
#
# INIT is a statically linked ARM executable; it becomes /init, PID 1. The
# kernel is named separately when the artifact is registered.
set -eu
[ $# -eq 3 ] || { echo "usage: $0 INIT BOARD_DTB OUTDIR" >&2; exit 2; }
init=$1 dtb=$2 out=$3
mkdir -p "$out/app"
cp "$dtb" "$out/params"
cp "$init" "$out/app/start"
printf '\0' >"$out/fex.bin"

# A `newc` cpio archive written by hand, so that no root access is needed for
# the console node and the bytes are the same on every host.
# member NAME MODE RDEV_MAJOR RDEV_MINOR CONTENT
ino=0
member() {
    ino=$((ino + 1))
    size=${#5}
    namesize=$((${#1} + 1))
    printf '070701%08X%08X%08X%08X%08X%08X%08X%08X%08X%08X%08X%08X%08X' \
        "$ino" "$2" 0 0 1 0 "$size" 0 0 "$3" "$4" "$namesize" 0
    printf '%s\0' "$1"
    pad $((110 + namesize))
    printf '%s' "$5"
    pad "$size"
}
pad() {
    n=$(((4 - $1 % 4) % 4))
    while [ "$n" -gt 0 ]; do printf '\0'; n=$((n - 1)); done
}
{
    member dev 16877 0 0 ''          # directory, 0755
    member dev/console 8576 5 1 ''   # character device 5:1, 0600
    # A placeholder: the runner replaces its content with app/start.
    member init 33261 0 0 'x'        # regular file, 0755
    member 'TRAILER!!!' 0 0 0 ''
} >"$out/flat.cpio"
