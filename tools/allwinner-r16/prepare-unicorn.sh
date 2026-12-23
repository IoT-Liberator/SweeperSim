#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Native macOS build. Use the same pinned source release as the Linux build.
set -eu
cd "$(dirname "$0")/../.."
work=.work/allwinner-r16
release=unicorn-2.1.4
archive="$work/$release.tar.gz"
hash=00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff

mkdir -p "$work/config"
if [ ! -f "$work/$release/src/qemu/configure" ]; then
    if [ ! -f "$archive" ]; then
        if [ "${CARGO_NET_OFFLINE:-}" = true ]; then
            echo "Missing offline source archive: $archive" >&2
            exit 1
        fi
        curl -fsSL "https://files.pythonhosted.org/packages/source/u/unicorn/$release.tar.gz" -o "$archive.part"
        printf '%s  %s\n' "$hash" "$archive.part" | shasum -a 256 -c -
        mv "$archive.part" "$archive"
    else
        printf '%s  %s\n' "$hash" "$archive" | shasum -a 256 -c -
    fi
    tar -xzf "$archive" -C "$work" "$release/src"
fi

# Upstream configure rejects absolute project paths containing spaces.
# Keep both build and source paths relative for the two header generators.
cd "$work/config"
if [ -s config-host.h ] && [ -s arm-softmmu/config-target.h ]; then
    exit 0
fi
qemu="../$release/src/qemu"
sed -e "s|^source_path=.*|source_path=$qemu|" \
    -e 's/"$source_path" "$PWD"/"$source_path" "."/' \
    "$qemu/configure" > configure-local
sh configure-local --cc=clang --target-list=arm-softmmu >cfg.log
for config in config-host arm-softmmu/config-target; do
    sh "$qemu/scripts/create_config" < "$config.mak" > "$config.h.part"
    mv "$config.h.part" "$config.h"
done
