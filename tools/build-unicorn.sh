#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build Unicorn 2.1.4 (ARM only) from the PyPI source archive with the speed
# patch in tools/allwinner-r16. Output: .work/allwinner-r16/fast/libunicorn.2.dylib, next to the
# patched source and the headers the dispatch shim is compiled against.
# Rebuilds only when the patch changes.
set -eu
cd "$(dirname "$0")/.."
sh tools/allwinner-r16/prepare-unicorn.sh
patch=tools/allwinner-r16/unicorn-2.1.4-speed.patch
out=.work/allwinner-r16/fast
want=$(shasum -a 256 "$patch" | cut -d' ' -f1)
if [ -f "$out/libunicorn.2.dylib" ] && [ "$(cat "$out/patch.sha256" 2>/dev/null)" = "$want" ]; then
  exit 0
fi
command -v cmake >/dev/null || { echo "cmake is required to build the patched Unicorn" >&2; exit 1; }
rm -rf "$out/src" "$out/build"
mkdir -p "$out"
cp -R .work/allwinner-r16/unicorn-2.1.4/src "$out/src"
patch -p1 -s -d "$out/src" < "$patch"
generator=()
if command -v ninja >/dev/null; then generator=(-G Ninja); fi
cmake -S "$out/src" -B "$out/build" "${generator[@]}" -DCMAKE_BUILD_TYPE=Release \
  -DUNICORN_ARCH=arm -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF > "$out/cmake.log" 2>&1
# The archive's configure step cannot run from a path with spaces, which this
# volume has, and leaves empty headers behind. prepare-unicorn.sh generates the same
# headers through relative paths.
cp .work/allwinner-r16/config/config-host.h "$out/build/config-host.h"
mkdir -p "$out/build/arm-softmmu"
cp .work/allwinner-r16/config/arm-softmmu/config-target.h "$out/build/arm-softmmu/config-target.h"
if ! cmake --build "$out/build" >> "$out/cmake.log" 2>&1; then
  tail -20 "$out/cmake.log" >&2
  exit 1
fi
cp "$out/build/libunicorn.2.dylib" "$out/libunicorn.2.dylib"
echo "$want" > "$out/patch.sha256"
