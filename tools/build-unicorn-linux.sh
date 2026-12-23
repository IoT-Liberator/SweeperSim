#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Private shared libraries for the separate GPL worker only.
set -euo pipefail
cd "$(dirname "$0")/.."
work="$PWD/.work/r16"
out="$work/linux"
archive="$work/unicorn-2.1.4.tar.gz"
hash=00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff
mkdir -p "$out"
if [[ ! -f "$archive" ]]; then
    if [[ ${1:-0} == 1 ]]; then echo "Missing $archive" >&2; exit 1; fi
    curl -fsSL --retry 3 https://files.pythonhosted.org/packages/source/u/unicorn/unicorn-2.1.4.tar.gz -o "$archive.part"
    echo "$hash  $archive.part" | sha256sum --check
    mv "$archive.part" "$archive"
fi
echo "$hash  $archive" | sha256sum --check
key=$(sha256sum tools/r16/unicorn-2.1.4-speed.patch "$0" | sha256sum | cut -c1-16)
base="$work/linux-$key"
q="$base/src"
b="$base/build"
if [[ ! -f "$base/patched" ]]; then
    mkdir -p "$base"
    tar -xzf "$archive" -C "$base" --strip-components=1 unicorn-2.1.4/src
    patch -p1 -s -d "$q" < tools/r16/unicorn-2.1.4-speed.patch
    touch "$base/patched"
fi
# The dispatch shim includes the host's TCG backend headers. The compiler, not
# uname, knows the host: a 32-bit container runs on a 64-bit kernel.
case $(cc -dumpmachine) in
    x86_64-*|i?86-*) tcg=i386 ;;
    aarch64-*) tcg=aarch64 ;;
    arm-*|armv7*) tcg=arm ;;
    *) echo "Unsupported host $(cc -dumpmachine)" >&2; exit 2 ;;
esac
cmake -S "$q" -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DUNICORN_ARCH=arm \
    -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON
cmake --build "$b" --target unicorn -j "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
cp -L "$b/libunicorn.so.2" "$out/libunicorn.so.2"
ln -sf libunicorn.so.2 "$out/libunicorn.so"
cc -shared -fPIC -O3 -I"$q/include" tools/r16/quantum.c -L"$out" -lunicorn -ldl \
    -Wl,-rpath,'$ORIGIN' -o "$out/quantum.so"
cc -shared -fPIC -O3 -std=gnu11 -DNDEBUG -include arm.h -DNEED_CPU_H -D_GNU_SOURCE \
    -D_FILE_OFFSET_BITS=64 -D_LARGEFILE_SOURCE -I"$b" -I"$q/glib_compat" -I"$q/qemu" \
    -I"$q/qemu/include" -I"$q/include" -I"$q/qemu/tcg" -I"$q/qemu/tcg/$tcg" \
    -I"$b/arm-softmmu" -I"$q/qemu/target/arm" tools/r16/arm_dispatch.c \
    -L"$out" -lunicorn -Wl,-rpath,'$ORIGIN' -Wl,-z,defs -o "$out/dispatch.so"
rustc --edition=2021 --crate-type=cdylib -O -C panic=abort tools/r16/timer.rs \
    -L "native=$out" -l dylib=unicorn -C 'link-arg=-Wl,-rpath,$ORIGIN' -o "$out/timer.so"
# The current Unix worker and its tests use these filenames on both platforms.
for name in quantum dispatch timer; do ln -sf "$name.so" "$out/$name.dylib"; done
ln -sf libunicorn.so.2 "$out/libunicorn.2.dylib"
