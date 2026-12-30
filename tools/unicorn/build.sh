#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Build the patched Unicorn (ARM only) and the three shims that sweepersim-unicorn-worker
# loads, on macOS and Linux (build.ps1 on Windows).
#   tools/unicorn/build.sh
# Output: .work/unicorn/macos or .work/unicorn/linux. The release in
# version.env is downloaded once; with CARGO_NET_OFFLINE=true the archive has
# to be in .work/unicorn already.
set -euo pipefail
here=tools/unicorn
cd "$(dirname "$0")/../.."
source "$here/version.env"
work=.work/unicorn
release=unicorn-$UNICORN_VERSION
archive=$work/$release.tar.gz
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
command -v cmake >/dev/null || { echo "cmake is required to build the patched Unicorn" >&2; exit 1; }

check() { [ "$(cmake -E sha256sum "$1" | cut -d' ' -f1)" = "$UNICORN_SHA256" ] || { echo "Wrong SHA-256: $1" >&2; exit 1; }; }
mkdir -p "$work"
if [ ! -f "$archive" ]; then
  [ "${CARGO_NET_OFFLINE:-}" != true ] || { echo "Missing offline source archive: $archive" >&2; exit 1; }
  curl -fsSL --retry 3 "$UNICORN_URL" -o "$archive.part"
  check "$archive.part"
  mv "$archive.part" "$archive"
fi
check "$archive"

# compile_shim SOURCE_TREE BUILD_TREE TCG_HOST COMPILER LINK_FLAGS...
# arm_dispatch.c is compiled against Unicorn's internal headers.
compile_shim() {
  local q=$1 b=$2 host=$3 compiler=$4
  shift 4
  "$compiler" -O3 -std=gnu11 -DNDEBUG -include arm.h -DNEED_CPU_H -D_GNU_SOURCE -D_FILE_OFFSET_BITS=64 -D_LARGEFILE_SOURCE \
    -I"$b" -I"$q/glib_compat" -I"$q/qemu" -I"$q/qemu/include" -I"$q/include" -I"$q/qemu/tcg" -I"$q/qemu/tcg/$host" \
    -I"$b/arm-softmmu" -I"$q/qemu/target/arm" "$here/shims/arm_dispatch.c" "$@"
}
timer() { rustc --edition=2021 --crate-type=cdylib -O -C panic=abort "$here/shims/timer.rs" "$@"; }

if [ "$(uname -s)" = Darwin ]; then
  out=$work/macos
  want=$(cat "$here/version.env" "$here/unicorn.patch" "$here/build.sh" | shasum -a 256 | cut -d' ' -f1)
  if [ ! -f "$out/libunicorn.2.dylib" ] || [ "$(cat "$out/sources.sha256" 2>/dev/null)" != "$want" ]; then
    rm -rf "$out/src" "$out/build" "$work/config"
    mkdir -p "$out/build/arm-softmmu" "$work/config"
    tar -xzf "$archive" -C "$work" "$release/src"
    # Upstream's configure step cannot run from a path with spaces and leaves
    # empty headers behind. Generate the two headers through relative paths.
    (
      cd "$work/config"
      qemu="../$release/src/qemu"
      sed -e "s|^source_path=.*|source_path=$qemu|" -e 's/"$source_path" "$PWD"/"$source_path" "."/' \
        "$qemu/configure" > configure-local
      sh configure-local --cc=clang --target-list=arm-softmmu >cfg.log
      for config in config-host arm-softmmu/config-target; do
        sh "$qemu/scripts/create_config" < "$config.mak" > "$config.h.part"
        mv "$config.h.part" "$config.h"
      done
    )
    cp -R "$work/$release/src" "$out/src"
    patch -p1 -s -d "$out/src" < "$here/unicorn.patch"
    generator=()
    if command -v ninja >/dev/null; then generator=(-G Ninja); fi
    cmake -S "$out/src" -B "$out/build" ${generator[@]+"${generator[@]}"} -DCMAKE_BUILD_TYPE=Release \
      -DUNICORN_ARCH=arm -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF > "$out/cmake.log" 2>&1
    cp "$work/config/config-host.h" "$out/build/config-host.h"
    cp "$work/config/arm-softmmu/config-target.h" "$out/build/arm-softmmu/config-target.h"
    cmake --build "$out/build" >> "$out/cmake.log" 2>&1 || { tail -20 "$out/cmake.log" >&2; exit 1; }
    cp "$out/build/libunicorn.2.dylib" "$out/libunicorn.2.dylib"
    echo "$want" > "$out/sources.sha256"
  fi
  link=("$out/libunicorn.2.dylib" -Wl,-rpath,@loader_path)
  clang -O3 -dynamiclib -I "$out/src/include" "$here/shims/quantum.c" "${link[@]}" -o "$out/quantum.dylib"
  timer -C link-arg="$out/libunicorn.2.dylib" -C link-arg="-Wl,-rpath,@loader_path" -o "$out/timer.dylib"
  compile_shim "$out/src" "$out/build" aarch64 clang -dynamiclib "${link[@]}" -o "$out/dispatch.dylib"
else
  case $PWD in *[\ :]*) echo "Unicorn cannot be configured in a path with spaces or colons: $PWD" >&2; exit 1 ;; esac
  out=$work/linux
  key=$(cat "$here/version.env" "$here/unicorn.patch" "$here/build.sh" | sha256sum | cut -c1-16)
  base=$work/linux-$key
  q=$base/src
  b=$base/build
  if [ ! -f "$base/patched" ]; then
    mkdir -p "$base"
    tar -xzf "$archive" -C "$base" --strip-components=1 "$release/src"
    patch -p1 -s -d "$q" < "$here/unicorn.patch"
    touch "$base/patched"
  fi
  mkdir -p "$out"
  cmake -S "$q" -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DUNICORN_ARCH=arm \
    -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON
  cmake --build "$b" --target unicorn
  cp -L "$b/libunicorn.so.2" "$out/libunicorn.so.2"
  ln -sf libunicorn.so.2 "$out/libunicorn.so"
  cc -shared -fPIC -O3 -I"$q/include" "$here/shims/quantum.c" -L"$out" -lunicorn -ldl \
    -Wl,-rpath,'$ORIGIN' -o "$out/quantum.so"
  compile_shim "$q" "$b" i386 cc -shared -fPIC -L"$out" -lunicorn -Wl,-rpath,'$ORIGIN' -Wl,-z,defs -o "$out/dispatch.so"
  timer -L "native=$out" -l dylib=unicorn -C 'link-arg=-Wl,-rpath,$ORIGIN' -o "$out/timer.so"
  # The worker and its tests use these file names on both platforms.
  for name in quantum dispatch timer; do ln -sf "$name.so" "$out/$name.dylib"; done
  ln -sf libunicorn.so.2 "$out/libunicorn.2.dylib"
fi
