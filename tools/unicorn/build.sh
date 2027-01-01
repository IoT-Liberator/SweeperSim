#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Build the patched Unicorn and its shims on macOS and Linux (build.ps1 on
# Windows): the ARM library with the three shims that sweepersim-unicorn-worker
# loads, and the AArch64 library with the one of sweepersim-unicorn-a64-worker.
#   tools/unicorn/build.sh
# Output: .work/unicorn/macos or .work/unicorn/linux, and a64 inside it. The release in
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

# compile_shim ARCH SHIM SOURCE_TREE BUILD_TREE TCG_HOST COMPILER LINK_FLAGS...
# A shim of one architecture, compiled against Unicorn's internal headers.
compile_shim() {
  local arch=$1 shim=$2 q=$3 b=$4 host=$5 compiler=$6
  shift 6
  "$compiler" -O3 -std=gnu11 -DNDEBUG -include "$arch.h" -DNEED_CPU_H -D_GNU_SOURCE -D_FILE_OFFSET_BITS=64 -D_LARGEFILE_SOURCE \
    -I"$b" -I"$q/glib_compat" -I"$q/qemu" -I"$q/qemu/include" -I"$q/include" -I"$q/qemu/tcg" -I"$q/qemu/tcg/$host" \
    -I"$b/$arch-softmmu" -I"$q/qemu/target/arm" "$here/shims/$shim" "$@"
}
timer() { rustc --edition=2021 --crate-type=cdylib -O -C panic=abort "$here/shims/timer.rs" "$@"; }

# mac_library ARCH OUT CONFIG PATCH...: libunicorn for one guest architecture in
# OUT, built anew when this script, the release or a patch has changed.
mac_library() {
  local arch=$1 out=$2 config_dir=$3 want patch
  shift 3
  want=$(cd "$here" && cat version.env "$@" build.sh | shasum -a 256 | cut -d' ' -f1)
  [ ! -f "$out/libunicorn.2.dylib" ] || [ "$(cat "$out/sources.sha256" 2>/dev/null)" != "$want" ] || return 0
  rm -rf "$out/src" "$out/build" "$config_dir"
  mkdir -p "$out/build/$arch-softmmu" "$config_dir"
  tar -xzf "$archive" -C "$work" "$release/src"
  # Upstream's configure step cannot run from a path with spaces and leaves
  # empty headers behind. Generate the two headers through relative paths.
  (
    cd "$config_dir"
    qemu="../$release/src/qemu"
    sed -e "s|^source_path=.*|source_path=$qemu|" -e 's/"$source_path" "$PWD"/"$source_path" "."/' \
      "$qemu/configure" > configure-local
    sh configure-local --cc=clang --target-list="$arch-softmmu" >cfg.log
    for config in config-host "$arch-softmmu/config-target"; do
      sh "$qemu/scripts/create_config" < "$config.mak" > "$config.h.part"
      mv "$config.h.part" "$config.h"
    done
  )
  cp -R "$work/$release/src" "$out/src"
  for patch in "$@"; do patch -p1 -s -d "$out/src" < "$here/$patch"; done
  generator=()
  if command -v ninja >/dev/null; then generator=(-G Ninja); fi
  cmake -S "$out/src" -B "$out/build" ${generator[@]+"${generator[@]}"} -DCMAKE_BUILD_TYPE=Release \
    -DUNICORN_ARCH="$arch" -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF > "$out/cmake.log" 2>&1
  cp "$config_dir/config-host.h" "$out/build/config-host.h"
  cp "$config_dir/$arch-softmmu/config-target.h" "$out/build/$arch-softmmu/config-target.h"
  cmake --build "$out/build" >> "$out/cmake.log" 2>&1 || { tail -20 "$out/cmake.log" >&2; exit 1; }
  cp "$out/build/libunicorn.2.dylib" "$out/libunicorn.2.dylib"
  echo "$want" > "$out/sources.sha256"
}

# linux_library ARCH BASE OUT PATCH...: the same on Linux, from the tree BASE.
linux_library() {
  local arch=$1 base=$2 out=$3 patch
  shift 3
  if [ ! -f "$base/patched" ]; then
    mkdir -p "$base"
    tar -xzf "$archive" -C "$base" --strip-components=1 "$release/src"
    for patch in "$@"; do patch -p1 -s -d "$base/src" < "$here/$patch"; done
    touch "$base/patched"
  fi
  mkdir -p "$out"
  cmake -S "$base/src" -B "$base/build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DUNICORN_ARCH="$arch" \
    -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON
  cmake --build "$base/build" --target unicorn
  cp -L "$base/build/libunicorn.so.2" "$out/libunicorn.so.2"
  ln -sf libunicorn.so.2 "$out/libunicorn.so"
}
# What names a Linux tree: this script, the release and the patches.
linux_key() { (cd "$here" && cat version.env "$@" build.sh | sha256sum | cut -c1-16); }

if [ "$(uname -s)" = Darwin ]; then
  out=$work/macos
  mac_library arm "$out" "$work/config" unicorn.patch
  link=("$out/libunicorn.2.dylib" -Wl,-rpath,@loader_path)
  clang -O3 -dynamiclib -I "$out/src/include" "$here/shims/quantum.c" "${link[@]}" -o "$out/quantum.dylib"
  timer -C link-arg="$out/libunicorn.2.dylib" -C link-arg="-Wl,-rpath,@loader_path" -o "$out/timer.dylib"
  compile_shim arm arm_dispatch.c "$out/src" "$out/build" aarch64 clang -dynamiclib "${link[@]}" -o "$out/dispatch.dylib"

  mac_library aarch64 "$out/a64" "$work/config-a64" unicorn.patch a64.patch
  compile_shim aarch64 a64.c "$out/a64/src" "$out/a64/build" aarch64 clang -dynamiclib "$out/a64/libunicorn.2.dylib" \
    -Wl,-rpath,@loader_path -o "$out/a64/a64.dylib"
else
  case $PWD in *[\ :]*) echo "Unicorn cannot be configured in a path with spaces or colons: $PWD" >&2; exit 1 ;; esac
  out=$work/linux
  base=$work/linux-$(linux_key unicorn.patch)
  q=$base/src
  b=$base/build
  linux_library arm "$base" "$out" unicorn.patch
  cc -shared -fPIC -O3 -I"$q/include" "$here/shims/quantum.c" -L"$out" -lunicorn -ldl \
    -Wl,-rpath,'$ORIGIN' -o "$out/quantum.so"
  compile_shim arm arm_dispatch.c "$q" "$b" i386 cc -shared -fPIC -L"$out" -lunicorn -Wl,-rpath,'$ORIGIN' -Wl,-z,defs -o "$out/dispatch.so"
  timer -L "native=$out" -l dylib=unicorn -C 'link-arg=-Wl,-rpath,$ORIGIN' -o "$out/timer.so"
  # The worker and its tests use these file names on both platforms.
  for name in quantum dispatch timer; do ln -sf "$name.so" "$out/$name.dylib"; done
  ln -sf libunicorn.so.2 "$out/libunicorn.2.dylib"

  a64=$work/linux-a64-$(linux_key unicorn.patch a64.patch)
  linux_library aarch64 "$a64" "$out/a64" unicorn.patch a64.patch
  compile_shim aarch64 a64.c "$a64/src" "$a64/build" i386 cc -shared -fPIC -L"$out/a64" -lunicorn \
    -Wl,-rpath,'$ORIGIN' -Wl,-z,defs -o "$out/a64/a64.so"
fi
