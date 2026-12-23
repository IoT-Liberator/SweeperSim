#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
set -eu
cd "$(dirname "$0")/.."
source ./env.sh

# Build the native runtime and its three shims together for the worker.
bash tools/build-unicorn.sh
f=.work/allwinner-r16/fast
clang -O3 -dynamiclib -I "$f/src/include" tools/allwinner-r16/quantum.c "$f/libunicorn.2.dylib" -Wl,-rpath,@loader_path -o "$f/quantum.dylib"
rustc --edition=2021 --crate-type=cdylib -O -C panic=abort tools/allwinner-r16/timer.rs \
  -C link-arg="$f/libunicorn.2.dylib" -C link-arg="-Wl,-rpath,@loader_path" \
  -o "$f/timer.dylib"
q="$f/src"
b="$f/build"
clang -dynamiclib -O3 -std=gnu11 -DNDEBUG -include arm.h -DNEED_CPU_H -D_GNU_SOURCE -D_FILE_OFFSET_BITS=64 -D_LARGEFILE_SOURCE \
  -I"$b" -I"$q/glib_compat" -I"$q/qemu" -I"$q/qemu/include" -I"$q/include" -I"$q/qemu/tcg" -I"$q/qemu/tcg/aarch64" \
  -I"$b/arm-softmmu" -I"$q/qemu/target/arm" tools/allwinner-r16/arm_dispatch.c "$f/libunicorn.2.dylib" -Wl,-rpath,@loader_path -o "$f/dispatch.dylib"

# The R16 runs in its own process: unicorn-worker (GPL-2.0-only) loads the
# library and the shims above. Cargo puts it next to sweepersim-bench in the target
# directory, where the command line looks for it.
cargo build --release --locked -p unicorn-worker
