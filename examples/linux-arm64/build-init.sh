#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Build a static guest program for aarch64-unknown-linux-musl.
#
#   build-init.sh [MANIFEST_DIR]      (default: init/ next to this script)
#
# Prints the path of the executable. With the target installed
# (`rustup target add aarch64-unknown-linux-musl`) it links with rust-lld and
# needs no C toolchain. Without it, set RUSTC to a toolchain that has the
# standard library's sources and install zig: std is then built from source.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
crate=$(cd "${1:-$here/init}" && pwd)
target=aarch64-unknown-linux-musl
out=${CARGO_TARGET_DIR:-$crate/target}
rustc=${RUSTC:-rustc}
sysroot=$("$rustc" --print sysroot)
export CARGO_TARGET_DIR="$out"
cd "$crate"
if [ -d "$sysroot/lib/rustlib/$target/lib" ]; then
    CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=rust-lld cargo build --release --target "$target" >&2
else
    library=$sysroot/lib/rustlib/src/rust/library
    [ -d "$library" ] || { echo "$rustc has neither the $target library nor std sources" >&2; exit 1; }
    command -v zig >/dev/null || { echo "zig is needed to link $target without its installed library" >&2; exit 1; }
    mkdir -p "$out"
    printf '#!/bin/sh\nexec zig cc -target aarch64-linux-musl -static "$@"\n' >"$out/zig-link"
    chmod +x "$out/zig-link"
    # std's own dependencies ship next to its sources.
    set -- --config "source.crates-io.replace-with='vendored'" \
        --config "source.vendored.directory='$library/vendor'"
    [ -d "$library/vendor" ] || set --
    # The linker is found through PATH: its directory may contain spaces.
    PATH="$out:$PATH" RUSTFLAGS="${RUSTFLAGS:-} -C link-self-contained=no" \
    RUSTC_BOOTSTRAP=1 RUSTC="$rustc" CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=zig-link \
        cargo "$@" build -Z build-std=std,panic_abort --release --target "$target" >&2
fi
name=$(sed -n 's/^name *= *"\(.*\)"/\1/p' Cargo.toml | head -n1)
echo "$out/$target/release/$name"
