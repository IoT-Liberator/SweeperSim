#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Lay out the Linux release under PREFIX (bin, lib, share), with licences and
# the worker's sources. Used by build-flatpak.sh and build-appimage.sh after
# tools/build-linux.sh.
#   tools/package/linux/stage-linux.sh PREFIX
set -euo pipefail
cd "$(dirname "$0")/../../.."
[ $# -eq 1 ] || { echo "usage: $0 PREFIX" >&2; exit 2; }
# The domain is iot-liberator.org; an application ID may not have a hyphen there.
app=org.iot_liberator.SweeperSim
files=$1
bin=$files/lib/sweepersim
licenses=$files/share/licenses/$app
mkdir -p "$files/bin" "$files/share/applications" "$files/share/icons" "$files/share/metainfo" \
 "$bin"/{worker,robots,scenes,tools/telemetry} "$licenses"
install -m 755 target/release/{sweepersim-gtk,sweepersim,sweepersim-unicorn-worker,sweepersim-unicorn-a64-worker} "$bin/"
for name in $(grep -v '^#' examples/packaged-libraries.txt); do install -m 755 "target/release/lib$name.so" "$bin/"; done
for name in sweepersim-gtk sweepersim; do ln -s "../lib/sweepersim/$name" "$files/bin/$name"; done
install -m 644 "tools/package/linux/$app.desktop" "$files/share/applications/"
metainfo=tools/package/linux/$app.metainfo.xml
newest=$(sed -n 's/.*<release version="\([^"]*\)".*/\1/p' "$metainfo" | head -n 1)
[ "$newest" = "$(cat VERSION)" ] || { echo "$metainfo: newest release is $newest, VERSION is $(cat VERSION)" >&2; exit 1; }
install -m 644 "$metainfo" "$files/share/metainfo/"
cp -R gui/GTK4/icons/hicolor "$files/share/icons/"
install -m 755 .work/unicorn/linux/{libunicorn.so.2,timer.so,dispatch.so,quantum.so} "$bin/worker/"
for name in timer dispatch quantum; do ln -s "$name.so" "$bin/worker/$name.dylib"; done
ln -s libunicorn.so.2 "$bin/worker/libunicorn.so"
ln -s libunicorn.so.2 "$bin/worker/libunicorn.2.dylib"
# The ARM64 emulator and its shim: their names are the 32-bit ones'.
mkdir -p "$bin/worker/a64"
install -m 755 .work/unicorn/linux/a64/{libunicorn.so.2,a64.so} "$bin/worker/a64/"
strip --strip-debug "$bin"/{sweepersim-gtk,sweepersim,sweepersim-unicorn-worker,sweepersim-unicorn-a64-worker,*.so} \
 "$bin"/worker/{libunicorn.so.2,dispatch.so,quantum.so,timer.so,a64/libunicorn.so.2,a64/a64.so}
shopt -s nullglob
# Each robot's directory as in the checkout: descriptions and meshes.
for robot in $(awk -F'\t' '!/^#/ && NF {print $2}' robots/registry.tsv); do
 for f in robots/"$robot"/{*.sdf,robot/*,dock/*}; do
  mkdir -p "$bin/${f%/*}"
  install -m 644 "$f" "$bin/$f"
 done
done
bash tools/package/stage-scenes.sh "$bin/scenes"
install -m 644 tools/telemetry/telemetry-view.{html,js} "$bin/tools/telemetry/"
cargo run --release --locked -p sweepersim-licences -- "$licenses"
