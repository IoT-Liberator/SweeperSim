#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Lay out the Linux release under PREFIX (bin, lib, share), with licences and
# the worker's sources. Used by build-flatpak.sh and build-appimage.sh after
# tools/build-linux.sh.
#   tools/package/linux/stage-linux.sh PREFIX
set -euo pipefail
cd "$(dirname "$0")/../../.."
[ $# -eq 1 ] || { echo "usage: $0 PREFIX" >&2; exit 2; }
app=org.iotliberator.SweeperSim
files=$1
bin=$files/lib/sweepersim
licenses=$files/share/licenses/$app
mkdir -p "$files/bin" "$files/share/applications" "$files/share/icons" \
 "$bin"/{worker,robots,examples/native-firmware/scenes,tools/telemetry} "$licenses"
install -m 755 target/release/{sweepersim-gtk,sweepersim-unicorn-worker,libsweepersim_engine.so,libnative_firmware_example.so,libsweepersim_fw_s50.so} "$bin/"
# GNOME 51 supplies OpenSSL 3. Fedora 45 links the simulation library to
# OpenSSL 4. Ship that SONAME separately and leave the platform ABI alone.
if readelf -d "$bin/libsweepersim_engine.so" | grep -F '[libcrypto.so.4]' >/dev/null; then
 install -m 755 /usr/lib64/libcrypto.so.4 "$files/lib/libcrypto.so.4"
 install -m 644 /usr/share/licenses/openssl-libs/LICENSE.txt "$licenses/OpenSSL-LICENSE.txt"
fi
ln -s ../lib/sweepersim/sweepersim-gtk "$files/bin/sweepersim-gtk"
install -m 644 "tools/package/linux/$app.desktop" "$files/share/applications/"
cp -R gui/GTK4/icons/hicolor "$files/share/icons/"
install -m 755 .work/unicorn/linux/{libunicorn.so.2,timer.so,dispatch.so,quantum.so} "$bin/worker/"
for name in timer dispatch quantum; do ln -s "$name.so" "$bin/worker/$name.dylib"; done
ln -s libunicorn.so.2 "$bin/worker/libunicorn.so"
ln -s libunicorn.so.2 "$bin/worker/libunicorn.2.dylib"
strip --strip-debug "$bin"/{sweepersim-gtk,sweepersim-unicorn-worker,*.so} "$bin"/worker/{libunicorn.so.2,dispatch.so,quantum.so,timer.so}
shopt -s nullglob
# Each robot's directory as in the checkout: descriptions and meshes.
for robot in $(awk -F'\t' '!/^#/ && NF {print $2}' robots/registry.tsv); do
 for f in robots/"$robot"/{*.sdf,robot/{scene.json,mesh.bin,diffuse-*.png},dock/{scene.json,mesh.bin,diffuse-*.png}}; do
  mkdir -p "$bin/${f%/*}"
  install -m 644 "$f" "$bin/$f"
 done
done
mkdir -p "$bin/scenes/default"
install -m 644 scenes/default/{house.json,house.mesh,house.view,surfaces.xml,furniture.xml} "$bin/scenes/default/"
install -m 644 examples/native-firmware/scenes/room.json "$bin/examples/native-firmware/scenes/"
install -m 644 tools/telemetry/telemetry-view.{html,js} "$bin/tools/telemetry/"
cargo run --release --locked -p sweepersim-licences -- "$licenses"
