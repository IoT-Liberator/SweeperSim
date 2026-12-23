#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Lay out the Linux release under PREFIX (bin, lib, share), with licences and
# the worker's sources. Used by build-flatpak.sh and build-appimage.sh after
# tools/build-gtk.sh.
#   tools/stage-linux.sh PREFIX SCRATCH
set -euo pipefail
cd "$(dirname "$0")/.."
[ $# -eq 2 ] || { echo "usage: $0 PREFIX SCRATCH" >&2; exit 2; }
app=org.iotliberator.SweeperSim
files=$1
job=$2
bin=$files/lib/sweepersim
licenses=$files/share/licenses/$app
src=$job/worker-source
mkdir -p "$files/bin" "$files/share/applications" "$files/share/icons/hicolor/scalable/apps" \
 "$bin"/{worker,models/scene,robots,examples/native-firmware/scenes,tools} "$licenses" "$src"/{crates,tools/r16,.work/r16}
install -m 755 target/release/{sweepersim-gtk,unicorn-worker,libs50_runtime.so,libnative_firmware_example.so,libsweepersim_fw_s50.so} "$bin/"
# GNOME 51 supplies OpenSSL 3. Fedora 45 links the simulation library to
# OpenSSL 4. Ship that SONAME separately and leave the platform ABI alone.
if readelf -d "$bin/libs50_runtime.so" | grep -F '[libcrypto.so.4]' >/dev/null; then
 install -m 755 /usr/lib64/libcrypto.so.4 "$files/lib/libcrypto.so.4"
 install -m 644 /usr/share/licenses/openssl-libs/LICENSE.txt "$licenses/OpenSSL-LICENSE.txt"
fi
ln -s ../lib/sweepersim/sweepersim-gtk "$files/bin/sweepersim-gtk"
install -m 644 "tools/flatpak/$app.desktop" "$files/share/applications/"
install -m 644 "tools/flatpak/$app.svg" "$files/share/icons/hicolor/scalable/apps/"
install -m 755 .work/r16/linux/{libunicorn.so.2,timer.so,dispatch.so,quantum.so} "$bin/worker/"
for name in timer dispatch quantum; do ln -s "$name.so" "$bin/worker/$name.dylib"; done
ln -s libunicorn.so.2 "$bin/worker/libunicorn.so"
ln -s libunicorn.so.2 "$bin/worker/libunicorn.2.dylib"
strip --strip-debug "$bin"/{sweepersim-gtk,unicorn-worker,*.so} "$bin"/worker/{libunicorn.so.2,dispatch.so,quantum.so,timer.so}
shopt -s nullglob
for id in 1 2 4; do
 mkdir -p "$bin/models/scene/$id"
 install -m 644 models/scene/"$id"/{scene.json,mesh.bin} "$bin/models/scene/$id/"
 for texture in models/scene/"$id"/diffuse-*.png; do install -m 644 "$texture" "$bin/models/scene/$id/";done
done
for robot in roborock-s50 roborock-s6-pure xiaomi-mjstg1; do
 install -m 644 "robots/$robot.sdf" "$bin/robots/"
done
mkdir -p "$bin/scenes/default" "$bin/docks"
install -m 644 scenes/default/{house.json,house.mesh,house.view,surfaces.xml,furniture.xml} "$bin/scenes/default/"
# The default scene names its station as ../../docks/...
install -m 644 docks/roborock-s50.sdf "$bin/docks/"
install -m 644 examples/native-firmware/scenes/room.json "$bin/examples/native-firmware/scenes/"
install -m 644 tools/telemetry-view.{html,js} "$bin/tools/"
install -m 644 LICENSE NOTICE THIRD-PARTY-NOTICES.txt "$licenses/"
install -m 644 crates/cortexsim-core/NOTICE "$licenses/cortexsim-core-NOTICE"
for name in cortexsim-core unicorn-worker sim-ipc-proto r16-soc;do
 for f in crates/"$name"/LICENSE*;do install -m 644 "$f" "$licenses/$name-${f##*/}";done
done
# Corresponding rebuild inputs for the private worker libraries and process.
echo '00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff  .work/r16/unicorn-2.1.4.tar.gz' | sha256sum --check
install -m 644 .work/r16/unicorn-2.1.4.tar.gz "$src/.work/r16/"
install -m 644 tools/build-unicorn-linux.sh "$src/tools/"
install -m 644 tools/r16/{arm_dispatch.c,quantum.c,timer.rs,unicorn-2.1.4-speed.patch} "$src/tools/r16/"
install -m 644 Cargo.lock NOTICE "$src/"
printf '[workspace]\nmembers = ["crates/sim-ipc-proto","crates/r16-soc","crates/unicorn-worker"]\nresolver = "2"\n[profile.release]\ndebug = 1\n' >"$src/Cargo.toml"
for name in sim-ipc-proto r16-soc unicorn-worker; do
 mkdir -p "$src/crates/$name/src"
 install -m 644 crates/"$name"/{Cargo.toml,LICENSE*} "$src/crates/$name/"
 (cd "crates/$name" && find src -type f -name '*.rs' -exec cp --parents '{}' "$src/crates/$name/" \; )
done
printf 'On x86_64 Linux with Rust, CMake, GCC, Ninja and patch installed, run\n\n    cargo build --release -p unicorn-worker\n    bash tools/build-unicorn-linux.sh 1\n\nThe libraries go in worker/ next to unicorn-worker. Preserve the symlinks.\n' >"$src/README.md"
tar -C "$job" -czf "$licenses/worker-source.tar.gz" worker-source
