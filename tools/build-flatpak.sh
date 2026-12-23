#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Package the release produced by tools/build-gtk.sh on x86_64 or aarch64
# Linux. The GNOME runtime exists for those two only.
set -euo pipefail
cd "$(dirname "$0")/.."
app=org.iotliberator.SweeperSim
version=${1:-0.1.5}
arch=$(uname -m)
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ && $arch =~ ^(x86_64|aarch64)$ ]] || exit 2
out=$PWD/target/dist
mkdir -p "$out" target/flatpak
job=$(mktemp -d "$PWD/target/flatpak/package.XXXXXXXX")
tree=$job/app
files=$tree/files
mkdir -p "$tree/var"
printf '[Application]\nname=%s\nruntime=org.gnome.Platform/%s/51\nsdk=org.gnome.Sdk/%s/51\n' "$app" "$arch" "$arch" >"$tree/metadata"
bash tools/package/stage-linux.sh "$files" "$job"
flatpak build-finish --command=sweepersim-gtk --socket=wayland --socket=fallback-x11 --device=dri "$tree"
flatpak build-export "$job/repo" "$tree" stable
bundle="SweeperSim-$version-linux-$arch.flatpak"
flatpak build-bundle --runtime-repo=https://dl.flathub.org/repo/flathub.flatpakrepo "$job/repo" "$job/$bundle" "$app" stable
install -m 644 "$job/$bundle" "$out/$bundle"
(cd "$out" && sha256sum "$bundle" >"$bundle.sha256" && sha256sum --check "$bundle.sha256")
printf 'Flatpak %s/%s\nBuild directory %s\n' "$out" "$bundle" "$job"
