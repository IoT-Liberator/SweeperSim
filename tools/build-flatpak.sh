#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Package the release produced by tools/build-linux.sh on x86_64 Linux.
set -euo pipefail
cd "$(dirname "$0")/.."
app=org.iot_liberator.SweeperSim
version=$(cat VERSION)
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ && $(uname -m) == x86_64 ]] || exit 2
out=$PWD/target/dist
mkdir -p "$out" target/flatpak
job=$(mktemp -d "$PWD/target/flatpak/package.XXXXXXXX")
tree=$job/app
files=$tree/files
mkdir -p "$tree/var"
printf '[Application]\nname=%s\nruntime=org.gnome.Platform/x86_64/51\nsdk=org.gnome.Sdk/x86_64/51\n' "$app" >"$tree/metadata"
bash tools/package/linux/stage-linux.sh "$files"
flatpak build-finish --command=sweepersim-gtk --socket=wayland --socket=fallback-x11 --device=dri "$tree"
flatpak build-export "$job/repo" "$tree" stable
bundle="SweeperSim-$version-linux-x86_64.flatpak"
flatpak build-bundle --runtime-repo=https://dl.flathub.org/repo/flathub.flatpakrepo "$job/repo" "$job/$bundle" "$app" stable
install -m 644 "$job/$bundle" "$out/$bundle"
(cd "$out" && sha256sum "$bundle" >"$bundle.sha256" && sha256sum --check "$bundle.sha256")
printf 'Flatpak %s/%s\nBuild directory %s\n' "$out" "$bundle" "$job"
