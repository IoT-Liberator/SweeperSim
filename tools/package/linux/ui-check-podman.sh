#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Run ui-check.py in a Fedora container, on a Linux computer with podman.
#   tools/package/linux/ui-check-podman.sh APP.AppImage
# APP may also be target/release/sweepersim-gtk of a build in this checkout.
# A failed run leaves a picture of the display in $UI_CHECK_OUT, by default a
# new temporary folder.
set -euo pipefail
cd "$(dirname "$0")/../../.."
[ $# -eq 1 ] && [ -f "$1" ] || { echo "usage: $0 APP" >&2; exit 2; }
app=$(realpath "$1")
extract=()
case $app in *.AppImage) extract=(--appimage-extract-and-run) ;; esac
out=$(realpath "${UI_CHECK_OUT:-$(mktemp -d)}")
exec podman run --rm --security-opt label=disable -v "$PWD:$PWD:ro" -v "$app:$app:ro" -v "$out:$out" \
  -e UI_CHECK_OUT="$out" -w "$PWD" fedora:45 bash -c '
  dnf -y -q --setopt=install_weak_deps=False --setopt=tsflags=nodocs install ImageMagick xorg-x11-server-Xvfb xorg-x11-xauth xdotool dbus-daemon at-spi2-core python3-gobject \
    gobject-introspection mesa-dri-drivers libglvnd-gles gtk4 libadwaita adwaita-icon-theme adwaita-sans-fonts adwaita-mono-fonts >/tmp/dnf.log 2>&1 || { cat /tmp/dnf.log >&2; exit 1; }
  python3 -B tools/package/linux/ui-check.py "$@"' ui-check "$app" "${extract[@]}"
