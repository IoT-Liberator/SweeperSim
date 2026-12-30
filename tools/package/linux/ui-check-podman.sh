#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Run ui-check.py in a Fedora container, on a Linux computer with podman.
#   tools/package/linux/ui-check-podman.sh APP.AppImage
# APP may also be target/release/sweepersim-gtk of a build in this checkout.
set -euo pipefail
cd "$(dirname "$0")/../../.."
[ $# -eq 1 ] && [ -f "$1" ] || { echo "usage: $0 APP" >&2; exit 2; }
app=$(realpath "$1")
extract=()
case $app in *.AppImage) extract=(--appimage-extract-and-run) ;; esac
exec podman run --rm --security-opt label=disable -v "$PWD:$PWD:ro" -v "$app:$app:ro" -w "$PWD" fedora:45 bash -c '
  dnf -y -q install xorg-x11-server-Xvfb xorg-x11-xauth xdotool dbus-daemon at-spi2-core python3-gobject \
    mesa-dri-drivers gtk4 libadwaita adwaita-icon-theme adwaita-sans-fonts adwaita-mono-fonts >/dev/null
  python3 -B tools/package/linux/ui-check.py "$@"' ui-check "$app" "${extract[@]}"
