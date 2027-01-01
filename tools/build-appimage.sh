#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Package the release produced by tools/build-linux.sh as an AppImage on x86_64
# Linux. The image needs a glibc at least as new as the build host's.
#   tools/build-appimage.sh
# APPIMAGETOOL names appimagetool, APPIMAGE_RUNTIME the type 2 runtime file.
set -euo pipefail
cd "$(dirname "$0")/.."
app=org.iot_liberator.SweeperSim
version=$(cat VERSION)
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ && $(uname -m) == x86_64 ]] || exit 2
: "${APPIMAGETOOL:?set APPIMAGETOOL}" "${APPIMAGE_RUNTIME:?set APPIMAGE_RUNTIME}"
out=$PWD/target/dist
mkdir -p "$out" target/appimage
job=$(mktemp -d "$PWD/target/appimage/package.XXXXXXXX")
root=$job/SweeperSim.AppDir
usr=$root/usr
bash tools/package/linux/stage-linux.sh "$usr"
licenses=$usr/share/licenses/$app
mkdir -p "$usr/lib" "$licenses/system"

# Libraries the host must provide: the C library, the graphics stack and the
# display protocol clients. Everything else travels in the image.
host='^(ld-linux.*|libc|libm|libdl|libpthread|librt|libresolv|libgcc_s|libstdc\+\+|libGL|libGLX|libGLdispatch|libEGL|libOpenGL|libgbm|libdrm|libvulkan|libX11|libX11-xcb|libxcb|libwayland-client|libfontconfig|libfreetype|libharfbuzz|libfribidi|libz|libexpat)\.so'
loaders=$(pkg-config --variable=gdk_pixbuf_moduledir gdk-pixbuf-2.0)
mkdir -p "$usr/lib/pixbuf-loaders"
[ -d "$loaders" ] && cp -a "$loaders"/*.so "$usr/lib/pixbuf-loaders/"
bundle_libraries() {
  ldd "$@" 2>/dev/null | awk '$2 == "=>" && $3 ~ /^\// { print $3 }' | sort -u | while read -r library; do
    name=${library##*/}
    # The emulators' libraries stay where they are, found beside what loads them:
    # both architectures' Unicorn has one name.
    [[ $name =~ $host || $library = "$bin"/worker/* || -e $usr/lib/$name ]] && continue
    # A library of the image's own programs is copied, and has its licence here.
    if [[ $library = "$usr"/* ]]; then
      install -m 755 "$library" "$usr/lib/$name"
      continue
    fi
    # The licence of the package each copied library came from: none, no image.
    package=$(rpm -qf --qf '%{NAME}' "$library" 2>/dev/null) ||
      { echo "no package owns $library: it would ship without its licence" >&2; exit 1; }
    install -m 755 "$library" "$usr/lib/$name"
    if [ -d "/usr/share/licenses/$package" ]; then
      cp -a "/usr/share/licenses/$package" "$licenses/system/" 2>/dev/null || true
    fi
    printf '%s  %s  %s\n' "$name" "$(rpm -qf --qf '%{NAME}-%{VERSION}-%{RELEASE}' "$library")" \
      "$(rpm -qf --qf '%{LICENSE}' "$library")" >>"$licenses/system/libraries.txt"
  done
}
bin=$usr/lib/sweepersim
bundle_libraries "$bin/sweepersim-gtk" "$bin/sweepersim" "$bin/sweepersim-unicorn-worker" \
  "$bin/sweepersim-unicorn-a64-worker" "$bin"/*.so "$bin"/worker/*.so "$bin"/worker/a64/*.so "$usr"/lib/pixbuf-loaders/*.so

mkdir -p "$usr/share/glib-2.0/schemas" "$usr/share/icons"
cp -a /usr/share/glib-2.0/schemas/org.gtk.gtk4.*.xml /usr/share/glib-2.0/schemas/org.gnome.desktop.*.xml \
  "$usr/share/glib-2.0/schemas/" 2>/dev/null || true
glib-compile-schemas "$usr/share/glib-2.0/schemas"
cp -a /usr/share/icons/Adwaita "$usr/share/icons/"

cat >"$root/AppRun" <<'RUN'
#!/bin/sh
here=$(dirname "$(readlink -f "$0")")
# Called by a link named sweepersim, the image is the command line.
case ${ARGV0##*/} in
  sweepersim) exec "$here/usr/lib/sweepersim/sweepersim" "$@" ;;
esac
export LD_LIBRARY_PATH="$here/usr/lib:$here/usr/lib/sweepersim${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export XDG_DATA_DIRS="$here/usr/share:${XDG_DATA_DIRS:-/usr/local/share:/usr/share}"
export GSETTINGS_SCHEMA_DIR="$here/usr/share/glib-2.0/schemas"
cache="${XDG_RUNTIME_DIR:-/tmp}/sweepersim-pixbuf.$$"
if command -v "$here/usr/lib/gdk-pixbuf-query-loaders" >/dev/null 2>&1; then
  "$here/usr/lib/gdk-pixbuf-query-loaders" "$here"/usr/lib/pixbuf-loaders/*.so >"$cache" &&
    export GDK_PIXBUF_MODULE_FILE="$cache"
fi
exec "$here/usr/lib/sweepersim/sweepersim-gtk" "$@"
RUN
chmod 755 "$root/AppRun"
query=$(command -v gdk-pixbuf-query-loaders-64 || command -v gdk-pixbuf-query-loaders || true)
if [ -n "$query" ]; then install -m 755 "$query" "$usr/lib/gdk-pixbuf-query-loaders"; fi
cp "tools/package/linux/$app.desktop" "gui/GTK4/icons/hicolor/scalable/apps/$app.svg" "$root/"

image="SweeperSim-$version-linux-x86_64.AppImage"
ARCH=x86_64 "$APPIMAGETOOL" --appimage-extract-and-run --runtime-file "$APPIMAGE_RUNTIME" "$root" "$out/$image"
(cd "$out" && sha256sum "$image" >"$image.sha256" && sha256sum --check "$image.sha256")
printf 'AppImage %s/%s\n' "$out" "$image"
