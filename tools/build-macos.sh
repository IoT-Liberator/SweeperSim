#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build the macOS app, SweeperSim.app. The default scene travels in the bundle.
#   --app PATH.app       build this bundle instead
#   --bundle-id ID       its CFBundleIdentifier (default org.iotliberator.sweepersim)
#   --name NAME          its CFBundleName (default SweeperSim)
#   --scene FILE         the default scene (DefaultScene; default
#                        $SWEEPERSIM_SCENE). A build never writes a scene file.
#   --extra-scene FILE   a further scene the app offers in File > Scene
#                        (SceneReferences); repeat for more
#   --work DIR           a build from a working copy: take the Cargo home, the
#                        temporary directory and the prebuilt Unicorn library
#                        and shims (DIR/.work/unicorn/macos) from the workspace DIR
#
# Scene paths are recorded in the built bundle's Info.plist only.
set -eu
caller=$PWD
cd "$(dirname "$0")/.."
# env.sh sets the checkout default. A working copy may have its own target.
work_target=${CARGO_TARGET_DIR:-}
source ./env.sh

absolute() { case "$1" in /*) printf '%s' "$1" ;; *) printf '%s/%s' "$caller" "$1" ;; esac; }
need() { [ $# -ge 2 ] && [ -n "$2" ] || { echo "$1 needs a value" >&2; exit 2; }; }
app="$PWD/dist/SweeperSim.app"
bundle_id=org.iotliberator.sweepersim
name=SweeperSim
scene=""
extras=()
work=""
while [ $# -gt 0 ]; do
  case "$1" in
    --app) need "$@"; app=$(absolute "$2"); shift 2 ;;
    --bundle-id) need "$@"; bundle_id=$2; shift 2 ;;
    --name) need "$@"; name=$2; shift 2 ;;
    --scene) need "$@"; scene=$(absolute "$2"); shift 2 ;;
    --extra-scene) need "$@"; extras+=("$(absolute "$2")"); shift 2 ;;
    --work) need "$@"; work=$(absolute "$2"); shift 2 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
case "$app" in *.app) ;; *) echo "--app must name a .app bundle" >&2; exit 2 ;; esac
packaged_scene="$PWD/scenes/default/house.json"
scene=${scene:-$SWEEPERSIM_SCENE}
for file in "$scene" ${extras[@]+"${extras[@]}"}; do
  [ -f "$file" ] || { echo "scene $file does not exist" >&2; exit 2; }
done

cargo_args=(--release --locked)
if [ -n "$work" ]; then
  if [ "${CARGO_NET_OFFLINE:-}" = true ]; then cargo_args+=(--offline); fi
  export CARGO_TARGET_DIR="${work_target:-$CARGO_TARGET_DIR}"
  export CARGO_HOME="$work/.work/cargo" TMPDIR="$work/.work/tmp"
  mkdir -p "$TMPDIR"
  unicorn="$work/.work/unicorn/macos"
else
  unicorn="$PWD/.work/unicorn/macos"
fi
cargo build "${cargo_args[@]}" -p sweepersim-engine --bin sweepersim-bench --lib
# Trusted public examples. SIL libraries and board nodes are separate interfaces.
cargo build "${cargo_args[@]}" --manifest-path firmware/Cargo.toml --lib \
  -p sweepersim-fw-s50 -p sweepersim-node-s50-ap
# The demo firmware: the S50's, and the one for any other robot.
cargo build "${cargo_args[@]}" --manifest-path examples/sweep-s50/Cargo.toml -p sweep-firmware
cargo build "${cargo_args[@]}" -p minimal-universal
examples=(libsweepersim_fw_s50 libsweepersim_node_s50_ap libsweep_firmware libminimal_universal)
# With --work, Unicorn and its shims are the workspace's.
if [ -z "$work" ]; then bash tools/unicorn/build.sh; fi
cargo build "${cargo_args[@]}" -p sweepersim-unicorn-worker
# The app's texts: its accessors, compiled with it, and the catalog of the bundle.
cargo run "${cargo_args[@]}" -p sweepersim-strings -- gui/strings "$PWD/.work/strings"
xcodegen generate --spec project.yml
xcodebuild -project SweeperSim.xcodeproj -scheme SweeperSim -configuration Release \
  -derivedDataPath "$PWD/.work/xcode" -destination 'generic/platform=macOS' build
executable="$PWD/.work/xcode/Build/Products/Release/SweeperSim"

frameworks="$app/Contents/Frameworks"
mkdir -p "$app/Contents/"{MacOS,Frameworks}
install -m 755 "$executable" "$app/Contents/MacOS/SweeperSim"

# The icon: Assets.car for the current system, an .icns for everything else.
mkdir -p "$app/Contents/Resources" "$PWD/.work"
xcrun actool gui/SwiftUI/Assets.xcassets --compile "$app/Contents/Resources" --platform macosx \
  --minimum-deployment-target 26.0 --app-icon AppIcon-macOS \
  --output-partial-info-plist "$PWD/.work/icon.plist" --errors --warnings >/dev/null

xcrun xcstringstool compile "$PWD/.work/strings/Localizable.xcstrings" --output-directory "$app/Contents/Resources"

# The interface reads its panel keys and analyzer channel list from
# gui/shared/data, which travels in the bundle (see below).
mkdir -p "$app/Contents/Resources/scenes/default"
install -m 644 scenes/default/{house.json,house.mesh,house.view,surfaces.xml,furniture.xml} \
  "$app/Contents/Resources/scenes/default/"
# "Small room (example)" of the session screen.
install -m 644 scenes/room.json "$app/Contents/Resources/scenes/"
# The robot descriptions keep their places under robots/: the default scene
# names its station as ../../robots/s50/dock.sdf. A reused bundle is emptied
# of them first. The app draws its own meshes.
rm -rf "$app/Contents/Resources/robots"
mkdir -p "$app/Contents/Resources/robots"
install -m 644 robots/registry.tsv "$app/Contents/Resources/robots/"
for sdf in robots/*/*.sdf; do
  mkdir -p "$app/Contents/Resources/$(dirname "$sdf")"
  install -m 644 "$sdf" "$app/Contents/Resources/$sdf"
done
source tools/unicorn/version.env
rm -rf "$app/Contents/Resources/Licenses"
cargo run "${cargo_args[@]}" -p sweepersim-licences -- "$app/Contents/Resources/Licenses" \
  --unicorn-archive "${work:-$PWD}/.work/unicorn/unicorn-$UNICORN_VERSION.tar.gz"
install -m 644 gui/shared/data/robot-s50.json gui/shared/data/analyzer-channels.json \
  "$app/Contents/Resources/"

# The Linux board runs inside the app. Unicorn and its three shims travel in
# the bundle and resolve each other there, not through the checkout.
install -m 755 "$CARGO_TARGET_DIR/release/libsweepersim_engine.dylib" "$frameworks/libsweepersim_engine.dylib"
for library in "${examples[@]}"; do
  install -m 755 "$CARGO_TARGET_DIR/release/$library.dylib" "$frameworks/$library.dylib"
done
install -m 755 "$unicorn/libunicorn.2.dylib" "$frameworks/libunicorn.2.dylib"
for shim in quantum dispatch timer; do
  install -m 755 "$unicorn/$shim.dylib" "$frameworks/$shim.dylib"
  install_name_tool -change @rpath/libunicorn.2.dylib @loader_path/libunicorn.2.dylib \
    "$frameworks/$shim.dylib"
done
# Unicorn runs in this GPL-2.0-only helper process,
# never in the app. The runtime looks for it beside the app's executable.
install -m 755 "${CARGO_TARGET_DIR:-target}/release/sweepersim-unicorn-worker" "$app/Contents/MacOS/sweepersim-unicorn-worker"
codesign --force --sign - "$app/Contents/MacOS/sweepersim-unicorn-worker"

# Finder launches do not inherit the checkout's environment, so the locations
# of the user's own images are recorded at build time.
plist="$app/Contents/Info.plist"
rm -f "$plist"
plutil -create xml1 "$plist"
put() { plutil -insert "$1" -string "$2" "$plist"; }
put CFBundleExecutable SweeperSim
put CFBundleIdentifier "$bundle_id"
put CFBundleName "$name"
put CFBundleShortVersionString "$(cat VERSION)"
put CFBundleVersion 1
put CFBundlePackageType APPL
put CFBundleIconFile AppIcon-macOS
put CFBundleIconName AppIcon-macOS
put LSMinimumSystemVersion 26.0
plutil -insert NSHighResolutionCapable -bool YES "$plist"
if [ -n "$SWEEPERSIM_FIRMWARE" ]; then put FirmwareReference "$SWEEPERSIM_FIRMWARE"; fi
# Where this build records runs, instead of the application data directory.
if [ -n "${SWEEPERSIM_RECORDINGS_DIR:-}" ]; then put RecordingsDirectory "$(absolute "$SWEEPERSIM_RECORDINGS_DIR")"; fi
if [ "$scene" != "$packaged_scene" ]; then put DefaultScene "$scene"; fi
# Further scenes for File > Scene, after the default.
if [ ${#extras[@]} -gt 0 ]; then
  plutil -insert SceneReferences -array "$plist"
  for file in "${extras[@]}"; do plutil -insert SceneReferences -string "$file" -append "$plist"; done
fi
# Image, params, fex.bin, flat.cpio and app/start.
linux_root=${SWEEPERSIM_LINUX_DIR:-}
if [ -z "$linux_root" ] && [ -n "$SWEEPERSIM_FIRMWARE" ]; then
  linux_root=$(dirname "$(dirname "$SWEEPERSIM_FIRMWARE")")
fi
if [ -n "$linux_root" ]; then put AllwinnerR16LinuxRoot "$linux_root"; fi

for library in libunicorn.2 quantum dispatch timer libsweepersim_engine "${examples[@]}"; do
  # The build directory does not belong in a shipped library's own name.
  install_name_tool -id "@rpath/$library.dylib" "$frameworks/$library.dylib" 2>/dev/null
  codesign --force --sign - "$frameworks/$library.dylib"
done
codesign --force --sign - "$app"
codesign --verify --deep --strict --verbose=2 "$app"
printf 'Built %s\n' "$app"
