#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build SweeperSim and its MCU bench. The default scene travels in the bundle.
#   --app PATH.app       build this bundle instead; the bench copy goes beside
#                        it as "NAME MCU Bench.app" unless --no-bench
#   --bundle-id ID       its CFBundleIdentifier (default org.iotliberator.sweepersim;
#                        the bench copy adds .banc)
#   --name NAME          its CFBundleName (default SweeperSim)
#   --scene FILE         the default scene (V6SceneReference; default
#                        $SWEEPERSIM_V6_SCENE). A build never writes a scene file.
#   --extra-scene FILE   a further scene the app offers in File > Scene
#                        (SceneReferences); repeat for more
#   --work DIR           a build from a working copy: take the Cargo home, the
#                        temporary directory and the prebuilt Unicorn library
#                        and shims (DIR/.work/allwinner-r16/fast) from the workspace DIR
#   --no-bench           no bench copy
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
bench="$PWD/dist/S50 MCU Bench.app"
bundle_id=org.iotliberator.sweepersim
name=SweeperSim
scene=""
extras=()
work=""
with_bench=1
while [ $# -gt 0 ]; do
  case "$1" in
    --app) need "$@"; app=$(absolute "$2"); bench="$(dirname "$app")/$(basename "$app" .app) MCU Bench.app"; shift 2 ;;
    --bundle-id) need "$@"; bundle_id=$2; shift 2 ;;
    --name) need "$@"; name=$2; shift 2 ;;
    --scene) need "$@"; scene=$(absolute "$2"); shift 2 ;;
    --extra-scene) need "$@"; extras+=("$(absolute "$2")"); shift 2 ;;
    --work) need "$@"; work=$(absolute "$2"); shift 2 ;;
    --no-bench) with_bench=0; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
case "$app" in *.app) ;; *) echo "--app must name a .app bundle" >&2; exit 2 ;; esac
packaged_scene="$PWD/scenes/default/house.json"
scene=${scene:-$SWEEPERSIM_V6_SCENE}
for file in "$scene" ${extras[@]+"${extras[@]}"}; do
  [ -f "$file" ] || { echo "scene $file does not exist" >&2; exit 2; }
done

cargo_args=(--release --locked)
if [ -n "$work" ]; then
  if [ "${CARGO_NET_OFFLINE:-}" = true ]; then cargo_args+=(--offline); fi
  export CARGO_TARGET_DIR="${work_target:-$CARGO_TARGET_DIR}"
  export CARGO_HOME="$work/.work/cargo" TMPDIR="$work/.work/tmp"
  unicorn="$work/.work/allwinner-r16/fast"
else
  unicorn="$PWD/.work/allwinner-r16/fast"
  mkdir -p .work/{cargo,tmp}
fi
cargo build "${cargo_args[@]}" -p sim-core --bin sweepersim-bench --lib
# Trusted public examples. SIL libraries and board nodes are separate interfaces.
cargo build "${cargo_args[@]}" --manifest-path firmware/Cargo.toml --lib \
  -p sweepersim-fw-s50 -p sweepersim-node-s50-ap
# The SIL example without a firmware profile, for the robots that are not the S50.
cargo build "${cargo_args[@]}" -p native-firmware-example
examples=(libsweepersim_fw_s50 libsweepersim_node_s50_ap libnative_firmware_example)
if [ -n "$work" ]; then
  # The worker only; Unicorn and its shims are the workspace's.
  cargo build "${cargo_args[@]}" -p unicorn-worker
else
  bash tools/build-allwinner-r16.sh
fi
xcodegen generate --spec project.yml
xcodebuild -project SweeperSim.xcodeproj -scheme SweeperSim -configuration Release \
  -derivedDataPath "$PWD/.work/xcode" -destination 'generic/platform=macOS' build
executable="$PWD/.work/xcode/Build/Products/Release/SweeperSim"

frameworks="$app/Contents/Frameworks"
mkdir -p "$app/Contents/"{MacOS,Frameworks}
# Everything runs inside the app now. An older bundle may still hold the
# helper that the MCU inspector used to launch.
rm -rf "$app/Contents/Helpers"
install -m 755 "$executable" "$app/Contents/MacOS/SweeperSim"

# The icon: Assets.car for the current system, an .icns for everything else.
mkdir -p "$app/Contents/Resources" "$PWD/.work"
xcrun actool gui/SwiftUI/Assets.xcassets --compile "$app/Contents/Resources" --platform macosx \
  --minimum-deployment-target 26.0 --app-icon AppIcon-macOS \
  --output-partial-info-plist "$PWD/.work/icon.plist" --errors --warnings >/dev/null

# The interface reads its robot description and analyzer channel list from
# the specification data, which travels in the bundle.
mkdir -p "$app/Contents/Resources/scenes/default"
install -m 644 scenes/default/{house.json,house.mesh,house.view,surfaces.xml,furniture.xml} \
  "$app/Contents/Resources/scenes/default/"
# "Small room (example)" of the session screen.
mkdir -p "$app/Contents/Resources/scenes/example"
install -m 644 examples/native-firmware/scenes/room.json "$app/Contents/Resources/scenes/example/"
# The robot descriptions keep their places under robots/: the default scene
# names its station as ../../robots/s50/dock.sdf. Left-overs of an older
# layout in a reused bundle go first. The app draws its own meshes.
rm -rf "$app/Contents/Resources/robots" "$app/Contents/Resources/docks"
mkdir -p "$app/Contents/Resources/robots"
install -m 644 robots/registry.tsv "$app/Contents/Resources/robots/"
for sdf in robots/*/*.sdf; do
  mkdir -p "$app/Contents/Resources/$(dirname "$sdf")"
  install -m 644 "$sdf" "$app/Contents/Resources/$sdf"
done
if [ -n "$work" ]; then mkdir -p .work/allwinner-r16 && cp "$work/.work/allwinner-r16/unicorn-2.1.4.tar.gz" .work/allwinner-r16/; fi
bash tools/package/bundle-licences.sh "$app"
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
# >>> engine/unicorn-worker: Unicorn runs in this GPL-2.0-only helper process,
# never in the app. The runtime looks for it beside the app's executable.
install -m 755 "${CARGO_TARGET_DIR:-target}/release/unicorn-worker" "$app/Contents/MacOS/unicorn-worker"
codesign --force --sign - "$app/Contents/MacOS/unicorn-worker"
# <<< engine/unicorn-worker

# Finder launches do not inherit the checkout's environment, so the locations
# of the user's own images are recorded at build time.
plist="$app/Contents/Info.plist"
rm -f "$plist"
plutil -create xml1 "$plist"
put() { plutil -insert "$1" -string "$2" "$plist"; }
put CFBundleExecutable SweeperSim
put CFBundleIdentifier "$bundle_id"
put CFBundleName "$name"
put CFBundleShortVersionString "${SWEEPERSIM_VERSION:-0.1.0}"
put CFBundleVersion 1
put CFBundlePackageType APPL
put CFBundleIconFile AppIcon-macOS
put CFBundleIconName AppIcon-macOS
put LSMinimumSystemVersion 26.0
plutil -insert NSHighResolutionCapable -bool YES "$plist"
if [ -n "$SWEEPERSIM_FIRMWARE" ]; then put FirmwareReference "$SWEEPERSIM_FIRMWARE"; fi
# Where this build records runs, instead of the application data directory.
if [ -n "${SWEEPERSIM_RECORDINGS_DIR:-}" ]; then put RecordingsDirectory "$(absolute "$SWEEPERSIM_RECORDINGS_DIR")"; fi
if [ "$scene" != "$packaged_scene" ]; then put V6SceneReference "$scene"; fi
# Further scenes for File > Scene, after the default.
if [ ${#extras[@]} -gt 0 ]; then
  plutil -insert SceneReferences -array "$plist"
  for file in "${extras[@]}"; do plutil -insert SceneReferences -string "$file" -append "$plist"; done
fi
# Image, diag.Image, params, fex.bin, flat.cpio and app/start.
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

[ "$with_bench" = 1 ] || exit 0
# The same build opened on the MCU bench: pins, registers and the chassis
# drawing instead of the robot window.
rm -rf "$bench"
cp -R "$app" "$bench"
plutil -replace CFBundleIdentifier -string "$bundle_id.banc" "$bench/Contents/Info.plist"
plutil -replace CFBundleName -string "S50 MCU Bench" "$bench/Contents/Info.plist"
plutil -insert LSEnvironment -json '{"SWEEPERSIM_LAYOUT":"banc"}' "$bench/Contents/Info.plist"
codesign --force --sign - "$bench"
codesign --verify --deep --strict "$bench"
printf 'Built %s\n' "$bench"
