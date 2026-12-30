#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Compile and run the macOS app's checks (gui/SwiftUI/Tests) against a built bundle.
#   tools/test-macos.sh [--app PATH.app] [--compile-only] [--launch]
# --launch also opens the app's window for 20 s, with settings of its own.
# Without SWEEPERSIM_FIRMWARE only the checks that need no vendor image run. With
# SWEEPERSIM_FIRMWARE (your own dump) and the Linux images, the board checks run too.
# Output goes to target/checks/.
set -eu
cd "$(dirname "$0")/.."
source ./env.sh
app="$PWD/dist/SweeperSim.app"
compile_only=0
launch=0
while [ $# -gt 0 ]; do
  case "$1" in
    --app) app=$2; shift 2 ;;
    --compile-only) compile_only=1; shift ;;
    --launch) launch=1; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
out="$PWD/target/checks"
mkdir -p .work/swift "$out"
cargo run --release --locked -p sweepersim-strings -- gui/strings "$PWD/.work/strings"
bash tools/swift-data.sh .work/strings/SharedData.swift
swiftc -parse-as-library -module-cache-path "$PWD/.work/swift" -import-objc-header gui/mac/words.h \
  gui/SwiftUI/session/{BenchState,McuRows,RunRows,EngineSession,Recording,ChannelList,RunRecording,Rows,RunReader,Snapshots,NativeRuntime,NativeView,RobotRun,RobotRun+Robot,RobotRun+Readouts,RobotRun+Commands,RobotRun+Bench,RobotRun+Session,RobotRun+Updates,Consoles,TraceGaps,SessionSetup,PoseSource,RobotData,RobotCatalog,RobotLive,SensorReadings,Joints,FinishedRows,PhysicsHistory,RobotScreen,Units,PowerFollower,Shortcuts,ShellWords,OpenedFile,LastSession,FirstRun}.swift \
  gui/SwiftUI/scene/{SceneFile,SceneLibrary,LidarScan,LidarDepth,PointCloud,CloudLayer,SceneProjection,SceneTheme,SceneMeshes,SceneRenderer,SceneViewport,SoftSkin,SceneRobot,ReferenceScan,SceneCamera,SceneMarks,BrushControls,SceneLayers,BrushSamples,BrushFloor,BrushLayer,ScenePose,FrameLayout,SceneBackdrop}.swift \
  gui/SwiftUI/panels/{PhysicsPanelData,Chrome,RobotTwin,TileGrid}.swift \
  gui/SwiftUI/mechanics/*.swift \
  gui/SwiftUI/map/{RobotMapModel,RobotMapLayer,RobotMapDrawing,RobotMapComparison,MapModes,LidarScope}.swift .work/strings/{Strings,SharedData}.swift gui/SwiftUI/drawing/CanvasDrawing.swift \
  gui/SwiftUI/Tests/*.swift -o .work/session-checks
if [ "$compile_only" = 1 ]; then exit 0; fi
# The session the app shares with the other apps.
cargo test --release --locked --manifest-path gui/shared/Cargo.toml
# The handle the app has on it, and its header.
cargo test --release --locked -p sweepersim-mac
# The command line, whose recording of a run the app's must equal.
cargo build --release --locked -p sweepersim-engine --bin sweepersim
export SWEEPERSIM_CLI="${CARGO_TARGET_DIR:-$PWD/target}/release/sweepersim"
set -o pipefail
contents="$app/Contents"
runtime="$contents/Frameworks/libsweepersim_mac.dylib"
[ -f "$runtime" ] || { echo "Build the app first: tools/build-macos.sh (missing $runtime)" >&2; exit 1; }
# The name macOS shows in its menus and dialogs.
bundle_name=$(plutil -extract CFBundleName raw "$contents/Info.plist")
[ "$bundle_name" = SweeperSim ] || { echo "the app calls itself $bundle_name" >&2; exit 1; }
# The checks are not the app's executable, so name the bundle's R16 worker.
export SWEEPERSIM_UNICORN_WORKER="$contents/MacOS/sweepersim-unicorn-worker"
# The bundle's virtualisation helper starts a guest of a few instructions.
if [ "$(sysctl -n kern.hv_support 2>/dev/null || echo 0)" = 1 ]; then
  cargo run --release --locked -p sweepersim-hypervisor-worker --example synthetic_guest -- "$out/guest"
  SWEEPERSIM_HYPERVISOR_WORKER="$contents/MacOS/sweepersim-hypervisor-worker" "$SWEEPERSIM_CLI" run \
    --robot switchbot_k10_plus --linux-image "$out/guest/Image" --device-tree "$out/guest/tree.dtb" \
    --scene scenes/bathroom/bathroom.json --for 1s --output "$out/guest/events"
  grep -q '"text":"ready"' "$out/guest/events" || { echo "the bundle's hypervisor worker did not run the guest" >&2; exit 1; }
  echo "HYPERVISOR_WORKER_OK"
else
  echo "This computer cannot virtualise: the bundle's hypervisor worker was not started."
fi
if [ -z "${SWEEPERSIM_FIRMWARE:-}" ]; then
  # The bundle's runtime library only: nothing here needs a vendor image.
  .work/session-checks "$runtime" | tee "$out/session.log"
  echo "Image-free checks passed. Set SWEEPERSIM_FIRMWARE to your own dump to run the board checks."
else
  # The bundle's runtime library, MCU firmware; then the bundle's libraries,
  # the Linux images, the scene and a recordings directory for the board check.
  .work/session-checks "$runtime" "$SWEEPERSIM_FIRMWARE" "$contents/Frameworks" \
    "${SWEEPERSIM_LINUX_DIR:-$(dirname "$(dirname "$SWEEPERSIM_FIRMWARE")")}" "$SWEEPERSIM_SCENE" "$out/recordings" \
    | tee "$out/session.log"
fi
if [ "$launch" = 1 ]; then
  mkdir -p "$out/home"
  HOME="$out/home" CFFIXED_USER_HOME="$out/home" "$contents/MacOS/SweeperSim" > "$out/launch.log" 2>&1 &
  pid=$!
  sleep 20
  kill "$pid" 2>/dev/null || { tail -5 "$out/launch.log" >&2; echo "the app did not stay open for 20 s" >&2; exit 1; }
  echo "LAUNCH_OK"
fi
