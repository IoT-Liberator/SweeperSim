#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Compile and run the macOS app's checks (gui/SwiftUI/Tests) against a built bundle.
#   tools/test-macos.sh [--app PATH.app] [--compile-only]
# Without SWEEPERSIM_FIRMWARE only the checks that need no vendor image run. With
# SWEEPERSIM_FIRMWARE (your own dump) and the Linux images, the board checks run too.
# Output goes to target/checks/.
set -eu
cd "$(dirname "$0")/.."
source ./env.sh
app="$PWD/dist/SweeperSim.app"
compile_only=0
while [ $# -gt 0 ]; do
  case "$1" in
    --app) app=$2; shift 2 ;;
    --compile-only) compile_only=1; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
out="$PWD/target/checks"
mkdir -p .work/swift "$out"
cargo run --release --locked -p sweepersim-strings -- gui/strings "$PWD/.work/strings"
bash tools/swift-data.sh .work/strings/SharedData.swift
# Every drawing: all of mechanics/ but the screen.
drawings=()
for file in gui/SwiftUI/mechanics/*.swift; do
  case $file in */MechanicsScreen.swift) ;; *) drawings+=("$file") ;; esac
done
swiftc -parse-as-library -module-cache-path "$PWD/.work/swift" -import-objc-header crates/engine/src/abi/session.h \
  gui/SwiftUI/session/{BenchState,EngineSession,Recording,RunRecording,Rows,RunReader,Snapshots,NativeRuntime,NativeView,RobotRun,Consoles,TraceGaps,SessionSetup,PoseSource,RobotData,RobotCatalog,RobotLive,RobotLiveFormatting,PhysicsHistory,Units}.swift \
  gui/SwiftUI/scene/{SceneFile,SceneLibrary,LidarScan,LidarDepth,SceneProjection,SceneTheme,SceneMeshes,SceneRenderer,SceneViewport,SoftSkin,SceneRobot,ReferenceScan,SceneCamera,BrushControls,BrushSamples,BrushFloor,BrushLayer}.swift \
  gui/SwiftUI/panels/{FrameLayout,PhysicsPanelData,Chrome,RobotTwin}.swift \
  "${drawings[@]}" \
  gui/SwiftUI/map/{RobotMapModel,RobotMapLayer,RobotMapView,RobotMapComparison}.swift .work/strings/{Strings,SharedData}.swift gui/SwiftUI/drawing/ShellCanvasDrawing.swift \
  gui/SwiftUI/Tests/*.swift -o .work/session-checks
if [ "$compile_only" = 1 ]; then exit 0; fi
# The command line, whose recording of a run the app's must equal.
cargo build --release --locked -p sweepersim-engine --bin sweepersim
export SWEEPERSIM_CLI="${CARGO_TARGET_DIR:-$PWD/target}/release/sweepersim"
set -o pipefail
contents="$app/Contents"
runtime="$contents/Frameworks/libsweepersim_engine.dylib"
[ -f "$runtime" ] || { echo "Build the app first: tools/build-macos.sh (missing $runtime)" >&2; exit 1; }
# The checks are not the app's executable, so name the bundle's R16 worker.
export SWEEPERSIM_UNICORN_WORKER="$contents/MacOS/sweepersim-unicorn-worker"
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
