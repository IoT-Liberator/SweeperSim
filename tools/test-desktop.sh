#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Compile and run the app's Swift checks against a built bundle.
#   tools/test-desktop.sh [--app PATH.app] [--compile-only]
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
mkdir -p .work/{swift,tmp} "$out"
# Every drawing: all of mechanics/ but the screen.
drawings=()
for file in gui/SwiftUI/mechanics/*.swift; do
  case $file in */MechanicsScreen.swift) ;; *) drawings+=("$file") ;; esac
done
swiftc -parse-as-library -module-cache-path "$PWD/.work/swift" \
  gui/SwiftUI/session/{Transport,Recording,NativeRuntime,NativeView,LinuxPanel,SessionSetup,PoseSource,RobotData,RobotCatalog,RobotLive,RobotLiveFormatting,PhysicsHistory}.swift \
  gui/SwiftUI/scene/{Scan,LidarDepth,HouseScene,SoftSkin,IdealScan,SceneFollow,BrushModel,BrushPath,BrushFloor,BrushLayer}.swift \
  gui/SwiftUI/panels/{FrameLayout,PhysicsPanelData,Chrome,RobotTwin}.swift \
  "${drawings[@]}" \
  gui/SwiftUI/map/{RobotMapLayer,RobotMapView}.swift gui/SwiftUI/app/Strings.swift gui/SwiftUI/drawing/ShellCanvasDrawing.swift \
  tools/check/{Brush,Map,Mechanics,IdealScan}Oracle.swift tools/check/{Session,SoftSkin,RobotLive,RobotLiveFormatting,PhysicsHistory,PhysicsPanel,Mechanics,SceneFollow,RobotMapView,IdealScan,Brush,UIFix,SessionSetup,RobotGeometry}Checks.swift -o .work/session-checks
if [ "$compile_only" = 1 ]; then exit 0; fi
set -o pipefail
contents="$app/Contents"
runtime="$contents/Frameworks/libsweepersim_engine.dylib"
[ -f "$runtime" ] || { echo "Build the app first: tools/build-desktop.sh (missing $runtime)" >&2; exit 1; }
# The checks are not the app's executable, so name the bundle's R16 worker.
export SWEEPERSIM_UNICORN_WORKER="$contents/MacOS/unicorn-worker"
if [ -z "${SWEEPERSIM_FIRMWARE:-}" ]; then
  # The bundle's runtime library only: nothing here needs a vendor image.
  .work/session-checks "$runtime" | tee "$out/session.log"
  echo "Image-free checks passed. Set SWEEPERSIM_FIRMWARE to your own dump to run the board checks."
else
  # The bundle's runtime library, MCU firmware; then the bundle's libraries,
  # the Linux images, the scene and a recordings directory for the board check.
  .work/session-checks "$runtime" "$SWEEPERSIM_FIRMWARE" "$contents/Frameworks" \
    "${SWEEPERSIM_LINUX_DIR:-$(dirname "$(dirname "$SWEEPERSIM_FIRMWARE")")}" "$SWEEPERSIM_V6_SCENE" "$out/recordings" \
    | tee "$out/session.log"
fi
