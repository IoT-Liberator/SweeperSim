#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build a command-line exporter with the same model sources as the Mac UI.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
destination=${1:-"$root/robots"}
mkdir -p "$root/.work" "$destination"
work=$(mktemp -d "$root/.work/scene-export.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
export HOME="$work" CFFIXED_USER_HOME="$work" TMPDIR="$work"
export S50_LABEL_SVG="$work/nonexistent.svg"
# Use only the layout declaration, without the runtime or a boot image.
sed -n '/^struct PhysicsV1:/,/^}/p' "$root/gui/SwiftUI/session/PhysicsHistory.swift" > "$work/Frame.swift"
xcrun swiftc -parse-as-library -O -module-cache-path "$work/modules" \
    "$root"/gui/SwiftUI/mechanics/{MechanicsKit,MechanicsModel,MechanicsStage,S50Dock,S50Housing,S50Underside,S6PureModel,MJSTG1Model}.swift \
    "$work/Frame.swift" "$root/tools/check/MechanicsOracle.swift" "$root/tools/build/ExportMechanics.swift" -o "$work/export"
"$work/export" "$root/robots" "$destination"
