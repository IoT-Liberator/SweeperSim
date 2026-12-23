#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build a command-line exporter with the same model sources as the Mac UI.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
destination=${1:-"$root/robots"}
mkdir -p "$root/.work" "$destination"
# The list of robots comes from the engine; SWEEPERSIM_ENGINE names a built one.
engine=${SWEEPERSIM_ENGINE:-}
if [ -z "$engine" ]; then
    (cd "$root" && source ./env.sh && cargo build --release --locked -p sweepersim-engine --lib)
    engine="$root/target/release/libsweepersim_engine.dylib"
fi
export SWEEPERSIM_ENGINE="$engine"
work=$(mktemp -d "$root/.work/scene-export.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
export HOME="$work" CFFIXED_USER_HOME="$work" TMPDIR="$work"
export SWEEPERSIM_LABEL_SVG="$work/nonexistent.svg"
# Use only the layout declaration, without a boot image.
sed -n '/^struct PhysicsV1:/,/^}/p' "$root/gui/SwiftUI/session/PhysicsHistory.swift" > "$work/Frame.swift"
# Every drawing: all of mechanics/ but the screen.
drawings=()
for file in "$root"/gui/SwiftUI/mechanics/*.swift; do
    case $file in */MechanicsScreen.swift) ;; *) drawings+=("$file") ;; esac
done
xcrun swiftc -parse-as-library -O -module-cache-path "$work/modules" \
    "${drawings[@]}" \
    "$root/gui/SwiftUI/session/RobotCatalog.swift" \
    "$work/Frame.swift" "$root/gui/SwiftUI/Tests/MechanicsReference.swift" "$root/tools/build/ExportMechanics.swift" -o "$work/export"
# The exporter reads robots/registry.tsv from the project root.
cd "$root"
"$work/export" "$root/robots" "$destination"
