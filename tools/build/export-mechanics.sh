#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Writes the meshes of the hand drawings in tools/pictures into OUTPUT_DIR,
# laid out like robots/. The files under robots/ are the source: name another
# directory to compare with them.
#   tools/build/export-mechanics.sh OUTPUT_DIR
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
[ $# -eq 1 ] || { echo "usage: export-mechanics.sh OUTPUT_DIR" >&2; exit 2; }
destination=$1
mkdir -p "$root/.work" "$destination"
work=$(mktemp -d "$root/.work/scene-export.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
export HOME="$work" CFFIXED_USER_HOME="$work" TMPDIR="$work"
export SWEEPERSIM_LABEL_SVG="$work/nonexistent.svg"
# Use only the layout declaration, without a boot image.
sed -n '/^struct PhysicsV1:/,/^}/p' "$root/gui/SwiftUI/session/PhysicsHistory.swift" > "$work/Frame.swift"
xcrun swiftc -parse-as-library -O -module-cache-path "$work/modules" \
    "$root"/tools/pictures/drawings/*.swift \
    "$root"/gui/SwiftUI/mechanics/{StudioFinish,RatingPlate}.swift \
    "$work/Frame.swift" "$root/tools/build/ExportMechanics.swift" -o "$work/export"
"$work/export" "$root/robots" "$destination"
