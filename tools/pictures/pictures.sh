#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Pictures of the hand-drawn robots beside the robots drawn from their files,
# with the app's own drawing code and no window.
#   tools/pictures/pictures.sh ENGINE_LIBRARY OUTPUT_DIR
#   tools/pictures/pictures.sh ENGINE_LIBRARY OUTPUT_DIR old|new DIRECTORY   # costs of one robot
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
cd "$root"
engine=$1 output=$2
shift 2
mkdir -p .work/pictures "$output"
source ./env.sh
cargo run --release --locked -p sweepersim-strings -- gui/strings "$root/.work/strings" >/dev/null
bash tools/swift-data.sh .work/strings/SharedData.swift
# The sources the app's checks compile, without the checks.
sources=$(sed -n '/^swiftc /,/-o \.work\/session-checks/p' tools/test-macos.sh |
  sed -e 's/^swiftc.*-import-objc-header [^ ]* \\$//' -e 's/ *-o .work\/session-checks//' -e 's/ *gui\/SwiftUI\/Tests\/\*\.swift//' -e 's/\\$//')
drawings=()
for file in gui/SwiftUI/mechanics/*.swift; do
  case $file in */MechanicsScreen.swift) ;; *) drawings+=("$file") ;; esac
done
eval "xcrun swiftc -parse-as-library -O -module-cache-path \"$root/.work/swift\" -import-objc-header crates/engine/src/abi/session.h \
  $(echo $sources) tools/pictures/drawings/*.swift tools/pictures/*.swift -o .work/pictures/pictures"
exec .work/pictures/pictures "$engine" "$output" "$@"
