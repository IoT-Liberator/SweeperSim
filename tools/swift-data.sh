#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Write what the macOS app shares with the others (gui/shared/data) as Swift.
#   tools/swift-data.sh OUTPUT.swift
set -eu
data="$(dirname "$0")/../gui/shared/data"
# plutil prints an array of numbers as Swift writes one.
array() { plutil -extract "$2" json -o - "$data/$1.json"; }
cat > "$1" <<SWIFT
// Written from gui/shared/data by tools/swift-data.sh.
enum SharedData {
  static let speeds: [Double] = $(array controls speeds)
  static let analyzerSpansMS: [UInt64] = $(array controls analyzer_spans_ms)
  static let roomTintsLight: [[Int]] = $(array palette room_tints_light)
  static let roomTintsDark: [[Int]] = $(array palette room_tints_dark)
  static let physics = #"""
$(cat "$data/physics.json")
"""#
  static let channels = #"""
$(cat "$data/channels.json")
"""#
}
SWIFT
