#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Write what the macOS app shares with the others (gui/shared/data) as Swift.
#   tools/swift-data.sh OUTPUT.swift
set -eu
data="$(dirname "$0")/../gui/shared/data"
# plutil prints an array of numbers as Swift writes one.
array() { plutil -extract "$2" json -o - "$data/$1.json"; }
number() { plutil -extract "$2" raw -o - "$data/$1.json"; }
cat > "$1" <<SWIFT
// Written from gui/shared/data by tools/swift-data.sh.
enum SharedData {
  static let speeds: [Double] = $(array controls speeds)
  static let speedLabels: [String] = $(array controls speed_labels)
  static let inspectorPages: [String] = $(array controls inspector_pages)
  static let runStepNS: UInt64 = $(number controls run_step_ns)
  static let analyzerSpansMS: [UInt64] = $(array controls analyzer_spans_ms)
  static let zoomMin: Double = $(number controls zoom_min)
  static let zoomMax: Double = $(number controls zoom_max)
  static let layerGroups: [[String]] = $(array layers groups)
  static let modelZoomMin: Double = $(number controls model_zoom_min)
  static let modelZoomMax: Double = $(number controls model_zoom_max)
  static let mapModes: [String] = $(array controls map_modes)
  static let scopeRanges: [Double] = $(array controls scope_ranges_m)
  static let scopeRange: Double = $(number controls scope_range_m)
  static let scaleBarMetres: [Double] = $(array controls scale_bar_m)
  static let scaleBarShare: Double = $(number controls scale_bar_share)
  static let brushArcOpacityLight: Double = $(number controls brush_arc_opacity_light)
  static let brushArcOpacityDark: Double = $(number controls brush_arc_opacity_dark)
  static let brushBandOpacity: Double = $(number controls brush_band_opacity)
  static let brushArcWidth: Double = $(number controls brush_arc_width_m)
  static let brushArcSpacing: Double = $(number controls brush_arc_spacing_m)
  static let brushFloorlessCells = "$(number controls brush_floorless_cells)"
  static let brushBandLight: [Int] = $(array palette brush_band_light)
  static let brushBandDark: [Int] = $(array palette brush_band_dark)
  static let brushArcLight: [Int] = $(array palette brush_arc_light)
  static let brushArcDark: [Int] = $(array palette brush_arc_dark)
  static let roomTintsLight: [[Int]] = $(array palette room_tints_light)
  static let roomTintsDark: [[Int]] = $(array palette room_tints_dark)
  static let physics = #"""
$(cat "$data/physics.json")
"""#
  static let channels = #"""
$(cat "$data/channels.json")
"""#
  static let shortcuts = #"""
$(cat "$data/shortcuts.json")
"""#
}
SWIFT
