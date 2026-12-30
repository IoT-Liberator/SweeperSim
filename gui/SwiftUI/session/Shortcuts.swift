// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The app's commands that have a shortcut, named as data/shortcuts.json names
/// them, which gives each its key.
enum AppCommand: String, CaseIterable {
  case runPause = "run_pause"
  case step, stop, reset, simulation
  case mcuFocus = "mcu_focus"
  case model, physics
  case openScene = "open_scene"
  case sessionSettings = "session_settings"
  case robotColumn = "robot_column"
  case inspector
  case analyzerWindow = "analyzer_window"
  case keyA = "key_a"
  case keyB = "key_b"
  case keyC = "key_c"
  case zoomIn = "zoom_in"
  case zoomOut = "zoom_out"
  case zoomFit = "zoom_fit"

  /// The shortcut a menu shows.
  var shortcut: KeyboardShortcut? {
    Self.data[rawValue].flatMap { entry in entry.shortcut(entry.key) }
  }

  /// Other keys that give the command, apart from those of the number pad,
  /// which type the same characters.
  var otherShortcuts: [KeyboardShortcut] {
    guard let entry = Self.data[rawValue] else { return [] }
    return (entry.also ?? []).filter { !$0.hasPrefix("numpad_") }.compactMap(entry.shortcut)
  }

  /// What a tooltip shows, such as `⇧⌘I`.
  var label: String {
    guard let entry = Self.data[rawValue], let held = entry.mac else { return "" }
    // In the order macOS shows them in.
    let marks = [("control", "⌃"), ("option", "⌥"), ("shift", "⇧"), ("command", "⌘")]
    let printed =
      switch entry.key {
      case "space": L.shortcutSpace
      case "right": "→"
      case "period": "."
      case "comma": ","
      case "plus": "+"
      case "minus": "−"
      default: entry.key.uppercased()
      }
    return marks.filter { held.contains($0.0) }.map(\.1).joined() + printed
  }

  private struct Entry: Decodable {
    let command, key: String
    let also, mac: [String]?

    /// `name` with this entry's modifiers; none without a Mac entry.
    func shortcut(_ name: String) -> KeyboardShortcut? {
      guard let mac else { return nil }
      let key: KeyEquivalent =
        switch name {
        case "space": .space
        case "right": .rightArrow
        case "period": "."
        case "comma": ","
        case "plus": "+"
        case "minus": "-"
        case "equal": "="
        default: KeyEquivalent(Character(name))
        }
      var held: EventModifiers = []
      if mac.contains("control") { held.insert(.control) }
      if mac.contains("option") { held.insert(.option) }
      if mac.contains("shift") { held.insert(.shift) }
      if mac.contains("command") { held.insert(.command) }
      return KeyboardShortcut(key, modifiers: held)
    }
  }

  private static let data: [String: Entry] = {
    struct File: Decodable { let commands: [Entry] }
    let file = try! JSONDecoder().decode(File.self, from: Data(SharedData.shortcuts.utf8))
    return Dictionary(uniqueKeysWithValues: file.commands.map { ($0.command, $0) })
  }()
}
