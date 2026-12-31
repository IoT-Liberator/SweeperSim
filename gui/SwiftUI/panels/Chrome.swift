// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// Colours that have a meaning of their own. Everything else in the window
/// uses the system's colours (labels, backgrounds, the accent the user chose).
enum Theme {
  /// Success.
  static let ok = adaptive(0x0E7A35, 0x32D74B)
  /// Alert text and marks; the system red is too light for small text on white.
  static let danger = adaptive(0xC0243C, 0xFF6B6B)
  /// The Linux domain's colour.
  static let linuxDomain = adaptive(0xB45309, 0xFFB568)
  /// The MCU domain follows the user's accent colour.
  static var mcuDomain: Color { .accentColor }

  /// The brushes' marks in the legend, as on the floor.
  static let brushBand = shared(SharedData.brushBandLight, SharedData.brushBandDark)
  static let brushArc = shared(SharedData.brushArcLight, SharedData.brushArcDark)
  private static func shared(_ light: [Int], _ dark: [Int]) -> Color {
    func hex(_ rgb: [Int]) -> Int { rgb[0] << 16 | rgb[1] << 8 | rgb[2] }
    return adaptive(hex(light), hex(dark))
  }

  static let panel = Color(nsColor: .controlBackgroundColor)
  static let window = Color(nsColor: .windowBackgroundColor)
  static let wellBackground = Color(nsColor: .textBackgroundColor)
  static let hairline = Color(nsColor: .separatorColor)
}

/// A value the engine does not deliver: the words, in the muted style.
/// Never a stale or invented number.
struct NoSignal: View {
  var body: some View {
    Text(L.sensorValueNoSignal).foregroundStyle(.secondary)
  }
}

/// A monospaced value, or "no signal" where there is no source.
struct ReadoutText: View {
  let value: String?
  var emphasis: Color? = nil
  var body: some View {
    if let value {
      Text(value).font(.system(.body, design: .monospaced)).monospacedDigit()
        .foregroundStyle(emphasis ?? .primary)
    } else {
      NoSignal().font(.system(.body, design: .monospaced))
    }
  }
}

/// A toggle drawn as a chip. On: filled, with a check mark. Off: outline only.
/// The state is therefore visible without colour, and exposed as a toggle.
struct ChipToggleStyle: ToggleStyle {
  var tint: Color = .accentColor
  var symbol: String = "checkmark"
  func makeBody(configuration: Configuration) -> some View {
    ChipBody(configuration: configuration, tint: tint, symbol: symbol)
  }

  private struct ChipBody: View {
    let configuration: ToggleStyleConfiguration
    let tint: Color
    let symbol: String
    @Environment(\.isEnabled) private var enabled
    @Environment(\.colorSchemeContrast) private var contrast
    var body: some View {
      Button {
        configuration.isOn.toggle()
      } label: {
        HStack(spacing: 4) {
          if configuration.isOn { Image(systemName: symbol).font(.caption.weight(.bold)) }
          configuration.label.lineLimit(1).fixedSize()
        }
        .font(.callout.weight(.medium))
        .padding(.horizontal, 10).frame(minHeight: 24)
        .foregroundStyle(configuration.isOn ? Color.white : Color.primary)
        .background(configuration.isOn ? tint : Color.clear, in: Capsule())
        .overlay(Capsule().strokeBorder(
          configuration.isOn ? tint : contrast == .increased ? Color.primary : Color.secondary.opacity(0.6)))
        .opacity(enabled ? 1 : 0.5)
      }
      .buttonStyle(.plain)
      .accessibilityAddTraits(.isToggle)
      .accessibilityValue(Text(configuration.isOn ? L.analyzerOn : L.analyzerOff))
    }
  }
}

/// A small title line for a panel: a name on the left, a note on the right.
struct PanelHeader<Trailing: View>: View {
  let title: String
  var symbol: String? = nil
  var symbolTint: Color = .secondary
  @ViewBuilder var trailing: Trailing
  var body: some View {
    HStack(spacing: 6) {
      if let symbol { Image(systemName: symbol).foregroundStyle(symbolTint) }
      Text(title).font(.headline).lineLimit(1)
      Spacer(minLength: 6)
      trailing.font(.caption).foregroundStyle(.secondary).lineLimit(1)
    }
  }
}

/// A label and a value on one row.
struct KeyValueRow: View {
  let key: String
  let value: String?
  var emphasis: Color? = nil
  var body: some View {
    HStack(alignment: .firstTextBaseline) {
      Text(key).foregroundStyle(.secondary)
      Spacer(minLength: 8)
      ReadoutText(value: value, emphasis: emphasis)
    }
    .font(.callout)
    .accessibilityElement(children: .combine)
  }
}
