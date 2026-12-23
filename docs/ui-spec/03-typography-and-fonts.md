# 03 · Typography and fonts

## The rule (mandatory)

**Each interface uses the platform's native fonts. No web fonts, no fonts embedded in the application.**

| Platform | Interface | Monospace (registers, consoles, analyzer, values) |
|---|---|---|
| macOS | SF Pro (the system font) | SF Mono |
| Windows 10/11 | Segoe UI Variable (Segoe UI on Windows 10) | Cascadia Mono (Consolas as fallback) |
| GNOME / Fedora | Adwaita Sans (the system's interface font) | Adwaita Mono (the system's monospace font) |

Do not request the font by name if the platform offers a system reference: SwiftUI `.font(.body)` / `.monospaced()`; WinUI typography styles from the theme and `Cascadia Mono`; GTK: the system's default font and the `.monospace` class. Respect the system's text-size setting where the platform offers one (Windows "Text size", GNOME "Text scaling factor"; macOS Dynamic Type does not generally apply on desktop; see below).

In the HTML mock-up Inter and JetBrains Mono are visible, because native fonts do not load in the preview environment. Do not implement them.

## Text scale

The mock-up was aligned to an integer scale; all values are in logical px/pt at 1×.

| Role | macOS (pt) | Windows (px, Fluent ramp) | GNOME |
|---|---|---|---|
| Panel title | 13 semibold (Headline) | 14 semibold (Body Strong) | class `heading` |
| Panel text | 13 (Body) | 14 (Body) or 12 (Caption) in dense areas | `body` |
| Secondary text, labels | 11–12 (Subheadline/Callout) | 12 (Caption) | `caption` |
| Values and data in monospace | 11–12 (SF Mono) | 12 (Cascadia Mono) | `.monospace` + `.numeric`, 11–12 |
| Absolute minimum | 10 pt | **12 px normal / 14 px semibold** (Microsoft) | ~11 pt body; do not go below `caption` |

Rules:
- No fractional sizes (9.5, 10.5, 11.5, 12.5 were removed from the mock-up).
- Numeric values that update in real time use tabular figures (`monospacedDigit`, `.numeric`, `FontFeatures tnum`) so that the columns do not "dance".
- The mock-up is dense (15–20 px rows in the analyzer/Focus). On Windows the 12 px minimum means the rows grow to ≥ 18 px; if they do not fit, **remove information or make the panel scrollable, do not shrink the text**.
- Localised strings can be longer than the English ones (the Romanian mock-up strings, for example): allow for ellipsis with a hint (tooltip), not clipping.
