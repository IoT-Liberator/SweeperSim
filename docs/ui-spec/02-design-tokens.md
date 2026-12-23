# 02 · Design tokens

Principle: in the native application **hex values are not hard-coded**. Each semantic role is bound to the platform's system resource, so that the system accent, high contrast and the light/dark modes work. The values in `data/tokens.json` are only the visual reference from the mock-up (roughly how the result should look).

## Semantic roles

| Role (from tokens.json) | Used for |
|---|---|
| `bg` | window background / the space between panels |
| `card` | panel surfaces (cards, dock, inspector) |
| `text` / `muted` | primary / secondary text |
| `lead` | tertiary text, the twin's label guide lines |
| `border`, `border2`, `divider` | outlines, separators |
| `tile`, `tileb` | telemetry tiles and row backgrounds |
| `chip`, `ctrl`, `seg`, `segon` | chip background, control, segmented group, active segment |
| `btn`, `btnon`, `btnoff` | flat buttons (GNOME) at rest / active / inactive |
| `val`, `valbg`, `onval` | accent (text, fill, text on fill) |
| `danger` | bump contact, error, bumper |
| `ok` | success state (synchronisation) |
| `hdr` | window bar background |

Each role exists in **light** and **dark**, for each platform.

## Mapping to native resources

| Role | macOS (AppKit/SwiftUI) | Windows (WinUI 3) | GNOME (libadwaita) |
|---|---|---|---|
| `bg` | `windowBackgroundColor` | `SolidBackgroundFillColorBase` (under Mica) | `@window_bg_color` |
| `card` | `controlBackgroundColor` / panel material | `CardBackgroundFillColorDefaultBrush`, `LayerFillColorDefaultBrush` | `@card_bg_color` |
| `text` | `labelColor` | `TextFillColorPrimaryBrush` | `@window_fg_color` |
| `muted` | `secondaryLabelColor` | `TextFillColorSecondaryBrush` | `@window_fg_color` with dim opacity (class `.dim-label`) |
| `lead` | `tertiaryLabelColor` (check the contrast, see below) | `TextFillColorTertiaryBrush` (same) | `.dim-label` |
| `border*`, `divider` | `separatorColor` | `DividerStrokeColorDefaultBrush`, `CardStrokeColorDefaultBrush` | `@borders`, `@card_shade_color` |
| `val`, `valbg` | `controlAccentColor` | `AccentFillColorDefaultBrush`, `SystemAccentColor` | `@accent_bg_color`, `@accent_color` |
| `onval` | `alternateSelectedControlTextColor` | `TextOnAccentFillColorPrimaryBrush` | `@accent_fg_color` |
| `danger` | `systemRedColor` | `SystemFillColorCriticalBrush` | `@error_color` |
| `ok` | `systemGreenColor` | `SystemFillColorSuccessBrush` | `@success_color` |
| `hdr` | bar material (toolbar) | Mica / Mica Alt | `@headerbar_bg_color` |

(The resource names are those in the platforms' documentation as of 2026-12-19; check them at implementation time.)

## Domain and channel colours (the application's own)

The pair **LINUX · R16** (amber) and **MCU · STM32** (blue) is the only colour with a meaning of its own. In light mode use the dark variants (amber `#B45309`, accent blue) so that they pass 4.5:1 on a light background. The analyzer channels have identification colours (see `analyzer-channels.json`), but each row also has a text name; colour is not the only identifier. In light mode the channel colours are darkened (e.g. turquoise `#0F766E`, orange `#C2410C`, teal/blue likewise) for contrast.

## Contrast (requirement)

- Normal text ≥ 4.5:1, large text (≥ 24 px or ≥ 19 px bold) ≥ 3:1, graphical components and states ≥ 3:1. The HIG review noted 4.5:1 as the Apple threshold and a higher target for small custom text; aim for 7:1 for 10–11 pt text where possible.
- Corrections already made in the mock-up (after the critique): light `lead` macOS `#5F7186`, Windows `#6B6B6B`, GNOME `#66656B`; light `ok` macOS `#0E7A35`, GNOME `#1B7F4B`; dark `lead` macOS `#A8A8AD`, GNOME `#A8A7A4`; light amber `#B45309`; light turquoise `#0F766E`.
- Consciously accepted exceptions: white on the system accent blue (GNOME `#3584E4` ≈ 3.77:1; macOS dark `#0A84FF` ≈ 3.65:1) is the platform's native combination; do not replace it with an accent of your own. Small text on accent buttons uses semibold weight.
- When the system colour (custom accent, high contrast) differs from the one in the mock-up, **the system wins**; then check the contrast on your own surfaces (scene, analyzer, twin).

## The scene and the data surfaces

The scene, the SLAM map, the terminals and the analyzer take their background from `card`/`tile` of the current mode (light = light, dark = dark). The drawing colours of the data (trail, lidar rays, contact, zones) must have a contrast ≥ 3:1 against the scene background in both modes and must also be distinguished by shape (solid/dashed line, marker), not only by hue: lidar ray = thin dashed line, contact = marker in a circle with the text label, trail = thick continuous line.
