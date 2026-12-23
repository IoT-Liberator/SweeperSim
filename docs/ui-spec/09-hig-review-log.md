# 09 · Log: independent critique against the HIGs

An independent reviewer (a separate model, instructed to be extremely critical) evaluated the 12 boards against the current guidelines of the three platforms, on 2026-12-19. Guidelines may be reworded; **re-check the links** before treating a statement as fixed. The reviewer reported that the Microsoft layout-metrics and SelectorBar pages did not load, so no statements about target sizes were made from them.

## Applied in the mock-up and in these specifications

| Finding | Guideline | Effect |
|---|---|---|
| Theme button in the application bar | Apple Dark Mode; GNOME UI Styling | removed; the application follows the system; GNOME: Light/Dark/System in the menu |
| macOS: application name as title; bordered buttons; primary action coloured in the bar | Apple Toolbars | title "Roborock S50" + subtitle; borderless buttons with symbols; no accent fill in the bar |
| macOS: unequal segments | Apple Segmented controls | equal segments |
| Windows: 48 px title bar loaded with commands | Microsoft Title bar | 32 px title bar + CommandBar with labels |
| Windows: rail with entries without a destination | Microsoft NavigationView | only real destinations (Simulation, MCU Focus) + Settings |
| GNOME: too many controls in the header | GNOME Header bars | start: play/step/reset/speed; centre: view switcher; end: status, menu, close |
| Text sizes outside the scale | Apple/Microsoft/GNOME typography | integer scale, per-platform minimum (macOS 10, Windows 12, GNOME ~11) |
| Contrast below 4.5:1 (tertiary grey, green, amber, turquoise, orange in light mode) | Apple Color; WCAG | dark colours in light mode (see `02`) |
| Synchronisation = three identical green dots | Apple Color, "Inclusive color" | check mark + text |
| Identical custom focus outline on all platforms | platform HIGs | native focus per platform |
| Bar commands without a menu/shortcut equivalent | Apple Toolbars | tooltip + shortcut + menu |

## Consciously rejected or deferred

| Finding | Decision | Reason |
|---|---|---|
| The twin with 11 labels is too busy; show names only on hover | **Kept**, with the recommendation from `04` (hover/table) if space shrinks | the product explicitly asks for the sensors with their physical position from the SDF to be visible at first glance |
| Native sidebar/inspector instead of fixed panels | **Kept for macOS (inspector) and GNOME (overlay split view)**; Windows keeps a fixed panel | two screens now; scales to more robots (see each platform) |
| Accent blue with white below 4.5:1 (GNOME 3.77:1; macOS dark 3.65:1) | **Kept** | the platform's native combination; the system dictates the accent |
| The colours in the mock-up are hex, not tokens | **Resolved in the spec**, not in the mock-up | HTML mock-up; native uses system resources (`02`) |
| Liquid Glass / acrylic material on the scene HUD | **Specified**, not drawn in the mock-up | HTML cannot render the native materials faithfully |

## Still open

- Liquid Glass: confirm the minimum target macOS version; the fallback is defined in `05`.
- libadwaita: confirm the version in the target Fedora (the spec assumes ≥ 1.6).
- The Adwaita palette may change between versions; always reuse named colours, not the values in `tokens.json`.
- Navigation with more than two views (sidebar/NavigationView with labels) is not drawn in the mock-up.
- The behaviours marked **[proposed]** in `04` await confirmation.

## Sources (reviewer, 2026-12-19; re-check)

Apple: developer.apple.com/design/human-interface-guidelines — dark-mode, color, toolbars, sidebars, typography, layout, windows.
Microsoft: learn.microsoft.com/windows/apps/design — basics/titlebar-design, controls/command-bar, controls/navigationview, signature-experiences/typography, style/mica, accessibility/accessibility-overview.
GNOME: developer.gnome.org/hig — guidelines/ui-styling, patterns/containers/header-bars, guidelines/typography.
