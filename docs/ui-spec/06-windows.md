> The x64 implementation lives in `Desktop.WinUI`. See [setup, tests and deviations](../windows.md).

# 06 · Windows 10/11 (WinUI 3, Windows App SDK)

Guidelines: Windows 11 design / Fluent 2 / WinUI 3 — title bar, CommandBar, NavigationView, Mica, typography, colours, accessibility. Check the current wording.

## Window frame

- **32 px title bar**: application icon, title "SweeperSim", then (secondary text) the compact status "Running · T+00:06.660 · Tick 479 520 808"; the caption buttons (minimise/maximise/close) of 46 × 32 px left to the system (`AppWindowTitleBar`). The 48 px bar is reserved for content such as search or a person; that is not the case here, so it stays 32 px. Drag area = all the empty space.
- Below it a **CommandBar** (40 px, `DefaultLabelPosition="Right"`): robot menu ("Roborock S50 ▾") · separator · Pause · Stop · Reset · Step · 1 instr. · Speed "1× ▾" · (on the right) the synchronisation chip. 20 px icons from Segoe Fluent Icons; secondary commands that do not fit move automatically into "…" (overflow).
- Material: **Mica** (Mica Alt for the title bar + CommandBar). The content sits on layers (`LayerFillColorDefaultBrush`, cards). Do not put material behind dense content. **Windows 10:** Mica does not exist; use a solid colour from the theme (`SolidBackgroundFillColorBase`) for the same look.
- The bottom status of the macOS/GNOME versions is **absorbed into the title bar** on Windows (there is no status bar any more). If you add "Modelled time · 72 MHz · Rapier · scene V6" on the right, put it in the CommandBar or in the settings/about page.

## Navigation

`NavigationView` with a pane on the left: destinations **Simulation** and **MCU Focus**, **Settings** at the bottom (`IsSettingsVisible`). `PaneDisplayMode="LeftCompact"` while there are two destinations; **`Auto`** with visible labels when more robots/views appear (the future entries: R16 SoC, Analyzer). No icon without an accessible label and a tooltip. The selection indicator is the standard one (3 × 16 px, accent), not drawn by you.

Control for "Top | Isometric": `SelectorBar` (Windows App SDK / Community Toolkit `Segmented`) or horizontal `RadioButtons`. The layer chips (Trail, Lidar, Contacts, Zones) = `ToggleButton`; the domain chips of the analyzer (MCU, Linux) = `ToggleButton` with an icon. Do not draw your own controls.

## Columns and panels

The right column: a fixed 440 epx panel on the Simulation screen (the window's right side bar, not a `NavigationView`); the 282 epx bottom dock in cards with 8 px corners (cards = 8, controls = 4). The dock and the column can be made resizable with a draggable separator (`GridSplitter` from the Community Toolkit) **[proposed]**.

## Colours, theme, accent

- Theme resources (`ThemeResource`) for everything; no hex in XAML. Accent = `SystemAccentColor`/`AccentFillColorDefaultBrush`; text on accent = `TextOnAccentFillColorPrimaryBrush` (black on the light accent in Windows dark mode).
- Theme: **follows the system**. The application's Settings may offer "System / Light / Dark" on the Settings page (not in the bar).
- **High contrast**: test all four High Contrast themes; do not depend on fixed colours. The data colours of the scene/analyzer have high-contrast variants (thick lines, textures).
- Focus: the platform's dual-tone `FocusVisual` indicator (the two outlines, white/black), not a coloured outline of your own.

## Typography

Minimum text **12 px normal or 14 px semibold**. The ramp: Caption 12/16, Body 14/20, Body Strong 14/20 semibold, Subtitle 20/28. Segoe UI Variable Text/Display (Segoe UI on Windows 10), Cascadia Mono for monospace. Respect "Text size" in Windows Accessibility.

## Resizing

Minimum width ~1100 epx; at small widths NavigationView switches to `Minimal`, the right column moves below the scene (`VisualStateManager`/`AdaptiveTrigger`), the dock becomes tabs. Test at 100/150/200% scaling.

## About

An About section reachable from Settings (the Settings destination of the `NavigationView`), as Fluent guidance has it: it states that the application is part of the IoT-Liberator family and carries a link (`HyperlinkButton`) to https://github.com/IoT-Liberator/SweeperSim .

## Specific checks

32 px title bar with native caption buttons, CommandBar with labels, NavigationView with labels at more than two destinations, Mica on Windows 11 and solid on 10, High Contrast, 200% scaling, all commands with `AccessKey`/`KeyboardAccelerator` (Pause = Space, Stop = Ctrl+., Reset = Ctrl+R, Step = F10), a tooltip with the shortcut on each.
