> Not implemented yet. This document is the specification for a port; contributions are welcome, see CONTRIBUTING.md at the repository root.

# 07 · GNOME / Fedora (GTK4 + libadwaita)

Guidelines: GNOME HIG (header bars, view switchers, sidebars, UI styling, typography, accessibility) and the libadwaita documentation. Check the wording and the versions.

Target version: libadwaita **≥ 1.6** (the system accent colour through `AdwStyleManager`), with `AdwToolbarView`, `AdwOverlaySplitView`, `AdwBreakpoint` (available since 1.4). Confirm the version shipped by the target Fedora before closing the choices.

## Window frame

`AdwApplicationWindow` → `AdwToolbarView` with an `AdwHeaderBar` on top (47 px in the mock-up; let the theme give the height).

**Header bar** (a small number of controls, so that the window can shrink):
- **Start**: Pause/Resume (toggle button), Step, Reset, speed menu "1× ▾". Flat buttons with a symbolic icon, with a tooltip and shortcut.
- **Centre**: `AdwViewSwitcher` with the two views: "Simulation" and "MCU Focus", in an `AdwViewStack`. (The label "MCU Focus" is the one the product asked for; if it is shortened further, "MCU".)
- **End**: the synchronisation chip, the main menu (☰), close. The main menu contains: Stop simulation, **Appearance (Light / Dark / System)**, Keyboard Shortcuts, About.

No more buttons in the header. "Stop" is in the menu, not in the bar.

## Columns

- The right column (Robot + Telemetry) = **`AdwOverlaySplitView`** with the sidebar at the **end** (`sidebar-position=end`), default width 440 px, collapsible; at small widths it becomes an overlay.
- The bottom dock: a resizable vertical `GtkPaned` (default height 282), with the three panels in a horizontal `GtkPaned`/`AdwBin`. [proposed] alternatively libpanel-style panels.
- The scene: a `GtkOverlay` over the main area; the HUD and the robot map as overlaid elements with the **`.osd`** style.
- Status bar at the bottom (simulation state, T+, tick, modelled time): **optional**; an `AdwToolbarView` with a flat bottom bar is acceptable, but it is not a standard libadwaita pattern. If you keep it, do not put commands in it.

## Style, colours, typography

- libadwaita **named** colours (`@window_bg_color`, `@window_fg_color`, `@headerbar_bg_color`, `@card_bg_color`, `@accent_bg_color`, `@accent_fg_color`, `@error_color`, `@success_color`, `@warning_color`), never hex. The system accent (1.6+) is respected; do not force the blue from the mock-up.
- Appearance through `AdwStyleManager` with `color-scheme`: PREFER_LIGHT / PREFER_DARK / DEFAULT. Default **DEFAULT** (follows the system); the user changes it in the main menu.
- Typography: the standard classes (`title-*`, `heading`, `body`, `caption`, `caption-heading`, `.numeric` for tabular figures, `.monospace`). Do not fix sizes in px; the text scaling from Settings (text scaling factor) must work. Fonts = the system's (Adwaita Sans / Adwaita Mono).
- Panels (cards) = `.card` with the theme's radius (not a fixed 12 px; mock-up: 12/6). Lists = `GtkListBox` with `.boxed-list` where appropriate; the analyzer rows are drawn, but keep the theme's height and spacing.
- Consoles: the Adwaita terminal palette for the level colours (messages, warnings); in light mode a light background.
- Focus: GTK's standard accent outline, not an outline of your own.

## Adaptive

`AdwBreakpoint` at small width: the right column becomes an overlay, the dock becomes an `AdwViewStack` with tabs (Linux · STM32 · Analyzer), the header's `AdwViewSwitcher` moves to an `AdwViewSwitcherBar` at the bottom. A recommended minimum width of ~360 px is not realistic for engineering content; aim for ~800 × 600 as the functional minimum and flag the exceptions.

## About

Use `AdwAboutDialog`, opened from the "About" item of the main menu. It states that the application is part of the IoT-Liberator family (for example in its `comments`) and sets its `website` to https://github.com/IoT-Liberator/SweeperSim .

## Specific checks

Header bar with close only on the right (system setting), centred `AdwViewSwitcher`, named colours, Light/Dark/System appearance in the menu, custom system accent, 200% scaling and 1.25× text scaling, full keyboard (F10 opens the main menu, Ctrl+? shortcuts).
