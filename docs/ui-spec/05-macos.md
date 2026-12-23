# 05 · macOS (SwiftUI + AppKit)

Guidelines: Apple HIG (macOS) — toolbars, sidebars, windows, layout, typography, color, dark mode, materials. Check the current wording before implementing.

## Window frame

- Standard window with native traffic-light buttons (not drawn). The window title = the current object, **not the application name**: "Roborock S50", with subtitle "Exploration V6 · running". Short title (the HIG recommends fewer than ~15 characters).
- The robot selector is the menu attached to the title (not a separate button in the bar).
- Unified toolbar (`NSToolbar` / `.toolbar` in SwiftUI); on macOS 26+ it automatically gets the Liquid Glass material. Do not tint the bar with the accent.
- Requirement: the application uses the window with content that extends under the bar (the scene under the toolbar), with the background-extension effect where the system offers it. If the target includes macOS < 26, fall back without glass: the classic bar material.

## Toolbar

Group 1 (left, after the title): `play.fill`/`pause.fill` as a single toggle, `stop.fill`, `forward.frame.fill` (Step 1 instruction), `arrow.counterclockwise` (Reset), speed menu "1×". Buttons **without a border**, symbol only, with a tooltip and the shortcut in the tooltip: Pause = Space, Stop = ⌘., Step = ⌘→, Reset = ⌘R.
Centre: segmented control "Simulation | MCU Focus" with equal segments (in SwiftUI a `Picker` with the `.segmented` style).
Right: the synchronisation chip (compact element without a border).
The primary action (Pause/Resume) is not coloured solid blue in the bar. At most 3 groups; the rest goes into automatic overflow.

**Each command in the bar also exists in the application menu** (Simulation ▸ Pause, Stop, Step, Reset, Speed) with the same shortcuts. Do not put commands only in the bar.

## Navigation and columns

Now: two screens → segmented control in the bar. When more robots or additional views appear (MCU, R16 SoC, Analyzer): move to `NavigationSplitView` with a **sidebar** (Scene · STM32 MCU · R16 SoC · Analyzer), icons in the system accent. Design the code so that the move does not rewrite the panels' content.

The right column (Robot + Telemetry) = **inspector** (`.inspector`), resizable and collapsible (with the system's standard inspector shortcut), default width 440 pt, minimum ~320 pt.

## The bottom dock

A split panel (`VSplitView`/horizontal `.inspector`) resizable by the user, default height 282 pt, remembered. Do not put critical commands at the bottom edge of the window; the "UART0 command" field is inside the Linux panel, not stuck to the edge.

## Materials and colours

- Background: `windowBackgroundColor`; panels: `controlBackgroundColor` or the sidebar material; the HUD on the scene uses a material (glass/ultra-thin), not opaque white.
- Accent: `controlAccentColor`, not the blue from the mock-up. Respect the accent chosen by the user in System Settings.
- Appearance: **follows the system**; do not offer an appearance setting of your own (Apple: "avoid an app-specific appearance setting"). The scene's rendering mode (if one is ever needed) stays a content option, not an interface option.
- Focus: the system focus ring (not a custom outline); full Tab navigation (System Settings "Full Keyboard Access").

## Resizing

Minimum window size ~1100 × 700. Below the width at which the right column no longer fits, the inspector collapses automatically; at small height the dock reduces to tabs. Do not clip text.

## About

Use the standard About panel (`NSApplication.orderFrontStandardAboutPanel(options:)`, reached from the "About" item of the application menu). In its credits (the `.credits` option) put one line saying that the application is part of the IoT-Liberator family, with a link to https://github.com/IoT-Liberator/SweeperSim .

## Specific checks

Native traffic lights, title = "Roborock S50", no border on the toolbar buttons, all commands also in the menu, working inspector, the same result in both system appearances and with the "Graphite" and "Multicolor" accents.
