# 10 · Acceptance checklist

Tick for each platform, **in both modes** (light and dark), at the standard and at the increased scaling. Add a screenshot for each screen (Simulation, MCU Focus) in light and dark mode at hand-over.

## Common (all platforms)

- [ ] The fonts are the native ones (macOS SF Pro/SF Mono · Windows Segoe UI Variable/Cascadia Mono · GNOME Adwaita Sans/Adwaita Mono). No font is embedded.
- [ ] There is no theme button in the application bar on macOS/Windows; GNOME has Light/Dark/System in the main menu.
- [ ] Light mode: the scene, the SLAM map, the consoles and the analyzer are light; dark mode: all dark; no "hybrid" area.
- [ ] Colours come from system resources (accent, background, text, error, success); changing the system accent is visible.
- [ ] Text contrast ≥ 4.5:1 and graphical elements ≥ 3:1 in both modes (measured, not estimated).
- [ ] No state is conveyed by colour alone: synchronisation, layers, analyzer domains, bump, sensors with no signal.
- [ ] Synchronous running: pause stops Rapier + MCU + Linux together; switching Simulation ↔ MCU Focus stops nothing.
- [ ] The robot twin is drawn from the SDF: one label per part of the chosen robot (11 on the S50), the positions match its SDF; the bumper in contact has arc + text + marker in the scene.
- [ ] The analyzer: groups LINUX · R16 / MCU · STM32; each domain toggle hides/shows the whole group; both active by default; the remaining rows recompose.
- [ ] The USART1 console is read-only, in its own panel; the Linux UART0 console has a command field.
- [ ] The physical buttons A·B·C can be actuated and produce events on the MCU channel.
- [ ] All commands in the bar also exist as a shortcut/menu; tooltip with the shortcut.
- [ ] Full keyboard navigation; visible native focus; the screen reader reads the name and state of every control and sensor.
- [ ] "Reduce motion", "Reduce transparency" / effects off, high contrast: the application remains usable.
- [ ] No text is clipped; ellipses have a tooltip.
- [ ] The placeholder values from the mock-up do not appear in the application; everything comes from the simulation/SDF.
- [ ] The About box says that the application is part of the IoT-Liberator family and links to https://github.com/IoT-Liberator/SweeperSim (macOS: standard About panel; Windows: About section in Settings; GNOME: `AdwAboutDialog`).

## macOS

- [ ] Window with native traffic-light buttons; title "Roborock S50" + subtitle.
- [ ] Unified toolbar, borderless buttons, commands also in the menu.
- [ ] Segmented control with equal segments (or a sidebar at ≥ 3 views).
- [ ] Inspector for the right column (collapsible, resizable); resizable dock.
- [ ] "Graphite" and "Multicolor" accents verified; Liquid Glass on macOS 26+, documented fallback on earlier versions.

## Windows

- [ ] 32 px title bar with native caption buttons; CommandBar with labels and overflow.
- [ ] NavigationView with labels at > 2 destinations, Settings at the bottom.
- [ ] Mica on Windows 11, solid colour on Windows 10.
- [ ] Tests in all High Contrast themes, at 100/150/200% and with increased "Text size".
- [ ] No text below 12 px (14 px semibold where applicable).

## GNOME

- [ ] `AdwHeaderBar` with start/centre/end as in `07`; a small number of controls.
- [ ] `AdwOverlaySplitView` at the end; breakpoints defined; HUD in `.osd`.
- [ ] Named colours; system accent respected; Light/Dark/System in the menu.
- [ ] Typography classes instead of fixed sizes; text scaling works.

## Hand-over

- [ ] Screenshots (Simulation + MCU Focus, light + dark) on each platform.
- [ ] The list of deviations from the specification, with the reason.
- [ ] The list of **[proposed]** items implemented and of those left out.
