# Robot simulator — UI specification package

Audience: the agent implementing the application's interface (macOS · Windows 10/11 · Fedora/GNOME).
The application: a simulator of robot vacuum cleaners (Roborock S5/S50, Mi Robot Vacuum-Mop Essential, others later). It emulates the MCU (STM32F103, Cortex-M3) and the Linux processor (Allwinner R16), with Rapier physics and data from SDF.

## Status

| Platform | Status |
|---|---|
| macOS | Implemented by the project |
| Windows (WinUI 3) | [Windows x64 port](../windows.md) |
| GNOME (GTK4 / libadwaita) | [Fedora x86_64 port and current limitations](../gtk.md) |

The GNOME port is open for contributions.

## How to use the package

Reading order: `00` → `01` → `04` → the file for your platform (`05`, `06` or `07`) → `02`, `03`, `08` → `10` at the end.

| File | Contains |
|---|---|
| `00-scope-and-invariants.md` | What the product is, rules that are not negotiable, what we do NOT do |
| `01-screens-and-regions.md` | The two screens (Simulation, MCU Focus), regions, dimensions, what data each shows |
| `02-design-tokens.md` | Semantic colour roles, mapping to native tokens, contrast |
| `03-typography-and-fonts.md` | Mandatory native fonts, text scale per platform |
| `04-components.md` | The application's own components (robot twin, analyzer, MCU bench, scene…), states and behaviour |
| `05-macos.md`, `06-windows.md`, `07-gnome.md` | How each platform's HIG applies: window structure, bars, navigation, materials, focus |
| `08-accessibility-and-input.md` | Keyboard, shortcuts, screen readers, state without colour |
| `09-hig-review-log.md` | Independent critique against the HIGs: what was applied, what was rejected, what remains open |
| `10-acceptance-checklist.md` | Checks to tick before declaring a platform done |
| `strings.md` | UI strings: Romanian string in the mock-up, English string, where it appears |
| `data/tokens.json` | Colour/font/radius values from the mock-up, per platform and mode |
| `../../gui/shared/data/robot-s50.json` | S50 geometry and sensors from the SDF |
| `../../gui/shared/data/analyzer-channels.json` | Analyzer channels, by domain |

## Precedence rules

1. The text of these specifications beats the mock-up it was written from. The mock-up is not part of the repository.
2. The platforms' official guidelines (Apple HIG, Windows 11 / Fluent / WinUI 3, GNOME HIG / libadwaita) beat any mock-up detail that is not explicitly marked "mandatory here". The mock-up is HTML imitating native controls: do not copy its CSS, use the platform's native controls.
3. The numeric values in the mock-up (mm, %, rad/s, bytes, times, house map, lidar rays, console texts) are placeholders. Real data comes from the simulation and from the SDF.
4. What is marked **[proposed]** is not in the mock-up and has not been confirmed by the product owner; implement it as a reasonable default and flag it at hand-over.

## What we do not know yet (ask before assuming)

- The language and API of the simulation core (MCU emulator, Linux emulator, Rapier) and the shape of the data flow towards the UI. The specification only describes what must be displayed and at what visual frequency; the UI↔core contract must be defined by you and confirmed.
- Minimum target versions: macOS (Liquid Glass assumes macOS 26+; see `05`), Windows (Mica only on Windows 11; see `06`), libadwaita (at least 1.6 for the system accent colour; check what the target Fedora ships).
- What the Mi Robot models look like (each has its own SDF and its own list of channels/sensors). The S50 spec is the template.
- The real behaviour of the controls marked **[proposed]**.

## Language

English is the base and only required UI language (product owner decision, 2026-12-20). UI strings are kept as localisable resources, not hard-coded. `strings.md` gives the English strings.
