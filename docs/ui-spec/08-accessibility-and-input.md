# 08 · Accessibility and input

Applicable on all platforms; each platform uses its native accessibility API (NSAccessibility / UI Automation / AT-SPI).

## Keyboard

- All commands reachable from the keyboard, in a logical focus order: window bar → navigation → scene and layers → right column → dock (consoles, analyzer).
- Shortcuts (to be adapted to the platform's convention; macOS with ⌘, Windows/GNOME with Ctrl):

| Command | macOS | Windows | GNOME |
|---|---|---|---|
| Pause / Resume | Space | Space | Space |
| Stop | ⌘. | Ctrl+. | Ctrl+. |
| Step 1 instruction | ⌘→ | F10 | Ctrl+→ |
| Reset | ⌘R | Ctrl+R | Ctrl+R |
| Simulation / MCU Focus view | ⌘1 / ⌘2 | Ctrl+1 / Ctrl+2 | Ctrl+1 / Ctrl+2 |
| Toggle MCU / Linux domain in the analyzer **[proposed]** | ⌥⌘M / ⌥⌘L | Alt+M / Alt+L | Alt+M / Alt+L |

Space must not take the key when the focus is in a text field (the Linux console). If a shortcut conflicts with a standard system one, the system wins. All shortcuts appear in the tooltip and in a menu (macOS: the menu bar; Windows: `KeyboardAccelerator` + tooltip; GNOME: the shortcuts window).

- The robot twin, the MCU bench diagram and the analyzer timeline have arrow-key navigation between elements, Enter to select, Esc to leave the area.
- No focus traps; no global keyboard handler that ignores the system.

## Screen reader

- Each control has an accessible name (the bar's icons are not "unnamed buttons").
- Data images (the scene, the SLAM map, the twin, the timeline) have a text description and, where they have live value, a tabular or navigable-list equivalent (sensor → value; channel → last value).
- Live updates do not flood the reader: telemetry values are not announced at every tick; state changes (contact, desynchronisation, error) are announced as events, politely (`polite`/`assertive` according to severity).
- The state of toggles is exposed (pressed/not pressed, selected), not only visually.

## State without colour

Every important state has at least two channels: colour + shape/icon/text. Mandatory examples:
- synchronisation: check mark/warning + text;
- layer active/inactive: fill + check mark, not just a tint;
- MCU/Linux domain active: fill + icon + `aria-pressed`;
- bump contact: red arc on the bumper **and** the "contact" label **and** a marker in the scene;
- analyzer channels: text name besides the colour;
- sensor with no signal: the text "no signal".
Avoid the red/green pair as the only cue; use variants that are also distinguished by lightness.

## Motion

Respect the system's "Reduce motion": the status pulse, the transition animations between screens and the scene movement in the isometric view disappear or become instantaneous. The simulation itself does not stop; only the animated decoration.

## Touch/click target and density

The mock-up is dense. On desktop, interactive controls stay ≥ 24 × 24 px (≥ 32 px for the main bar; each platform's guide may require more). The informative rows of the analyzer (15 px) are not primary targets; selecting them is also possible from the keyboard. Do not make controls smaller to fit more information.

## Contrast and special themes

High contrast and "Reduce transparency" (macOS) / "Transparency effects" turned off (Windows) / High Contrast themes: the materials (glass/Mica/acrylic) become opaque surfaces with visible outlines; the data remains legible.
