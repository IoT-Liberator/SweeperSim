# 04 · The application's own components

The components below do not exist as standard widgets. They are built from native primitives (native vector drawing, not images), with the behaviour and accessibility defined here. Everything that is a standard control (buttons, toggles, lists, tabs) is made with the platform's native control.

Convention: **[mock-up]** = behaviour present in the mock-up; **[proposed]** = recommended, not confirmed.

---

## 1. The robot twin ("Robot · live")

Purpose: the robot seen from above, with each sensor at its physical position from the SDF and with its current value.

**Drawing** (every figure from the robot's SDF, through `sweepersim_catalog`; the values below are the S50's):
- Circular body, radius 0.1765 m. Display scale: 1 m = 450 px in the mock-up; at implementation, scale with the window, keeping the proportions.
- Wheels as rectangles at y = ±0.1195 m (22 × 70 mm at scale).
- LiDAR turret at (0.031; 0) m, radius 0.044 m, with a dotted ring.
- Bumper: 180° front arc; the segment in contact is coloured `danger` (thick arc) and the text label "contact" appears.
- Cliff sensors (4): dotted ring at the position under the robot; Wall follow: short dotted radius, oriented at yaw −64°.
- Dock IR receivers (3): small squares on the edge; "Dock IR ×3" is a single label.
- IMU: inside, at (0.11; 0). "FRONT" mark at the top. Legend "top / underneath" (solid line = mounted on top, dotted = underneath).

**Labels (callouts)**: one per part the robot has, left of the centre line on the left (on the S50: 6 left, 5 right). Each = name (semibold) + coloured monospace value (`val` = normal, `danger` = alert, `muted` = no signal). A guide line from the label to the sensor position, with a dot at the end. The vertical order of the labels follows the sensor position on the x axis (front on top, rear at the bottom).

**Values** (placeholders in the mock-up): cliff = distance in mm, IMU = angular velocity rad/s, wheels = PWM command %, LiDAR = "5 Hz · active", wall = "clear"/distance, bumper = "contact"/"clear".

**Interaction**: [proposed] hover/focus on a sensor highlights its label and position and shows in a tooltip the identifier from the SDF and the threshold; click selects the sensor and brings it out in the inspector. Each label is keyboard-focusable.

**Accessibility**: the container has a text description ("The robot seen from above, with its sensors and their current state"); each label is exposed as an element with name + value; the alert state is also text ("contact"), not only red.

**Density**: if after resizing the labels do not fit, switch to name-on-hover display and a full table in "Telemetry" (the HIG review's recommendation), do not shrink the font below the platform minimum.

## 2. The simulated scene

- 2D top-down and isometric rendering of the house plan, the obstacles, the robot, the trail, the lidar rays and the contact. Source: Rapier state + SDF.
- **Layers** toggleable independently: Trail, Lidar, Contacts, Zones. When a layer is off it is not drawn and the chip shows the "off" state (no fill, no check mark), with `aria-pressed="false"`.
- **Contact (bump)**: marker in a circle at the contact point + label "BUMP · front-left · t = 6.658 s"; the same event appears on the analyzer at the corresponding moment **[proposed]**.
- **Lidar rays**: thin dashed line; the impact points are marked more heavily (shape, not only hue).
- **Zoom/pan**: − / + / "Centre on robot"; pan by dragging; zoom with scroll/pinch **[proposed]**.
- The HUD on the scene: a small panel with the platform's material background (glass/acrylic/`.osd`), not custom opaque paint.

## 3. "Robot map" inset (SLAM)

The map built by the robot's own application, not the truth from the simulation. It is rendered in the same style as the scene but labelled distinctly ("Robot map" + "SLAM" badge). Below it, the map's status line (e.g. "LoadMap_Failed → new mapping"). It behaves as a floating panel anchored bottom-left; **[proposed]** collapsible.

## 4. Physical buttons (A · B · C)

Three buttons: Start/Clean, Dock/Home, Spot. Each press triggers the corresponding MCU input and is visible on the "Buttons A·B·C" channel in the analyzer. Implemented as native buttons with a text label; the letter A/B/C is the badge, not the label.

## 5. Telemetry tiles

Six tiles (3 × 2 grid): small title, large monospace value with tabular figures, subtitle. Values update at a visual rate of ≤ 30 Hz; nothing is animated apart from the value update. The "Full inspector ›" link opens the expanded inspector.

## 6. Consoles

- **Linux UART0**: scrollable log, monospace, "UART0 command" field + "Send" button; Enter sends. Header: "Linux UART0", on the right "R16 · N lines". Moderate syntax colours (timestamp / level); in light mode use dark variants.
- **STM32 USART1**: the same look, **without** an input field, label "USART1 · read-only".
- Text selection and copying are mandatory; auto-scroll with "follow the end" that stops when the user scrolls up **[proposed]**.

## 7. Logic analyzer

Data: `../../gui/shared/data/analyzer-channels.json`.

- **Name column** (132 px): rows of 15 px, grouped under domain headers "LINUX · R16" (amber) and "MCU · STM32" (blue). Each row: short coloured bar (3 × 10 px) + name + current value (monospace).
- **Timeline**: on each row, byte blocks (labelled with the value: "FA A0", "APP_DONE", "18 B") for the serial channels and pulses/level for the digital channels (DRDY, PE9, PE11, buttons). Time axis above (ms), default window 20 ms.
- **Domain toggles** in the header: "MCU" and "Linux". Each is a button with state (fill with the domain colour + icon + `aria-pressed`). Turning a domain off removes its header and channels from the list; the remaining rows recompose without gaps. Both active by default. **[mock-up]** for both states.
- **Playback cursor** (bottom): the position in time, the time value ("6658.218 ms") and a jump to "Last transfer". Dragging = navigating in time; when paused the timeline remains navigable **[proposed]**.
- **"Bytes" tab**: byte view of the selected stream (hex + ASCII) **[proposed, not drawn]**.
- **Time window selector** ("20 ms ▾"): 1 / 5 / 20 / 100 ms / 1 s **[proposed]**.
- The bump event and button presses are marked with a vertical marker across all channels **[proposed]**.
- Accessibility: an equivalent data table (channel name, domain, last value) available to the screen reader; the channel colour is not the only identifier.

## 8. The synchronisation chip

A single indicator in the window bar: three elements "Rapier / MCU / Linux", each with a **check mark (ok state) + name**, then the real-time factor ("1.01×") and the offset ("Δ 0.044 ms"). If an element falls out of sync, the check mark becomes a warning sign plus text ("MCU lagging") and the chip gets `role="status"`. It does not rely on green/red alone. In the window bar it appears compact; the detail (the numbers) can move to the status bar.

## 9. MCU Focus — components

- **CPU card**: key–value rows (monospace for values), the PC register highlighted with `val`. "All CPU registers ›" opens the full list **[proposed]**.
- **Peripherals list**: native single-selection list; the selected row has an indicator + a discreet accent background; on the right the byte volume.
- **MCU bench** (the diagram): central chip + side nodes (cards) + labelled connections (protocol, value). Selected connection = 4 px accent; unselected = 2 px `lead`; not physically confirmed = dotted; alert = `danger`. Each node and each connection is focusable and has an accessible name ("Encoders, 262 pulses per revolution, 50 Hz"). Positioning is determined by the application (the node list depends on the model).
- **Peripheral inspector**: key–value table of the selected peripheral.
- **Physical context**: mini-scene with the robot and the contact; "Open scene ›" returns to Simulation keeping the context.

## 10. Window bars and navigation

Platform-specific, in `05`/`06`/`07`. What is common: the same commands (Pause/Resume, Stop, Step 1 instruction, Reset, Speed 1×), the same navigation between the two screens, the same synchronisation chip; their representation differs.

## UI strings (localisable resources)

English is the base and only required UI language. Strings are kept as localisable resources, not hard-coded.

English (base language): Simulation · MCU Focus · Pause · Stop · Reset · Step · 1 instr. · Trail · Lidar · Contacts · Zones · Top · Isometric · Robot map · Physical buttons · Telemetry · Full inspector · Linux UART0 · STM32 USART1 · Logic analyzer · Bytes · Send · UART0 command · Running · Emulated Cortex-M3 · Registers · Peripherals · MCU bench · Peripheral inspector · Physical context · Open scene · Choose robot.

The complete list, with the Romanian strings of the mock-up and where each appears, is in `strings.md`.
