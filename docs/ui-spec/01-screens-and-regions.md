# 01 · Screens and regions

Reference window: 1440 × 900. The application must remain usable in smaller windows (see "Resizing" for each platform); the dimensions below are those of the mock-up.

Two screens, the same window, the same simulation state:

- **Simulation** (default)
- **MCU Focus**

Switching between them does not stop or restart anything. The playback position, the analyzer channel selection and the scene view (Top / Isometric) are preserved when switching.

## The Simulation screen

```
┌──────────────────────────── window bar (platform-specific) ──────────────────────────────────┐
│ ┌────────────── Scene (flex) ───────────────┐ ┌──── Right column, 440 px ───────────┐       │
│ │ HUD (top-left)    layer chips             │ │ Robot (twin from SDF)              │       │
│ │ Isometric | Top           − 100% + ◎      │ │ Physical buttons A · B · C         │       │
│ │            house plan, trail,             │ │ Telemetry (6 tiles)                │       │
│ │            lidar rays, contact            │ │                                    │       │
│ │ Robot map (SLAM) – inset                  │ │                                    │       │
│ └───────────────────────────────────────────┘ └────────────────────────────────────┘       │
│ ┌──────────────────────── Bottom dock, 282 px ─────────────────────────────────────┐       │
│ │ Linux UART0 │ STM32 USART1 │ Logic analyzer (channels by domain + timeline)       │       │
│ └──────────────────────────────────────────────────────────────────────────────────┘       │
│ status bar (macOS, GNOME: 24–28 px; Windows: status is in the title bar)                    │
└───────────────────────────────────────────────────────────────────────────────────────────┘
```

### The scene
- The house plan seen from above (default) or isometric. The trail travelled, the lidar rays, the contact point (bump) with the label "BUMP · front-left · t = 6.658 s", the cleaned zones (label "25 · cleaning"), the dock.
- **HUD** (top-left, over the scene): "Exploration V6 · running"; X, Y, Yaw; "Reality (SDF) · 9 zones · 5 cm cell".
- **Layer chips** (group, each toggleable, state visible through fill/check mark + `aria-pressed`): Trail, Lidar, Contacts, Zones.
- **View**: Top | Isometric (segmented control/selector, exactly one option active).
- **Zoom**: − / percentage / + / Centre on robot.
- **"Robot map" inset** (SLAM): the map built by the robot's own application, with its status ("LoadMap_Failed → new mapping" in the example). It can be collapsed/hidden **[proposed]**. The inset sits over the scene, bottom-left; it has a native panel background, not custom paint.
- The values of the lidar rays, the house plan and the map in the mock-up are invented: they are replaced with real data.

### The right column (440 px, on macOS: inspector)
1. **Robot** — the robot twin seen from above, 11 labels with the sensors (see `04`). Header "Robot · live", on the right "Sensors and geometry from SDF".
2. **Physical buttons** — Start/Clean, Dock, Spot. Actuatable; each press produces an event on the "Buttons A·B·C" channel in the analyzer.
3. **Telemetry** — 6 tiles: Position (X, Y, Yaw), Velocity (mm/s, rad/s), Motors PWM (left/right, %), Encoders (left/right pulses), IMU · SPI2 (rad/s, DRDY), Lidar · R16 (rays, Hz, state). Link "Full inspector ›".

### The bottom dock (282 px, resizable on macOS/GNOME)
Three panels side by side:
1. **Linux UART0** — terminal log (R16, line count), "UART0 command" field + "Send".
2. **STM32 USART1** — read-only log ("MCU · 18 lines"), no input field.
3. **Logic analyzer** (the widest) — tabs "Logic analyzer" | "Bytes"; time window (default 20 ms); two domain toggles (MCU, Linux); channel-name column of 132 px with 15 px rows grouped by domain; timeline with byte blocks and digital pulses; playback cursor with current time and "Last transfer". Details in `04`.

### The status bar
"Running", T+ simulated time, local MCU, tick; on the right: "Modelled time · 72 MHz", "Rapier · scene V6". Informative only (no critical command here).

## The MCU Focus screen

Three columns in a frame with the same bars as Simulation:

- **Left, 300 px**: card "Emulated Cortex-M3" (engine, HCLK, Flash/RAM, firmware, registers PC/SP/LR/xPSR/IPSR/PRIMASK/VTOR, "All CPU registers ›") and the "Peripherals" list (USART1, USART2·DMA, SPI2·IMU, TIM2·TIM3, EXTI·GPIO) with byte volume; the selected row has a selection indicator.
- **Centre (flex)**: "MCU bench · full.bin" — the block diagram: STM32F103 chip in the centre (PC, SP, tick, "synchronous with Rapier"); on the left Allwinner R16 (Linux · UART0), USART1 console, Buttons A·B·C, LED·TIM2 CH3 (marked "not physically confirmed", dotted line); on the right Bosch IMU (SPI2·DRDY), Left motor, Right motor (TIM3·PWM), Encoders (262 pulses/rev · 50 Hz), Bumper (GPIO · threshold 4.5 mm). The links have labels with protocol and value; the selected link is thickened; the bumper is highlighted with `--danger` on contact. Subtitle: "Focused view: Rapier and Linux keep running, in sync".
- **Right, 340 px**: "Peripheral inspector" (default USART2 · DMA: RX/TX CH6/CH7, version, responses, TLV, request, MCU tick) and "Physical context" (mini-scene with the robot, the trail, the ray and the contact) with the link "Open scene ›" to Simulation.

Selecting a peripheral in the list updates the inspector and highlights the corresponding link in the diagram **[proposed]** (in the mock-up it is static on USART2·DMA).

## Screen states to cover

| State | Behaviour |
|---|---|
| Running | status pulse visible; "Pause" active |
| Paused | the simulation freezes synchronously (Rapier + MCU + Linux); the timeline remains navigable |
| Stopped / not loaded | empty areas with a text message and an action ("Choose robot", "Load firmware") |
| Robot map unavailable | inset with the status message (e.g. "LoadMap_Failed → new mapping") |
| Contact (bump) active | red arc on the bumper + text label + marker in the scene + marker on the analyzer |
| Sensor with no signal | the displayed value is "no signal", muted colour, not a stale value |
