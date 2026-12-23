# 00 · Scope and invariants

## Purpose of the interface

A firmware/robotics engineer must see, in a single synchronised window: the house, the trail, the lidar and the physical contacts (bump); the robot with its sensors in their real positions; the serial outputs (the UARTs); the buses on a logic analyzer; the map built by the robot application itself (SLAM). Plus an "MCU Focus" view that shows the Cortex-M3 emulator and its peripherals in detail.

The application is a demonstration of correctly applying each platform's interface guidelines in an engineering/simulation tool. The native look is not a skin: the window structure, controls, materials, typography and behaviour follow the platform.

## Invariants (not negotiable)

1. **Synchronous running.** Rapier + the MCU emulator + the Linux emulator run together. There is no "MCU only" mode and the UI must not suggest one. "MCU Focus" only changes what is displayed; the simulation continues.
2. **The robot comes from the SDF.** Sensor positions, wheels, bumper and the LiDAR turret are drawn from the SDF of the chosen model, as the engine's `sweepersim_catalog` lists it. Nothing is marked "approximate" any more. What is not in the SDF (physical buttons, MCU) comes from the model's configuration.
3. **The analyzer separates the domains.** Each channel belongs either to the MCU or to the Linux processor, depending on the model. On the S50: the LiDAR goes to Linux; the buttons and the rest go to the MCU. The user can show/hide each domain.
4. **The USART1 console has its own panel.** It is strictly STM32 USART1 (read-only); it is not an analyzer tab. The Linux console is UART0 (with a command field).
5. **The robot's physical buttons** (Start/Clean, Dock/Home, Spot) are both MCU channels in the analyzer and inputs that can be actuated from the UI.
6. **Complete light and dark modes, following the system.** There is no hybrid variant (light frame with dark scene/dock). In light mode the map, terminals and analyzer are light.
7. **Native fonts** on every platform (see `03`). No web fonts or embedded fonts.
8. **State is not conveyed by colour alone.**

## What we do not do (now)

- No MCU-only mode.
- No overlay on reality (AR/overlay). If the rendering model changes later, this is revisited.
- No theme button in the application bar (macOS/Windows). GNOME: the Light/Dark/System choice in the main menu.
- No "approximate" labels on geometry.

## Identity

On all three platforms the About box says that the application is part of the IoT-Liberator family and links to https://github.com/IoT-Liberator/SweeperSim . How each platform presents it is in the "About" section of `05`, `06` and `07`.

The application is called **SweeperSim** on every platform (application menu, About, package or bundle name). The window title is the current robot, not the application; see each platform file.

## What "done" means

Each platform passes `10-acceptance-checklist.md`, in both modes, with the native font, at 100% and at the system scaling (macOS Retina, Windows 100/150/200%, GNOME 100/200%).
