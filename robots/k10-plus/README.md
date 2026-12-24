# SwitchBot K10+

[`robot.sdf`](robot.sdf) describes the K10+ for the simulator. This page says how its figures are obtained and what each rests on, so that any owner can repeat the measurements on their own robot and improve them. The purpose is interoperability: running the robot's own software, and other software, against a faithful model of the body. What the simulated robot does differently is in the [known limits](../../docs/physics-models.md#known-limits).

## Method

1. **Parts.** Photograph the board and look its chips up in their data sheets. The maker's specification gives mass, size, battery and suction.
2. **Console.** The robot has no secure boot, and its U-Boot reacts to Ctrl+B and Ctrl+D on the serial console.
3. **Flash image.** `rkdeveloptool` over micro-USB, with the robot's own loader, does not read the NAND areas that hold the root and user file systems. With another loader sent straight into RAM, the whole NAND can be read through the SPL. Nothing is written to the robot.
4. **Original software in the simulator.** It runs from that image, so it can be watched against a body whose every movement is known.
5. **The robot's own logs.** The image holds them. They give wheel current driving straight and pressed, pack voltage and sensor readings, as numbers.
6. **A shell, if wanted.** Exploring the running robot takes a change to its root file system: an SSH server such as dropbear, and a user of your own with your own key.

Steps 1 to 5 leave the robot as it was. Step 6 changes it, so read the image first. The figures below come from steps 1 to 5.

## Figures

*Logs*: numbers from the robot's own logs. *Simulator*: the original software against the simulated body, comparing its figures with what the body did. A *log unit* is what the robot's software writes wheel currents in.

| Figure | Value (range) | Source | What it sets |
| --- | --- | --- | --- |
| Wheel current driving straight | 36 to 37 log units (middle half 33 to 39), 648 readings a wheel | logs | `current_ma` |
| Wheel current, highest | 73 log units (99 %: 63), 3717 readings | logs | `friction`: pressed is at most twice free |
| Log units for each volt at the converter | 131 (118 to 157) | simulator | turns 36 to 37 units into 0.28 V |
| Current at which the software reports slip | 72 log units | simulator | a check |
| Wheel friction at the axle | 0.16 Nm (0.045 to 0.20) | estimate, from the measured ratio and an estimated tyre grip of 0.16 Nm | `friction` |
| Motor resistance at the axle | 28 ohm | estimate, see below | `resistance_ohm` |
| Full scale of the wheel current | 813 mA | estimate: the free wheel's 126 mA is the measured 0.28 V of 1.8 V | `current_ma` |
| Way for each encoder pulse | 0.31 mm (0.29 to 0.33), 44 readings | simulator | `ticks_per_wheel_revolution` |
| Scanner speed | 318 rpm (317 to 322; extremes 308 to 377), 86 readings | logs | `update_rate` |
| Scanner points a turn | 400 | logs | `samples` |
| Wall sensor reading | 15, constant, 7006 readings | logs | the sensor is left out |
| Vertical acceleration while running | 10.0 m/s² (9.1 to 11.0), 7030 readings | logs | not modelled |
| Gyro bias | about 0.9 on two axes, unit not known, 81 readings | logs | not modelled |
| Pack voltage | 15.6 V (13.7 to 16.1; highest 19.8), 3059 readings | logs | checks the described pack |
| Divider in front of the pack's voltage | 11 | estimate | `pack_divider` |
| Floor sensor over floor and over nothing | 1.4 V and 0.2 V | estimate | `floor`, `dark` |
| Places of the parts | 8 mm either way | photograph | poses |
| Mass, diameter, height, battery, 30 W, 2500 Pa, one side brush | | maker's specification | |

The 28 ohm rests on nothing measured. It is chosen so that, with the friction and full scale that give the measured pair of currents, the wheels still reach 0.27 m/s, itself an estimate.

## Keep private

No vendor code or text is in this repository, and no flash image. An image holds what is personal to its robot and home: keep yours to yourself.
