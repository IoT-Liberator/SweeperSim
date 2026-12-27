# SwitchBot K10+

[`robot.sdf`](robot.sdf) describes the K10+ for the simulator. This page says how its figures are obtained and what each rests on, so that any owner can repeat the measurements on their own robot and improve them. The purpose is interoperability: running the robot's own software, and other software, against a faithful model of the body. What the simulated robot does differently is in the [known limits](../../docs/known-limits.md#switchbot-k10).

The look of the robot and of its station in the apps (`robot/`, `dock/`) is estimated from published pictures and manuals, not measured.

## The station

[`dock.sdf`](dock.sdf) is the K10+'s own station: it stands wherever a scene stands one, and a session starts with the robot backed onto it. While the robot's contacts press the station's, its charger sees a 24 V supply: it says so on a pin and on an analog input, and charges the pack while the software enables it, at a constant current and then, with the pack's terminals held at 16.8 V, at a falling one, as the MP2659 on the board does; the pack is full at 16.48 V.

Four infrared emitters in the station send their codes at the same time, and the robot steers by which of them each of its receivers sees. Placed in each of the seven zones in front of the station, the original kernel in the simulator reads the codes expected there, on all three receivers. The receivers' middles are 50 mm above the floor (measured by hand on a K10+, about 2 mm either way); the directions and apertures of emitters and receivers are estimates. The original software does not yet [find its way back](../../docs/known-limits.md#switchbot-k10) to the station.

The robot backs onto its station: its two charging bars are on its rear face, about 33 degrees to each side of straight back, 132 mm apart as the manual draws them. Of its three infrared receivers two look forward through the front window; the third looks out about 66 degrees right of forward, through the dark slot on that side of the bumper. That the third is the one on `GPIO2_B5` follows from the other two being at the front.

Every figure of the station and of the charger is an estimate: the station's shape and contact places, the robot's contact places, its supply's current, the charge current and the divider in front of the station's voltage. None was measured on a station: the recordings of a K10+ were made away from it.

## In an app

Choose **SwitchBot K10+** in the session settings. Its one processor, the RK3308, takes a firmware library, such as the [sweep example](../../examples/sweep/), or your robot's flash image. The desktop app runs the flash image on a Mac with Apple silicon. All three apps run firmware libraries.

The flash image is a file of 276,824,064 bytes: the pages of the 256 MiB NAND chip in order, each with its spare bytes. A dump from a chip reader is laid out differently. Make the file from a logical image with `nand-image`:

```sh
cargo run --release -p sweepersim-rockchip-nand --bin nand-image -- LOGICAL-IMAGE NEW-RAW-IMAGE
```

The robot probably changes the file while it runs: choose a copy, and keep the original. Choose **Emulated, from a flash image**, pick the file, start the session and press **A · Start / Clean**. The panel has two keys, start and home. The image holds what is personal to your robot and home; so do the run's recordings.

From a terminal: `sweepersim run --robot switchbot_k10_plus --scene ROOM.json --flash COPY`. In a build from source, `sweepersim` runs the image through `sweepersim-hypervisor-worker` beside it, which you build and, on a Mac, sign yourself: [how](../../crates/hypervisor-worker/README.md#running-it).

## Method

1. **Parts.** Photograph the board and look its chips up in their data sheets. The maker's specification gives mass, size, battery and suction.
2. **Console.** The robot has no secure boot, and its U-Boot can be interrupted from the serial console with Ctrl+B or Ctrl+D.
3. **Flash image.** `rkdeveloptool` over micro-USB, with the robot's own loader, does not read the NAND areas that hold the root and user file systems. With another loader sent straight into RAM, the whole NAND can be read through the SPL. Nothing is written to the robot.
4. **Original software in the simulator.** It runs from that image, so it can be watched against a body whose every movement is known.
5. **The robot's logs.** The image holds them: pack voltage and sensor readings as numbers.
6. **The running robot.** What its programs tell each other while it cleans gives wheel currents, speed and scanner noise. Listening takes a shell on the robot: an SSH server such as dropbear and a user of your own with your own key, added to its root file system. **This changes the robot, at your own risk: a mistake can leave it unable to start.** Then listen only, and send what you hear to the computer instead of storing it on the robot. Leave the analog converter's files under `/sys/bus/iio` alone: in the simulator, reading them beside the robot's own programs stopped its kernel.

Steps 1 to 5 leave the robot as it was. Read the image before step 6.

## Figures

*Room* (step 6): measured on a K10+ while it cleaned a room, in vacuum mode without the mop pad, over 16 minutes. *Logs* (step 5): numbers from the robot's own logs. *Simulator*: the original software against the simulated body, comparing its figures with what the body did. A *log unit* is what the robot's software gives wheel currents in.

The last column names what the figure sets in `robot.sdf`; "a check" sets nothing and is compared with the simulated robot.

| Figure | Value (range) | Source | What it sets |
| --- | --- | --- | --- |
| Wheel current driving straight | 13 to 15 log units (median of each wheel; 99 %: 19 to 21) | room | `current_ma` |
| Wheel current turning in place | 12 to 13 log units (99 %: 29) | room | a check |
| Wheel current crossing a low sill | peaks of 18 to 41 log units | room | a check |
| Wheel current, highest | 48 log units in the room, 73 in the logs | room, logs | a check: the simulated wheel held against a wall draws about 54. The logs hold only averages of 36 and more, so they say nothing about driving |
| Speed crossing a low sill | 0.22 to 0.27 m/s | room | a check |
| Scanner noise at rest | 3.8 mm at 0.6 to 0.9 m, 7.5 mm at 2 to 3 m | room | not modelled |
| Log units for each volt at the converter | 131 (118 to 157) | simulator | turns 13 to 15 units into about 0.1 V |
| Current at which the software reports slip | 72 log units | simulator | a check |
| Wheel friction at the axle | 0.06 Nm | estimate | `friction` |
| Motor resistance at the axle | 40.7 ohm | estimate: gives 0.45 Nm and 11.33 rad/s at 14.4 V | `resistance_ohm` |
| Full scale of the wheel current | 850 mA | estimate: the free wheel's 47 mA is the measured current driving straight | `current_ma` |
| Way for each encoder pulse | 0.319 mm (0.315 to 0.321), the scanner's distances against the wheels in three cleanings | room | `ticks_per_wheel_revolution` |
| Scanner speed | 312 rpm (a turn every 192 ms, 99 %: 203 ms), 5060 readings | room | `update_rate` |
| Scanner points a turn | 400 | logs | `samples` |
| Scanner angle zero | 124.4 degrees clockwise from forward, within a few degrees: in the software's scans, ahead is at 55 degrees | room, simulator | `zero` of the scanner |
| Wall sensor reading | 15, constant, 7006 readings | logs | the sensor is left out |
| Vertical acceleration while running | 10.0 m/s² (9.1 to 11.0), 7030 readings | logs | not modelled |
| Gyro bias | about 0.9 on two axes, unit not known, 81 readings | logs | not modelled |
| Pack voltage | 15.6 V (13.7 to 16.1; highest 19.8), 3059 readings | logs | checks the described pack |
| Divider in front of the pack's voltage | 11 | estimate | `pack_divider` |
| Floor sensor over floor and over nothing | 1.4 V and 0.2 V | estimate | `floor`, `dark` |
| Places of the parts | 8 mm either way | photograph | poses |
| Mass, diameter, height, battery, 30 W, 2500 Pa, one side brush | | maker's specification | |

## Keep private

No vendor code or text is in this repository, and no flash image. An image holds what is personal to its robot and home: keep yours to yourself.
