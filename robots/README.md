# Robots

One directory per robot, holding everything about it:

```text
robots/NAME/
  robot.sdf     description: links, joints, motors, sensors and, in sim: elements, the rest
  units/        single robots of the model (optional, see below)
  dock.sdf      description of the station, for robots that have one (s50 and k10-plus)
  robot/        mesh of the robot: scene.json, mesh.bin, diffuse-N.png (optional)
  dock/         mesh of the station, in the same format (optional)
```

| Directory | ID | Built-in name | Model |
| --- | ---: | --- | --- |
| `s50` | 1 | `roborock_s50` | Roborock S50 |
| `s6-pure` | 2 | `roborock_s6_pure` | Roborock S6 Pure |
| `mjstg1` | 4 | `xiaomi_mijia_g1_mjstg1` | Xiaomi Mijia G1 (MJSTG1) |
| [`k10-plus`](k10-plus/README.md) | 5 | `switchbot_k10_plus` | SwitchBot K10+ |

How the figures of the [S50](s50/physics.md) and the [K10+](k10-plus/physics.md) were obtained, and how to do it for another robot: [calibrating a robot](../docs/calibration.md).

The directory name is only a path. `--robot`, the C interfaces and the MCP server use the built-in name or the ID. A built-in robot's `sim:profile` equals its ID. ID 3 is reserved: never use it.

Where the MJSTG1's inertial sensor sits is unknown: the figure in its description is a placeholder, not a measurement.

The S6 Pure and the MJSTG1 have a station mesh but no `dock.sdf`: nothing simulates their stations. [Where the meshes come from](#where-the-meshes-come-from) says what each drawing rests on.

A station's description has box collisions: `plate`, the floor the robot drives onto, `upright`, and as many more as its shape needs. All but `plate` are walls, to the robot's body and to its scanner.

A scene's station is drawn from the robot's `dock/`. A robot without that gets a mesh made from the collision shapes of its station: its own (`sim:station`), else the one the scene names in `dockFile`.

`sim:station` names a station of this directory, by its model name, as the robot's own. It stands wherever a scene stands a station, in place of the one the scene names, and a session starts with the robot seated on it unless the caller says where it starts. The robot is seated when its `sim:charging_contacts` press the station's: facing the station with contacts ahead of the axle, backed onto it with contacts behind. A contact is `x y z` for a flat one (down on the robot, up on the station) or `x y z yaw` for an upright one that faces that way, as on the K10+ and its station.

A station's `sim:beacon` has `sim:timing_us` (cell, zero pulse, one pulse, and from one frame's start to the next), the four emitters `sim:inner_left`, `sim:inner_right`, `sim:outer_left` and `sim:outer_right`, each with `sim:code`, `sim:position`, `sim:yaw_rad`, `sim:fov_rad`, `sim:vertical_fov_rad` and `sim:range`, and optionally `sim:centre_overlap`, how far a shield lets the inner beams reach past the centre line, twice over. Its attribute `sends` is `in_turn` (the default) or `together`. A robot's receivers are the three children of `sim:docking_ir_system/sim:electrical_channels`, in the order of its board's receiver inputs, each with the same figures but no code.

## Versions

`<sim:version>1</sim:version>` inside `<model>`, of a robot's and of a station's description, is the version of the `sim:` elements. A description without it is version 1. This program reads version 1 and refuses a newer one, saying which it reads. The number goes up only when a file could be read wrongly by an older program: an element that changes its meaning, unit or default, or a new one that the simulation is wrong without. A new element that may be left unread does not make a new version.

A `sim:` element that the format does not have is not an error, since a file of yours may carry its own. It is said once, with its path: by `sweepersim names --robot FILE`, on the standard error of a headless run and in the app's engine lines. The same holds for a [scene file](../docs/scene-format.md#versions). Elements of SDF itself that are not read are not named.

## What a description must have

[`examples/box-robot`](../examples/box-robot) is a robot of your own with nothing but this list, and its meshes: a box on two wheels, a skid and a bumper. It is read and checked as a whole, and an error names the element by its path, one at a time. The engine asks for:

1. `<sdf>` with one `<model name="NAME">`.
2. Links `wheel_left` and `wheel_right`, mirrored across the X axis (the same x, opposite y, the left one positive), each with a cylinder collision `tyre`.
3. A joint `drive_left` with `sim:encoder`, which has `sim:ticks_per_wheel_revolution`.
4. A joint `front_bumper_slide` and a link `front_bumper` with a collision `shell`. The shell is a cylinder around the whole robot, also on a square one: it touches as a circle, and its radius is the figure `body.radius`. The joint has `axis/limit/lower`, the travel backwards as a negative number, and `sim:trigger_displacement`, at most that travel. `sim:release_displacement`, if given, is where the closed switches open again, above 0 and at most the trigger; without it they open at the trigger.
5. A link `chassis`, the first in the file and the root of the joints' tree.
6. [`sim:processors`](#processors-board-and-profile).
7. In every link an `inertial` with `mass` and `inertia` (`ixx`, `iyy`, `izz`; no products), all positive. A collision is a cylinder, a box or a sphere. Every joint has a `type`, `parent`, `child` and, unless fixed, `axis/xyz`; limits include 0, and a drive has none. The joints join all links into one tree.
8. A revolute joint `caster_swivel`. Its child is a castor's fork, or for a skid a link with a sphere of low friction.
9. In `front_bumper_slide` (prismatic): `sim:angular_coverage_rad`, the width of the front arc that moves, and `sim:left_switch_angle_range` and `sim:right_switch_angle_range`.
10. Joints `suspension_left` and `suspension_right` from the chassis to the hubs that carry the wheels, each with `sim:wheel_drop_switch_trigger`, a height in metres (negative: below the model pose). A joint is prismatic (a slide, up) or revolute (an arm: about a sideways axis through the pivot the joint's `pose` gives, ahead of the axle or behind it, positive lifting the wheel; its limits and spring are then angles and torques).
11. Revolute joints `drive_left` and `drive_right` from hub to wheel, each with `sim:encoder`, `sim:rotor_inertia`, a positive `axis/limit/effort` and a positive `axis/dynamics/damping`.
12. `sim:floor_friction`, one element for each floor with `sim:mu_static` and `sim:mu_kinetic`. The first is used where a scene names no floor; a scene that names one the table lacks is refused.

Sensors are optional: a robot lists only what it has ([names](../docs/firmware-names.md)). `sweepersim names --robot FILE` reads a description and its meshes and says what is wrong.

## One robot of a model

A description in `robots/NAME/robot.sdf` is the model: what is the same in every robot of it. What manufacture leaves open on one robot, such as how far the scanner's beam rises or a gyro's bias, goes into a file of that robot: `robots/NAME/units/*.sdf`, or any file of yours, wherever you keep it. It includes the model and changes some values ([SDFormat's parameters](http://sdformat.org/tutorials/pose_semantics_docs/param_passing_proposal/1.7)), and it is opened like any description: `--robot FILE`, or in an app. `sweepersim names --robot FILE` shows what it changes, from what to what. Examples to copy: [one S50](s50/units/first.sdf) and [one K10+](k10-plus/units/first.sdf), the latter in short:

```xml
<sdf version="1.9" xmlns:sim="urn:iot-liberator:sim" xmlns:experimental="http://sdformat.org/schemas/experimental">
  <model name="switchbot_k10_plus">
    <include>
      <uri>model://switchbot_k10_plus</uri>
      <experimental:params>
        <sensor element_id="chassis::lds" action="modify">
          <sim:beam_elevation_deg sim:uncertainty="0.05" sim:tolerance="0.25 1.75" sim:source="how you measured it">0.96</sim:beam_elevation_deg>
        </sensor>
      </experimental:params>
    </include>
  </model>
</sdf>
```

- `<uri>` is `model://` and a built-in name, which works from anywhere, or a `.sdf` file beside or above yours (`../robot.sdf`). The meshes, drawings and station are those of the included model.
- The `<model>` has the included model's name and holds the one include, nothing else. The included file includes nothing itself.
- `element_id` is the names of links, joints and sensors joined by `::`, and the element's tag is that of its target. `action="modify"` changes values the model states: the elements inside are found by their tag (and `name`), and a value the model does not state cannot be modified. `action="add"` puts a new element into the target, either on a direct child of a modified element or on an element of its own with a `name`, whose `element_id` then names the parent. `remove` and `replace` are not read.
- A changed value may say of itself `sim:uncertainty` (one standard deviation, in the value's unit), `sim:tolerance` (the lowest and highest a maker allows) and `sim:source` (how it was found). The simulation does not read them; a program that keeps a calibration does. Without `sim:tolerance` no range is known.

What a robot's own error can be given in:

| Error | Element | Without it |
| --- | --- | --- |
| Gyro and accelerometer bias, rad/s and m/s², in the robot's axes | `imu/…/noise/bias_mean`, added to the draw of `bias_stddev` | 0 |
| Inertial sensor's delay from the body's motion to the chip's registers, s | `sim:latency` in `angular_velocity` or `linear_acceleration` | as the model says |
| Gyro scale: how much too much it reads, as a share | `sim:scale_error` in an axis of `angular_velocity` | 0 |
| The inertial chip's clock: how much too fast it runs, as a share (the S50's BMI160) | `sim:clock_error` in the `imu` sensor | 0 |
| Scanner angle zero, degrees clockwise; what the robot's software counts with stays | `sim:zero_error_deg` in the `lds` sensor | 0 |
| Scanner beam rise, degrees | `sim:beam_elevation_deg` | 0 |
| Left and right way per pulse | `sim:ticks_per_wheel_revolution` of each drive joint | as the model says |

A drawn bias is replaced, not added to, when the unit also sets `bias_stddev` to 0. The model has to state a figure, at its nominal value, for a unit to change it.

## Vibration of an inertial sensor

`sim:vibration` in an `imu` sensor holds `sim:enabled` and RMS figures, in the robot's axes, given once for all three or one for each of x, y and z. The accelerometer's, m/s²: `sim:active_rms` while a wheel or a brush runs, `sim:rest_rms` at rest, and, where told apart, `sim:turning_rms` (driving, turning faster than 30 degrees a second) and `sim:fan_rms` (only the fan runs); without them `active_rms` counts. The gyroscope's, rad/s: `sim:gyro_rms` while the wheels run and `sim:gyro_turning_rms` while turning; without them it does not shake. The terms are white. A chip's model filters them as it filters everything it is given ([physics](../docs/physics-models.md#inertial-sensor)).

## Side brushes

`sim:cleaning_mechanisms` holds `sim:side_brush`, or `sim:side_brushes` for a pair. `sim:blades` is the number of evenly spaced blades, 1 to 6 (3 if not given), and `sim:blade_yaw` the direction of one blade's tip from the hub before the brush has turned, in radians from forward towards the left (0 if not given). The right brush of a pair is the mirror image of the left one. The trace on the floor has one arc per blade, so both must agree with the mesh.

## Processors, board and profile

Three `sim:` elements inside `<model>` say what the robot is made of:

```xml
<sim:profile>1</sim:profile>
<sim:board>s50_mainboard</sim:board>
<sim:processors tightly_coupled="false">
  <sim:processor name="ap" chip="Allwinner R16" role="navigation"/>
  <sim:processor name="mcu" chip="STM32F103" role="motion"/>
</sim:processors>
```

- `sim:processors` is required. `name` is the slot: what sessions and events call the processor, unique, made of `a-z`, `0-9`, `_` and `-`, and none of the engine's own names (`motor`, `navigation`, `panel`, `lidar`, `sense`, `link`, `world`, `engine`). `chip` is the part, or `unknown`. `role` is `motion`, `navigation`, `both` or `neither`; a robot has one navigation and one motion processor, or one with `both`. `linux="true"` says that a processor runs Linux, where its chip does not tell.
- `tightly_coupled` is `true` when emulated and library processors may never be mixed, else `false`, or `unknown`.
- `sim:board` names the board, not the robot, and with it the built-in class the wiring fits. Leave it out when none does.
- `sim:profile` is the number that input recordings and the physics history carry. Without it the number is 0. A copy of a robot keeps its profile.

An attribute or child element that these three do not define, or one of them given twice, is an error. A value that is not confirmed is `unknown`, or marked in a comment.

## Wires

`sim:wires` says where each signal of the board meets a processor, one `sim:wire` each:

```xml
<sim:wires>
  <sim:wire signal="encoder_left">mcu:PE9</sim:wire>
  <sim:wire signal="wheel_left_direction" active="high">mcu:PE7</sim:wire>
  <sim:wire signal="wheel_left_pwm">mcu:TIM3_CH4</sim:wire>
</sim:wires>
```

The place follows the processor's slot name: a pin (`PE9`), a timer output (`TIM3_CH4`), both for a pin that a timer also drives (`PB10/TIM2_CH3`), or a serial port (`USART2`). A signal for a direction or a switch has `active`: the level that runs the motor forward, or that the switch gives when operated. On the S50's board the bumpers' and keys' wires may leave it out, for `high` and `low`. A floor sensor's wire has the sensor's name, one for each, up to four. A description with the S50's board needs every signal of [`s50/robot.sdf`](s50/robot.sdf), and one with the K10+'s every signal of [`k10-plus/robot.sdf`](k10-plus/robot.sdf), where the lists are. A signal the board does not have, a pin or timer output used twice, an analog signal on a pin without an ADC input and a timer output that cannot reach its pin are refused. The names of the brush outputs come from the order in which the vendor firmware drives them; the direction of rotation is unverified.

The K10+'s `radio_link`, the port to its radio processor, may be left out. A description with it takes the phone app's commands in a run of a flash image, and the run's MCU console shows what goes over the link ([frames](k10-plus/README.md#the-link-to-the-radio-processor)); one without it takes none.

## Circuits

`sim:circuits` names the parts that answer a processor's firmware at once, one `sim:circuit` each: a name, the part, the processor's places it hangs on and its options.

```xml
<sim:circuits>
  <sim:circuit processor="mcu">imu bmi160 SPI2 PB12 int=PA15</sim:circuit>
  <sim:circuit processor="mcu">charger bq24773 I2C1 0x6a shunt_mohm=10</sim:circuit>
  <sim:circuit processor="mcu">switch 4052 PA0 select=PD11,PD9 supply_switch=PE12 wall_input=0</sim:circuit>
  <sim:circuit processor="ap">compass_right qmc TWI1 0x2c supply=DLDO3</sim:circuit>
</sim:circuits>
```

| Part | Places | Options |
| --- | --- | --- |
| `bmi160`, inertial sensor | SPI bus, chip select pin | `int`: the interrupt pin |
| `bq24773`, battery charger | I²C bus, address | `shunt_mohm`: the sense resistors, 10 unless given |
| `4052` or `sgm48752`, analog switch | pin of the converter, two for one with two outputs | `select`: two pins, bit 0 first; `supply_switch`: the pin of the switch in front of the adapter's supply; `wall_input`: the input of the wall receiver; `pack_divider`: volts of the pack for each volt at its input |
| `icm43600`, inertial sensor | I²C bus, address | `int`: the interrupt pin |
| `hym8563`, real-time clock | I²C bus, address | `int`: the interrupt pin; `set`: what it shows at power-on, as `2026-01-01T12:00:00` |
| `camsense_x2`, scanner | serial port | `supply`: the pin of its supply. Its angle zero is `sim:phase_deg` of the `lds` sensor |
| `reflective`, floor sensor, named after its `sensor` | pin of the converter | `emitter`: the pin of its lamp; `active`: the level of that pin that lights the lamp, `high` unless said; `floor`, `dark`: volts over floor and over nothing |
| `qmc`, compass | two-wire bus, address | `supply`: the regulator output that powers it; the rest of the part is in the `sim:qmc` of the sensor of the same name |
| `axp22x`, power controller | none | one `register=value` for each register the boot loader has set |

The S50's board needs the first three beside its motion processor. A pin that a wire or another circuit has already is refused.

## The scanner

The `lidar` sensor `lds` gives the sample count, the range and the rate in SDF's own elements. Beside them, all optional: `sim:lens_offset` (the lens's distance from the turning axis, m, and its angle), what the cover hides (below), `sim:sector_time` (s), `sim:beam_elevation_deg` (how far upwards of the scanner's plane the beam leaves; 0 without it), `sim:zero_error_deg` (how much farther clockwise one robot's beams leave than its software counts with; 0 without it), `sim:phase_deg` (where bin 0 points, degrees clockwise from forward; 98.4, the S50's convention, for a description that does not say it), and `sim:beam`, the width of the laser's beam:

```xml
<sim:beam>
  <sim:wavelength_nm>793</sim:wavelength_nm>
  <sim:divergence_deg>1.4</sim:divergence_deg>
  <sim:merge_step>0.1</sim:merge_step>
</sim:beam>
```

`sim:finish` says what the scanner makes of a surface with a finish that a [scene](../docs/scene-format.md#surface-xml) names: `black_gloss`, `black_matt` or `black_window`, in its attribute `name`, one element each. The name `glass` is the scanner's too, though no scene gives it as a finish: its table is the share lost of what comes back through a [pane](../docs/physics-models.md#glass) or by way of it, the angle the one on the pane.

```xml
<sim:finish name="black_matt">
  <sim:incidence_deg>5 30</sim:incidence_deg>   <!-- the angles of the columns, rising -->
  <sim:lost_pct>0.2 26 45</sim:lost_pct>   <!-- a distance in metres, then the share lost at each angle, percent -->
  <sim:lost_pct>1 9 17</sim:lost_pct>
  <sim:range_offset_mm>0</sim:range_offset_mm>   <!-- how much farther than the surface it reads -->
</sim:finish>
```

The rows go by rising distance. Between the figures the share is taken straight, beyond them the nearest holds ([physics](../docs/physics-models.md#finishes)). A finish without an element is any surface; without one for `glass` nothing more is lost there.

`sim:range_noise` is the error of the ranges, two gaussian parts, each as a standard deviation in mm at no distance and in mm for each metre:

```xml
<sim:range_noise>
  <sim:ray_mm>0 1.2</sim:ray_mm>   <!-- drawn for every ray -->
  <sim:turn_mm>2.3 1.8</sim:turn_mm>   <!-- drawn once a turn -->
</sim:range_noise>
```

Without it, or with zeros, ranges are exact. Raise the figures to see when a map breaks. The K10+'s and the S50's scanners were each measured on one robot; the S6 Pure has older figures from a K10+ and the MJSTG1 has none ([physics](../docs/physics-models.md#range-noise)). The inertial sensor's noise, bias and vibration are in its own `sensor` ([physics](../docs/physics-models.md#inertial-sensor)).

What the cover hides is given in one of two ways, by what is known of it. `sim:blind_bins`, a first and last sample index, is for gaps measured in a scanner's own output, where the cover's shape is not known: the same samples are lost at any distance. `sim:blind_sector_deg`, a centre and width, is a post of the cap, with `sim:cap_radius` and `sim:receiver_xy`: the laser and the receiver each lose it, the receiver by the distance of what is hit. A description with `sim:blind_bins` is read by those alone.

`divergence_deg` is the angle in the scan plane between the directions where the light has 1/e² of its strength on the axis, as a reading shows it: what the head turns during a sample is in it. Returns nearer to each other than `merge_step` of their distance are read as one, at their centroid ([physics](../docs/physics-models.md#the-beam)). The wavelength sets the index of glass. Without `sim:beam`, or with no divergence, the beam is a line.

## Processors by model

| Model | Processors | Basis |
| --- | --- | --- |
| Roborock S50 | STM32F103 (motion), Allwinner R16 running Linux (navigation) | emulated by this simulator |
| Roborock S6 Pure | STM32F103VCT6, Allwinner R16 (quad-core Cortex-A7) | draft, see its SDF |
| Xiaomi Mijia G1, also sold as Mi Robot Vacuum-Mop Essential | AM308S and ESP-WROOM-32D | reported, not confirmed; the SDF says `unknown` |
| SwitchBot K10+ | RK3308 running Linux (motion and navigation) and RTL8762C (radio) | RK3308 virtualised on a Mac with Apple silicon; the radio is not emulated |

## S50 MCU pins without a settled meaning

Of the four panel lamp outputs, `lamp_0` to `lamp_3`, the MCU bench reports the share of a period each is commanded high (`panelHighPct`), which is not a light measurement; lamp colour, position and active polarity are unverified. PC8 is an output that has been observed high and PE13 a floating input; what they connect to is unknown.

`sweepersim run --send mcu.usart1.rx=HEX@1s` queues bytes on USART1 of an MCU that runs alone, at the baud rate its firmware has set (8N1).

## The list

[`registry.tsv`](registry.tsv) names the built-in robots, one line each: the ID, the directory, the short name, the title and the title in the Mac app, separated by tabs. The first line is the default robot. The engine, the MCP server, the three apps, the mesh checks and the packages all take the list from there. The model name, the number of side brushes and the presence of a LiDAR turret are read from the robot's description.

## Adding a robot

A robot of your own needs no code and no line in this repository: give its description to `--robot FILE`, or choose the file in an app. Start from [`examples/box-robot/robot.sdf`](../examples/box-robot/robot.sdf), which has [only what is required](#what-a-description-must-have); [`s50/robot.sdf`](s50/robot.sdf) shows everything else. The SDF file is the source of truth for links, inertia, joints, motor limits and sensors; the `sim:` elements (namespace `urn:iot-liberator:sim`) hold the rest. Use SI units and the REP-103 frame (+X forward, +Y left, +Z up), with the origin at the centre of the shell at floor level. Cite where each value comes from and mark what is estimated or unverified. Use public information and your own measurements, no firmware or material you may not share. See `crates/engine/src/description/mod.rs` for what is read.

To make it built in:

1. Write `robots/NAME/robot.sdf`, with `<model name="name">`.
2. Add one line to `registry.tsv`, with an ID that no robot has had (1 to 5 are not free) and the same number as `sim:profile`. Then `--robot name` and the MCP server know it. The catalogue tests read the registry automatically. Add the robot to the sentence that names the built-in ones to an MCP client (`INSTRUCTIONS` in `crates/engine/src/bin/sweepersim/mcp/mod.rs`), and the robot to the tables here and in `README.md`, `docs/mcp.md` and `docs/firmware-interface.md`.
3. Supply both `robot/` and `dock/` meshes for the built-in checks. Include the brush positions in `sim:cleaning_mechanisms` and list the texture sizes in `gui/shared/src/scene_check.rs` and `robots/test_meshes.py`. In `gui/SwiftUI/Tests/BrushChecks.swift`, add the expected brush geometry and speeds and check the number and order of side brushes. For a user-supplied description the meshes are optional. See [How a robot is drawn](#how-a-robot-is-drawn).


A board with its own electronics gets a class: a file in `crates/engine/src/robot_classes/` and its line in `CLASSES` there. Without one the robot runs firmware libraries.

## How a robot is drawn

All three apps draw a robot from the mesh files beside its description: `robot/` for the robot and, if there is one, `dock/` for its station. Without `robot/scene.json` the robot is drawn from the collision shapes of the description, in plain colours that tell the parts apart: bumper, scanner and its cap, wheels, castor, and the brushes that `sim:cleaning_mechanisms` places. Parts are told by the names of links (`front_bumper`, `lds_cap`, `hub_left`, `hub_right`, `wheel_left`, `wheel_right`, `caster_fork`, `caster_wheel`) and of shapes (`shell`, `turret`). A station without a mesh is made from its boxes the same way.

The meshes do not take part in the simulation: change them freely. A mesh file that breaks a rule below is not used, and the app and `sweepersim names --robot FILE` say which file and why: a broken `robot/` leaves the robot drawn from its collision shapes, a broken `dock/` is not used, and the station is made from its shapes. A changed file is read again when a session starts, and whenever the app reads the robot anew.

## Where the meshes come from

All are this project's own work, under Apache-2.0; [NOTICE](../NOTICE) says what goes for their lettering. The mesh files are the source of how a robot and its station look. The sizes and joints that a robot moves by come from its description.

| Mesh | How it was made | What its shape rests on | Licence |
| --- | --- | --- | --- |
| `s50/robot` | shapes written as code, saved as mesh files | the underside: estimated from [Korben](https://korben.info/reparer-xiaomi-roborock-s50.html)'s photos of a dismantled S50, with thanks; the rest and the finishes: from public photos | Apache-2.0 |
| `s50/dock` | the same | the outer size in the S5 and S6 Pure manuals; how it divides into ramp and tower, its profiles and springs are estimated by eye | Apache-2.0 |
| `s6-pure/robot` | the same | public product photos of the S6 Pure and the four views in Valetudo's gallery; the bumper, scanner and lower housing are laid out as the S50's | Apache-2.0 |
| `s6-pure/dock` | the same | the shape of `s50/dock`, in darker finishes | Apache-2.0 |
| `mjstg1/robot` | the same | estimates from the photos on Xiaomi's site, the G1 manual and Robotics.ua's review of the G1 | Apache-2.0 |
| `mjstg1/dock` | the same | the same | Apache-2.0 |
| `k10-plus/robot` | a parametric model, generated by a script | tape measurements and a phone scan of a K10+ ([how](k10-plus/physics.md#method)); no photograph or scan is part of it | Apache-2.0 |
| `k10-plus/dock` | modelled for this project | estimated from the pictures on SwitchBot's site and its manuals, not measured | Apache-2.0 |

## Changing a robot's meshes

A mesh is a few files, described below, so any 3D tool with a script for them will do. The meshes of [`examples/box-robot`](../examples/box-robot) are small ones to start from: a body, a bumper and two wheels, each a box. Its `robot.sdf` has the pivots and, in `sim:profile`, the `id` they carry.

1. Model the robot in millimetres, +X forward, +Y left, +Z up, with the origin of its description, all joints at rest. Give each part the bone it moves with (under "Bones"), and put each moving part where its link is in the description: that point is its pivot.
2. Write `scene.json`, `mesh.bin` and the textures into `robots/NAME/robot/` (and `dock/` for a station, with every part on the bone `Dock`). A station is modelled in the frame of its description: the origin at the middle of its rear edge on the floor, +X into the room. Apps place it by the scene's `dock`, with no offset of their own.
3. Look at it in an app, on the **3D Model** screen, which shows the robot alone. A built-in robot's meshes also pass the two checks below.

## Meshes, version 1

| Directory | Vertices | Triangles | Parts | Materials | PNGs |
| --- | ---: | ---: | ---: | ---: | ---: |
| `s50/robot` | 164088 | 145293 | 60 | 28 | 1 |
| `s50/dock` | 24564 | 37942 | 6 | 6 | 1 |
| `s6-pure/robot` | 204614 | 225858 | 58 | 30 | 2 |
| `s6-pure/dock` | 25268 | 38942 | 8 | 8 | 1 |
| `mjstg1/robot` | 182996 | 207252 | 49 | 18 | 1 |
| `mjstg1/dock` | 26842 | 41746 | 8 | 8 | 1 |
| `k10-plus/robot` | 194301 | 268168 | 204 | 64 | 2 |
| `k10-plus/dock` | 63330 | 71688 | 12 | 12 | 1 |

## File layout

A scene's drawing uses the same format, with a few differences ([scene format](../docs/scene-format.md#drawing)).

Each mesh directory numbers its vertices, materials and textures by itself. One reader serves all three apps (`crates/engine/src/description/mesh_file.rs`); it loads `robot/` and, if it exists, `dock/`.

- `scene.json` is an object with `version` (1), `id`, `vertexCount`, `indexCount`, `parts`, `materials` and `pivots`, and optionally `plate` and `backdrop`. Any other key is refused, there as in a part or a material. `id` is the robot's `sim:profile`, 0 for a description without one.
- `mesh.bin` has no header: `vertexCount` records of eight little-endian float32 values, x, y, z, nx, ny, nz, u, v, all finite, then `indexCount` little-endian uint32 values, zero-based indices into those records. Its length is exactly `32 * vertexCount + 4 * indexCount` bytes. Each three indices are a triangle, counterclockwise seen from outside. Give each vertex a normal of length 1.
- `parts` is a list of `{"bone", "material", "firstIndex", "indexCount"}`: a bone, a place in `materials` counted from 0, and a run of indices, `firstIndex` counted from the first index. In the order of the list the runs cover all indices without gap or overlap: the first starts at 0, each next one where the one before ends, and each holds a multiple of three.
- `pivots` maps a bone's name to the point `[x, y, z]` it turns or slides about. Every bone a part names needs one, also `Case` and `Dock` (`[0, 0, 0]`).
- A material is `{"color", "emission", "metalness", "roughness", "texture"}`: `color` is sRGB with alpha, four numbers; `emission` three; each of these numbers and `metalness` and `roughness` is from 0 to 1. `texture` is null or the name of a PNG file in the same directory, such as `diffuse-0.png`, without any path. Use top-left UV origin, clamp to edge and multiply the sampled color by the material color. The S50 lid UVs reach slightly beyond the edge. Transparent surfaces keep their alpha and are drawn after opaque ones.
- Roughness is one minus the shininess of a Blinn surface. Camera, light rig and floor shadows belong to each app. Text, logos and extrusions are part of the geometry or the textures.
- `pivots`, `plate` and its size lie within 100 m of the origin.

Size limits: `scene.json` 1 MiB; 5000000 vertices and 15000000 indices, at least one of each; a PNG file 16 MiB and 4096 by 4096 pixels; the textured materials of one mesh together 33554432 pixels, a texture counted once for each material that shows it.

Optional. A reader must follow `with` and `without`. The others are for the look and may be ignored, as the GTK4 and WinUI 3 apps do:

| Where | Field | Meaning |
| --- | --- | --- |
| material | `specular` | grey level of the highlight, 0 to 1 |
| material | `reflection` | strength of a reflected photo studio, for glass and polished metal |
| material | `softbox` | strength of two soft studio lamps reflected in the surface |
| material | `lamp` | RGB emission while the scanner's lamp is lit, in place of `emission` |
| part | `with` | the id of a removable part, `bin`, `cloth` or `tank`: drawn only while that is on the robot |
| part | `without` | the same, drawn only while it is off. A part has one of the two at most, and only for a removable part the robot's description has |
| part | `bristles` | true for the vanes of the main brush, which are flattened 1.8 mm above the floor as they pass it |
| part | `plate` | true for a generic rating plate, left out where the user's own artwork is shown |
| scene | `plate` | `{"center": [x, y, z], "size": [width, height]}` of the rating plate under the robot, mm |
| scene | `backdrop` | three RGB colours of a lighter studio for the dark appearance, behind a black robot |

The Mac app shows your own rating plate from the SVG file that `SWEEPERSIM_LABEL_SVG` or the `LabelSVG` user default names.

## Bones

A part moves with its bone, one of these names, as the engine poses the joints for all three apps (`crates/engine/src/abi/view/rig.rs`). To turn about the pivot c it uses c + R(p − c); normals turn without translation.

| Bone | Transform before applying the robot's body pose |
| --- | --- |
| Case | No additional transform |
| Bumper, Cap | Translate along +X and +Z respectively by signed travel in mm |
| ArmL, ArmR | Translate along +Z by the respective suspension height. A bone whose pivot is not on the wheel's axle, fore and aft, turns about that pivot instead, as far as puts the axle at that height |
| Left, Right | Spin around +Y at the matching wheel pivot, then apply its arm travel |
| Fork | Swivel around +Z at Fork |
| Roller | Spin around +Y at Roller, then apply the Fork swivel |
| Main | Spin around +Y at Main |
| SideA, SideB | Spin around +Z at that hub. Negate the angle when its pivot has positive Y |
| Scanner, Beam | Rotate around +Z at Scanner. Beam is shown only while the live scanner spins |
| Indicator | As Case; shown only while the scanner's lamp is lit |
| Ground, StationGround | None: flat things on the floor under the robot and its station, which stay |
| Dock | The station description's frame, placed at the scene's `dock` |

The robot body rolls around X, then pitches around Y, then takes its display position. Multiply travel in metres by 1000 once. Brush angles are motor-on seconds times RPM times π/30 radians, using the respective SDF speeds. SideB exists only for a robot with two side brushes, whose SideA is on the left. Cap, Scanner and Beam exist only for a robot with a scanner.

## Checks of the built-in robots

The meshes under `robots/` are held to more than the rules above. A robot of your own need not pass these checks, which ask for a station too:

```sh
python3 robots/test_meshes.py
cargo run --release --locked --manifest-path gui/shared/Cargo.toml --bin scene-check
```

- The pivots are exactly those the description gives, within 0.001 mm, `Dock` only in `dock/`, and each has a part.
- Every triangle has an area and faces where its normals point; every normal has length 1.
- Every material is used. A directory holds `scene.json`, `mesh.bin` and its textures, nothing else.
- Textures are 8-bit RGBA with an sRGB chunk, of the sizes the checks list, each used; a textured part's UVs span 0 to 1, with less than 0.01 beyond.
- The robot has both a `robot/` and a `dock/`.

Both take a directory laid out like `robots/` as an argument (`scene-check`: append `-- /path/to/it`).
