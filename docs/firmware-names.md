# Names in the firmware interface

This page is written from the engine's table (`crates/engine/src/library_runner/names.rs`); a test compares them.
A published name never changes meaning. `sweepersim names --robot ID` lists what one robot has.

A processor has only what it has on the real board: the motion processor everything but the lidar,
the navigating one the lidar and its motor; one processor for both, and `all`, everything. A robot
lists only what its description gives it. Names starting `cliff_` and `wall_follow` begin with the
sensor's name in the description: renaming it in a copied description renames the input. A port is
named after the processor or device at its other end; every processor has the port `console`.

Codes are 12-bit converter codes, 0 to 4095. `sweepersim_read` gives the unit shown. Switches are 0 or 1.

| Input | Unit | Meaning |
|---|---|---|
| `wheel.{left,right}.pulses` | count | encoder pulses since the start; only grows, also backwards |
| `wheel.{left,right}.current` | A | motor winding; positive pushes forward |
| `wheel.{left,right}.hanging` | bool | 1: the wheel hangs, the robot is lifted or over an edge |
| `imu.gyro.{x,y,z}` | rad/s | turn rate about the body's axes; z positive turns left. The value is the sensor's word |
| `imu.accel.{x,y,z}` | m/s^2 | specific force along the body's axes; z is +9.81 at rest. The value is the sensor's word |
| `bumper.{left,right}` | bool | 1: that half is pressed |
| `cliff_*.drop` | bool | 1: no floor below. A robot has at most four floor sensors |
| `cliff_*.code` | count | reflected light: about 2300 over floor, 300 over none (S50) |
| `wall_follow.code` | count | reflected light, higher is closer; 1023: nothing within 55 mm (S50) |
| `cap.pressed` | bool | 1: the lidar's cap is pressed |
| `bin.removed` | bool | 1: the dust bin is out |
| `key.{start,dock,spot}` | bool | 1 while held |
| `dock_ir.{left,top,right}.level` | bool | receiver pin, timed: **0 while the station's light arrives**, 1 otherwise. On a K10+ `top` is the receiver on the right side |
| `dock.pilot` | bool | 1: on the contacts, the station still sends only its test voltage |
| `dock.present` | bool | 1: the station gives its full supply |
| `adapter.voltage` | V | from the station; 0 away from it |
| `adapter.current` | A | from the station; 0 away from it |
| `battery.voltage` | V | code at the pack; 0 when the pack has cut itself off |
| `battery.current` | count | size only, no sign. Amperes: code times `battery.current.charge` while the station supplies, else times `battery.current.discharge` |
| `battery.temperature` | count | divider with an NTC, equal resistors at 25 °C. r = code / 4096; °C = 1 / (1/298.15 + ln(r / (1 − r)) / `battery.temperature.beta`) − 273.15 |
| `charger.charging` | bool | 1: current flows into the cells |
| `fan.tach` | Hz | tachometer pulses per second |

| Output | Range | Meaning |
|---|---|---|
| `wheel.{left,right}.duty` | -1 to 1 | positive drives forward; **0 brakes** |
| `main_brush.duty` | -1 to 1 | positive is the cleaning direction; 0 lets it run out |
| `side_brush.duty` | -1 to 1 | positive is the cleaning direction; 0 lets it run out |
| `fan.duty` | 0 to 1 | 0 lets it run out |
| `lidar.duty` | 0 to 1 | the turret's motor: turns above 0.25, about 300 rpm at 0.7 (S50) |
| `charger.gate` | 0 or 1 | 1 connects the station's supply |
| `charger.current` | 0 to 8 A | charging current; needs the gate |
| `led.{0,1,2,3}` | 0 to 1 | the panel's four light outputs, recorded only. Which light is which is not known |

| Figure | Unit | Meaning |
|---|---|---|
| `wheel.track` | m | between the wheels' middles |
| `wheel.radius` | m | tyre radius under load |
| `wheel.pulses_per_turn` | 1 | encoder pulses in one turn of a wheel |
| `body.radius` | m | outline with the bumper released |
| `body.x` | m | the outline's centre ahead of the axle |
| `cliff_*.x` | m | where that floor sensor sits, ahead of the axle |
| `cliff_*.y` | m | where that floor sensor sits, left of the middle |
| `lidar.{x,y}` | m | turret axis in the body frame |
| `lidar.lens_offset` | m | from the turret axis to the lens; used as in the header's formula |
| `lidar.lens_angle` | rad | used as in the header's formula |
| `lidar.range_min` | m | what lies nearer gives `metres` 0 |
| `lidar.range_max` | m | what lies farther gives `metres` 0 |
| `lidar.rays_per_turn` | 1 | measurements in a turn |
| `lidar.turns_per_second` | 1/s | the intended speed |
| `port.NAME.baud` | 1/s | speed of that port, 10 bits for each byte |
| `battery.current.charge` | A | for one code |
| `battery.current.discharge` | A | for one code |
| `battery.temperature.beta` | K | of the NTC |

## From duty to speed

A wheel stands still while the motor's torque is below the friction of its gearbox: below the duty
`friction × resistance / (torque per ampere × supply)`, or for a description without a motor model
`friction / stall torque`. Rolling, the casters and the floor add to that,
and a turn on the spot takes more than straight driving, so start above the figure.
From there to a duty of 1 the speed rises about evenly up to the top speed, which is measured by a
run of the simulator, both wheels at 1, straight ahead on the default floor, with the battery as a session
starts it. A real robot may differ.

| Robot | Gearbox friction alone | Top speed at full duty |
|---|---|---|
| `roborock_s50` | 0.15 (at 15.6 V) | 0.42 m/s |
| `roborock_s6_pure` | 0.15 | 0.42 m/s |
| `xiaomi_mijia_g1_mjstg1` | 0.15 | 0.30 m/s |
| `switchbot_k10_plus` | 0.07 (at 14.4 V) | 0.48 m/s |

## The wall sensor

`wall_follow.code` is one beam from the side of the robot. The code rises as the wall comes closer, but
nothing to see reads lower than a wall at the far end of the range.

| Robot | Looks | Touching the shell | At the end of its range | Nothing there |
|---|---|---|---|---|
| `roborock_s50` | 64 degrees to the right of straight ahead | 3415 | 1188 at 55 mm from the shell | 1023 |
| `roborock_s6_pure` | no wall sensor | | | |
| `xiaomi_mijia_g1_mjstg1` | no wall sensor | | | |
| `switchbot_k10_plus` | no wall sensor | | | |
