# Roborock S50: what software in the loop sees and commands

One call of `s50_sil_v1_step` per 1 ms of virtual time and per slot: first
navigation (role 2, slot `ap`), then the microcontroller (role 1, slot
`mcu`) with navigation's output as its `request`. Only the microcontroller's
duty reaches the motors. Both receive the same sensor batch, measured at the
end of the previous millisecond. No map, pose or other ground truth is given.

## Sensors (struct in sweepersim://abi/sil.h)

| Field | Unit | Notes |
|---|---|---|
| tick | 72 MHz ticks | the only clock: 72000 per step |
| dt | s | 0.001 |
| pulses[2] | count | left, right; cumulative, unsigned: they count edges, not direction |
| wheels[2] | m/s | measured rim speed, left, right |
| gyro[3] | rad/s | [2] is yaw rate, counterclockwise positive |
| accel[3] | m/s^2 | about +9.81 on [2] at rest |
| raw_gyro, raw_accel | LSB | raw IMU words |
| bumper | bits | 1 left half, 2 right half |
| cliff | bits | one per floor sensor, set when no floor is seen; in model order: front left, front right, side left, side right (see the SDF) |
| keys | bits | 1 Start/Clean, 2 Dock, 4 Spot, held as long as pressed |
| lds_bumper | 0/1 | the turret's cap was pressed |
| rays[..ray_count] | | lidar samples of the last step: bin 0..359, metres (0: no echo), angle in radians from straight ahead, counterclockwise. The turret turns about 5 times per second |

The turret is carried behind or ahead of the wheel axle as the SDF says
(sensor `lds`); ranges are measured from the turret, not from the axle.

## Commands (Actuation)

- Navigation: set `flags = 2`, `linear` (m/s), `angular` (rad/s). The values
  go to the microcontroller's `request`; they move nothing by themselves.
- Microcontroller: set `flags = 1`, `duty = [left, right]` in -1..1.
  No flag means the motors stop. Keep `abi` and `size` as given.

Track between the drive wheels and other dimensions are in the SDF
(sweepersim://robot/roborock_s50.sdf); the example uses a track of 0.239 m.

## Board I/O extension

Export `s50_sil_io_v1_step` as well and it is called instead of
`s50_sil_v1_step`, with what the microcontroller has at its pins and room for
what it drives (structs in sweepersim://abi/sil.h; a complete example:
sweepersim://example/dock/lib.rs). A library without it behaves as before and
has none of the following.

| `Board` field | Meaning |
|---|---|
| flags | 1 battery fitted, 2 dock supply present, 4 dock pilot, 8 charge gate closed, 16 charging, 32 battery cut off, 64 dust bin removed, 128 turret cap pressed, 256/512 left/right wheel hanging |
| ir_levels, ir_edges[..edge_count] | the three dock infrared receiver pins (left, top, right): level now and each edge of the last step; 0 while the carrier is received |
| cliff_adc[4] | floor receivers, left front, right front, left side, right side: about 2300 over floor, 300 over none |
| wall_adc | wall-follow receiver, 12 bit: 1023 nothing within 55 mm, higher is closer |
| battery_adc, battery_v/a/c | pack voltage, current (positive: charging), temperature, as ADC codes and in units |
| battery_soc | the simulator's own state of charge; no pin carries it |
| adapter_v/a | the station's supply as the board sees it |
| wheel_current_a[2], fan_tach_hz | drive motor currents, fan tachometer |

| `Outputs` field | Meaning |
|---|---|
| main_brush, side_brush | -1..1 |
| fan, scanner | 0..1. Taken: scanner from the `ap` slot, everything else from `mcu` |
| flags 1, charge_current_a | close the charge gate and set the charger current |
| led[4] | 0..1, recorded only |

Outputs arrive zeroed: a library that exports the extension in the `ap` slot
must drive the scanner or it stands still (about 300 rpm at 0.70, it turns
above 0.25 and takes a second or two to spin up). With the extension the
wheel motors run from the pack's voltage and the encoders count motor slots.

The station puts its pilot on the pads first (`adapter_v` about 4 V, flag 4)
and its supply after 150 ms; charging starts when the gate is closed. The
charger inhibits itself if it is not programmed for 175 s, which the host does
for you while flag 1 is set.

Wheel speeds are signed (negative backwards); pulses are not. Ray angles are
nominal bearings and do not include the lens offset. Console lines are
returned up to 16000 characters. Version 2 (robot config, processor link,
strict sessions, storage), recording and replay:
sweepersim://firmware-interface.

Not modelled: magnetometer, dust. Each call takes zero virtual time, so there
is no deadline to miss; a call that does not return is killed by the server's
watchdog.

## Reporting to the server through the console

Lines a library writes to standard error are the console. The server reads
these; all are optional, and coordinates are in your own odometry frame: origin
at the start pose, x forward, y left, radians counterclockwise.

- `@pose X Y YAW`: your pose estimate. Evaluation reports its error.
- `@map WIDTH HEIGHT CELL_M X0 Y0 CELLS`: your map. CELLS holds
  WIDTH*HEIGHT characters, rows from y = Y0 upwards: `#` occupied, `.` free,
  `?` unknown. (X0, Y0) is the corner of the first cell. The last one counts.
- `@phase NAME`: a phase of your behaviour begins (for example `wall_follow`,
  `coverage`, `dock`). Evaluation reports time and distance per phase.

Print these a few times per second at most, never every step.
