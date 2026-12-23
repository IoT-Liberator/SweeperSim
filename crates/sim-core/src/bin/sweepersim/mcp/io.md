# Roborock S50: software in the loop

The contract (every field, unit and limit, timing, board I/O extension, version
2, link, recording) is `sweepersim://firmware-interface`. The structs are in
`sweepersim://abi/sil.h`. This page is what you need to start.

A library exports `s50_sil_v1_create`, `s50_sil_v1_step` and
`s50_sil_v1_destroy`. The step is called once per 1 ms of virtual time for the
slot `ap` (role 2, navigation), then for `mcu` (role 1), which gets the AP's
result as `request`. The same file may serve both. Keep all state in the
context, use no wall clock, never unwind, and write only to standard error.

- AP: set `flags = 2`, `linear` (m/s), `angular` (rad/s, positive turns left).
  This only informs the MCU.
- MCU: set `flags = 1`, `duty = [left, right]` in -1..1. Without the flag the
  motors stop. Keep `abi` and `size` as given.

The S50:

- `cliff` bits: front left, front right, side left, side right.
- Lidar: 360 bins, about 5 turns a second, up to 8 samples per step; `angle` is
  radians from straight ahead, counterclockwise, and `metres` 0 means no echo.
  The turret is not on the wheel axle.
- Track, turret position and other dimensions:
  `sweepersim://robot/roborock_s50.sdf`. The example uses a track of 0.239 m.
- Not modelled: magnetometer, dust.

Dock infrared, battery and charging, wall and cliff ADC codes, brushes, fan and
scanner need the board I/O extension, `s50_sil_io_v1_step` (example:
`sweepersim://example/dock/lib.rs`). With it, the `ap` slot must drive the
scanner or it stands still.

To have your pose, map and phases evaluated, print `@pose`, `@map` and `@phase`
lines: formats in the contract, under the console.
