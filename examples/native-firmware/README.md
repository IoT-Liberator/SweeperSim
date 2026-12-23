# Native firmware example

Firmware for the simulator's native (software-in-the-loop) mode: no emulated
processor, one host library per processor slot, called once per 1 ms control
tick. This library implements both slots of the Roborock S50 model through
the `s50_sil_v1` interface (`crates/sweepersim-sil/include/sil.h` describes it):

- `src/navigation.rs` (role 2, the application processor's job): waits for
  Start/Clean, then drives ahead, follows a wall on its right with the lidar,
  turns before obstacles, and backs off and turns away after a bumper or cliff
  contact. A second press stops it.
- `src/mcu.rs` (role 1): turns the requested body velocity into wheel duties
  with a feed-forward PI loop per wheel, and never drives forward over a
  missing floor.
- `src/lib.rs`: the three exported C functions and the shared structures.

Rules for any native firmware: keep all state in the context that
`s50_sil_v1_create` returns, use only the inputs and the tick counter (no wall
time, threads or unseeded randomness) so runs are reproducible, never unwind
across the boundary, and do not write to stdout.

Build and run it headless for ten virtual minutes as fast as the host allows,
pressing Start/Clean at one second:

```sh
cargo build --release -p native-firmware-example -p sim-core
L=target/release/libnative_firmware_example.dylib
target/release/sweepersim run --scene examples/native-firmware/scenes/room.json \
  --mcu-library $L --navigation-library $L --for 600s --pace max \
  --press-start-at 1s --output run.ndjson
```

`scenes/room.json` is a 4 m x 3 m room with a box, a wall stub and a step
edge. Licensed under Apache-2.0, like the engine.
