# Native firmware example

Software-in-the-loop firmware for both processors of the Roborock S50 model,
on the version 1 interface
([firmware-interface.md](../../docs/firmware-interface.md)).

- `src/navigation.rs` (role 2): waits for Start/Clean, then drives ahead,
  follows a wall on its right with the lidar, turns before obstacles, and backs
  off and turns after a bumper or cliff contact. A second press stops it.
- `src/mcu.rs` (role 1): turns the requested body velocity into wheel duties
  with a feed-forward PI loop per wheel, and never drives forward over a missing
  floor.
- `src/lib.rs`: the three exported C functions and the structures.

Run ten virtual minutes as fast as the host allows, pressing Start/Clean at one
second (`.so` on Linux):

```sh
cargo build --release -p native-firmware-example -p sweepersim-engine
L=target/release/libnative_firmware_example.dylib
target/release/sweepersim run --scene examples/native-firmware/scenes/room.json \
  --mcu-library $L --navigation-library $L --for 600s --pace max \
  --press-start-at 1s --output run.ndjson
```

`scenes/room.json` is a 4 m × 3 m room with a box, a wall stub and a floor drop.
