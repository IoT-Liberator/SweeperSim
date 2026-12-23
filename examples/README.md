# Examples

Start with [`minimal-universal`](minimal-universal): the smallest firmware
library that drives a robot, in Rust (`src/lib.rs`) and in C (`minimal.c`). It
drives ahead, backs off after a bump, and runs on every robot as the whole robot.

```sh
cargo build --release -p minimal-universal
sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json \
    --processor all=library:target/release/libminimal_universal.dylib --for 10s
```

On Linux the file ends in `.so`; on Windows it is `minimal_universal.dll`. In C:

```sh
cc -shared -fPIC -I crates/firmware/include examples/minimal-universal/minimal.c -o libminimal.so
```

The interface itself is described in
[`sweepersim_firmware.h`](../crates/firmware/include/sweepersim_firmware.h) and
the [`sweepersim-firmware`](../crates/firmware/src/lib.rs) crate; every name a
robot can list is in [`docs/firmware-names.md`](../docs/firmware-names.md).

The other folders:

| Folder | What it is |
|---|---|
| [`sweep-s50`](sweep-s50) | A real one: two processors of the S50 that share only bytes; cleaning, docking, replay |
| [`native-firmware`](native-firmware), [`dock-firmware`](dock-firmware), [`v2-firmware`](v2-firmware) | Libraries of the software-in-the-loop interfaces |
| [`linux-arm64`](linux-arm64), [`linux-allwinner-r16`](linux-allwinner-r16), [`arm64-bare`](arm64-bare) | Programs for an emulated or virtualised application processor |
