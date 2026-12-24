# Examples

Start with [`minimal-universal`](minimal-universal): the smallest firmware
library that drives a robot, in Rust (`src/lib.rs`) and in C (`minimal.c`). It
drives ahead, backs off after a bump, and runs on every robot as the whole robot.

In the root of the clone:

```sh
cargo build --release -p sweepersim-engine -p minimal-universal
target/release/sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json \
    --processor all=library:target/release/libminimal_universal.dylib --for 10s \
    --output run.ndjson
```

On Linux the file ends in `.so`; on Windows it is `minimal_universal.dll`.
`run.ndjson` then holds what happened, one record on each line: the robot's
true place (`"type":"truth"`) five times a second, its contacts, and last a
summary that ends with `"exit_code":0`. To watch the robot, open the app and
choose this library as the whole robot.

The same in C, run the same way:

```sh
cc -shared -fPIC -I crates/firmware/include examples/minimal-universal/minimal.c -o libminimal.so
```

To make it yours, copy `minimal-universal` out of the repository. In its
`Cargo.toml`, give `sweepersim-firmware` the path to your clone's
`crates/firmware` and add an empty `[workspace]` section; then `cargo build
--release` there.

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
