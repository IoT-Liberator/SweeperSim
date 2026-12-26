# Examples

Start with [`minimal-universal`](minimal-universal): the smallest firmware
library that drives a robot, in Rust (`src/lib.rs`) and in C (`minimal.c`). It
waits for Start, drives ahead, backs off after a bump, and runs on every robot
as the whole robot. The MCP tool `firmware_template` writes the same source
as a new crate of your own.

In the root of the clone:

```sh
cargo build --release -p sweepersim-engine -p minimal-universal
target/release/sweepersim run --robot roborock_s50 --scene scenes/room.json \
    --processor all=library:target/release/libminimal_universal.dylib --for 10s \
    --press-start-at 1s --output run.ndjson
```

On Linux the file ends in `.so`; on Windows it is `minimal_universal.dll`.
`run.ndjson` then holds what happened, one record on each line: the robot's
true place (`"type":"truth"`) five times a second, each change of a sensor such
as the bumper (`"type":"sensor"`) and of an output (`"type":"signal"`), what the
firmware printed (`"type":"console"`), and last a summary with `"exit_code":0`.
A truth record's `contacts` stay empty with firmware libraries. The
[firmware interface](../docs/firmware-interface.md#running-it) has the first
things to look at and says what judges a run. To watch the robot,
[build and open the app](../README.md#quick-start) and choose this library as
the whole robot.

The same in C, run the same way:

```sh
cc -shared -fPIC -I crates/firmware/include examples/minimal-universal/minimal.c -o libminimal.so
```

To make it yours, copy `minimal-universal` out of the repository. In its
`Cargo.toml`, give the package your own name and `sweepersim-firmware` the path
to your clone's `crates/firmware`, and add an empty `[workspace]` section; then
`cargo build --release` there. Change the name in `firmware!` too: messages use
that one. `sweepersim names --robot ID` lists what a robot has.

For a robot of your own, copy [`box-robot`](box-robot) and give its
`robot.sdf` to `--robot` in place of the name. Its description is the smallest
one that runs ([what it must have](../robots/README.md#what-a-description-must-have)):

```sh
cp -r examples/box-robot myrobot
target/release/sweepersim run --robot myrobot/robot.sdf --scene scenes/room.json \
    --processor all=library:target/release/libminimal_universal.dylib --for 10s \
    --press-start-at 1s --output run.ndjson
```

The interface itself is described in
[`sweepersim_firmware.h`](../crates/firmware/include/sweepersim_firmware.h) and
the [`sweepersim-firmware`](../crates/firmware/src/lib.rs) crate; every name a
robot can list is in [`docs/firmware-names.md`](../docs/firmware-names.md).

The apps and packages bring the libraries that
[`packaged-libraries.txt`](packaged-libraries.txt) names.

The other folders:

| Folder | What it is |
|---|---|
| [`sweep`](sweep) | A real one: a core that knows no robot, and a target for the S50 (two processors that share only bytes) and the K10+ (one); cleaning, docking, replay |
| [`linux-s50`](linux-s50) | Your own Linux program on the S50's emulated application processor |
| [`linux-k10plus`](linux-k10plus) | A Linux program for the SwitchBot K10+'s application processor, run virtualised |
