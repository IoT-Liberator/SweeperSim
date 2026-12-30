# Examples

Start with `minimal-universal`, the smallest firmware library that drives a
robot. It waits for Start, drives ahead and backs off after a bump. Both the
[Rust library](minimal-universal/src/lib.rs) and the [C library](minimal-universal/minimal.c)
run as the whole robot. The MCP tool `firmware_template` writes the Rust source
into a new crate.

On macOS or Linux, run these Bash commands from the repository root.

```bash
source ./env.sh
cargo build --release --locked -p sweepersim-engine --bin sweepersim
cargo build --release --locked -p minimal-universal
case "$(uname -s)" in
  Darwin) fw=target/release/libminimal_universal.dylib ;;
  Linux)  fw=target/release/libminimal_universal.so ;;
esac
target/release/sweepersim run --robot roborock_s50 --scene scenes/bathroom/bathroom.json \
    --processor "all=library:$fw" --for 10s --press-start-at 1s --output run.ndjson
```

On Windows, run these commands from the repository root in PowerShell.

```powershell
cargo build --release --locked -p sweepersim-engine --bin sweepersim
cargo build --release --locked -p minimal-universal
$fw = (Resolve-Path .\target\release\minimal_universal.dll).Path
.\target\release\sweepersim.exe run --robot roborock_s50 --scene scenes/bathroom/bathroom.json `
    --processor "all=library:$fw" --for 10s --press-start-at 1s --output run.ndjson
```

`run.ndjson` then holds what happened, one record on each line: the robot's
true place (`"type":"truth"`) five times a second, each change of a sensor such
as the bumper (`"type":"sensor"`) and of an output (`"type":"signal"`), what the
firmware printed (`"type":"console"`), and last a summary with `"exit_code":0`.
A truth record's `contacts` stay empty with firmware libraries. The
[firmware interface](../docs/firmware-interface.md#running-it) has the first
things to look at and says what judges a run. To watch the robot,
[build and open the app](../README.md#quick-start) and choose this library as
the whole robot.

To build the C library on macOS or Linux, run these commands. Then run the same
`target/release/sweepersim run` command with the new `$fw` value.

```bash
case "$(uname -s)" in
  Darwin) fw=target/release/libminimal.dylib ;;
  Linux)  fw=target/release/libminimal.so ;;
esac
cc -shared -fPIC -I crates/firmware/include examples/minimal-universal/minimal.c -o "$fw"
```

To make it yours, copy `minimal-universal` out of the repository. In its
`Cargo.toml`, give the package your own name and `sweepersim-firmware` the path
to your clone's `crates/firmware`, and add an empty `[workspace]` section; then
`cargo build --release` there. Change the name in `firmware!` too: messages use
that one. `sweepersim names --robot ID` lists what a robot has.

For a robot of your own, copy [`box-robot`](box-robot) to `myrobot`. In the
example command above, pass `--robot myrobot/robot.sdf` in place of
`--robot roborock_s50`. See [what a description must have](../robots/README.md#what-a-description-must-have)
before adding parts to this model.

The interface itself is described in
[`sweepersim_firmware.h`](../crates/firmware/include/sweepersim_firmware.h) and
the [`sweepersim-firmware`](../crates/firmware/src/lib.rs) crate; every name a
robot can list is in [`docs/firmware-names.md`](../docs/firmware-names.md).

The apps and packages bring the libraries that
[`packaged-libraries.txt`](packaged-libraries.txt) names.

The other folders:

| Folder | What it is |
|---|---|
| [`sweep`](sweep) | Demo firmware for cleaning and docking, with a shared control core, targets for the S50 and K10+, and a recording replay test |
| [`linux-s50`](linux-s50) | Your own Linux program on the S50's emulated application processor |
| [`linux-k10plus`](linux-k10plus) | A minimal Linux guest for the hypervisor worker's generic virtual ARM64 board |
| [`own-room`](own-room) | A small scene of your own, as [add a scene](../docs/add-a-scene.md) makes it |
