# Contributing to SweeperSim

[Discussions](https://github.com/IoT-Liberator/SweeperSim/discussions) are a good place for questions about robots and design ideas. Use [issues](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose) for a reproducible problem or a focused request. For sensitive reports, follow the [security policy](SECURITY.md). Please follow the [code of conduct](CODE_OF_CONDUCT.md).

## No vendor firmware

**The repository contains no vendor firmware, and none may be added.** Users supply images dumped from their own devices. Do not put firmware, flash or memory dumps, Linux images, keys, serial numbers, tokens or maps of a private home in a commit, an issue, a pull request, a screenshot or a log. Use generated or invented data in tests and examples. A pull request that adds such material will be closed, and the history may need to be rewritten.

## Build and test

For Fedora x86_64, see [GTK4 setup and verification](docs/gtk.md).

The steps below cover macOS 26 or later. To build on a Mac, you also need the following.

- a stable Rust toolchain (`cargo`, `rustc`);
- Xcode and XcodeGen (`xcodebuild`, `xcodegen`, `clang`, `codesign`, `install_name_tool`, `plutil`);
- `pkg-config`, `cmake` and `patch`, with optional `ninja`;
- network access once for the Cargo crates and for [the Unicorn build](tools/unicorn/build.sh) to download and verify the Unicorn 2.1.4 source archive. Offline builds can reuse the extracted source or the verified archive at `.work/unicorn/unicorn-2.1.4.tar.gz`.

`env.sh` puts the Cargo cache and scratch files under `.work/` and build outputs under `target/` in the checkout, and names the variables for your own images. The demo needs no images. The app records runs in its Application Support folder; see [telemetry](docs/telemetry.md) to record elsewhere.

| Script | What it does | What it needs |
| --- | --- | --- |
| `tools/build-macos.sh` | Builds the engine, the patched Unicorn and its shims and the SwiftUI app, then signs the bundle ad hoc under `dist/` | Xcode, XcodeGen, CMake |
| `tools/test-macos.sh` | Compiles the app's Swift checks and runs them against the built bundle | The bundle. With `SWEEPERSIM_FIRMWARE` and your Linux directory it also runs the board checks |
| `tools/build-linux.sh` | Builds the GTK4 app and what it runs | Fedora packages in [the GTK4 guide](docs/gtk.md) |
| `tools/build-windows.ps1` | Builds the WinUI 3 app and what it runs; `-Package` makes the MSI | [the Windows guide](docs/winui-rust.md) |
| `tools/unicorn/build.sh`, `build.ps1` | Builds the patched Unicorn and the worker's shims (the app builds call them) | CMake |
| `same-runs` | Compares what two builds record on the reference runs ([below](#same-recordings-before-and-after)) | Two release builds |

The tests that need no image, as CI runs them:

```sh
source ./env.sh
cargo test --release --locked --workspace
cargo test --release --locked --manifest-path firmware/Cargo.toml --workspace --target-dir target
```

Two physics fixture tests (the committed duty trace and the IMU sequence) were recorded with the release profile and are skipped in debug builds. The ignored tests need images that you dumped from your own robot, or a built Unicorn. They are never in the repository, and CI cannot supply them. In a pull request, say which tests you ran and which you could not.

`cargo fmt --manifest-path firmware/Cargo.toml --all --check` checks the firmware examples; CI requires it. After a dependency change, run `python3 tools/third-party-notices.py`.

Where tests go in `sim-core`: unit tests are in `<module>/tests.rs`, declared `#[cfg(test)] mod tests;` (a block under 100 lines may stay at the end of its module).
Firmware benches are `<module>/firmware_tests*`, never in a product file.

## Same recordings before and after

A change must not alter what the simulator records unless it says so. `same-runs` runs the same configurations with two release builds and shows the first difference. Build the base, only its engine, and then your change:

```sh
source ./env.sh
git worktree add ../base "$(git merge-base origin/main HEAD)"
(cd ../base && cargo build --release --locked --target-dir "$OLDPWD/target/base" -p sim-core --bins --example same-call)
cargo build --release --locked -p sim-core --lib --bins --example same-call -p native-firmware-example -p dock-firmware-example
cargo build --release --locked --manifest-path firmware/Cargo.toml -p sweepersim-fw-s50 -p sweepersim-node-s50-ap --target-dir target
cargo run --release --locked -p same-runs -- target/base/release target/release
```

Both engines load the example libraries of your change.

| Run | What it covers | What it does not |
| --- | --- | --- |
| L | Library firmware on the S50, S6 Pure and Mijia G1: driving a room, and the dock example at a station. IMU noise is on in the `sweepersim run` half | |
| N | Register libraries in both S50 processor slots, serial and parallel | The robot moves only 4 cm |
| M | A free echo image as the S50's MCU, a register library as Linux, serial and parallel | Motors and IMU stay at 0: nothing about driving, charging or infrared on an emulated MCU |
| B | The S50's MCU alone with the same image | As M |
| D | The committed duty recording replayed through physics, every pose | |

L, N and M compare the events of `sweepersim run`, L also the values each library got and returned and what it printed; L, N, M and B the text and telemetry of the C functions the apps call. Host times are left out. A run that fails or records only part is reported and never counts as the same.

CI does this on every pull request. If a change is meant to alter recordings, say so in a commit trailer, `Recordings-change: L D (why)`; runs that fail are never accepted.

## Licence of contributions

| Part | Licence of your contribution |
| --- | --- |
| Application (SwiftUI and WinUI 3) and engine (Rust) | Apache-2.0 |
| `unicorn-worker` and `tools/unicorn/shims/` | GPL-2.0-only |
| `crates/cortexsim-core` | MIT, as derived from the work of `danish9661` (see `crates/cortexsim-core/LICENSE`) |
| `crates/sim-ipc-proto`, `crates/allwinner-r16`, `crates/rockchip-rk3308` | `MIT OR Apache-2.0` |

By opening a pull request you agree that your contribution is released under the licence of the part it changes. Do not copy GPL code into the application or the engine. If you are unsure where a change belongs, ask in a discussion first. See [NOTICE](NOTICE).

## Adding a robot

A robot is a directory under `robots/` with an SDF 1.9 file, `robot.sdf`, plus a model configuration for what SDF has no place for (for example the physical buttons and the MCU). The SDF file is the source of truth for links, inertia, joints, motor limits and sensors. The `sim:` elements (namespace `urn:iot-liberator:sim`) hold the rest. [`robots/README.md`](robots/README.md) lists what the directory holds and how a robot is added. Use `robots/s50/robot.sdf` as the template and see `crates/sim-core/src/robot/mod.rs` for what is read.

- Cite where each value comes from, and mark what is estimated or unverified.
- Use SI units and the REP-103 frame: +X forward, +Y left, +Z up.
- Add the file to the model tests in `robot/mod.rs`.
- Build the model from public information and your own measurements. Do not include firmware, or material copied from vendor firmware or documents that you may not share.

## Porting the UI to Windows or GNOME

SweeperSim uses SwiftUI on macOS, WinUI 3 on Windows and GTK4 with libadwaita on Fedora. See the [Windows x64](docs/windows.md) and [Fedora x86_64](docs/gtk.md) guides for build instructions, checks and current limitations.

1. Read [`docs/ui-spec/README.md`](docs/ui-spec/README.md) first. It gives the reading order, the precedence rules and the open questions.
2. Read the file for your platform: [`06-windows.md`](docs/ui-spec/06-windows.md) or [`07-gnome.md`](docs/ui-spec/07-gnome.md).
3. Finish with [`10-acceptance-checklist.md`](docs/ui-spec/10-acceptance-checklist.md). Tick every item in both light and dark mode before you call the port done, and include the result in the pull request.

The contract between the interface and the engine is not final. Open a discussion before you start, so that it can be agreed with you.

## Describe your change

Explain the behaviour before and after the change. List the commands you ran, their results and anything you could not verify. Keep tests that need no firmware, tests that use your own images, and observations on a real robot separate. Changes must keep runs deterministic: the same inputs must give the same run in virtual time.
