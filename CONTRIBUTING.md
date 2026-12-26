# Contributing to SweeperSim

[Discussions](https://github.com/IoT-Liberator/SweeperSim/discussions) are a good place for questions about robots and design ideas. Use [issues](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose) for a reproducible problem or a focused request. For sensitive reports, follow the [security policy](SECURITY.md). Please follow the [code of conduct](CODE_OF_CONDUCT.md).

## No vendor firmware

**The repository contains no vendor firmware, and none may be added.** Users supply images dumped from their own devices. Do not put firmware, flash or memory dumps, Linux images, keys, serial numbers, tokens or maps of a private home in a commit, an issue, a pull request, a screenshot or a log. Use generated or invented data in tests and examples. A pull request that adds such material will be closed, and the history may need to be rewritten.

A source note that says *interoperability analysis* (`[analysis]` in the robot descriptions) means that the figure was established by analysing how a robot's firmware and configuration use its hardware, so that software can work with a model of it. No vendor code or bytes come with it.

## Build and test

See [Build on Windows](docs/build-windows.md) and [Build on Fedora](docs/build-fedora.md). Where things are: [architecture](docs/architecture.md). Rules for the apps: [interface guidelines](docs/interface-guidelines.md).

On a Mac (macOS 26 or later) install what the [README](README.md#quick-start) lists; `ninja` is optional, `patch` is needed. The first build needs the network for Cargo crates and the Unicorn 2.1.4 source archive; offline builds reuse the source or the archive in `.work/unicorn/`.

`env.sh` puts scratch files under `.work/`, the Cargo cache too unless `CARGO_HOME` is set already, and build outputs under `target/` in the checkout, and names the variables for your own images. The demo needs no images. The app records runs in its Application Support folder; see [telemetry](docs/telemetry.md) to record elsewhere.

| Script | What it does | What it needs |
| --- | --- | --- |
| `tools/build-macos.sh` | Builds the engine, the patched Unicorn and its shims and the SwiftUI app, then signs the bundle ad hoc under `dist/` | Xcode, XcodeGen, CMake |
| `tools/test-macos.sh` | Compiles the app's Swift checks and runs them against the built bundle | The bundle. With `SWEEPERSIM_FIRMWARE` and your Linux directory it also runs the board checks |
| `tools/build-linux.sh` | Builds the GTK4 app and what it runs | Fedora packages in [the Fedora guide](docs/build-fedora.md) |
| `tools/build-windows.ps1` | Builds the WinUI 3 app and what it runs; `-Package` makes the MSI | [the Windows guide](docs/build-windows.md) |
| `tools/unicorn/build.sh`, `build.ps1` | Builds the patched Unicorn and the worker's shims (the app builds call them) | CMake |
| `tools/evaluate/` | [Scores the vendor's map](tools/evaluate/README.md) over many emulated S50 runs (macOS) | Your own images, Python 3 |
| `sweepersim-compare-runs` | Compares what two builds record on the reference runs ([below](#same-recordings-before-and-after)) | Two release builds |

The tests that need no image, as CI runs them:

```sh
source ./env.sh
# The MCP tests of the workspace load these example libraries.
cargo test --release --locked --workspace
cargo build --release --locked --manifest-path examples/sweep/Cargo.toml --target-dir target
cargo test --release --locked --manifest-path examples/sweep/Cargo.toml --target-dir target -- --include-ignored
```

Two physics fixture tests (the committed duty trace and the IMU sequence) were recorded with the release profile and are skipped in debug builds. CI also runs the ignored tests for `sweepersim-compare-runs` and `examples/sweep` after building their binaries. Some other tests require a local build of Unicorn or images from your own robot. CI does not supply robot images. In a pull request, say which tests you ran and which you could not.

CI checks the formatting of the examples, the app crates and several workspace crates; the `format` job in [`ci.yml`](.github/workflows/ci.yml) has the commands. After a dependency change, run `python3 tools/third-party-notices.py`.

Where tests go in `sweepersim-engine`: unit tests are in `<module>/tests.rs`, declared `#[cfg(test)] mod tests;` (a block under 100 lines may stay at the end of its module).
Firmware benches are `<module>/firmware_tests*`, never in a product file.

## Same recordings before and after

A change must not alter what the simulator records unless it says so. `sweepersim-compare-runs` runs the same configurations with two release builds and shows the first difference. Build the base and then your change, each with the libraries its runs load:

```sh
source ./env.sh
git worktree add ../base "$(git merge-base origin/main HEAD)"
cp crates/engine/examples/same-call.rs ../base/crates/engine/examples/
(cd ../base && cargo build --release --locked --target-dir "$OLDPWD/target/base" -p sweepersim-engine --bins --example same-call --example duty-replay -p sweepersim-reference-firmware -p s50-ap-registers -p s50-mcu-registers)
cargo build --release --locked -p sweepersim-engine --lib --bins --example same-call --example duty-replay -p sweepersim-reference-firmware -p s50-ap-registers -p s50-mcu-registers
if [ "$(uname -s)" = Darwin ]; then
  # The recording identifies the loaded library by its file contents.
  build_reference() {
    CARGO_PROFILE_RELEASE_DEBUG=0 cargo rustc --release --locked -p sweepersim-reference-firmware \
      --target-dir "$1" -- -Cstrip=symbols -Cdebuginfo=0 -Clink-arg=-Wl,-S -Clink-arg=-Wl,-reproducible \
      -Clink-arg=-Wl,-install_name,@rpath/libsweepersim_reference_firmware.dylib
  }
  (cd ../base && build_reference "$OLDPWD/target/base")
  build_reference "$PWD/target"
fi
cargo run --release --locked -p sweepersim-compare-runs -- target/base/release target/release
```

On macOS, the linker embeds the build path in the library by default. The Darwin block gives both reference libraries the same install name and leaves out debug data so that identical sources give the same fingerprint.

Both builds are driven by the same caller, `examples/same-call.rs`. Each build loads its own libraries: the reference firmware beside the tool
(`crates/compare-runs/firmware`), which uses every output unevenly and
charges, and the two register libraries.

| Run | What it covers | What it does not |
| --- | --- | --- |
| L | Library firmware on the S50, S6 Pure and Mijia G1: driving a room, and the dock example at a station. IMU noise is on in the `sweepersim run` half | |
| N | Register libraries in both S50 processor slots, serial and parallel | The robot moves only 4 cm |
| M | A free echo image as the S50's MCU, a register library as Linux, serial and parallel | Motors and IMU stay at 0: nothing about driving, charging or infrared on an emulated MCU |
| B | The S50's MCU alone with the same image | As M |
| D | The committed duty recording replayed through physics, every pose | |

L, N and M compare the events of `sweepersim run`, L also the values each library got and returned and what it printed; L, N, M and B the events and telemetry of a run through the C functions the Mac app calls, B also the chip's last state and registers. Host times are left out. A run that fails or records only part is reported and never counts as the same.

CI does this on every pull request. If a change is meant to alter recordings, say so in a commit trailer, `Recordings-change: L D (why)`: it accepts differences in the rows it names and no others; runs that fail are never accepted.

## Licence of contributions

By opening a pull request you agree that your contribution is released under the licence of the part it changes, as [NOTICE](NOTICE) lists them: Apache-2.0 unless it says otherwise. Do not copy GPL code into the application or the engine. If you are unsure where a change belongs, ask in a discussion first.

## Where to start

The [known limits](docs/known-limits.md) are open work.

## Adding a robot

See [robots/README.md](robots/README.md#adding-a-robot).

## Describe your change

Explain the behaviour before and after the change. List the commands you ran, their results and anything you could not verify. Keep tests that need no firmware, tests that use your own images, and observations on a real robot separate. Changes must keep runs deterministic: the same inputs must give the same run in virtual time.
