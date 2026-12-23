# CortexSim in SweeperSim

The S50 runtime uses one Rust MCU library. Cargo resolves the existing
`s50_stm32` imports to the local package `cortexsim-core`. The built-in
F103 map, event timing contract and S50 wiring remain in the S50 path.
The thread named `s50-stm32` keeps its name.

## Source and licence

[CortexSim](https://github.com/IoT-Liberator/CortexSim/tree/2efcc8c0211e13b86a6b23caceb5b17e0daba968)
revision `2efcc8c0211e13b86a6b23caceb5b17e0daba968` supplies the following
MIT-licensed files. The package version alone does not identify this revision.
See [LICENSE](../crates/cortexsim-core/LICENSE) and
[NOTICE](../crates/cortexsim-core/NOTICE).

| Upstream | SweeperSim | Upstream tree or blob ID |
| --- | --- | --- |
| crates/core/src | crates/cortexsim-core/src | f7c719d4ea9d014c7ed7b05121b51d7ab86bdf22 |
| crates/core/Cargo.toml | crates/cortexsim-core/Cargo.toml | 213a30ff834923e79761a71da4b352b62f29f8d3 |
| crates/core/LICENSE | crates/cortexsim-core/LICENSE | d4814ecfd9f707910c1525ce241ca4b65cf77c97 |
| NOTICE | crates/cortexsim-core/NOTICE | Repository notice |

The whole source of the core and its unit tests is local. The upstream
standalone integration tests and other application crates are outside this
build.
With the normal Cargo registry cache prepared, no repository access or
credentials are needed to build or test. To update the core, copy the exact
source trees above from a reviewed upstream revision, update this table
and review the lockfile. Place board-specific changes in SweeperSim.
Shared chip changes belong in CortexSim before refreshing the snapshot.

## Local differences

Besides the SPDX header lines, one file differs from the revision above:
`src/peripherals/adc.rs`. Starting a calibration aborts a conversion in
flight; the S50's firmware needs this to wake its MCU from sleep. The rule is
inferred from that firmware's behaviour, not documented by the chip vendor.
Carry the change over when refreshing, until upstream has it.

```sh
cargo build --offline --locked --release -p sim-core --lib
cargo test --offline --locked --release -p cortexsim-core --lib
cargo test --offline --locked --release -p sim-core --bin s50
```

The core also models chips that no robot in SweeperSim uses yet. They are part of
the upstream snapshot and are not reachable from the application.
