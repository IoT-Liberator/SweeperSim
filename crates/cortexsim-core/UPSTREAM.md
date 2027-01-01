# Vendored CortexSim

The MCU emulator in this crate is copied from [CortexSim](https://github.com/IoT-Liberator/CortexSim/tree/2efcc8c0211e13b86a6b23caceb5b17e0daba968)
revision `2efcc8c0211e13b86a6b23caceb5b17e0daba968` (the package version alone
does not identify it). Licence: MIT, see [LICENSE](LICENSE) and [NOTICE](NOTICE).

SweeperSim uses its Cortex-M3 emulation as the STM32F103; the models of other
chip families come with it, unused. A change to a chip goes into CortexSim
first and is copied here from there.

| Upstream | Here | Upstream tree or blob ID |
| --- | --- | --- |
| crates/core/src | src | f7c719d4ea9d014c7ed7b05121b51d7ab86bdf22 |
| crates/core/Cargo.toml | Cargo.toml | 213a30ff834923e79761a71da4b352b62f29f8d3 |
| crates/core/LICENSE | LICENSE | d4814ecfd9f707910c1525ce241ca4b65cf77c97 |
| NOTICE | NOTICE | Repository notice |

The upstream integration tests and other application crates are not copied. To
update, copy these trees from a reviewed upstream revision, update this table
and review the lockfile. Board-specific changes belong in SweeperSim; shared
chip changes belong in CortexSim first.

## Local differences

Besides the SPDX header lines, these differ. The S50's parts are not here: the
BMI160 (`peripherals/bosch.rs`) and the BQ24773 (`ext_devices/bq24773.rs`) are
in `crates/parts`, and `peripherals/spi.rs` takes devices on any SPI bus
(`SpiSlave`, `Peripherals::spi_slave`) instead of an IMU built into SPI2.
`peripherals/gpio.rs` has `release_input_pin`, so that a board can leave a pin
undriven again. In `peripherals/adc.rs`
Starting a calibration aborts a conversion in flight; the S50's firmware needs
this to wake its MCU from sleep. The rule is inferred from that firmware's
behaviour, not documented by the chip vendor. Carry it over until upstream has
it. `cpu/fpu.rs` is written so that it compiles without warnings, with the
same results. `NOTICE` begins with a note of SweeperSim's on the folders it
names.

`cpu/still.rs`, its tests and its hooks in `cpu/` (rounds of a loop that change
nothing are skipped) are taken from CortexSim's branch `families-apart`,
revision 9aaae87, ahead of the copy; `rustcpu_still` in `native.rs` sets them.
`CORTEXSIM_STILL=off|check|skip` overrides what SweeperSim asks for; `check`
executes the rounds and stops the program if one was not as proven.

## CortexSim's environment variables

`S50_IWDG_DIAG`, `S50_STM32_FIXTURES`, `S50_CENSUS_DIR` and `FUZZ_CASES` (with
`FUZZ_OUT`) belong to CortexSim; SweeperSim sets none of them. The tests of
`cpu/census.rs` and `cpu/diffuzz.rs` check nothing of the processor without
their input, although they pass: `diffuzz.rs` runs no case without `FUZZ_CASES`,
and `census.rs` writes its classifications only into `S50_CENSUS_DIR`.

## Tests

```sh
cargo test --locked --release -p cortexsim-core --lib
```
