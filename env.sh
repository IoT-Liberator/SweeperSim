# SPDX-License-Identifier: Apache-2.0
# Source from the root of the checkout before Cargo invocations.
export TMPDIR="$PWD/.work/tmp"
export CARGO_HOME="$PWD/.work/cargo"
export CARGO_TARGET_DIR="$PWD/target"
export SWEEPERSIM_FIRMWARE="${SWEEPERSIM_FIRMWARE:-}"
export SWEEPERSIM_TIMING_ROOT="${SWEEPERSIM_TIMING_ROOT:-}"
export S50_STM32_FIXTURES="${S50_STM32_FIXTURES:-$PWD/.work/upstream-fixtures}"
export SWEEPERSIM_V6_SCENE="${SWEEPERSIM_V6_SCENE:-$PWD/scenes/default/house.json}"
