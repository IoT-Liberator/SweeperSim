# SPDX-License-Identifier: Apache-2.0
# shellcheck shell=bash
# Source before calling Cargo by hand: everything it writes stays in the checkout.
here=$(cd "$(dirname "${BASH_SOURCE:-$0}")" && pwd)
export TMPDIR="$here/.work/tmp"
mkdir -p "$TMPDIR"
export CARGO_HOME="$here/.work/cargo"
export CARGO_TARGET_DIR="$here/target"
# Your own MCU image, for the builds and tests that take one.
export SWEEPERSIM_FIRMWARE="${SWEEPERSIM_FIRMWARE:-}"
# The default scene.
export SWEEPERSIM_SCENE="${SWEEPERSIM_SCENE:-$here/scenes/default/house.json}"
unset here
