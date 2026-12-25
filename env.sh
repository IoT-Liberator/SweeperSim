# SPDX-License-Identifier: Apache-2.0
# shellcheck shell=bash
# Source before calling Cargo by hand: what it writes stays in the checkout,
# except where CARGO_HOME or TMPDIR is set already.
here=$(cd "$(dirname "${BASH_SOURCE:-$0}")" && pwd)
export TMPDIR="${TMPDIR:-$here/.work/tmp}"
mkdir -p "$TMPDIR"
export CARGO_HOME="${CARGO_HOME:-$here/.work/cargo}"
# Cargo's own target/ in each crate's workspace: a crate copied out of the
# checkout does not build over the checkout's libraries.
unset CARGO_TARGET_DIR
# Your own MCU image, for the builds and tests that take one.
export SWEEPERSIM_FIRMWARE="${SWEEPERSIM_FIRMWARE:-}"
# The default scene.
export SWEEPERSIM_SCENE="${SWEEPERSIM_SCENE:-$here/scenes/default/house.json}"
unset here
