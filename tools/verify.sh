#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Local integration tests with your own MCU image (SWEEPERSIM_FIRMWARE), two RX
# captures and demo fixtures. Output goes to target/verify/. The Unicorn
# comparison runs when the Python host library is installed with
#   python3 -m pip install --target .work/unicorn unicorn==2.1.4
set -eu
cd "$(dirname "$0")/.."
source ./env.sh
[ -n "$SWEEPERSIM_FIRMWARE" ] || { echo "Set SWEEPERSIM_FIRMWARE to your own MCU image." >&2; exit 2; }
out=target/verify
mkdir -p "$TMPDIR" "$out"
shasum -a 256 "$SWEEPERSIM_FIRMWARE" | cut -d' ' -f1 > "$out/firmware.sha256"
cargo build --locked --release -p sim-core
target/release/sweepersim-bench --sram 48 > "$out/negative.log"
target/release/sweepersim-bench --sram 64 > "$out/version.log"
target/release/sweepersim-bench --imu > "$out/bosch.log"
cat "$out/negative.log" "$out/version.log" "$out/bosch.log"
if [ -d .work/unicorn ]; then
  python3 -B tools/check/compare_cores.py > "$out/unicorn.log"
  cat "$out/unicorn.log"
else
  echo "Skipped: tools/check/compare_cores.py (no .work/unicorn)"
fi
export FUZZ_CASES="$PWD/.work/cpu-cases" FUZZ_OUT="$PWD/.work/cpu-results"
cargo test --release --workspace --locked -- --include-ignored --nocapture > "$out/workspace.log" 2>&1 || { tail -32 "$out/workspace.log"; exit 1; }
grep -E 'Summary |test result:' "$out/workspace.log"
