#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# A package's emulated ARM64 processor: its command line starts a guest of a few
# instructions with --cpu emulate, which takes the packed worker, the library
# and the shim, found by themselves. GUEST_DIR holds what
# `cargo run -p sweepersim-hypervisor-worker --example synthetic_guest` wrote,
# and takes the run's events; the paths are as the command itself sees them.
#   tools/package/guest-check.sh GUEST_DIR SCENE COMMAND [ARGUMENTS]
set -euo pipefail
[ $# -ge 3 ] || { echo "usage: $0 GUEST_DIR SCENE COMMAND [ARGUMENTS]" >&2; exit 2; }
guest=$1 scene=$2
shift 2
events=$guest/events-$$
"$@" run --robot switchbot_k10_plus --cpu emulate --linux-image "$guest/Image" \
  --device-tree "$guest/tree.dtb" --scene "$scene" --for 1s --output "$events" ||
  { echo "guest-check: the run failed" >&2; exit 1; }
grep -q '"text":"ready"' "$events" ||
  { echo "guest-check: the emulated processor did not run the guest" >&2; tail -c 2000 "$events" >&2; exit 1; }
rm -f "$events"
echo "guest-check passed: $*"
