#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Start a packaged app with its own test of the native example, and move the
# pointer over its window while it runs. Fails when the app does not pass
# within the time limit. Needs a display (xvfb-run) and xdotool.
#   tools/package/linux/start-check.sh APP [ARGUMENTS]
set -euo pipefail
[ $# -ge 1 ] || { echo "usage: $0 APP [ARGUMENTS]" >&2; exit 2; }
# A Wayland session of the caller would hide the window from xdotool.
unset WAYLAND_DISPLAY
log=$(mktemp)
(
  while sleep 0.2; do
    for y in 250 450 650; do
      for x in 200 500 800 1100 1400; do
        xdotool mousemove "$x" "$y" || true
        sleep 0.1
      done
    done
  done
) &
pointer=$!
trap 'kill "$pointer" 2>/dev/null || true; rm -f "$log"' EXIT
status=0
timeout --kill-after=10 300 "$@" --self-test native 2>&1 | tee "$log" || status=$?
[ "$status" = 0 ] || { echo "start-check: the app ended with $status" >&2; exit 1; }
# A window that closes before the test is through also ends with 0.
grep -q '^PASS ' "$log" || { echo "start-check: the app did not report that it passed" >&2; exit 1; }
