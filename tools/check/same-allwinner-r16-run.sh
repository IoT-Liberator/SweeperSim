#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Two runs of the R16 host with the same options must agree on everything
# the guest can influence. Only host-time lines may differ, and the last
# field of the banner, which names how the AP is hosted (in-process before
# the worker split, unicorn-worker after it); IPC lines describe the worker.
# Usage: tools/check/same-allwinner-r16-run.sh FIRST.log SECOND.log
set -eu
[ $# -eq 2 ] || { echo "usage: $0 FIRST.log SECOND.log" >&2; exit 2; }
# The MAP line of a map dump ends with the host time the dump took.
strip() {
  grep -a -v -E '^(CORE|CPU|SYNC|IPC) ' "$1" |
    sed -E -e '/^MAP /s/ host_us=[0-9]+//' \
      -e '1s/^(UNICORN .*) · (in-process|unicorn-worker)$/\1 · HOST/'
}
a=$(mktemp) b=$(mktemp)
trap 'rm -f "$a" "$b"' EXIT
strip "$1" > "$a"
strip "$2" > "$b"
if cmp -s "$a" "$b"; then
  echo "SAME_RUN_OK $(wc -l < "$a" | tr -d ' ') lines, $(wc -c < "$a" | tr -d ' ') bytes"
else
  diff "$a" "$b" | head -20
  echo "SAME_RUN_FAILED"
  exit 1
fi
