#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Run one headless configuration: LABEL BINARY [simulator options].
# SWEEPERSIM_RUN_ROOT selects the output parent; SWEEPERSIM_PROJECT_ROOT selects the project.
set -eu
[ "$#" -ge 2 ] || { echo 'usage: run_once.sh LABEL BINARY [extra options]' >&2; exit 2; }
label=$1; binary=$2; shift 2
project=${SWEEPERSIM_PROJECT_ROOT:-$(cd "$(dirname "$0")/../.." && pwd)}
out=${SWEEPERSIM_RUN_ROOT:-"$project/target/validate"}/$label
# run_many.sh makes the folder first. A run that is already there fails on maps.
mkdir -p "$out"
mkdir "$out/maps"
# A run that never starts still leaves the file its readers open.
: > "$out/run.ndjson"
cd "$project"
SWEEPERSIM_FIRMWARE=$( . ./env.sh >/dev/null 2>&1; printf %s "$SWEEPERSIM_FIRMWARE" )
SWEEPERSIM_SCENE=$( . ./env.sh >/dev/null 2>&1; printf %s "$SWEEPERSIM_SCENE" )
root=${SWEEPERSIM_LINUX_DIR:-$(dirname "$(dirname "$SWEEPERSIM_FIRMWARE")")}
export SWEEPERSIM_MAP_DUMP="$out/maps" SWEEPERSIM_MAP_EVERY=30
printf '%s\n' "$SWEEPERSIM_SCENE" > "$out/scene.path"
printf 'SWEEPERSIM_MAP_DUMP=%q SWEEPERSIM_MAP_EVERY=30 ' "$SWEEPERSIM_MAP_DUMP" > "$out/command.sh"
printf '%q ' "$binary" run --root "$root" --firmware "$SWEEPERSIM_FIRMWARE" --scene "$SWEEPERSIM_SCENE" --unicorn-library "$project/.work/unicorn/macos/libunicorn.2.dylib" --shim-dir "$project/.work/unicorn/macos" --for 900s --press-start-at 120s "$@" --output "$out/run.ndjson" >> "$out/command.sh"
printf '< /dev/null > /dev/null 2> %q\n' "$out/run.err" >> "$out/command.sh"
date -u '+%Y-%m-%dT%H:%M:%SZ' > "$out/uptime-start.txt"
uptime >> "$out/uptime-start.txt"
"$binary" run --root "$root" --firmware "$SWEEPERSIM_FIRMWARE" --scene "$SWEEPERSIM_SCENE" --unicorn-library "$project/.work/unicorn/macos/libunicorn.2.dylib" --shim-dir "$project/.work/unicorn/macos" --for 900s --press-start-at 120s "$@" --output "$out/run.ndjson" < /dev/null > /dev/null 2> "$out/run.err" &
pid=$!
printf 'unix_time cpu_percent rss_kib\n' > "$out/process.csv"
while kill -0 "$pid" 2>/dev/null; do
  sample=$(ps -o %cpu=,rss= -p "$pid" 2>> "$out/sampling.err" || true)
  [ -z "$sample" ] || printf '%s %s\n' "$(date +%s)" "$sample" >> "$out/process.csv"
  sleep 5
done
set +e
wait "$pid"; status=$?
set -e
printf '%s\n' "$status" > "$out/exit-status.txt"
grep -a -m 1 -o 'AP speed [0-9.]*x' "$out/run.ndjson" > "$out/ap-speed.txt" || true  # effective speed, from the banner
date -u '+%Y-%m-%dT%H:%M:%SZ' > "$out/uptime-end.txt"
uptime >> "$out/uptime-end.txt"
exit "$status"
