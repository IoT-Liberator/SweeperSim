#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Run one headless configuration: LABEL BINARY [simulator options].
# S50_RUN_ROOT selects the output parent; S50_PROJECT_ROOT selects the project.
set -eu
[ "$#" -ge 2 ] || { echo 'usage: run-config.sh LABEL BINARY [extra options]' >&2; exit 2; }
label=$1; binary=$2; shift 2
project=${S50_PROJECT_ROOT:-$(cd "$(dirname "$0")/../../.." && pwd)}
out=${S50_RUN_ROOT:-"$project/target/validate"}/$label
mkdir -p "$(dirname "$out")"
if [ -n "${S50_SCENE_FILE:-}" ] && [ -d "$out" ]; then
  : # ensemble prepared the scene in this directory
else
  mkdir "$out"
fi
mkdir "$out/maps"
cd "$project"
S50_FIRMWARE=$( . ./env.sh >/dev/null 2>&1; printf %s "$S50_FIRMWARE" )
S50_V6_SCENE=$( . ./env.sh >/dev/null 2>&1; printf %s "$S50_V6_SCENE" )
S50_V6_SCENE=${S50_SCENE_FILE:-$S50_V6_SCENE}
root=$(dirname "$(dirname "$S50_FIRMWARE")")
export S50_MAP_DUMP="$out/maps" S50_MAP_EVERY=30
printf '%s\n' "$S50_V6_SCENE" > "$out/scene.path"
printf 'S50_MAP_DUMP=%q S50_MAP_EVERY=30 ' "$S50_MAP_DUMP" > "$out/command.sh"
printf '%q ' "$binary" --r16-native --root "$root" --firmware "$S50_FIRMWARE" --scene "$S50_V6_SCENE" --unicorn-library "$project/.work/r16/fast/libunicorn.2.dylib" --shim-dir "$project/.work/r16/fast" --seconds 900 --auto-clean "$@" >> "$out/command.sh"
printf '< /dev/null > %q 2> %q\n' "$out/run.log" "$out/run.err" >> "$out/command.sh"
date -u '+%Y-%m-%dT%H:%M:%SZ' > "$out/uptime-start.txt"
uptime >> "$out/uptime-start.txt"
"$binary" --r16-native --root "$root" --firmware "$S50_FIRMWARE" --scene "$S50_V6_SCENE" --unicorn-library "$project/.work/r16/fast/libunicorn.2.dylib" --shim-dir "$project/.work/r16/fast" --seconds 900 --auto-clean "$@" < /dev/null > "$out/run.log" 2> "$out/run.err" &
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
sed -n 1p "$out/run.log" | grep -a -o 'AP speed [0-9.]*x' > "$out/ap-speed.txt" || true  # effective speed, from the banner
date -u '+%Y-%m-%dT%H:%M:%SZ' > "$out/uptime-end.txt"
uptime >> "$out/uptime-end.txt"
exit "$status"
