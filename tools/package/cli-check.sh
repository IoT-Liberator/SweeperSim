#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The small test of a package's command line: its version, 20 s of a run with an
# example library, and an MCP client's first two requests. Run it from any
# folder; LIBRARY and SCENE are paths as the command itself sees them.
#   tools/package/cli-check.sh LIBRARY SCENE COMMAND [ARGUMENTS]
set -euo pipefail
[ $# -ge 3 ] || { echo "usage: $0 LIBRARY SCENE COMMAND [ARGUMENTS]" >&2; exit 2; }
library=$1 scene=$2
shift 2
version=$(cat "$(dirname "$0")/../../VERSION")
out=$(mktemp)
trap 'rm -f "$out"' EXIT
fail() { echo "cli-check: $*" >&2; tail -c 2000 "$out" >&2; exit 1; }

"$@" --version >"$out" || fail "--version failed"
[ "$(cat "$out")" = "sweepersim $version" ] || fail "--version does not say sweepersim $version"

"$@" run --scene "$scene" --processor "all=library:$library" \
  --for 20s --press-start-at 200ms --pace max >"$out" || fail "the run failed"
last=$(tail -n 1 "$out")
for part in '"record":"summary"' '"virtual_s":20' '"exit_code":0'; do
  [[ $last == *$part* ]] || fail "the run's summary lacks $part"
done

# The example libraries lie beside the program, so the catalog names them.
printf '%s\n' \
  '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-11-25","capabilities":{},"clientInfo":{"name":"cli-check","version":"1"}}}' \
  '{"jsonrpc":"2.0","method":"notifications/initialized"}' \
  '{"jsonrpc":"2.0","id":2,"method":"tools/list"}' \
  '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"sim_catalog","arguments":{}}}' |
  "$@" mcp --robot roborock_s50 >"$out" || fail "the MCP server failed"
for part in '"serverInfo"' '"session_create"' minimal_universal sweep_s50; do
  grep -q -- "$part" "$out" || fail "the MCP server's replies lack $part"
done
echo "cli-check passed: $*"
