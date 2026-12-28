#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copy the packaged scenes (scenes/packaged.txt, and the list itself) to a
# scenes directory. A scene in a folder of its own takes the whole folder.
#   tools/package/stage-scenes.sh DESTINATION [SCENES]
set -euo pipefail
scenes=${2:-"$(dirname "$0")/../../scenes"}
mkdir -p "$1"
install -m 644 "$scenes/packaged.txt" "$1/"
grep -v '^#' "$scenes/packaged.txt" | while IFS= read -r scene; do
  [ -n "$scene" ] || continue
  [ -f "$scenes/$scene" ] || { echo "scenes/packaged.txt lists $scene, which is missing" >&2; exit 1; }
  from=$scene
  case $scene in */*) from=${scene%/*} ;; esac
  (cd "$scenes" && find "$from" -type f ! -name '.*') | while IFS= read -r file; do
    mkdir -p "$1/$(dirname "$file")"
    install -m 644 "$scenes/$file" "$1/$file"
  done
done
