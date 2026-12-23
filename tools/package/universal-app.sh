#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Merge two builds of the app, one per architecture, into a universal one and
# sign it ad hoc. tools/build-desktop.sh builds for the Mac it runs on.
#   tools/package/universal-app.sh ARM64.app X86_64.app OUT.app
set -euo pipefail
[ $# -eq 3 ] && [ -d "$1/Contents" ] && [ -d "$2/Contents" ] && [ ! -e "$3" ] ||
  { echo "usage: $0 ARM64.app X86_64.app OUT.app (which must not exist)" >&2; exit 2; }
arm=$1
intel=$2
out=$3

# The same files on both sides, or one architecture would ship incomplete.
diff <(cd "$arm" && find . ! -path '*/_CodeSignature*' | sort) \
  <(cd "$intel" && find . ! -path '*/_CodeSignature*' | sort)

ditto "$arm" "$out"
machos=()
while IFS= read -r -d '' file; do
  relative=${file#"$out"/}
  case $(file -b "$file") in
    *Mach-O*) ;;
    *) continue ;;
  esac
  lipo -create "$arm/$relative" "$intel/$relative" -output "$file"
  lipo "$file" -verify_arch arm64 x86_64
  machos+=("$file")
done < <(find "$out/Contents" -type f -print0)
[ ${#machos[@]} -gt 0 ] || { echo "no Mach-O files in $arm" >&2; exit 1; }

# Inner code first, then the bundle, which also signs its main executable.
for file in "${machos[@]}"; do
  [ "$file" = "$out/Contents/MacOS/SweeperSim" ] || codesign --force --sign - "$file"
done
codesign --force --sign - "$out"
codesign --verify --deep --strict --verbose=2 "$out"
printf 'Built %s\n' "$out"
