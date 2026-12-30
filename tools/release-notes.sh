#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Print the notes of the release that VERSION names: its entry of CHANGELOG.md,
# then .github/release-notes.md, with how to check the download, as the user
# guide says it, in place of its line @CHECK@.
# Fails unless CHANGELOG.md and the store entry name the same newest version.
set -euo pipefail
cd "$(dirname "$0")/.."
version=$(cat VERSION)
fail() { echo "release-notes: $*" >&2; exit 1; }
metainfo=tools/package/linux/org.iot_liberator.SweeperSim.metainfo.xml
newest=$(sed -n 's/.*<release version="\([^"]*\)".*/\1/p' "$metainfo" | sed -n 1p)
logged=$(sed -n 's/^## \([0-9][0-9.]*\).*/\1/p' CHANGELOG.md | sed -n 1p)
[ "$newest" = "$version" ] || fail "$metainfo: newest release is $newest, VERSION is $version"
[ "$logged" = "$version" ] || fail "CHANGELOG.md: newest entry is $logged, VERSION is $version"
changes=$(awk -v v="$version" '$1 == "##" { on = ($2 == v); next } on' CHANGELOG.md | sed 's/^###/##/')
[ -n "$changes" ] || fail "CHANGELOG.md: the entry of $version is empty"
check=$(awk '/^### Check the download$/ { on = 1; print "### Check the file first"; next } /^##/ { on = 0 } on' docs/user-guide.md)
[ -n "$check" ] || fail "docs/user-guide.md: no section Check the download"
printf '%s\n\n' "$changes"
CHECK=${check//X.Y.Z/$version} awk '$0 == "@CHECK@" { print ENVIRON["CHECK"]; next } { print }' \
  .github/release-notes.md | sed "s/@VERSION@/$version/g"
