#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Put the licences, the third-party notices and the sources of the GPL-2.0-only
# worker into a macOS app bundle. Called by tools/build-desktop.sh.
#   tools/package/bundle-licences.sh APP.app
set -eu
cd "$(dirname "$0")/../.."
[ $# -eq 1 ] && [ -d "$1/Contents" ] || { echo "usage: $0 APP.app" >&2; exit 2; }
out="$1/Contents/Resources/Licenses"
archive=.work/allwinner-r16/unicorn-2.1.4.tar.gz
[ -f "$archive" ] || { echo "Missing $archive: the Unicorn sources must travel with the app." >&2; exit 1; }
printf '%s  %s\n' 00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff "$archive" | shasum -a 256 -c - >/dev/null
rm -rf "$out"
mkdir -p "$out"
install -m 644 LICENSE NOTICE THIRD-PARTY-NOTICES.txt "$out/"
install -m 644 crates/cortexsim-core/NOTICE "$out/cortexsim-core-NOTICE"
for crate in cortexsim-core unicorn-worker sim-ipc-proto allwinner-r16 cpu-backend; do
  for file in crates/"$crate"/LICENSE*; do install -m 644 "$file" "$out/$crate-${file##*/}"; done
done

job=$(mktemp -d "${TMPDIR:-/tmp}/sweepersim-worker.XXXXXXXX")
trap 'rm -rf "$job"' EXIT
src="$job/worker-source"
mkdir -p "$src"/{tools/allwinner-r16,.work/allwinner-r16,crates}
install -m 644 "$archive" "$src/.work/allwinner-r16/"
install -m 644 env.sh Cargo.lock NOTICE "$src/"
install -m 644 tools/build-unicorn.sh "$src/tools/"
# The subset workspace needs a smaller lock file, so no --locked here.
sed 's/ --locked//' tools/build-allwinner-r16.sh > "$src/tools/build-allwinner-r16.sh"
install -m 644 tools/allwinner-r16/{prepare-unicorn.sh,arm_dispatch.c,quantum.c,timer.rs,unicorn-2.1.4-speed.patch} "$src/tools/allwinner-r16/"
printf '[workspace]\nmembers = ["crates/sim-ipc-proto","crates/allwinner-r16","crates/cpu-backend","crates/unicorn-worker"]\nresolver = "2"\n[profile.release]\ndebug = 1\n' > "$src/Cargo.toml"
for crate in sim-ipc-proto allwinner-r16 cpu-backend unicorn-worker; do
  mkdir -p "$src/crates/$crate"
  cp -R crates/"$crate"/{Cargo.toml,LICENSE*,src} "$src/crates/$crate/"
done
printf 'Sources of unicorn-worker and of the libraries it loads (GPL-2.0-only).\nOn an Apple silicon Mac with Rust, Xcode, CMake and patch:\n\n    bash tools/build-allwinner-r16.sh\n\nThe worker is target/release/unicorn-worker, the libraries are in .work/allwinner-r16/fast.\n' > "$src/README.md"
COPYFILE_DISABLE=1 tar -C "$job" -czf "$out/worker-source.tar.gz" worker-source
