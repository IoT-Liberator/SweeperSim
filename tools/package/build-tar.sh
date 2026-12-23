#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build the GTK4 release and pack it as a .tar.gz, inside a throwaway Debian 13
# container of the wanted architecture (amd64, arm64, i386 or armhf), run as
# root from the checkout. It installs packages: do not run it on your own system.
#   docker run --rm --platform linux/386 -v "$PWD:/src" -w /src debian:trixie \
#     bash tools/package/build-tar.sh VERSION
set -euo pipefail
cd "$(dirname "$0")/../.."
[ $# -eq 1 ] && [[ $1 =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "usage: $0 VERSION" >&2; exit 2; }
version=$1
deb=$(dpkg --print-architecture)
case $deb in
    amd64) arch=x86_64 host=x86_64-unknown-linux-gnu ;;
    arm64) arch=aarch64 host=aarch64-unknown-linux-gnu ;;
    i386) arch=i386 host=i686-unknown-linux-gnu ;;
    armhf) arch=armv7 host=armv7-unknown-linux-gnueabihf ;;
    *) echo "Unsupported architecture $deb" >&2; exit 2 ;;
esac

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake ninja-build pkg-config patch curl ca-certificates file \
    libgtk-4-dev libadwaita-1-dev libepoxy-dev libgl-dev libssl-dev

# rustup would guess the kernel's architecture, which is 64-bit here even in a
# 32-bit container.
export RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo
curl -fsSL -o /tmp/rustup-init "https://static.rust-lang.org/rustup/dist/$host/rustup-init"
curl -fsSL "https://static.rust-lang.org/rustup/dist/$host/rustup-init.sha256" |
    awk '{print $1 "  /tmp/rustup-init"}' | sha256sum --check
chmod +x /tmp/rustup-init
/tmp/rustup-init -y --profile minimal --default-host "$host" --default-toolchain stable
export PATH="$CARGO_HOME/bin:$PATH"

export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-4}"
bash tools/build-gtk.sh
# The worker and the patched Unicorn on this architecture.
S50_UNICORN_DIR="$PWD/.work/r16/linux" \
    cargo test --release --locked -p unicorn-worker -- --include-ignored --test-threads=1

mkdir -p target/dist target/tar
job=$(mktemp -d "$PWD/target/tar/package.XXXXXXXX")
name="SweeperSim-$version-linux-$arch"
bash tools/package/stage-linux.sh "$job/$name" "$job"
cat >"$job/$name/README.txt" <<EOF
SweeperSim $version for Linux $arch.

Needs GTK 4.12 or later, libadwaita 1.6 or later, libepoxy, OpenSSL 3 and a
glibc as new as Debian 13's. Run bin/sweepersim-gtk.
EOF
# Everything must resolve before the archive leaves this system.
if ldd "$job/$name/lib/sweepersim/sweepersim-gtk" "$job/$name/lib/sweepersim/unicorn-worker" | grep 'not found'; then
    exit 1
fi
tar -C "$job" --owner=0 --group=0 -czf "target/dist/$name.tar.gz" "$name"
printf 'Archive %s/target/dist/%s.tar.gz\n' "$PWD" "$name"
