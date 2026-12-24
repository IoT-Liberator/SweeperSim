#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build the GTK4 app and what it runs, for Fedora Linux x86_64.
#   tools/build-linux.sh [--native-only] [--offline] [--test] [--run [APP OPTIONS]]
# Run from a Linux filesystem, including WSL2 ext4.
set -euo pipefail
cd "$(dirname "$0")/.."
# A single rustc at a time also works on memory-constrained WSL hosts.
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-1}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cargo_args=(--release --locked)
build_board=1
run=0
test_ui=0
while (($#)); do
    case "$1" in
        --native-only) build_board=0 ;;
        --offline) export CARGO_NET_OFFLINE=true; cargo_args+=(--offline) ;;
        --test) test_ui=1 ;;
        --run) run=1; shift; break ;;
        *) echo "Unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
pkgs=(-p sweepersim-engine -p minimal-universal)
if ((build_board)); then pkgs+=(-p sweepersim-unicorn-worker); fi
cargo build "${cargo_args[@]}" "${pkgs[@]}"
cargo build "${cargo_args[@]}" --manifest-path examples/sweep-s50/Cargo.toml -p sweep-firmware --target-dir target
cargo build "${cargo_args[@]}" --workspace --manifest-path firmware/Cargo.toml --target-dir target
if ((build_board)); then
    bash tools/unicorn/build.sh
fi
cargo build "${cargo_args[@]}" --manifest-path gui/GTK4/Cargo.toml
install -m 755 gui/GTK4/target/release/sweepersim-gtk target/release/sweepersim-gtk
if ((test_ui)); then
    cargo run "${cargo_args[@]}" --manifest-path gui/shared/Cargo.toml --bin scene-check
    cargo test "${cargo_args[@]}" -p sweepersim-worker-link
    if ((build_board)); then
        SWEEPERSIM_UNICORN_DIR="$PWD/.work/unicorn/linux" cargo test "${cargo_args[@]}" -p sweepersim-unicorn-worker -- --include-ignored --test-threads=1
    fi
    cargo test "${cargo_args[@]}" -p sweepersim-engine --test view_rig --test view_trace --test view_stream
    cargo test "${cargo_args[@]}" -p sweepersim-engine --lib default_scene
    LIBRARY_PATH="$PWD/target/release:${LIBRARY_PATH:-}" LD_LIBRARY_PATH="$PWD/target/release:${LD_LIBRARY_PATH:-}" \
        cargo test "${cargo_args[@]}" --manifest-path gui/shared/Cargo.toml --lib
    gcc -std=c11 -Wall -Wextra -Werror crates/engine/tests/view_abi.c -Ltarget/release -lsweepersim_engine -lm \
        -Wl,-rpath,'$ORIGIN' -o target/release/test-view
    target/release/test-view crates/engine/tests/view-slice.mesh
    target/release/verify-sweepersim-fw
    target/release/sweepersim-gtk --self-test native
    target/release/sweepersim-gtk --self-test bench
    if ((build_board)); then target/release/sweepersim-gtk --self-test echo; fi
fi
if ((run)); then exec target/release/sweepersim-gtk "$@"; fi
