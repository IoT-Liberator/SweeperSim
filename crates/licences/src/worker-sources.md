# Sources of sweepersim-unicorn-worker

The worker and the libraries it loads are GPL-2.0-only; see
crates/unicorn-worker/LICENSE. This tree holds the worker's crates, the Unicorn
source archive (.work/unicorn), the patch, the shims and the build scripts
(tools/unicorn) and, in dependencies, any crates from crates.io that the worker
is built from on this platform.

The files in dependencies are there to read: Cargo downloads those crates again
when you build.

You need stable Rust and CMake. From the top of this tree:

On macOS (Apple silicon, with the Xcode command line tools) and Linux (x86_64,
with GCC, Ninja and patch, in a path without spaces or colons):

    bash tools/unicorn/build.sh
    cargo build --release -p sweepersim-unicorn-worker

On Windows (x64, with MSVC 2022, the Windows SDK and Git, in PowerShell):

    .\tools\unicorn\build.ps1 -Offline
    cargo build --release -p sweepersim-unicorn-worker

The worker is target/release/sweepersim-unicorn-worker. The libraries are built into
.work/unicorn/macos, linux or win-x64; a package has them in the worker folder
beside the worker (in Contents/Frameworks on macOS). Keep the symbolic links.
