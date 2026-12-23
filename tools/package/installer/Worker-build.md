# SweeperSim worker sources for Windows x64

The standalone worker and Unicorn are GPL-2.0-only. See crates/unicorn-worker/LICENSE.
The IPC and Allwinner R16 crate directories contain their own licence texts. The
dependencies directory contains the Cargo source archives used for this target.
The upstream Unicorn 2.1.4 source archive is in .work/allwinner-r16. The patch and the
Windows shims are in tools/allwinner-r16.

Extract the whole ZIP. With MSVC 2022 x64, Windows SDK, CMake, Git for Windows
and stable Rust x86_64-pc-windows-msvc installed, run in PowerShell from the
extracted directory

    cargo build --release -p unicorn-worker
    .\tools\build-unicorn.ps1 -Offline

Cargo resolves the worker subset of the original workspace lock file. Fetches
of Cargo dependencies require a connection unless they are already cached.
The executable is target/release/unicorn-worker.exe. Put the DLLs from
.work/allwinner-r16/win-x64 under worker/ next to the executable. The SweeperSim host
starts the worker with matching shared memory and event names.
