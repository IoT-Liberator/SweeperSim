# SweeperSim for Windows x64

The native Rust WinUI 3 application opens the default house and can run
the included S50 demonstration. Select **Start / Clean** to run it.

See the [build and test guide](winui-rust.md) for toolchain setup, the
independent ARM worker and scene assets. Use PowerShell from the checkout:

```powershell
.\tools\build-windows.ps1 -Run
.\tools\build-windows.ps1 -Package -PackageVersion 0.1.5
```

The MSI and its SHA-256 file land in `target/dist/rust`. The package
installs the desktop application, public default house, demo firmware and
worker. Installers built locally are unsigned.

For an interactive installer check, pass the MSI to
`tools/package/installer/Test-Msi.ps1 -Msi <path-to-msi>`.

## Headless example

After building the desktop dependencies, run the CLI with the version and
scene options listed by `target/release/sweepersim.exe --help`. The desktop
and CLI share the Rust runtime. The [example firmware instructions](../firmware/README.md)
describe the demo libraries and their verifier.
