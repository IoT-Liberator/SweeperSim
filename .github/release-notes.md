## Packages

| Platform | File |
| --- | --- |
| macOS 26 or later, Apple silicon and Intel | `-macos-universal.dmg` |
| Windows x64 | `-win-x64.msi` |
| Windows 10, 32-bit x86 | `-win-x86.msi` |
| Windows on ARM64 (the R16 worker runs as x64, under emulation) | `-win-arm64.msi` |
| Linux x86_64 and aarch64, GNOME Platform 51 | `.flatpak` |
| Linux x86_64 with a recent glibc (built on Fedora) | `.AppImage` |
| Linux x86_64 and aarch64 with Debian 13's libraries or newer | `.tar.gz` |

There are no 32-bit Linux packages. On i386 or armv7, build from source;
`tools/package/build-tar.sh` does it in a Debian 13 container.

`SHA256SUMS` lists the checksum of each file.

## These packages are not signed

No package is signed with a developer certificate, and the macOS app is not
notarised. Your system will warn you, and you should only continue if the
checksum matches.

- **macOS:** the app is signed ad hoc. After the first blocked launch, open
  **System Settings → Privacy & Security** and choose **Open Anyway**.
- **Windows:** SmartScreen reports an unknown publisher. Choose **More info**,
  then **Run anyway**.
- **Linux:** make the AppImage executable before running it.

## Firmware and licences

No vendor firmware is included. SweeperSim is Apache-2.0; the separate
`unicorn-worker` process and Unicorn are GPL-2.0-only, and each package carries
their sources. Not affiliated with any robot or chip maker.
