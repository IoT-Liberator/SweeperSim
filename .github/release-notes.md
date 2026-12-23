## Packages

| Platform | File |
| --- | --- |
| macOS 26 or later, Apple silicon | `.dmg` |
| Windows x64 | `.msi` |
| Linux x86_64, GNOME Platform 51 | `.flatpak` |
| Linux x86_64 with a recent glibc (built on Fedora) | `.AppImage` |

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
`sweepersim-unicorn-worker` process and Unicorn are GPL-2.0-only, and each package carries
their sources. Not affiliated with any robot or chip maker.
