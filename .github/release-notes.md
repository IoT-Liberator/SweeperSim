## Install

[Install](https://github.com/IoT-Liberator/SweeperSim/blob/v@VERSION@/docs/user-guide.md#install) says which file to take and how to open it: the packages are not signed.

@CHECK@

## What runs where

| | macOS | Windows | Linux |
| --- | --- | --- | --- |
| Firmware libraries, any robot | yes | yes | yes |
| S50 microcontroller from your image | yes | yes | yes |
| S50 Linux from your prepared directory or flash image | yes | yes | yes |
| K10+ original programs from your flash image | Apple silicon | no | no |

No firmware is included. The packages hold the desktop app and `sweepersim`, the [command line and MCP server](https://github.com/IoT-Liberator/SweeperSim/blob/v@VERSION@/docs/user-guide.md#the-command-line-in-the-packages).

## Known limits

The K10+ starts on its station and charges there, but its original programs do not yet get back onto it by themselves and clean only as the button on the robot starts them, without the app's mapping run, and many physical figures are estimates. The list is in [known limits](https://github.com/IoT-Liberator/SweeperSim/blob/v@VERSION@/docs/known-limits.md).

## Licences

SweeperSim is Apache-2.0, with parts under other licences as [NOTICE](https://github.com/IoT-Liberator/SweeperSim/blob/v@VERSION@/NOTICE) lists. The separate `sweepersim-unicorn-worker` process and Unicorn are GPL-2.0-only, and each package carries their sources. Not affiliated with any robot or chip maker.
