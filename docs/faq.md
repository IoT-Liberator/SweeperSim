# Questions

## Is a robot's firmware included?

No. SweeperSim contains no vendor firmware and no tool to dump it from a robot. You bring images from a robot you own: [use your own firmware and images](user-guide.md#use-your-own-firmware-and-images).

## Do I need a robot to try it?

No. The apps bring a house and a demo firmware, which cleans and goes home. [Getting started](getting-started.md) takes about ten minutes.

## Which robots can it simulate?

Roborock S50 and S6 Pure, Xiaomi Mijia G1 and SwitchBot K10+. They differ in what runs on them: see [supported robots](../README.md#supported-robots). You can also [describe your own robot](../robots/README.md#adding-a-robot).

## Which computers does it run on?

Macs with Apple silicon, x64 Windows and x86_64 Linux. The exact versions and packages are under [install](user-guide.md#install). The packages hold the desktop app, the [command line](user-guide.md#the-command-line-in-the-packages) and the [MCP server](mcp.md).

## Do the K10+'s original programs need a Mac?

No. On a Mac with Apple silicon they run virtualised, on the computer's own ARM cores, which is fast. Everywhere else, and on that Mac if you choose **Emulated** under **CPU engine**, the processor is emulated: several times slower than real time, and alike from one run to the next on one build. Both need a flash image of your own K10+. Firmware libraries for the K10+ run on all three systems.

## Why is it slow?

The S50's Linux processor is emulated: its instructions are translated for your computer as they run, and most computers cannot do that in real time. The demo firmware needs no emulation and is much lighter. The measured speeds are in the [known limits](known-limits.md#roborock-s50).

## Why does my computer warn me when I install it?

The packages are not signed with a developer certificate. The user guide says how to [check a download](user-guide.md#check-the-download) and how to [open it](user-guide.md#open-an-unsigned-package).

## Can it flash or control my real robot?

No. It does not connect to a robot: everything it moves is simulated.

## Is data about my home sent anywhere?

SweeperSim's own code opens no network connection, and its [MCP server](mcp.md) talks only over standard input and output. A link to the project's page opens in your browser when you choose it. An MCP client that you connect, such as an AI agent, reads what the server answers, and may pass it on to its own service; a firmware or register library is a program of its own and can do what you can.

## May I run firmware that I do not trust?

No. A firmware or register library runs with your own rights, and the emulators are not a sandbox. See the [security policy](../SECURITY.md#what-the-simulator-does-and-does-not-protect).

## Where are the logs and recordings?

The consoles in the app show what the firmware and the engine say. Recordings are files: [telemetry](telemetry.md#record) says where each app puts them, and `sweepersim run --output FILE` writes one from the command line. They can hold data from your firmware and your home, so keep them private.

## Can I use a room of my own?

Yes. A scene is one JSON file: [add a scene](add-a-scene.md) goes from nothing to your room on the screen.

## Does it behave like the real robot?

Not exactly: it is not a calibrated model, and many values are estimates. The [known limits](known-limits.md) list the differences that are known. What may come next is in the [roadmap](roadmap.md).

## How do I report a fault?

[Open an issue](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose), with the version, your system, the robot and what you did; attach no firmware, dumps, keys or maps of your home. Ask questions in [Discussions](https://github.com/IoT-Liberator/SweeperSim/discussions), and report security concerns [privately](../SECURITY.md#report-a-concern-privately).

## Under which licence is it?

The application, the engine, the example firmware, the robots and the scenes are Apache-2.0. Some parts have other licences: the S50's ARM emulator, Unicorn, and the process that runs it are GPL-2.0-only. [NOTICE](../NOTICE) lists each part.
