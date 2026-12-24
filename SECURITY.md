# Security policy

## Report a concern privately

[Open a private security advisory for SweeperSim](https://github.com/IoT-Liberator/SweeperSim/security/advisories/new). Keep security details out of public issues, discussions and pull requests.

If the form is unavailable, open an issue titled **Request for a private security contact** with only the question “How can I reach a maintainer privately?” Wait for a private channel before sharing details.

Include the commit, operating system and version, robot model, run mode (emulated or native) and observed impact. Describe the component involved: the application, the engine, the shared-memory link to the worker, the loading of images or firmware and register libraries, or the recording and export of runs. A short example using synthetic data is ideal.

**Keep private data out of every report, including private advisories.** The repository contains no vendor firmware and none may be added. Do not attach firmware, flash or memory dumps, Linux images, keys, serial numbers, tokens, Wi-Fi details, account data or maps of a private home. Use invented values in examples.

## What the simulator does and does not protect

SweeperSim runs images that you supply from your own devices. Those images can contain secrets. Treat them, the runs and the exports as private data on your own computer.

A firmware library or a register library runs as your own program code. It is **not** sandboxed. Load only libraries that you built or trust.

The simulator does not connect to a real robot. It is not a security boundary for untrusted firmware.

The ARM emulator (Unicorn, GPL-2.0-only) runs in a separate worker process that talks to the application over shared memory. The separation exists for licensing. The worker is not sandboxed, so do not rely on it as a security measure.

## Supported code

Development takes place on `main`. Identify the exact revision in a report, including for older builds. Please coordinate disclosure with the maintainers while they assess the impact. There is no fixed response time or maintenance commitment for older revisions.
