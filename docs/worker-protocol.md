# The worker protocol

For developers who write a process that emulates or virtualises a processor. The engine calls such a process a worker. The protocol is the crate [`worker-link`](../crates/worker-link/src/lib.rs), MIT or Apache-2.0; its source is the reference for every number and layout.

## Why a separate process

- **Licence.** Unicorn is GPL-2.0-only. It and the process that loads it stay outside the Apache-2.0 application ([NOTICE](../NOTICE)).
- **Faults.** A crash in an emulator ends the worker, and the run fails with a sentence; the program that hosts the run lives on.

A worker is not a sandbox ([security](../SECURITY.md#what-the-simulator-does-and-does-not-protect)).

There are two: [`unicorn-worker`](../crates/unicorn-worker/src/main.rs) for the S50's Allwinner R16 and [`hypervisor-worker`](../crates/hypervisor-worker/src/serve.rs) for the K10+'s RK3308. The host side is [`worker_client.rs`](../crates/engine/src/processor/worker_client.rs), which knows nothing about a chip.

## What is shared

The host makes one shared memory object for each worker. It holds:

| Part | Written by | Holds |
| --- | --- | --- |
| Header | host, then the worker once | magic, ABI version, session, hardware profile, the place of each part, the worker's state and capabilities |
| Mailbox | both | the words each side waits on |
| Command, reply | host, worker | one message each |
| Two event rings | one side each | timestamped events, such as bytes of the serial ports |
| RAM | both | the guest's memory |

A [hardware profile](../crates/worker-link/src/layout.rs) names the board the worker is to be: its RAM and the window of its devices.

## Start

1. The host starts the worker with `--shm NAME --session HEX --wake pipe|address --spin-us N`, followed by the worker's own options.
2. The worker reads these with `WorkerArgs::parse`, starts `lifetime::exit_when_stdin_closes`, and calls `Worker::attach` with its capabilities and a check of the profile.
3. `attach` checks the header. It refuses another major ABI version, another session or a profile the worker does not take, and the host shows the reason. Otherwise the worker is ready.
4. The host loads files into RAM and sends `INIT`. Its text describes the board, one line for each thing that boots and each [circuit](../crates/worker-link/src/circuit.rs) on it. A worker defines its own lines for what boots.

A worker never writes to its standard output: on macOS and Linux it may carry the wake-ups. Messages for a person go to standard error.

## Messages

One command is outstanding at a time, and every command gets exactly one reply. A message is a header with an opcode, a sequence, a generation and a status, followed by a payload. A payload may only grow at its end: a reader fills a shorter one with zeros and ignores the rest of a longer one.

| Command | The worker |
| --- | --- |
| `INIT` | builds the guest, or builds it anew. It carries a generation newer than the last |
| `RUN_QUANTUM` | sets the values it is given, runs the guest for one stretch of time, and replies with what the board did and the values of the watched points |
| `DELIVER` | takes the received bytes in the ring without running, when there are more than the ring holds |
| `DRAIN` | moves events that did not fit in the ring into it, and says how many wait |
| `POINT`, `SET_POINT`, `GET_POINT` | finds a named value of the board, sets it or reads it |
| `READ_REGS` | replies with the processor's registers |
| `SHUTDOWN` | closes the guest, replies and ends |

A command with an old generation gets `STALE_GENERATION`; one before `INIT`, `NOT_INITIALIZED`; an opcode the worker does not have, `UNSUPPORTED`. The [statuses and payloads](../crates/worker-link/src/proto.rs) are in one file.

**Points** are how values cross the board without the protocol knowing the chip: a pin, a supply, a quantity a part measures. The host looks a point up by name and uses its number afterwards.

**Events** go through the rings, not through messages: bytes a guest sends and receives, changes of pins, and a request of the guest to power off or reset. A full ring never drops one: the worker keeps the rest and says how many in its reply.

## The clock

The guest runs only while a `RUN_QUANTUM` is outstanding, so a host that stops asking has paused it. `step` is the length of the stretch in ticks of 24 MHz, whatever the chip's own clock is; `wake_limit` is a tick that a sleeping guest is not woken after. The reply says why the stretch ended: the time or code budget was used, the guest waits for an interrupt, or it faulted.

A guest that waits may skip ahead instead of running. With the flag `NOTIFY_DECISION` the worker says before it starts whether it will run or sleep, so the host can go on with the rest of the robot.

An emulator counts its own time, so a run repeats. A virtualised processor follows the computer's clock, so its runs differ.

## Stop and faults

- The host ends a worker with `SHUTDOWN`, then closes its standard input, and kills it if it stays.
- A worker ends when its standard input closes, so none is left behind when the host dies.
- A fault of the guest is a normal reply to `RUN_QUANTUM`, with a sentence in `fault`. A command that fails replies `ENGINE_ERROR` or `BAD_REQUEST` with a sentence.
- The host notices a worker that exits and ends the run with that reason. A worker that does not answer is reported on standard error and not killed, so that a debugger can hold it.
- A reply that does not match its command breaks the protocol: the host kills the worker.

## Write a new worker

1. Add a profile to [`layout.rs`](../crates/worker-link/src/layout.rs) if none fits.
2. Make a program that attaches as under [Start](#start), then loops: `Worker::next`, handle the opcode, `reply`. Stop when `next` says the host is gone.
3. Announce `caps::BOARD` and answer every command in the table. The host requires these capabilities.
4. Handle events in `RUN_QUANTUM` and `DELIVER`, and flush what you send before you reply.
5. On the host side, start it with `Client::boot` of `worker_client.rs` from a [processor](../crates/engine/src/processor/mod.rs) of the engine, which the robot's class drives ([how a robot is put together](architecture.md#how-a-robot-is-put-together)).

[`ipc-test-worker`](../crates/worker-link/src/bin/ipc-test-worker.rs) is a small worker with no emulator, and [its tests](../crates/worker-link/tests/two_process.rs) run it against a host:

```sh
cargo test --release --locked -p sweepersim-worker-link
```
