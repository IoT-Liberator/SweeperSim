# The C interface

How a program runs a robot through the engine's library, as the desktop apps do. The header [`session.h`](../crates/engine/src/abi/session.h) is the reference: every function, the configuration and command texts, the rows a program reads and their layouts. This page is the way into it. To write firmware instead, see the [firmware interface](firmware-interface.md); to drive runs from a script or an agent, the [command line and MCP](mcp.md) are simpler.

## A session from start to end

1. `sweepersim_catalog_v1` lists the robots, the processors of each and the choices they offer.
2. `sweepersim_open_v1` takes a JSON text that names the robot, the scene and what stands in each processor slot, and makes a session. Nothing runs yet.
3. `sweepersim_command_v1` with `"start"` loads the run and holds it at time zero. `"resume"`, `"pause"`, `"step"` and `"input"` drive it.
4. `sweepersim_wait_v1` returns when there may be something new, and `sweepersim_read_v1` copies it: where the robot is, what its sensors read, the console, the lidar's rays, its map.
5. `"stop"` ends the run and completes its recordings. `sweepersim_close_v1` frees the session.

Before a program ends, it also calls `sweepersim_leave_if_library_stuck_v1`, for the case of a firmware library that never finishes loading.

## Threads

One thread commands, one call at a time; only `"stop"` may also come from another thread while a command is in progress, which ends a `"start"` that a library or a worker never answers. Another waits and reads, also while a command is in progress. `open`, `command`, `wait` and `close` may take as long as the run does, so a window calls none of them on the thread that draws; `read` does not wait. Call `close` only when no other call is in progress; `"stop"` ends a wait.

## Memory

- The texts you pass are yours; the library reads them during the call. They are UTF-8 and end with a zero byte.
- Answers arrive through your `write` callback. The bytes are valid only during that call and have no zero byte at the end: copy what you keep. The callback must not throw or `longjmp` out.
- Rows are copied into your buffer. A buffer is aligned to 8 bytes.
- A session is yours from a successful `open` until `close`.

## Results

| Function | Returns |
| --- | --- |
| `catalog`, `open`, `command` | 0 success; 1 refused or failed; -1 the engine panicked. With 1 and -1 the callback has had a sentence to show |
| `wait` | 1 go on reading; 0 the run has ended; -1 invalid arguments; -2 panic |
| `read` | the number of rows, or of bytes for the map; -1 invalid arguments; -2 panic |

A command that succeeds can still tell of a failed run: its reply has `"state": "failed"` and an `"error"`.

## Versions

The version of a function is the end of its name, `_v1`. The layout of its rows belongs to that version: a changed layout comes as a function with another name. The catalog's answer carries `"version": 1` of its own.

## The smallest program

`host.c` runs the [smallest example firmware](../examples/README.md) on an S50 for 10 s of virtual time and prints where it got to.

```c
#include <stdio.h>
#include "session.h"

/* The engine's answers: JSON, or the sentence of a refusal. */
static void print(void *user, const uint8_t *bytes, size_t len) {
    (void)user;
    if (len) printf("%.*s\n", (int)len, (const char *)bytes);
}

int main(int argc, char **argv) {
    if (argc != 3) {
        fprintf(stderr, "usage: %s SCENE.json FIRMWARE_LIBRARY\n", argv[0]);
        return 2;
    }
    char config[4096];
    snprintf(config, sizeof config,
             "{\"robot\":\"roborock_s50\",\"scene\":\"%s\",\"pace\":\"maximum\","
             "\"end_ns\":10000000000,\"slots\":{\"all\":{\"firmware_library\":\"%s\"}}}",
             argv[1], argv[2]);

    sweepersim_session *session;
    if (sweepersim_open_v1(config, &session, print, NULL) != 0) return 1;

    const char *commands[] = {
        "\"start\"",
        "{\"input\":{\"button\":{\"id\":\"start\",\"hold_ms\":250}}}",
        "\"resume\"",
    };
    int failed = 0;
    for (int i = 0; i < 3 && !failed; i++)
        failed = sweepersim_command_v1(session, commands[i], print, NULL) != 0;

    /* A window does this on a thread of its own. */
    uint64_t seen = 0, revision = 0;
    sweepersim_truth_v1 truth = {0};
    while (!failed && sweepersim_wait_v1(session, seen, &seen) == 1)
        sweepersim_read_v1(session, SWEEPERSIM_READ_TRUTH, revision, &truth, 1, &revision);
    printf("after %.1f s the robot is at x %.2f m, y %.2f m\n",
           truth.ns / 1e9, truth.pose[0], truth.pose[1]);

    failed |= sweepersim_command_v1(session, "\"stop\"", print, NULL) != 0;
    sweepersim_close_v1(session);
    sweepersim_leave_if_library_stuck_v1(1);
    return failed;
}
```

The paths go into the JSON as they are, so this program takes paths without `"` or `\`. A real program writes its JSON with a library.

On macOS or Linux, from the repository root, with `host.c` saved there:

```sh
source ./env.sh
cargo build --release --locked -p sweepersim-engine --lib
cargo build --release --locked -p minimal-universal
cc -std=c11 -I crates/engine/src/abi host.c -L target/release -lsweepersim_engine \
   -Wl,-rpath,"$PWD/target/release" -o host
case "$(uname -s)" in
  Darwin) fw=target/release/libminimal_universal.dylib ;;
  Linux)  fw=target/release/libminimal_universal.so ;;
esac
./host examples/own-room/room.json "$fw"
```

On Windows the library is `sweepersim_engine.dll`; link with the `sweepersim_engine.dll.lib` that the build puts beside it.

## Emulated processors

Images of your own go into `slots` in place of a library ([forms of an image](../crates/engine/src/abi/session.h)). An emulated Linux also needs `"host"`: the ARM emulator, its shims and the worker process, which a [build of the apps](../README.md#quick-start) makes.
