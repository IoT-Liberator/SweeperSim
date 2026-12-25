/* SPDX-License-Identifier: Apache-2.0 */
/* The C interface an app runs a robot through: five functions.

   Text goes in as NUL-terminated UTF-8 and comes out through a `write`
   callback, which borrows the bytes for the call and must not unwind.

   Status: 0 success; 1 refused or failed, and `write` has had the sentence to
   show; -1 the engine panicked, and `write` has had a sentence too.

   Ownership and threads: open makes a session that the caller owns until
   close. command may be called from any thread, one call at a time; read from
   one thread of its own, also while a command is in progress. open, command,
   read and close may wait for the run, so never call them on a thread that
   draws or answers input. close only when no other call is in progress: the
   "stop" command ends a waiting read. */
#ifndef SWEEPERSIM_SESSION_V1_H
#define SWEEPERSIM_SESSION_V1_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sweepersim_write)(void *user, const uint8_t *bytes, size_t len);
typedef struct sweepersim_session sweepersim_session;

/* The robots: every built-in one, then those of extra_json (a JSON array of
   description paths, or NULL). examples_json is a JSON array of the firmware
   libraries the caller brings, or NULL. out receives
   {"version":1,"robots":[...]} once.
   A robot: name, sdf, geometry, profile, libraries_only (why it takes no
   emulated processor, or null), processors, choices and offered:
   an object from slot to the library of examples_json that the robot is
   offered first, each library saying itself what it is for.
   geometry, in metres and radians of the model frame: radius, height,
   bumper_coverage, bumper_trigger, wheels (left, right), rangers, lidar
   (position, turret_radius, samples in a turn), imu, dock_receivers,
   main_brush (null without one, or under an attached mop that covers it:
   position, width, rpm), side_brushes (position, sweep_radius, rpm_normal,
   rpm_wall_follow) and drive_limits ([m/s, rad/s], or null).
   A processor slot: slot, role (navigation, motion or both), chip, core and
   linux (each null where unknown), and images: the forms its image comes in,
   each with files (flash, boot_directory, kernel, flash_image; the first is
   needed), warning (or null) and map_saving. A choice is one permitted set:
   an object from slot to image, register_library or firmware_library. A set
   that leaves the navigation slot out runs the MCU alone, on the bench. */
int32_t sweepersim_catalog_v1(const char *extra_json, const char *examples_json,
    sweepersim_write out, void *user);

/* Make a session from config_json and validate it, without starting it:
   {
     "robot": "a name of the catalog, or a description file",
     "scene": "scene file; the robot starts on its dock",
     "slots": { SLOT: one of
        {"image": file}            one's own raw MCU image
        {"vendor_image": file}     the robot maker's
        {"boot_directory": dir, "kernel": file (optional)}
        {"flash_image": file}
        {"register_library": file}
        {"firmware_library": file} },
     "host": {"unicorn_library": file, "shim_dir": dir, "unicorn_worker": file}
             (all optional; an emulated Linux needs the first two),
     "pace": "real_time" (default), "maximum" or a factor of real time (1 is
             "real_time"),
     "map_saving": false,
     "end_ns": virtual time at which the run ends (optional),
     "signal_interval_ms": interval of samples (optional),
     "record_descriptor": writable file descriptor for telemetry, duplicated
             before the call returns (optional, not on Windows)
   } */
int32_t sweepersim_open_v1(const char *config_json, sweepersim_session **session,
    sweepersim_write refusal, void *user);

/* command_json is one of:
     "start"                    load, and stand paused at time zero
     "resume" | "pause"
     {"run_until": "mcu_reply" | "imu_read"}   pauses when it comes;
                                driving goes on without waiting for it
     {"step": ns}               run that long and return when paused
     {"pace": "real_time" | "maximum" | factor}   a factor of 1 is real time
     {"input": {"button": {"id": "start"|"dock"|"spot"|"cap", "hold_ms": n}}}
     {"input": {"drive": [m_per_s, rad_per_s]}}
     {"input": {"place": [x_m, y_m, yaw_rad]}}
     {"input": {"console": "bytes for the Linux console, in hexadecimal"}}
     {"trace": bool}            tell the MCU's transfers
     {"robot_map": seconds | null}   how often the robot's own map is told
     "info"
     "stop"                     end the run, close its files and its text
   The reply is {"state": "created"|"paused"|"running"|"stopped"|"failed",
   "robot": name, "ns": virtual time reached, "error": sentence or null}.
   "error" says why the run failed, or why its recording did not close. An MCU
   alone whose chip stops on a fault does not fail: it pauses, and each line of
   its state says why. */
int32_t sweepersim_command_v1(sweepersim_session *session, const char *command_json,
    sweepersim_write reply, void *user);

/* The run's text: the lines an app draws from. For an MCU alone, one line of
   JSON state at each sample, pause and input. */
#define SWEEPERSIM_READ_TEXT 1u
/* sweepersim_pose_v1 rows: where the robot truly is, in order of time. */
#define SWEEPERSIM_READ_POSES 2u
/* sweepersim_point_v1 rows: the whole trail of the poses, thinned where it is
   old. The cursor is the trail's revision; capacity at least
   SWEEPERSIM_TRAIL_POINTS. Returns 0 while the trail is the one at `after`. */
#define SWEEPERSIM_READ_TRAIL 3u
#define SWEEPERSIM_TRAIL_POINTS 16384u

/* The layout of a row is part of the function's version: it changes only with
   sweepersim_read_v1 becoming another function. */
typedef struct {
    uint64_t ns;      /* virtual time */
    double x, y, yaw; /* axle middle in the scene, metres and radians */
} sweepersim_pose_v1;
typedef struct { double x, y; } sweepersim_point_v1;

/* Fill rows with up to capacity rows of `kind` (for the text, bytes) that
   follow the cursor `after`, which is 0 at first and then the value the last
   call stored in *next; each kind has a cursor of its own. Returns how many, -1
   for invalid arguments, -2 if the engine panicked. The text waits until there
   is some and returns 0 when the run has ended and everything was read; a text
   that is not read holds the run back, and with it a command that waits for the
   run, such as "pause". The other kinds never wait and return 0 where there is
   nothing new. */
int32_t sweepersim_read_v1(sweepersim_session *session, uint32_t kind, uint64_t after,
    void *rows, uint32_t capacity, uint64_t *next);

/* End the session and free it. NULL does nothing. */
void sweepersim_close_v1(sweepersim_session *session);

#ifdef __cplusplus
}
#endif
#endif
