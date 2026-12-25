/* SPDX-License-Identifier: Apache-2.0 */
/* The C interface an app runs a robot through: six functions.

   Text goes in as NUL-terminated UTF-8 and comes out through a `write`
   callback, which borrows the bytes for the call and must not unwind.

   Status: 0 success; 1 refused or failed, and `write` has had the sentence to
   show; -1 the engine panicked, and `write` has had a sentence too.

   Ownership and threads: open makes a session that the caller owns until
   close. command may be called from any thread, one call at a time; wait and
   read from one thread of their own, also while a command is in progress. open,
   command, wait, read and close may wait for the run, so never call them on a
   thread that draws or answers input. close only when no other call is in
   progress: the "stop" command ends a waiting wait or read.

   What an app draws comes in two shapes.
   Histories are rows in order of time. A reader passes its cursor, 0 at first
   and then the value the last read stored in *next; each kind has a cursor of
   its own. A run waits for no reader: the oldest rows go, and *next - after -
   rows returned is how many went, or more, when the reader lags.
   Latest states are one row or one block with a revision. A reader passes the
   revision it has, 0 at first. *next is the current one: the state is in the
   buffer, and as long as returned, when *next differs from `after`; while it
   is the same, nothing is written.
   Ids in rows are indices into lists of names this interface gives.

   The reading thread needs no polling: it calls wait, then reads what it
   draws, and ends when wait returns 0. */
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
             before the call returns (optional, not on Windows),
     "events_descriptor": the same for the recording of the run: the lines of
             JSON the command line writes, complete once "stop" has answered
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

/* Wait until the run may have something new since `after`, 0 at first, and
   store in *now the value to wait after next. Returns 1; 0 once the run has
   ended and nothing has come since `after`; -1 for invalid arguments, -2 if
   the engine panicked. */
int32_t sweepersim_wait_v1(sweepersim_session *session, uint64_t after, uint64_t *now);

/* The layout of a row is part of the function's version: it changes only with
   sweepersim_read_v1 becoming another function. Every layout has a fixed size,
   and a buffer of rows is aligned to 8 bytes. Times named ns are virtual time
   in nanoseconds since the start; places are the scene's metres, angles are
   radians counterclockwise. */

/* Neither shape, but a stream of bytes: the run's text, the lines an app draws
   from. For an MCU alone, one line of JSON state at each sample, pause and
   input. Returns bytes; *next is after plus them. It waits until there is some
   and returns 0 when the run has ended and everything was read. Once somebody
   has read it, the run waits for a text that lags, but no command does. */
#define SWEEPERSIM_READ_TEXT 1u

/* History of sweepersim_pose_v1: where the robot truly is. */
#define SWEEPERSIM_READ_POSES 2u
typedef struct {
    uint64_t ns;
    double x, y, yaw; /* axle middle */
} sweepersim_pose_v1;

/* Latest state of sweepersim_point_v1 rows: the whole trail of the poses,
   thinned where it is old; capacity at least SWEEPERSIM_TRAIL_POINTS. */
#define SWEEPERSIM_READ_TRAIL 3u
#define SWEEPERSIM_TRAIL_POINTS 16384u
typedef struct { double x, y; } sweepersim_point_v1;

/* History of sweepersim_signal_v1: a signal's new value. `signal` is an id of
   the list of signals. */
#define SWEEPERSIM_READ_SIGNALS 4u
typedef struct {
    uint64_t ns;
    uint32_t signal;
    uint32_t reserved;
    double value;
} sweepersim_signal_v1;

/* History of sweepersim_mark_v1: what happened to the run or to the robot. */
#define SWEEPERSIM_READ_MARKS 5u
#define SWEEPERSIM_MARK_RUNNING 1u /* the run goes on */
#define SWEEPERSIM_MARK_PAUSED 2u
#define SWEEPERSIM_MARK_STOPPED 3u /* the run has ended */
#define SWEEPERSIM_MARK_FAILED 4u
#define SWEEPERSIM_MARK_TRACING 5u /* value: 1 on, 0 off */
#define SWEEPERSIM_MARK_KEY 6u /* id: the key's channel; value: 1 down or
    taken by the firmware, 0 up or not taken */
#define SWEEPERSIM_MARK_FAULT 7u /* a processor's fault; id: 0 processor, 1
    kernel panic, 2 watchdog reset, 3 reset; the engine's console has why */
#define SWEEPERSIM_MARK_INPUT 8u /* an input took effect; id: its number */
typedef struct {
    uint64_t ns;
    uint32_t kind;
    uint32_t id;
    double value;
} sweepersim_mark_v1;

/* History of sweepersim_pin_v1: transfers on the buses and edges of the pins,
   told while the run is traced and by an MCU alone at all times. */
#define SWEEPERSIM_READ_PINS 6u
typedef struct {
    uint64_t ns;      /* 0 while the time of `tick` is not known */
    uint64_t tick;    /* the motion processor's clock, 72 MHz */
    uint32_t channel; /* an id of the list of channels */
    uint32_t value;   /* the byte, the word or the level */
    uint32_t reply;   /* what came back, or the transfer's second word */
    uint32_t reserved;
} sweepersim_pin_v1;

/* History of sweepersim_console_v1: what the consoles and the engine wrote. A
   line longer than one row goes on in the next rows of its channel. */
#define SWEEPERSIM_READ_CONSOLE 7u
typedef struct {
    uint64_t ns;
    uint32_t channel; /* an id of the list of channels */
    uint16_t length;  /* bytes used */
    uint16_t ends;    /* 1: the line ends after these bytes */
    uint8_t bytes[48];
} sweepersim_console_v1;

/* History of sweepersim_name_v1: the names of the ids that rows give. It holds
   every id of the rows read before, so read it after them. */
#define SWEEPERSIM_READ_NAMES 8u
#define SWEEPERSIM_SIGNAL_NAMES 0u
#define SWEEPERSIM_CHANNEL_NAMES 1u
typedef struct {
    uint32_t list; /* SWEEPERSIM_*_NAMES */
    uint32_t id;
    char name[56]; /* UTF-8, ended by a zero byte */
} sweepersim_name_v1;

/* Latest state, one sweepersim_truth_v1: where the robot truly is. */
#define SWEEPERSIM_READ_TRUTH 9u
typedef struct {
    uint32_t abi, size;  /* 1 and sizeof */
    uint32_t run, epoch; /* the physics worker; how often it put the robot anew */
    uint64_t sequence;   /* physics steps, from 1 */
    uint64_t ticks;      /* virtual time, 1/72000000 s */
    double pose[3];      /* axle middle x, y and heading */
    double z, roll, pitch;
    double scanner[2];   /* the turntable's axis */
    double head, rpm;    /* the beam's bearing from the heading; turns a minute */
    double bin, scanner_z, floor_z;
    uint32_t flags;      /* 1 there is a scanner, 2 it turns */
    uint32_t bins;       /* samples in a turn */
} sweepersim_truth_v1;

/* Latest state, one sweepersim_live_v1: what the firmware is given and what it
   commands. Pairs are left, right; triples x, y, z. A field means something
   only where its flag is set. */
#define SWEEPERSIM_READ_LIVE 10u
#define SWEEPERSIM_LIVE_SCANNER 1u
#define SWEEPERSIM_LIVE_SCANNER_TURNS 2u
#define SWEEPERSIM_LIVE_WALL 4u          /* there is a wall sensor */
#define SWEEPERSIM_LIVE_WALL_VALID 8u
#define SWEEPERSIM_LIVE_IMU 16u
#define SWEEPERSIM_LIVE_WALL_SELECTED 32u
#define SWEEPERSIM_LIVE_CLIFF_ADC 64u
#define SWEEPERSIM_LIVE_LIBRARY 128u     /* the firmware is a library */
#define SWEEPERSIM_LIVE_CLIFF_FIRST 256u /* and three bits on: ranks fitted */
#define SWEEPERSIM_LIVE_DOCK_IR 4096u    /* bits 16, 20, 24: left, top, right */
#define SWEEPERSIM_LIVE_DOCK_POWER 8192u
#define SWEEPERSIM_LIVE_DOCK_SEATED 16384u
#define SWEEPERSIM_LIVE_DOCK_PILOT 32768u
#define SWEEPERSIM_LIVE_DOCK_RATED 268435456u
#define SWEEPERSIM_LIVE_CHARGING 536870912u
typedef struct {
    uint32_t abi, size, run, epoch;
    uint64_t sequence, ticks;  /* as in sweepersim_truth_v1 */
    double velocity[2];        /* axle forward m/s, turn rad/s */
    double rim[2], duty[2];    /* tyre speed m/s, motor duty -1..1 */
    uint64_t pulses[2];        /* encoder edges given to the firmware */
    double travel_mm;          /* the bumper's */
    double pose[3], rpm;
    uint32_t flags, bumper, cliff, wall; /* a bit a side or rank */
    uint16_t cliff_adc[4];     /* front left, right; side left, right */
    int16_t raw_gyro[3], raw_accel[3];   /* the IMU's registers */
    uint32_t imu_hz;
    uint64_t rays;             /* bearings sampled since the last stop */
} sweepersim_live_v1;

/* History of sweepersim_physics_v1: the steps of the physics, 400 a virtual
   second. Body axes: +x forward, +y left, +z up. */
#define SWEEPERSIM_READ_PHYSICS 11u
typedef struct {
    uint32_t abi, size, run, epoch;
    uint64_t sequence, ticks;
    double roll, pitch;
    double accel[3];       /* specific force, m/s2 */
    double yaw_rate;
    double suspension[2], compression[2];  /* m */
    double angle[2], speed[2], rim[2], load[2]; /* rad, rad/s, m/s, N */
    double swivel, roller; /* rad */
    double bumper, cap;    /* m, negative when pressed */
    double head, rpm;
    uint32_t flags;        /* 1 scanner, 2 it turns, 4 and 8 a wheel slips,
        16 a cap, 32 a roller, 64 an MCU alone */
    uint32_t model;        /* the description's sim:profile */
} sweepersim_physics_v1;

/* Latest state of sweepersim_triangle_v1: the soft bodies as they lie. */
#define SWEEPERSIM_READ_SOFT_SKIN 12u
#define SWEEPERSIM_TRIANGLES 32768u /* at most */
typedef struct {
    float kind;
    float corners[9];
} sweepersim_triangle_v1;

/* Latest state of sweepersim_ray_v1: the newest sample of every bearing of the
   scanner, in the order of the bearings; none while it stands. At most
   SWEEPERSIM_SCAN_RAYS. */
#define SWEEPERSIM_READ_SCAN 13u
#define SWEEPERSIM_SCAN_RAYS 4096u
typedef struct {
    uint64_t ns;
    uint32_t bin, reserved;
    double from[2], to[2]; /* where the light left and ended */
    double metres;         /* 0 without an echo */
} sweepersim_ray_v1;

/* Latest state, in bytes: a sweepersim_map_v1 and then width * height pairs of
   bytes, a cell's class (0 unknown, 1 wall, 2 floor, 3 other) and its room (0
   none), row by row from the lowest. The robot's own map, told while the
   "robot_map" command asks for it; at most SWEEPERSIM_MAP_BYTES. */
#define SWEEPERSIM_READ_ROBOT_MAP 14u
#define SWEEPERSIM_MAP_BYTES 2097224u
#define SWEEPERSIM_MAP_OK 0u
#define SWEEPERSIM_MAP_EMPTY 1u      /* no cell is known yet */
#define SWEEPERSIM_MAP_NONE 2u       /* the robot has made none */
#define SWEEPERSIM_MAP_UNREADABLE 3u /* not this time: the rest is as before */
typedef struct {
    uint64_t ns;
    uint32_t status, pose_valid;
    double x, y, yaw;         /* where the robot believes it is, its map's m */
    double left, bottom, cell; /* the first cell's lower left corner; its side */
    uint32_t width, height;
} sweepersim_map_v1;

/* Latest state of sweepersim_point_v1: the path the robot believes it drove, in
   its map's metres; at most SWEEPERSIM_PATH_POINTS. */
#define SWEEPERSIM_READ_ROBOT_PATH 15u
#define SWEEPERSIM_PATH_POINTS 65536u

/* Latest state, one sweepersim_progress_v1. */
#define SWEEPERSIM_READ_PROGRESS 16u
#define SWEEPERSIM_PROGRESS_SPEED 1u   /* speed is known */
#define SWEEPERSIM_PROGRESS_GAP 2u     /* there are two processors' clocks */
#define SWEEPERSIM_PROGRESS_LAGGING 4u /* and they lag */
typedef struct {
    uint64_t ns;
    double wall_s; /* time spent running */
    double speed;  /* virtual seconds in each of the last */
    double gap_ms; /* between the processors' clocks */
    uint32_t flags, reserved;
} sweepersim_progress_v1;

/* Latest state of sweepersim_value_v1: what the engine and the chips count,
   and for SWEEPERSIM_READ_REGISTERS the registers of an MCU alone; at most
   SWEEPERSIM_VALUES. */
#define SWEEPERSIM_READ_COUNTERS 17u
#define SWEEPERSIM_VALUES 256u
typedef struct {
    char name[56]; /* UTF-8, ended by a zero byte */
    uint64_t value;
} sweepersim_value_v1;

/* Latest state, one sweepersim_mcu_v1: a motion processor run on its own. Its
   transfers are SWEEPERSIM_READ_PINS. */
#define SWEEPERSIM_READ_MCU 18u
#define SWEEPERSIM_MCU_READY 1u
#define SWEEPERSIM_MCU_VERSION 2u /* it has answered for its version */
#define SWEEPERSIM_MCU_HALTED 4u
typedef struct {
    uint64_t ns, tick;           /* tick: its own clock, 72 MHz */
    uint64_t replies, imu_bytes, imu_edges;
    uint64_t link_missed, console_missed, resets;
    uint32_t flags, hclk_hz;
    double lamp_pct, lamps_pct[4]; /* -1 where nothing drives it */
    char why[160]; /* why it halted or refused what was asked */
} sweepersim_mcu_v1;

#define SWEEPERSIM_READ_REGISTERS 19u /* sweepersim_value_v1 */

/* History of sweepersim_report_v1: the motion reports of an MCU alone. */
#define SWEEPERSIM_READ_REPORTS 20u
typedef struct {
    uint64_t ns;
    uint32_t ms, reserved; /* its own millisecond */
    int32_t wheels[2];
    double accel[3], gyro[3], attitude[4]; /* m/s2, rad/s, x y z w */
    double filtered_counts;
} sweepersim_report_v1;

/* Latest state, one sweepersim_derived_v1: what the run adds up to. */
#define SWEEPERSIM_READ_DERIVED 21u
typedef struct {
    uint64_t ns;
    double distance_m, speed_m_s, top_speed_m_s, stationary_s;
    double slip_s;                   /* a drive wheel slipped */
    double covered_m2, reachable_m2; /* floor under the body */
    double dock_m, dock_rad;         /* from seated; -1 without a station */
} sweepersim_derived_v1;

/* Fill rows with up to capacity rows of `kind` (for the text, bytes) from the
   cursor `after`, and store the next cursor or the revision in *next, as
   above. Returns how many rows, -1 for invalid arguments, a cursor no read has
   given or a buffer too small for a latest state, -2 if the engine panicked.
   Only the text waits. */
int32_t sweepersim_read_v1(sweepersim_session *session, uint32_t kind, uint64_t after,
    void *rows, uint32_t capacity, uint64_t *next);

/* End the session and free it. NULL does nothing. */
void sweepersim_close_v1(sweepersim_session *session);

#ifdef __cplusplus
}
#endif
#endif
