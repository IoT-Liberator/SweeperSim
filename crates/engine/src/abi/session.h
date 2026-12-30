/* SPDX-License-Identifier: Apache-2.0 */
/* The C interface a program runs a robot through.

   catalog, open and command take text as NUL-terminated UTF-8, answer through
   a `write` callback, which borrows the bytes for the call and must not
   unwind, and return a status: 0 success; 1 refused or failed, and `write` has
   had the sentence to show; -1 the engine panicked, and `write` has had a
   sentence too. wait and read return what their own comments say.

   Ownership and threads: open makes a session that the caller owns until
   close. command may be called from any thread, one call at a time, but for
   "stop", which may also come while another command is in progress: it ends a
   "start" that a library or a worker never answers. wait and read are called
   from one thread of their own, also while a command is in progress. open,
   command, wait and close may wait for the run, so never call them on a thread
   that draws or answers input; read does not wait. close only when no other
   call is in progress: the "stop" command ends a wait.

   An app lists the robots (catalog), opens a session for one, commands "start"
   and then "resume", draws what it reads, and commands "stop" before close.

   What an app draws comes in two shapes.
   Histories are rows in order of time. A reader passes its cursor, 0 at first
   and then the value the last read stored in *next; each kind has a cursor of
   its own. A run waits for no reader: the oldest rows go, and *next - after -
   rows returned is how many went, or more, when the reader lags.
   Latest states are one row, a set of rows or one block of bytes, with a
   revision. A reader passes the revision it has, 0 at first. *next is the
   current one: when it differs from `after` the whole state is in the buffer,
   as many rows as returned, none included; while it is the same, nothing is
   written and 0 is returned.
   Ids in rows are indices into the lists of names of SWEEPERSIM_READ_NAMES.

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
   emulated processor, or null), board_names (the names of the board's ports,
   buses, timers and clock by the word the views ask for them; of its motion
   chip also mcu_core, mcu_flash_kib and mcu_ram_kib, as text, absent where
   the board names no such chip; {} where its wiring is not described), buttons (the panel keys it has, of start,
   dock and spot), keys_on_robot (those keys stand on the robot itself),
   commands (those of the phone app that a run of its flash
   image takes: [{"id", "title": key in the string table}]), library_robot_map (a run of firmware libraries tells the
   robot's own map and path), removable (the parts a hand can take off it: id of bin,
   cloth or tank; fitted, when a run starts; and libraries, whether a
   firmware library is told of it), processors, choices and offered:
   an object from slot to the library of examples_json that the robot is
   offered first, each library saying itself what it is for.
   geometry, in metres and radians of the model frame: radius, height,
   bumper_coverage, bumper_trigger, wheels (left, right), rangers, lidar
   (position, turret_radius, samples in a turn), imu, dock_receivers,
   main_brush (null without one, or under an attached mop that covers it:
   position, width, rpm), side_brushes (position, sweep_radius, rpm_normal,
   rpm_wall_follow) and drive_limits ([m/s, rad/s], or null).
   A processor's number, where a row gives one, is 1 + its place in its
   robot's "processors"; 0 where no processor is meant. The names of channels
   begin with the processor's slot.
   A processor slot: slot, role (navigation, motion or both), chip, core and
   linux (each null where unknown), and images: the forms its image comes in,
   each with files (flash, boot_directory, kernel, flash_image; the first is
   needed), warning (or null), map_saving, robot_map (a run tells the robot's
   own map and path) and console_input (its Linux console takes what is
   typed). A choice is one permitted set:
   an object from slot to image, register_library or firmware_library. A set
   that leaves the navigation slot out runs the MCU alone, on the bench. */
int32_t sweepersim_catalog_v1(const char *extra_json, const char *examples_json,
    sweepersim_write out, void *user);

/* Make a session from config_json and validate it, without starting it. On
   success *session is the new session and `refusal` is called with no bytes;
   otherwise *session is NULL.
   A key that is not listed here or for a command, a value of another type and
   one out of range are refused, and `refusal` names the key; a member that is
   null counts as not there.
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
     "end_ns": virtual time at which the run ends, above 0 (optional),
     "signal_interval_ms": interval of samples, at least 1 (optional),
     "record_power": true records the electrical channels of an emulated
                     board too (optional),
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
                                hold_ms from 1 to 3600000, 250 if not given
     {"input": {"command": {"id": "clean", "values": {}}}}
                                a command of the robot's phone app, one of the
                                reply's "commands"; none takes a value yet
     {"input": {"drive": [m_per_s, rad_per_s]}}
     {"input": {"place": [x_m, y_m, yaw_rad]}}
     {"input": {"console": "bytes for the Linux console, in hexadecimal"}}
     {"input": {"part": {"id": "bin"|"cloth"|"tank", "fitted": bool}}}
                                put a part on the robot or take it off
     {"trace": bool}            tell the MCU's transfers
     {"robot_map": seconds | null}   how often the robot's own map is told
     "info"                     also wakes a waiting wait, so that its thread
                                reads what it has since been asked for
     "stop"                     end the run and close its files
   The reply is {"state": "created"|"paused"|"running"|"stopped"|"failed",
   "robot": name, "ns": virtual time reached, "error": sentence or null,
   "commands": [{"id", "title": key in the string table}],
   "pace": the run takes a speed while it runs, "step": it can be stepped,
   "mcu_console": the channel of the run's MCU console, or null}.
   "error" says why the run failed, or, in the reply to "stop" and after, why
   its recording is not whole. An MCU alone whose chip stops on a fault does
   not fail: it pauses, and sweepersim_mcu_v1 says why. */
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
   radians counterclockwise, unless a row says otherwise. Fields named
   reserved are 0. The capacity of a read counts rows, or bytes for the robot's
   map. */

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
   the list SWEEPERSIM_SIGNAL_NAMES. */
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
    kernel panic, 2 watchdog reset, 3 reset; value: the processor's number; the
    console channel "engine" says why */
#define SWEEPERSIM_MARK_INPUT 8u /* an input took effect; id: which of the
    inputs given to the run, counted from 1 */
#define SWEEPERSIM_MARK_LOSS 9u /* events were lost; value: how many; id: 0
    by their producer, 1 by the engine's record, 2 by a reader */
typedef struct {
    uint64_t ns;
    uint32_t kind;
    uint32_t id;
    double value;
} sweepersim_mark_v1;

/* History of sweepersim_pin_v1: transfers on the buses and edges of the pins,
   told while the run is traced and by an MCU alone at all times. `channel` is
   an id of the list SWEEPERSIM_CHANNEL_NAMES. A channel's name is the slot of
   a processor, a dot and one of these, or one of these alone, and says how
   value and reply read (reply is 0 where nothing is said):
     usart1.tx, usart2.tx, usart2.rx, uart0.tx, uart0.rx
                          value: the byte
     spi2                 value: the word sent; reply: the word received
     imu.drdy             value: the pin's level, 0 or 1
     encoder.left, encoder.right
                          value: the pin's level, 0 or 1
     panel.keys           value: the keys held, a bit each: 1 start, 2 dock,
                          4 spot
     bumpers              value: the switches closed, a bit each: 1 left,
                          2 right
     scanner              a burst of the scanner's bytes handed to Linux;
                          value: the first byte; reply: how many
     two_wire             a two-wire bus step; value: the controller's status;
                          reply: its data register
     supply               a supply switched; value: its number; reply: its
                          millivolts, 0 for off */
#define SWEEPERSIM_READ_PINS 6u
typedef struct {
    uint64_t ns;      /* 0 for what happened before the start */
    uint64_t tick;    /* the motion processor's clock */
    uint32_t channel;
    uint32_t value;
    uint32_t reply;
    uint32_t tick_hz; /* ticks in a second */
} sweepersim_pin_v1;

/* History of sweepersim_console_v1: what the consoles and the engine wrote. A
   line longer than one row goes on in the next rows of its channel. The
   channel "engine" is what the engine itself says. */
#define SWEEPERSIM_READ_CONSOLE 7u
typedef struct {
    uint64_t ns;
    uint32_t channel; /* an id of the list SWEEPERSIM_CHANNEL_NAMES */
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
    uint64_t ns;
    uint64_t sequence;   /* physics steps, from 1 */
    double pose[3];      /* axle middle x, y and heading */
    double z, roll, pitch;
    double scanner[2];   /* the turntable's axis */
    double head, rpm;    /* the beam's bearing from the heading; turns a minute */
    double bin;          /* the sample the beam is at, fractions included */
    double scanner_z;    /* the height of the beam's plane at the turntable */
    double floor_z;      /* the floor's height where the robot started */
    uint32_t flags;      /* 1 there is a scanner, 2 it turns */
    uint32_t bins;       /* samples in a turn */
} sweepersim_truth_v1;

/* Latest state, one sweepersim_live_v1: what the firmware is given and what it
   commands. Pairs are left, right; triples x, y, z. A field means something
   only where its flag is set, for the fields a flag names. */
#define SWEEPERSIM_READ_LIVE 10u
#define SWEEPERSIM_LIVE_SCANNER 1u       /* rpm */
#define SWEEPERSIM_LIVE_SCANNER_TURNS 2u
#define SWEEPERSIM_LIVE_WALL 4u          /* there is a wall sensor */
#define SWEEPERSIM_LIVE_WALL_VALID 8u    /* wall */
#define SWEEPERSIM_LIVE_IMU 16u          /* raw_gyro, raw_accel, imu_hz */
#define SWEEPERSIM_LIVE_WALL_SELECTED 32u /* the firmware reads that phase */
#define SWEEPERSIM_LIVE_CLIFF_ADC 64u    /* cliff_adc */
#define SWEEPERSIM_LIVE_LIBRARY 128u     /* the firmware is a library */
#define SWEEPERSIM_LIVE_CLIFF_FIRST 256u /* this and the three bits above it:
    the cliff sensors fitted, in the order of cliff_adc */
#define SWEEPERSIM_LIVE_DOCK_IR 4096u    /* the station's beams are modelled:
    four bits each at 16, 20 and 24 for the left, top and right receiver */
#define SWEEPERSIM_LIVE_DOCK_POWER 8192u /* the four flags of the station */
#define SWEEPERSIM_LIVE_DOCK_SEATED 16384u
#define SWEEPERSIM_LIVE_DOCK_PILOT 32768u /* the pilot voltage is there */
#define SWEEPERSIM_LIVE_DOCK_RATED 268435456u /* the charging voltage is */
#define SWEEPERSIM_LIVE_CHARGING 536870912u
#define SWEEPERSIM_LIVE_NO_STATION 1073741824u /* the station's parts are
    modelled and the scene has none */
typedef struct {
    uint64_t ns;
    uint64_t sequence;         /* physics steps, from 1 */
    double velocity[2];        /* axle forward m/s, turn rad/s */
    double rim[2], duty[2];    /* tyre speed m/s, motor duty -1..1 */
    uint64_t pulses[2];        /* encoder edges given to the firmware */
    double travel_mm;          /* how far the bumper is pushed in */
    double pose[3], rpm;       /* x, y, heading; the scanner's turns a minute */
    uint32_t flags, bumper, cliff, wall; /* bumper: a bit a side that is
        closed; cliff: a bit a sensor without floor; wall: the sensor's phase */
    uint16_t cliff_adc[4];     /* front left, right; side left, right */
    int16_t raw_gyro[3], raw_accel[3];   /* the IMU's registers */
    uint32_t imu_hz;
    uint64_t rays;             /* bearings sampled since the last stop */
} sweepersim_live_v1;

/* History of sweepersim_physics_v1: the steps of the physics, 400 a virtual
   second. Body axes: +x forward, +y left, +z up. */
#define SWEEPERSIM_READ_PHYSICS 11u
typedef struct {
    uint64_t ns;
    uint64_t sequence;     /* physics steps, from 1 */
    double roll, pitch;
    double accel[3];       /* specific force, m/s2 */
    double yaw_rate;       /* rad/s */
    double suspension[2], compression[2];  /* m */
    double angle[2], speed[2], rim[2], load[2]; /* of each drive wheel: rad,
        rad/s, m/s, N */
    double swivel, roller; /* the castor's two angles, rad */
    double bumper, cap;    /* the front shell's and the scanner cap's travel,
        m, negative when pressed */
    double head, rpm;      /* as in sweepersim_truth_v1 */
    uint32_t flags;        /* 1 scanner, 2 it turns, 4 and 8 the left and the
        right wheel slips, 16 there is a cap, 32 a roller, 64 an MCU alone,
        128 and 256 the main and the side brush motor is driven */
    uint32_t model;        /* the catalog's "profile" of the robot, 0 none */
} sweepersim_physics_v1;

/* Latest state of sweepersim_triangle_v1: the soft bodies as they lie. */
#define SWEEPERSIM_READ_SOFT_SKIN 12u
#define SWEEPERSIM_TRIANGLES 32768u /* at most */
#define SWEEPERSIM_SOFT_BAG 1u  /* a bag of pellets */
#define SWEEPERSIM_SOFT_FOAM 2u /* foam, as in upholstery */
typedef struct {
    float kind;       /* SWEEPERSIM_SOFT_* of the body it belongs to */
    float corners[9]; /* x, y, z of three corners, metres of the scene, z up */
} sweepersim_triangle_v1;

/* Latest state of sweepersim_ray_v1: the newest sample of every bearing of the
   scanner, in the order of the bearings; none while its turntable stands, but
   for the preview. At
   most SWEEPERSIM_SCAN_RAYS. */
#define SWEEPERSIM_READ_SCAN 13u
#define SWEEPERSIM_SCAN_RAYS 4096u
typedef struct {
    uint64_t ns;
    uint32_t bin; /* the bearing: which sample of the turn */
    uint32_t preview; /* 1: of the full turn an MCU alone shows while its
                         turntable stands at the start or after a placing */
    double from[3], to[3];  /* x, y and height where the light left and ended;
        without an echo, where something stopped it, if anything did. A plain
        grid scene's beam is level */
    double metres;         /* 0 without an echo */
    uint32_t turns; /* times a pane of glass turned the light, at most 3 */
    uint32_t reserved;
    double path[4][3]; /* with turns: the turning places and, after them, where
                          the light really ended (`to` is where the scanner
                          takes it to have); zero beyond, and without turns */
} sweepersim_ray_v1;

/* Latest state, in bytes: a sweepersim_map_v1, then width * height pairs of
   bytes, a cell's class (0 unknown, 1 wall, 2 floor, 3 other) and its room (0
   none), row by row from the lowest, and then `rooms` sweepersim_room_v1, at
   any alignment. The robot's own map, at most SWEEPERSIM_MAP_BYTES: an
   emulated Linux tells it while the "robot_map" command asks for it, firmware
   libraries as they print it. */
#define SWEEPERSIM_READ_ROBOT_MAP 14u
#define SWEEPERSIM_MAP_BYTES 2097808u
#define SWEEPERSIM_MAP_OK 0u
#define SWEEPERSIM_MAP_EMPTY 1u      /* no cell is known yet */
#define SWEEPERSIM_MAP_NONE 2u       /* the robot has made none */
#define SWEEPERSIM_MAP_UNREADABLE 3u /* not this time: the rest is as before */
typedef struct {
    uint64_t ns;              /* when what is here last changed */
    uint32_t status, pose_valid;
    double x, y, yaw;         /* where the robot believes it is, its map's m */
    double left, bottom, cell; /* the first cell's lower left corner; its side */
    uint32_t width, height;
    uint32_t pairs;  /* believed poses paired with true ones */
    uint32_t fitted; /* 1: they give the fit that follows */
    uint32_t rooms, reserved;
    double angle, tx, ty; /* true = rotate(believed, angle) + (tx, ty) */
    double rms, peak;     /* how far the paired poses stay apart, m */
    char why[32];         /* UTF-8, ended by a zero byte: why it is unreadable,
                             or, with any other status, "unplaced": no pose
                             of the map is known, so it gets no fit */
} sweepersim_map_v1;
typedef struct {
    uint32_t id;
    uint32_t column, row; /* a cell of the room near its middle */
    uint32_t cells;
} sweepersim_room_v1;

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
    double wall_s; /* seconds of the computer's clock spent running */
    double speed;  /* virtual seconds for each of those, lately */
    double gap_ms; /* between the two processors' clocks */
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
#define SWEEPERSIM_MCU_READY 1u   /* its firmware listens on its serial port */
#define SWEEPERSIM_MCU_VERSION 2u /* it has answered for its version */
#define SWEEPERSIM_MCU_HALTED 4u
#define SWEEPERSIM_MCU_MOVES 8u   /* it drives a body: what moves is told */
typedef struct {
    uint64_t ns, tick;           /* tick: its own clock, at tick_hz */
    uint64_t replies;            /* to the question for its version */
    uint64_t imu_bytes, imu_edges; /* read from the IMU; its data-ready edges */
    uint64_t link_missed, console_missed; /* bytes sent to a serial port that
        was not listening: the link's, the service console's */
    uint64_t resets;             /* asked for by its firmware */
    uint32_t flags, hclk_hz;     /* hclk_hz: the clock its firmware set */
    uint32_t tick_hz, processor; /* the chip's number */
    double lamp_pct, lamps_pct[4]; /* brightness, percent; -1 where nothing
        drives it */
    double pose[3];      /* where it stands: x, y and heading */
    double command[2];   /* the drive asked of it: m/s, rad/s */
    double duty[2], rim[2];     /* left, right: motor duty -1..1, tyre m/s */
    double accel[3], gyro[3];   /* what its IMU feels: m/s2, rad/s */
    double scanner_rpm;  /* turns a minute; -1 without a scanner */
    uint64_t pulses[2], reports; /* encoder edges given to it; motion reports */
    uint32_t bumper, cliff;      /* a bit a closed switch; a bit a sensor
        without floor */
    int16_t reported[4]; /* the two bytes of the bumper and of the floor report
        it last sent Linux; -1 for none */
    char why[160]; /* UTF-8, ended by a zero byte: why it halted, or why the
        last command was refused; empty after one that succeeded */
} sweepersim_mcu_v1;

#define SWEEPERSIM_READ_REGISTERS 19u /* sweepersim_value_v1 */

/* History of sweepersim_report_v1: the motion reports of an MCU alone. */
#define SWEEPERSIM_READ_REPORTS 20u
typedef struct {
    uint64_t ns;
    uint32_t ms; /* its own millisecond */
    uint32_t processor;    /* the number of the chip that made it */
    int32_t wheels[2];     /* encoder counts, left and right */
    double accel[3], gyro[3], attitude[4]; /* m/s2, rad/s, x y z w */
    double filtered_counts; /* the firmware's filtered mean of the counts */
} sweepersim_report_v1;

/* Latest state, one sweepersim_derived_v1: what the run adds up to since its
   start. Putting the robot somewhere else is no travel. */
#define SWEEPERSIM_READ_DERIVED 21u
typedef struct {
    uint64_t ns;
    double distance_m, speed_m_s, top_speed_m_s, stationary_s;
    double slip_s;                   /* a drive wheel slipped */
    double covered_m2, reachable_m2; /* floor under the body */
    double dock_m, dock_rad;         /* from seated; -1 without a station */
} sweepersim_derived_v1;

/* History of sweepersim_cloud_point_v1: every place the scanner's light came
   back from since the run began, the first echo of each cell of 5 mm; no point
   without an echo, none of the preview's turn. It stays through pauses and
   after the stop, and begins anew with a run. At most SWEEPERSIM_CLOUD_BATCH
   rows a read: read on while a read gives rows. *next - rows returned is
   `after`, unless the cloud began anew: then what the reader holds is dropped,
   and the rows are its first. At most SWEEPERSIM_CLOUD_POINTS points; it is
   full, and takes no more, once the low 32 bits of *next reach that. */
#define SWEEPERSIM_READ_CLOUD 22u
#define SWEEPERSIM_CLOUD_POINTS 4194304u
#define SWEEPERSIM_CLOUD_BATCH 65536u
#define SWEEPERSIM_CLOUD_MIRRORED 1u /* seen by way of a pane of glass */
typedef struct {
    float x, y, z; /* the scene's metres, z up */
    uint32_t kind; /* 0 or SWEEPERSIM_CLOUD_MIRRORED */
} sweepersim_cloud_point_v1;

/* Fill rows with up to capacity rows of `kind` from the
   cursor `after`, and store the next cursor or the revision in *next, as
   above. Returns how many rows (bytes for the map), -1 for
   invalid arguments, an unknown kind, a cursor no read has given or a buffer
   too small for a latest state, -2 if the engine panicked. */
int32_t sweepersim_read_v1(sweepersim_session *session, uint32_t kind, uint64_t after,
    void *rows, uint32_t capacity, uint64_t *next);

/* End the session and free it. NULL does nothing. */
void sweepersim_close_v1(sweepersim_session *session);

/* A firmware library that never finishes loading holds the system's loader, and
   no run can start after it. Then this ends the process with `code` at once,
   without its exit handlers, which would wait for the loader; else it does
   nothing. Call it before the program ends, once the sessions are closed. */
void sweepersim_leave_if_library_stuck_v1(int32_t code);

#ifdef __cplusplus
}
#endif
#endif
