/* SPDX-License-Identifier: Apache-2.0 */
/* The macOS app's run: the session that gui/shared keeps for the Linux and
   Windows apps, behind one handle.

   The handle belongs to the main thread: every function that takes a
   sweepersim_app is called there, none of them waits, and only
   sweepersim_app_poll_v1 takes in what the run has told. A watch and a job are
   the two things that other threads are given.

   LENT MEMORY. sweepersim_app_rows_v1 and sweepersim_app_view_v1 hand out
   pointers into the app's own memory. They hold until the next
   sweepersim_app_poll_v1, sweepersim_app_do_v1 or sweepersim_app_free_v1, and
   no longer: read them inside one closure that calls none of these, copy what
   is to be kept, and ask anew every time.

   Text is NUL-terminated UTF-8. Answers come through a sweepersim_write of
   session.h, which borrows the bytes for the call. A status is 0 done; 1
   refused, and `write` has had the sentence; -1 the app panicked, and `write`
   has had a sentence too. No panic crosses this interface. */
#ifndef SWEEPERSIM_APP_V1_H
#define SWEEPERSIM_APP_V1_H
#include "words.h"
#include "../../crates/engine/src/abi/view/view.h"

typedef struct sweepersim_app sweepersim_app;
typedef struct sweepersim_watch sweepersim_watch;
typedef struct sweepersim_job sweepersim_job;

/* config_json: {"resources": the folder with scenes, robots and Viewer,
   "libraries": the folder of the example libraries, the ARM emulator and its
   shims, "recordings": where runs without a chosen file are recorded, of
   which the newest ten stay, "language": a locale name}. It may also have
   "preferences": the folder where the robot and files last chosen
   (preferences.json) and the saved board paths (board.json) are kept, none
   without it; "robot": what --robot named; "flash" and "boot": the images a
   build of one's own brings. The folders of the first successful call hold for
   the process. On success *app is the handle
   and `refusal` gets no bytes; else *app is NULL.
   It reads the robots and what was remembered: call it off the main thread. */
int32_t sweepersim_app_open_v1(const char *config_json, sweepersim_app **app,
    sweepersim_write refusal, void *user);

/* A run goes on or a session is starting. */
#define SWEEPERSIM_APP_BUSY 1u
#define SWEEPERSIM_APP_STARTING 2u
/* There is a run and it has not ended. */
#define SWEEPERSIM_APP_RUNNING 4u
#define SWEEPERSIM_APP_PAUSED 8u
#define SWEEPERSIM_APP_STOPPING 16u
/* A step is under way. */
#define SWEEPERSIM_APP_STEPPING 32u
/* The MCU alone runs until a reply or an IMU read. */
#define SWEEPERSIM_APP_AWAITING 64u
/* The run is the MCU alone; an emulated board with its Linux side. */
#define SWEEPERSIM_APP_BENCH 128u
#define SWEEPERSIM_APP_BOARD 256u
#define SWEEPERSIM_APP_TAKES_SPEED 512u
#define SWEEPERSIM_APP_TAKES_STEP 1024u
/* gap_ms is told; and the run lags. */
#define SWEEPERSIM_APP_GAP 2048u
#define SWEEPERSIM_APP_LAGGING 4096u
/* "close" was asked and nothing goes on: the files are closed. */
#define SWEEPERSIM_APP_CLOSED 8192u
/* pose is told. */
#define SWEEPERSIM_APP_POSE 16384u

/* The pin channels, numbered 1 to 12 as data/channels.json numbers them; 0 is
   no channel. */
#define SWEEPERSIM_APP_CHANNELS 13u

/* Where the app stands. A revision changes when what it counts does; compare
   it together with `run`, since a new run counts some from the start again. */
typedef struct {
    uint64_t run;           /* counted from 1; 0 while there is none */
    uint32_t flags, reserved;
    uint64_t tick;          /* the MCU's, 72 to the microsecond */
    double speed_asked;     /* times real time */
    double speed_reached;   /* below 0: not told */
    double gap_ms;
    double lamp_pct;        /* below 0: no lamp is driven */
    double pose[3];         /* x, y in metres, heading in radians */
    uint64_t transfers[SWEEPERSIM_APP_CHANNELS]; /* of each channel since the start */
    uint64_t said_revision; /* read "said" */
    uint64_t consoles_revision;
    uint64_t live_revision;
    uint64_t physics_revision; /* the view */
    uint64_t map_revision;  /* the map and the path the robot believes */
    uint64_t scan_revision;
    uint64_t trail_revision;
    uint64_t soft_revision;
    uint64_t cloud_list;    /* another list: drop the points had */
    uint64_t cloud_points;  /* how many it holds */
    uint64_t counters_revision;
    uint64_t registers_revision;
    uint64_t gaps_revision;
    uint64_t samples_lost;  /* physics samples that were lost */
    uint64_t events_lost;   /* other rows that were lost */
} sweepersim_app_state;

/* Take what the run has told and start what waits; fill *state. Never waits.
   Ends every loan. */
void sweepersim_app_poll_v1(sweepersim_app *, sweepersim_app_state *state);

/* One of:
     {"run": scene}  start with the choices applied, in this scene, and
                remember them; refused where a needed file is empty
     {"form": change}  the session screen; see below
     {"start": {"robot", "scene", "flash", "boot", "kernel", "linux_image",
                "linux_library", "map_saving", "cpu", "whole", "mcu", "nav",
                "record", "power"}}   each may be left out; ends what goes on
                                      first. Why a session cannot start comes
                                      later, in "said". For checks, which name
                                      their own files; the app sends "run"
     "play"     run or pause; "stop"; "again" start over; "close" end all and
                write what is remembered; poll until SWEEPERSIM_APP_CLOSED
                before the handle is freed
     {"step": ticks}
     {"speed": place in the speed list of data/controls.json, from 0}
     {"key": "start"|"dock"|"spot"}
     {"command": id of the robot's phone app}
     {"fit": ["bin"|"cloth"|"tank", bool]}
     {"drive": [m_per_s, rad_per_s]}   the MCU alone; a paused one starts
     {"place": [x_m, y_m, yaw_rad]}    the MCU alone; it pauses first
     {"until": "mcu_reply"|"imu_read"} the MCU alone
     {"type": "a line for the Linux console"}
     {"wants": {"transfers", "cloud", "power": bool}}
                what is on screen, so that the run gives it; all false at first
   A change of the form is one of:
     "open"     a new draft of the choices for the next run
     "apply"    the draft becomes them
     {"robot": line}, {"robot_file": path}  the latter after its "read_robot" job
     {"processor": [row, option]}, {"whole_robot": bool},
     {"library_board": bool}, {"map_saving": bool}, {"power": bool}
     {"cpu": line of the CPU engine list}
     {"chip_id": text}  the chip ID field
     "chip_id_looked"  the "chip_id" job has finished
     {"record": path, or empty}
     {"file": [field, path]}, {"back": field}  put its default back
     {"loaded": text}  what the "load" job of the board paths has given
   A field is "robot_library", "mcu_library", "navigation_library",
   "mcu_image", "boot_directory", "kernel" or "linux_image".
   A refusal is of the action or its arguments: what the run refuses comes
   later, in "said". Ends every loan. */
int32_t sweepersim_app_do_v1(sweepersim_app *, const char *action_json,
    sweepersim_write refusal, void *user);

/* Kinds of rows. All are the run's; each layout is that of session.h or
   view.h. */
#define SWEEPERSIM_APP_LIVE 1u      /* one sweepersim_live_v1 */
#define SWEEPERSIM_APP_TRUTH 2u     /* one sweepersim_truth_v1 */
#define SWEEPERSIM_APP_MCU 3u       /* one sweepersim_mcu_v1, of an MCU alone */
#define SWEEPERSIM_APP_REGISTERS 4u /* sweepersim_value_v1 */
#define SWEEPERSIM_APP_COUNTERS 5u  /* sweepersim_value_v1 */
#define SWEEPERSIM_APP_TRAIL 6u     /* sweepersim_point_v1 */
#define SWEEPERSIM_APP_SCAN 7u      /* sweepersim_ray_v1 */
#define SWEEPERSIM_APP_SOFT 8u      /* sweepersim_triangle_v1 */
#define SWEEPERSIM_APP_MAP 9u       /* one sweepersim_map_v1, once one is told */
#define SWEEPERSIM_APP_MAP_CLASSES 10u /* uint8_t a cell, as session.h says */
#define SWEEPERSIM_APP_MAP_ROOMS 11u   /* uint8_t a cell */
#define SWEEPERSIM_APP_ROOMS 12u    /* sweepersim_room_v1 */
#define SWEEPERSIM_APP_PATH 13u     /* sweepersim_point_v1 */
/* sweepersim_cloud_point_v1, in the order seen: as many as lie together from
   `from` on; ask again from there for the rest. A point had does not change
   while cloud_list stays. */
#define SWEEPERSIM_APP_CLOUD 14u
#define SWEEPERSIM_APP_GAPS 15u     /* sweepersim_app_gap */

/* A span of the run's ticks that holds no transfers. */
typedef struct {
    uint64_t from, to; /* to is UINT64_MAX while it goes on */
} sweepersim_app_gap;

/* The rows of `kind` from the index `from` on, and how many in *count; NULL
   and 0 where there are none. LENT until the next poll, do or free. */
const void *sweepersim_app_rows_v1(sweepersim_app *, uint32_t kind,
    uint64_t from, uint32_t *count);

typedef struct {
    uint64_t tick;
    uint32_t channel, reserved;
    uint64_t value, reply; /* as sweepersim_pin_v1 */
} sweepersim_transfer;

/* Copy the newest `capacity` transfers of `channel` up to `tick`, oldest
   first, and return how many; *upto counts all that are kept up to it. */
uint32_t sweepersim_app_transfers_v1(sweepersim_app *, uint32_t channel,
    uint64_t tick, sweepersim_transfer *out, uint32_t capacity, uint64_t *upto);

/* "said": {"phase", "engine" (the status bar's words for a run that says how
   its processor is run, else null), "fault" (empty for none), "log_file", "recording" (paths
   or null), "commands": [{"id", "title"}], "parts": {"motor_controller",
   "mcu_console", "logic_analyzer", "robot_map", "console_input", "keys": [id],
   "keys_on_robot", "removable": [{"id", "fitted", "enabled"}]} or null without
   a run}, as the last poll found it.
   "form": the draft: {"robots": [titles], "robot": line, "gone_robot" and
   "libraries_only": sentence or null, "rows": [{"motion", "title", "options",
   "selected"}], "files": [{"file", "title", "row", "path", "value": what the
   field shows, "warning" and "back": text or null, "directory", "library"}],
   "whole_robot", "map_saving", "library_board": bool or null where it is not
   offered, "cpu": null or {"title", "options", "selected", "help", "refused":
   why an option is not listed, or null}, "board", "bench", "record", "power",
   "refusal": why a run cannot start, or null}.
   "chosen": the choices for the next run: {"robot": as --robot takes it,
   "board": on an emulated board or the bench, "linux": its
   Linux side is emulated, "bench", "local_mcu": the motor controller is a
   library, "motor_controller", "logic_analyzer", "robot_map",
   "console_input", "mcu_file": name or null, "power", "revision": counts the
   choices that differ from the ones before}.
   {"console": {"linux": bool, "after": total}}: {"total": lines ended since the
   start, "lines": those after `after` that are kept, "waiting": the line not
   yet ended, or null}; after 0 for a run not read yet. */
int32_t sweepersim_app_read_v1(sweepersim_app *, const char *what_json,
    sweepersim_write out, void *user);

/* THE WORDS OF A RUN, also read by sweepersim_app_read_v1, as gui/shared
   words them for the Linux and Windows apps: {name: {what the window knows}}.
   "run" is the run the window shows, as sweepersim_app_state numbers it; its
   values are taken from the session, and any other number has none, as before
   the first run. A NULL app has no run either. A value not told is null.

   {"names": {"board": the catalog's board_names, "lidar": bool}}:
     {"channels": {id: {"title", "listed"}}, "peripherals": {id: name},
     "sources": {number: name}}, each name null where the robot has no such
     thing; "listed" is the name in the list of peripherals.
   {"column": {"run", "lidar", "data_ready": the board names the IMU's
     data-ready pin, "imu_bus"}}: {"parts": {part: {"state": "normal"|"alert"|
     "no_signal"|"not_modelled", "text", "detail", "rate"}}, "tiles":
     [{"title", "value", "note", "help", "unavailable"}]}.
   {"joints": {"run", "lidar", "tick": of the physics step}}:
     {"single": [{"label", "value", "right"}], "paired": [...]}.
   {"page": {"name": "chassis"|"motors"|"imu"|"sensors"|"processors"|"power",
     "run", "lidar", "tick": chassis, where the history stands, "sensors":
     [[label, part]], "counters": {name: text}}}: the page's text, a string.
   {"sync": {"bench", "board", "motor", "running", "lagging": bool, "asked",
     "reached", "gap_ms", "seconds", "tick", "led": number, "clock": text,
     "counters": {name: count}}}: the sync chip, the status bar and the
     counters: {"chip": {"marks": [{"name", "mark": "ok", "lagging", "idle" or
     null}], "note", "speed", "offset", "spoken"}, "time", "tick", "mode",
     "modelled", "counted": {name: text}}.
   {"map": {"bench", "told", "running": bool, "status": the engine's, left out
     before it was read, "why", "width", "height", "cell" (m), "walls",
     "rooms", "path", "time" (s), "pairs", "fit": [rms m, peak m, turn rad],
     "pose": [x m, y m]}}: {"state", "line", "summary", "alignment",
     "orientation", "description"}; state is null where there is a map to show,
     orientation where it cannot lie in the scene.

   The MCU's screens, {"card"|"detail"|"latest"|"dump"|"registers": {"run",
   "selection": detail and latest, a channel's or peripheral's id, "running":
   as the window has it, "lidar", "bench", "emulated": from a flash image,
   "motor", "has_board": bool, "board": board_names, "core", "chip",
   "linux_chip", "file", "line": the console's last, "ticks_per_turn",
   "sample_hz", "bumper_trigger"}}:
   "card": {"title", "rows": [[id, name, value]], "registers": [[name, value]]
   or null, "counts": {channel: text}}; "detail": [[name, value]]; "latest":
   [line], newest first; "dump" (the details window's registers) and
   "registers" (all of them): a string. */

/* The advance width of `text` in the font the app writes it in. role: 0 a
   box's title, 1 its second text, 2 a wire's kind, 3 its value, 4 the chip's
   name, 5 what runs on it, 6 a value on it, 7 its last line. */
typedef double (*sweepersim_app_measure)(void *user, const char *text,
    double size, uint32_t role);

/* The MCU's diagram. ask_json: what "card" takes, and "width", "height", its
   size. {"line", "values": [[name, value]], "nodes": [{"id", "left",
   "peripheral", "title", "subtitle", "link", "value", "spoken"}]}; with
   `measure` also "fit": {"side", "chip", "name", "line", "values": [text],
   "phase"} and in each node "fit": {"height", "title", "subtitle", "link",
   "value"}, each text {"lines", "size"} or null. NULL measure: nothing is
   fitted. */
int32_t sweepersim_app_diagram_v1(sweepersim_app *, const char *ask_json,
    sweepersim_app_measure measure, void *measure_user, sweepersim_write out,
    void *user);

/* The run's physics view for the reading functions of view.h (stats, history,
   cursor, brush_time, sweeps); never push, observe, reset, feed or free it.
   NULL without a run. LENT until the next poll, do or free. */
void *sweepersim_app_view_v1(sweepersim_app *);

/* A watch of the true place of whatever run the app has, for a thread that
   draws by itself. It outlives the app and is freed on its own. */
sweepersim_watch *sweepersim_app_watch_v1(sweepersim_app *);
/* Any thread. 1 and the newest true place with its run; 0 without one. */
int32_t sweepersim_watch_truth_v1(const sweepersim_watch *, uint64_t *run,
    sweepersim_truth_v1 *out);
void sweepersim_watch_free_v1(sweepersim_watch *);

/* Work that reads or writes files. One of: an export as CSV, "scan" or
   {"transfers": {"mcu": bool, "linux": bool, "tick": up to here}};
   {"read_robot": path} of a description, before the form chooses it;
   {"board": "present"|"load"|"remove"|{"save": {"scene": path}}}, the saved
   paths. The main thread takes a copy of what it needs; NULL where there is
   nothing to take, as an export without a run, or for another text. */
sweepersim_job *sweepersim_app_job_v1(sweepersim_app *, const char *job_json);
/* Any thread. Writes the text, or why there is none with status 1, and frees
   the job. "present" gives "true" or "false"; "load" gives the text of
   {"loaded"}, with its "scene". */
int32_t sweepersim_job_finish_v1(sweepersim_job *, sweepersim_write out, void *user);

/* Frees the handle. A run that still goes on is told to stop and not waited
   for: "close" and poll first to have its files whole. */
void sweepersim_app_free_v1(sweepersim_app *);
#endif
