#ifndef SWEEPERSIM_SIL_V1_H
#define SWEEPERSIM_SIL_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Software-in-the-loop controller, ABI v1. One library per processor slot
   (the same file may serve both). The host calls step once per 1 ms of
   virtual time. Never write to stdout, unwind, or keep the pointers.
   The full contract: docs/firmware-interface.md. */
enum { SWEEPERSIM_SIL_V1_ABI=1 };
enum { SWEEPERSIM_SIL_MCU=1, SWEEPERSIM_SIL_NAVIGATION=2, SWEEPERSIM_SIL_DIRECT=3 };
/* Actuation.flags */
enum { SWEEPERSIM_SIL_DUTY=1, SWEEPERSIM_SIL_VELOCITY=2 };

typedef struct {
    uint64_t tick;      /* 72 MHz board ticks when the sample was taken */
    uint32_t bin;       /* bearing slot of the turret, 0..bins-1 (S50: 360) */
    uint32_t reserved;
    double metres;      /* 0: nothing returned light */
    double angle;       /* radians from straight ahead, counterclockwise */
} SweeperSimSilRay;

typedef struct {
    uint32_t abi, size;
    uint64_t tick;          /* 72 MHz board ticks at the start of this step */
    double dt;              /* seconds, 0.001 */
    uint64_t pulses[2];     /* cumulative encoder pulses, left and right */
    double wheels[2];       /* measured rim speed, m/s */
    double accel[3];        /* m/s^2 */
    double gyro[3];         /* rad/s, [2] is yaw rate */
    int16_t raw_gyro[3];
    int16_t raw_accel[3];
    uint32_t bumper;        /* bit 0 left, bit 1 right */
    uint32_t cliff;         /* one bit per floor sensor */
    uint32_t keys;          /* bit 0 Start, bit 1 Dock, bit 2 Spot */
    uint32_t lds_bumper;    /* turret cap pressed */
    uint32_t ray_count, reserved;
    SweeperSimSilRay rays[8]; /* rays acquired during the previous step */
} SweeperSimSilSensors;

typedef struct {
    uint32_t abi, size;     /* leave as the host set them */
    uint32_t flags, reserved;
    double duty[2];         /* left, right, -1..1, with SWEEPERSIM_SIL_DUTY */
    double linear, angular; /* m/s, rad/s, with SWEEPERSIM_SIL_VELOCITY */
} SweeperSimSilActuation;

/* create returns a private context, or NULL for an unsupported pair. */
void *s50_sil_v1_create(uint32_t abi, uint32_t role);
/* 0 on success; anything else ends the run. result arrives zeroed. */
int32_t s50_sil_v1_step(void *ctx, const SweeperSimSilSensors *sensors,
                        const SweeperSimSilActuation *request,
                        SweeperSimSilActuation *result);
void s50_sil_v1_destroy(void *ctx);

/* Optional board I/O extension, version 1. Export s50_sil_io_v1_step as
   well and the host calls it instead of s50_sil_v1_step; create and destroy
   stay. It carries what the S50 microcontroller has at its pins. */
enum { SWEEPERSIM_SIL_IO_ABI=1 };
/* SweeperSimSilBoard.flags */
enum { SWEEPERSIM_SIL_BATTERY=1, SWEEPERSIM_SIL_DOCK_PRESENT=2,
       SWEEPERSIM_SIL_DOCK_PILOT=4, SWEEPERSIM_SIL_CHARGE_GATE=8,
       SWEEPERSIM_SIL_CHARGING=16, SWEEPERSIM_SIL_BATTERY_CUT=32,
       SWEEPERSIM_SIL_BIN_REMOVED=64, SWEEPERSIM_SIL_CAP_PRESSED=128,
       SWEEPERSIM_SIL_WHEEL_DROP_LEFT=256, SWEEPERSIM_SIL_WHEEL_DROP_RIGHT=512 };
/* SweeperSimSilBoard.flags of a robot with one application processor: what is
   not modelled for it. The values behind a set bit are zero and mean
   nothing. No battery is a clear SWEEPERSIM_SIL_BATTERY. Never set for the S50. */
enum { SWEEPERSIM_SIL_NO_CLIFF_ADC=1<<16, SWEEPERSIM_SIL_NO_WALL_ADC=1<<17,
       SWEEPERSIM_SIL_NO_DOCK_IR=1<<18, SWEEPERSIM_SIL_NO_CURRENTS=1<<19,
       SWEEPERSIM_SIL_NO_FAN_TACH=1<<20, SWEEPERSIM_SIL_NO_BIN_SWITCH=1<<21,
       SWEEPERSIM_SIL_NO_CAP_SWITCH=1<<22, SWEEPERSIM_SIL_NO_SCANNER_MOTOR=1<<23 };
/* SweeperSimSilOutputs.flags */
enum { SWEEPERSIM_SIL_CHARGE_ENABLE=1 };

typedef struct {
    uint64_t tick;          /* 72 MHz board ticks */
    uint32_t receiver;      /* 0 front left, 1 top, 2 front right */
    uint32_t level;         /* 0 while the carrier is received */
} SweeperSimSilIrEdge;

typedef struct {
    uint32_t abi, size;
    uint64_t tick;
    uint32_t flags;
    uint32_t ir_levels;         /* bit i: level of receiver pin i, 1 idle */
    uint16_t cliff_adc[4];      /* left front, right front, left side, right side */
    uint16_t wall_adc;
    uint16_t battery_adc[3];    /* voltage, current, thermistor */
    double battery_v;
    double battery_a;           /* positive while charging */
    double battery_c;
    double battery_soc;         /* simulator convenience, no pin carries it */
    double adapter_v, adapter_a;
    double wheel_current_a[2];
    uint32_t fan_tach_hz;
    uint32_t edge_count;
    SweeperSimSilIrEdge ir_edges[8]; /* edges of the previous step */
} SweeperSimSilBoard;

typedef struct {
    uint32_t abi, size;     /* leave as the host set them */
    uint32_t flags, reserved;
    double main_brush, side_brush;  /* -1..1 */
    double fan;                     /* 0..1 */
    double scanner;                 /* 0..1, read from the AP slot */
    double charge_current_a;        /* with SWEEPERSIM_SIL_CHARGE_ENABLE */
    double led[4];                  /* 0..1 */
} SweeperSimSilOutputs;

/* requested: the application processor's outputs when ctx is the MCU,
   otherwise zero. outputs arrives zeroed with its header set. */
int32_t s50_sil_io_v1_step(void *ctx, const SweeperSimSilSensors *sensors,
                           const SweeperSimSilBoard *board,
                           const SweeperSimSilActuation *request,
                           const SweeperSimSilOutputs *requested,
                           SweeperSimSilActuation *result,
                           SweeperSimSilOutputs *outputs);

/* ── Version 2 ─────────────────────────────────────────────────────────
   Beside v1: a library that exports sweepersim_sil_v2_create is driven through
   these functions, any other through the ones above. It adds the robot's
   figures at create, the framed link between the processors and persistent
   storage. The structs above are reused. */
enum { SWEEPERSIM_SIL_ABI=2 };
/* Config.flags and Input.flags */
enum { SWEEPERSIM_SIL_STRICT=1, SWEEPERSIM_SIL_LINK=2,
       SWEEPERSIM_SIL_BOARD=4 /* Input only: board holds your pins */ };
enum { SWEEPERSIM_SIL_PAYLOAD=240, SWEEPERSIM_SIL_FRAMES=4,
       SWEEPERSIM_SIL_IN_FLIGHT=64, SWEEPERSIM_SIL_STORAGE=65536 };

/* Body frame: origin at the middle of the wheel axle, +X forward, +Y left. */
typedef struct {
    uint32_t abi, size;
    uint32_t role;          /* 1 MCU, 2 navigation, 3 direct AP */
    uint32_t flags;
    char model[64];         /* ends in a zero byte */
    double track_m, wheel_radius_m, body_radius_m;
    double shell_x_m;       /* shell centre ahead of the axle */
    double pulses_per_turn;
    double lidar_pose[3];   /* x, y, yaw */
    double lidar_lens_offset_m, lidar_lens_angle_rad;
    double lidar_range_m, lidar_turns_per_s;
    double cliff_pose[8][3];    /* x, y, z (0), in the order of the cliff bits */
    uint32_t cliff_count, lidar_bins, max_rays, payload_max;
    uint32_t frames_per_step, link_baud;
    uint64_t seed;
} SweeperSimSilConfig;

typedef struct {
    uint32_t seq;           /* yours; the host never changes it */
    uint16_t len, flags;    /* flags: 0 */
    uint64_t sent_tick;     /* set by the host */
    uint8_t data[240];
} SweeperSimSilFrame;

typedef struct {
    uint32_t abi, size, flags;
    uint32_t rx_count, tx_free, rx_waiting;
    SweeperSimSilSensors sensors;
    SweeperSimSilBoard board;         /* all zero without SWEEPERSIM_SIL_BOARD */
    SweeperSimSilActuation request;
    SweeperSimSilOutputs requested;
    SweeperSimSilFrame rx[4];       /* arrived for this step */
} SweeperSimSilInput;

typedef struct {
    uint32_t abi, size;     /* leave as the host set them */
    uint32_t tx_count, reserved;
    SweeperSimSilActuation result;
    SweeperSimSilOutputs outputs;
    SweeperSimSilFrame tx[4];       /* to send */
} SweeperSimSilOutput;

void *sweepersim_sil_v2_create(const SweeperSimSilConfig *config);
/* out arrives zeroed with its headers set. 0 on success. */
int32_t sweepersim_sil_v2_step(void *ctx, const SweeperSimSilInput *in, SweeperSimSilOutput *out);
void sweepersim_sil_v2_destroy(void *ctx);
/* Optional. Called once after create. bytes holds what the previous session of
   this slot left (zeros at first) and stays valid until destroy returns; write
   it whenever you like. This one pointer you may keep. */
int32_t sweepersim_sil_v2_storage(void *ctx, uint8_t *bytes, uint32_t len);

#ifdef __cplusplus
}
#endif
#endif
