/* SPDX-License-Identifier: Apache-2.0 */
/* The layouts of session.h as a C compiler sees them: each has the size the
   engine gives it, and needs no more than 8-byte alignment. */
#include "../src/abi/session.h"
#include <stddef.h>

#define LAYOUT(type, bytes) \
    _Static_assert(sizeof(type) == (bytes) && _Alignof(type) <= 8, #type)
#define AT(type, field, offset) _Static_assert(offsetof(type, field) == (offset), #type "." #field)

LAYOUT(sweepersim_pose_v1, 32);
LAYOUT(sweepersim_point_v1, 16);
LAYOUT(sweepersim_signal_v1, 24);
LAYOUT(sweepersim_mark_v1, 24);
LAYOUT(sweepersim_pin_v1, 32);
LAYOUT(sweepersim_console_v1, 64);
LAYOUT(sweepersim_name_v1, 64);
LAYOUT(sweepersim_truth_v1, 128);
LAYOUT(sweepersim_live_v1, 168);
LAYOUT(sweepersim_physics_v1, 216);
LAYOUT(sweepersim_triangle_v1, 40);
LAYOUT(sweepersim_ray_v1, 176);
LAYOUT(sweepersim_cloud_point_v1, 16);
LAYOUT(sweepersim_map_v1, 160);
LAYOUT(sweepersim_room_v1, 16);
LAYOUT(sweepersim_progress_v1, 40);
LAYOUT(sweepersim_value_v1, 64);
LAYOUT(sweepersim_mcu_v1, 448);
LAYOUT(sweepersim_report_v1, 112);
LAYOUT(sweepersim_derived_v1, 80);

AT(sweepersim_pin_v1, channel, 16);
AT(sweepersim_console_v1, bytes, 16);
AT(sweepersim_truth_v1, pose, 16);
AT(sweepersim_truth_v1, flags, 120);
AT(sweepersim_live_v1, pulses, 64);
AT(sweepersim_live_v1, flags, 120);
AT(sweepersim_live_v1, cliff_adc, 136);
AT(sweepersim_live_v1, rays, 160);
AT(sweepersim_physics_v1, flags, 208);
AT(sweepersim_map_v1, left, 40);
AT(sweepersim_map_v1, angle, 88);
AT(sweepersim_ray_v1, preview, 12);
AT(sweepersim_ray_v1, to, 40);
AT(sweepersim_ray_v1, turns, 72);
AT(sweepersim_ray_v1, path, 80);
AT(sweepersim_cloud_point_v1, kind, 12);
AT(sweepersim_mcu_v1, lamp_pct, 80);
AT(sweepersim_mcu_v1, pose, 120);
AT(sweepersim_mcu_v1, why, 288);
AT(sweepersim_pin_v1, tick_hz, 28);
AT(sweepersim_mcu_v1, tick_hz, 72);
_Static_assert(SWEEPERSIM_MARK_LOSS == 9u, "the marks");

_Static_assert(SWEEPERSIM_MAP_BYTES == sizeof(sweepersim_map_v1) + 2u * 1024u * 1024u + 31u * sizeof(sweepersim_room_v1), "a whole map");

_Static_assert(SWEEPERSIM_TRIANGLES == 32768u && SWEEPERSIM_TRAIL_POINTS == 16384u, "the longest states");

/* Every kind, numbered from 1 without a gap. */
const uint32_t session_layout_kinds[] = {
    SWEEPERSIM_READ_POSES, SWEEPERSIM_READ_TRAIL, SWEEPERSIM_READ_SIGNALS,
    SWEEPERSIM_READ_MARKS, SWEEPERSIM_READ_PINS, SWEEPERSIM_READ_CONSOLE, SWEEPERSIM_READ_NAMES,
    SWEEPERSIM_READ_TRUTH, SWEEPERSIM_READ_LIVE, SWEEPERSIM_READ_PHYSICS, SWEEPERSIM_READ_SOFT_SKIN,
    SWEEPERSIM_READ_SCAN, SWEEPERSIM_READ_ROBOT_MAP, SWEEPERSIM_READ_ROBOT_PATH, SWEEPERSIM_READ_PROGRESS,
    SWEEPERSIM_READ_COUNTERS, SWEEPERSIM_READ_MCU, SWEEPERSIM_READ_REGISTERS, SWEEPERSIM_READ_REPORTS,
    SWEEPERSIM_READ_DERIVED, SWEEPERSIM_READ_CLOUD,
};
_Static_assert(SWEEPERSIM_CLOUD_POINTS == 4194304u && SWEEPERSIM_CLOUD_BATCH == 65536u, "the cloud");
