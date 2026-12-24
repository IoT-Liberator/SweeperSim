/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_NATIVE_OPTIONS_V1_H
#define SWEEPERSIM_NATIVE_OPTIONS_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Optional, per sweepersim_native_create_v1 session, before the synchronous run.
   power: 0 = board TLM1, 1 = board TLM2 with power, 2 = inherit the launch
   setting SWEEPERSIM_TELEMETRY_POWER (enabled iff "1"). Firmware sessions remain TLM1.
   worker_utf8: optional NUL-terminated UTF-8 executable path, copied on
   success. NULL retains default lookup via SWEEPERSIM_UNICORN_WORKER or sibling.
   Resolution and opening happen only when the board runs.
   The last successful call replaces both choices. With no call, both are
   inherited. This neither opens a recording nor changes its destination.
   Continue to pass the already-open file to sweepersim_native_record_v1 (Unix)
   or sweepersim_native_record_handle_v1 (Windows).
   Status: 0 success, 1 invalid argument, 2 already started, 3 closed,
   -1 panic. Failure does not alter the previous options. */
int32_t sweepersim_native_run_options_v1(void *ctx,uint32_t power,const char *worker_utf8);

/* Optional Emulated board override per processor before sweepersim_native_run_oem_v1.
   role 1 = the MCU, 2 = the Linux processor. kind 0 and NULL reset that role to inherited
   run arguments. kind 1 = custom flash image or Linux kernel. kind 2 =
   trusted register library (sweepersim_registers.h), not a firmware library.
   For kinds 1 and 2, path_utf8 is NUL terminated and copied. Like run_options
   this setter never opens files. Status codes are the same as above.
   A replaced MCU ignores firmware. A replaced AP ignores kernel. An AP
   library also ignores root, unicorn_lib, shim_dir and worker and requires
   auto_clean = 0. Ignored run arguments may be NULL. A custom kernel still
   needs root and emulator dependencies. Set each role independently.
   Explicit overrides are incompatible with run_firmware and run_bench. */
int32_t sweepersim_native_processor_v1(void *ctx,uint32_t role,uint32_t kind,const char *path_utf8);

/* Explicit SDF of the emulated board and of the MCU bench, per session. A NUL-terminated UTF-8 robot ID or SDF
   path is resolved immediately. NULL restores the first robot of the registry.
   Only a robot whose board is emulated is accepted, else 1. A custom SDF keeps
   its own parameters.
   Selection does not mutate other sessions or firmware sessions. */
int32_t sweepersim_native_board_robot_v1(void *ctx,const char *model_utf8);
/* The robots: every built-in one, then those of extra_json (a JSON array of
   description paths, or NULL). examples_json is a JSON array of the firmware
   libraries the caller brings, or NULL. out receives
   {"version":1,"robots":[...]} once.
   A robot: name, sdf, geometry, profile, libraries_only (why it takes no
   emulated processor, or null), processors, choices and offered:
   an object from slot to the library of examples_json that the robot is
   offered first, each library saying itself what it is for.
   A processor slot: slot, role (navigation, motion or both), chip, core and
   linux (each null where unknown), and images: the forms its image comes in,
   each with files (flash, boot_directory, kernel, flash_image; the first is
   needed), warning (or null) and map_saving. A choice is one permitted set:
   an object from slot to image, register_library or firmware_library. A set
   that leaves the navigation slot out runs the MCU alone, on the bench.
   Returns 0, or 1 with the reason passed to out. */
int32_t sweepersim_catalog_v1(const char *extra_json, const char *examples_json,
    void (*out)(void *user, const uint8_t *bytes, size_t len), void *user);
/* A flash image that the emulated Linux boots in place of its boot directory,
   opened read-write as it is. NULL restores the directory. */
int32_t sweepersim_native_board_flash_v1(void *ctx,const char *image_utf8);

/* "Map saving" for this session's sweepersim_native_run_oem_v1: 0 off (default),
   1 on. On places the phone app's one-digit setting file on the emulated data
   partition before the robot's services start. A local AP library ignores it. */
int32_t sweepersim_native_board_map_saving_v1(void *ctx,uint32_t on);

#ifdef __cplusplus
}
#endif
#endif
