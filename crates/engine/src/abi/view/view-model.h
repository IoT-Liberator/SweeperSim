/* SPDX-License-Identifier: Apache-2.0 */
/* The model of a robot as an app draws it. */
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* `description` is the path of a robot.sdf. `output` is called first with a
 * JSON text: {"profile", "radius", "height" (mm), "rpm": [main, side],
 * "meshes": [{"folder": path} | {"made": manifest}]}, the robot first and its
 * station second. Then once per made mesh, in order, with its mesh.bin.
 * The formats are those of robots/README.md. Returns 0; 1 after handing over
 * why there is no model.
 */
int32_t sweepersim_native_view_model_v1(const char *description,
    void (*output)(void *user, const uint8_t *bytes, size_t count), void *user);
#ifdef __cplusplus
}
#endif
