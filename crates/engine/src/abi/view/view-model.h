/* SPDX-License-Identifier: Apache-2.0 */
/* The model of a robot as an app draws it. */
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* `description` is the path of a robot.sdf, `station` that of the station of
 * the scene (its dockFile) or NULL. `output` is called first with a
 * JSON text: {"profile", "radius", "height" (mm), "rpm": [main, side],
 * "fitted": the ids of the removable parts that are on when a run starts,
 * "fault": text or null, "meshes": [...]}, the robot's mesh first and its
 * station's second. A mesh is the fields of scene.json (robots/README.md),
 * checked, and "textures": the file names. Then for each mesh, in order: its
 * vertices followed by its indices, and the file of each texture in the order
 * of its names. A mesh file that cannot be drawn is not an error: the mesh is
 * made from the collision shapes, and "fault" says why. A station without a
 * drawing is made from its shapes: the robot's own, else `station`'s. Returns 0; 1 after handing over why there is no model.
 */
int32_t sweepersim_native_view_model_v1(const char *description, const char *station,
    void (*output)(void *user, const uint8_t *bytes, size_t count), void *user);

/* A scene's drawing in the mesh format of a robot (docs/scene-format.md):
 * `path` is its directory or its scene.json. `output` is called with the JSON
 * text of one mesh, then its vertices followed by its indices, then the file of
 * each texture. Returns 0; 1 after handing over why there is no drawing.
 */
int32_t sweepersim_native_view_drawing_v1(const char *path,
    void (*output)(void *user, const uint8_t *bytes, size_t count), void *user);
#ifdef __cplusplus
}
#endif
