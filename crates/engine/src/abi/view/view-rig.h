/* SPDX-License-Identifier: Apache-2.0 */
/* Additive C ABI. Include the existing 232-byte SweeperSimPhysicsV1 declaration first. */
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum SweeperSimRigBone {
    SweeperSimCase, SweeperSimBumper, SweeperSimCap, SweeperSimScanner, SweeperSimBeam, SweeperSimLeft, SweeperSimRight,
    SweeperSimFork, SweeperSimRoller, SweeperSimMain, SweeperSimSideA, SweeperSimSideB, SweeperSimDock, SweeperSimGround,
    SweeperSimStationGround, SweeperSimIndicator, SweeperSimArmL, SweeperSimArmR, SweeperSimRigBoneCount
};

/* model is the number the run's samples of the robot carry. NULL frame or foreign model => identity for all 18.
 * For preview use a zeroed frame with abi=1, size=232 and model set.
 * live 0/1. Nominal brush RPM and cumulative active times non-negative.
 * pivots[18][3] is XYZ in mm from scene.json, absent entries zero.
 * out[18][16] is column-major M*v, translation in mm at 12..14,
 * or System.Numerics row-major v*M with identical storage.
 * capacity counts matrices. Case includes roll and pitch. Dock, Ground
 * and StationGround are identity. Compose camera/layout after this call.
 * Return 1 to show Beam and Indicator, 0 to hide, -1 for invalid arguments
 * with no writes. For every valid call all 18 matrices are written.
 */
int32_t sweepersim_native_view_rig_v1(
    uint32_t model, const SweeperSimPhysicsV1 *frame, uint32_t live,
    const float *pivots,
    double main_rpm, double side_rpm, double main_seconds, double side_seconds,
    float *out, uint32_t capacity);
#ifdef __cplusplus
}
#endif
