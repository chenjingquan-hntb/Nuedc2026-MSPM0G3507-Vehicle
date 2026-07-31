#ifndef ROCKER_KINEMATICS_H
#define ROCKER_KINEMATICS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Clamp a requested pipe angle to the mechanically configured range [rad]. */
float RockerKinematics_ClampPipeAngleRad(float pipe_angle_rad);

/** Convert a pipe-angle target to motor angle relative to software zero [deg]. */
float RockerKinematics_PipeAngleToMotorDeg(float pipe_angle_rad);

/** Convert a pipe-angle target to a wrapped QD4310 target angle [mrad]. */
uint16_t RockerKinematics_PipeAngleToMotorMilliRad(
    float pipe_angle_rad);

/**
 * Convert vehicle-forward linear acceleration to the pipe angle that balances
 * the ball against the accelerating-frame inertial force [rad].
 */
float RockerKinematics_ForwardAccelToBallCompensationRad(
    float forward_accel_mps2);

#ifdef __cplusplus
}
#endif

#endif /* ROCKER_KINEMATICS_H */
