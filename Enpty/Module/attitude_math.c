/**
 * @file    attitude_math.c
 * @brief   姿态模块内部四元数数学实现
 * @version 1.0
 * @date    2026-07-10
 */

#include <math.h>
#include <stddef.h>

#include "attitude_math.h"
#include "Module/rocker_kinematics.h"
#include "Config/config_params.h"
#include "Config/config_errors.h"

#define ATTITUDE_MATH_NORM_MIN  0.000001f

int AttitudeMath_NormalizeQuaternion(Attitude_Quaternion_t *quaternion)
{
    float norm;

    if (quaternion == NULL) {
        return ERR_PARAM;
    }
    norm = sqrtf((quaternion->w * quaternion->w)
                 + (quaternion->x * quaternion->x)
                 + (quaternion->y * quaternion->y)
                 + (quaternion->z * quaternion->z));
    if (!isfinite(norm) || (norm < ATTITUDE_MATH_NORM_MIN)) {
        return ERR_FAULT;
    }
    quaternion->w /= norm;
    quaternion->x /= norm;
    quaternion->y /= norm;
    quaternion->z /= norm;
    return ERR_OK;
}

int AttitudeMath_AlignFromAccel(const Attitude_Vector_t *accel_mg,
                                Attitude_Quaternion_t *quaternion)
{
    float roll_rad;
    float pitch_rad;
    float half_roll;
    float half_pitch;
    float horizontal_norm;
    float accel_norm;

    if ((accel_mg == NULL) || (quaternion == NULL)) {
        return ERR_PARAM;
    }
    accel_norm = sqrtf((accel_mg->x * accel_mg->x)
                       + (accel_mg->y * accel_mg->y)
                       + (accel_mg->z * accel_mg->z));
    if (!isfinite(accel_norm) || (accel_norm < ATTITUDE_MATH_NORM_MIN)) {
        return ERR_RANGE;
    }
    horizontal_norm = sqrtf((accel_mg->y * accel_mg->y)
                            + (accel_mg->z * accel_mg->z));
    roll_rad = atan2f(accel_mg->y, accel_mg->z);
    pitch_rad = atan2f(-accel_mg->x, horizontal_norm);
    half_roll = 0.5f * roll_rad;
    half_pitch = 0.5f * pitch_rad;
    quaternion->w = cosf(half_roll) * cosf(half_pitch);
    quaternion->x = sinf(half_roll) * cosf(half_pitch);
    quaternion->y = cosf(half_roll) * sinf(half_pitch);
    quaternion->z = -sinf(half_roll) * sinf(half_pitch);
    return AttitudeMath_NormalizeQuaternion(quaternion);
}

int AttitudeMath_IntegrateQuaternion(Attitude_Quaternion_t *quaternion,
                                     const Attitude_Vector_t *omega_rad_s,
                                     float dt_s)
{
    Attitude_Quaternion_t derivative;

    if ((quaternion == NULL) || (omega_rad_s == NULL)) {
        return ERR_PARAM;
    }
    if (!isfinite(omega_rad_s->x) || !isfinite(omega_rad_s->y)
        || !isfinite(omega_rad_s->z) || !isfinite(dt_s)) {
        return ERR_PARAM;
    }
    if (dt_s <= 0.0f) {
        return ERR_RANGE;
    }
    derivative.w = -0.5f * ((quaternion->x * omega_rad_s->x)
                   + (quaternion->y * omega_rad_s->y)
                   + (quaternion->z * omega_rad_s->z));
    derivative.x = 0.5f * ((quaternion->w * omega_rad_s->x)
                   + (quaternion->y * omega_rad_s->z)
                   - (quaternion->z * omega_rad_s->y));
    derivative.y = 0.5f * ((quaternion->w * omega_rad_s->y)
                   - (quaternion->x * omega_rad_s->z)
                   + (quaternion->z * omega_rad_s->x));
    derivative.z = 0.5f * ((quaternion->w * omega_rad_s->z)
                   + (quaternion->x * omega_rad_s->y)
                   - (quaternion->y * omega_rad_s->x));
    quaternion->w += derivative.w * dt_s;
    quaternion->x += derivative.x * dt_s;
    quaternion->y += derivative.y * dt_s;
    quaternion->z += derivative.z * dt_s;
    return AttitudeMath_NormalizeQuaternion(quaternion);
}

#define ROCKER_PI_F         3.14159265358979323846f
#define ROCKER_RAD2DEG      57.29577951308232f
#define ROCKER_DEG2RAD      (1.0f / ROCKER_RAD2DEG)
#define ROCKER_TWO_PI_MRAD      6283U
#define ROCKER_GEOM_EPSILON_MM  0.000001f

static float rocker_clampf(float value, float lower, float upper)
{
    return (value < lower) ? lower : ((value > upper) ? upper : value);
}

float RockerKinematics_ClampPipeAngleRad(float pipe_angle_rad)
{
    if (!isfinite(pipe_angle_rad)) return 0.0f;
    return rocker_clampf(pipe_angle_rad,
                         -ROCKER_PIPE_ANGLE_LIMIT_RAD,
                         ROCKER_PIPE_ANGLE_LIMIT_RAD);
}

float RockerKinematics_PipeAngleToMotorDeg(float pipe_angle_rad)
{
    const float frame_diagonal = sqrtf((ROCKER_FRAME_X * ROCKER_FRAME_X) +
                                       (ROCKER_FRAME_Y * ROCKER_FRAME_Y));
    const float frame_angle = atan2f(ROCKER_FRAME_Y, ROCKER_FRAME_X);
    float pipe_angle = RockerKinematics_ClampPipeAngleRad(pipe_angle_rad);
    float a2 = frame_angle - pipe_angle;
    float l2;
    float a3;
    float a4;
    float command_rad;
    float motor_offset_deg;

    l2 = sqrtf((frame_diagonal * frame_diagonal) +
               (ROCKER_ROCKER_LENGTH * ROCKER_ROCKER_LENGTH) -
               (2.0f * frame_diagonal * ROCKER_ROCKER_LENGTH * cosf(a2)));

    if (l2 < ROCKER_GEOM_EPSILON_MM) {
        return ROCKER_MOTOR_ZERO_DEG;
    }

    a3 = acosf(rocker_clampf(
        ((l2 * l2) + (ROCKER_ROCKER_LENGTH * ROCKER_ROCKER_LENGTH) -
         (frame_diagonal * frame_diagonal)) /
        (2.0f * l2 * ROCKER_ROCKER_LENGTH), -1.0f, 1.0f));
    a4 = acosf(rocker_clampf(
        ((ROCKER_CRANK_LENGTH * ROCKER_CRANK_LENGTH) + (l2 * l2) -
         (ROCKER_COUPLER_LENGTH * ROCKER_COUPLER_LENGTH)) /
        (2.0f * ROCKER_CRANK_LENGTH * l2), -1.0f, 1.0f));

    command_rad = ROCKER_PI_F - a3 - a4 + pipe_angle;
    motor_offset_deg = rocker_clampf(
        ROCKER_MOTOR_DIRECTION * command_rad * ROCKER_RAD2DEG,
        -ROCKER_MOTOR_SOFT_LIMIT_DEG,
        ROCKER_MOTOR_SOFT_LIMIT_DEG);

    return ROCKER_MOTOR_ZERO_DEG + motor_offset_deg;
}

uint16_t RockerKinematics_PipeAngleToMotorMilliRad(
    float pipe_angle_rad)
{
    float motor_deg =
        RockerKinematics_PipeAngleToMotorDeg(pipe_angle_rad);
    float angle_mrad = motor_deg * ROCKER_DEG2RAD * 1000.0f;

    if (angle_mrad < 0.0f) {
        angle_mrad += (float)ROCKER_TWO_PI_MRAD;
    } else if (angle_mrad >= (float)ROCKER_TWO_PI_MRAD) {
        angle_mrad -= (float)ROCKER_TWO_PI_MRAD;
    }
    return (uint16_t)(angle_mrad + 0.5f);
}

float RockerKinematics_ForwardAccelToBallCompensationRad(
    float forward_accel_mps2)
{
    if (!isfinite(forward_accel_mps2)) return 0.0f;

    /* In the accelerating vehicle frame, the ball experiences an inertial
     * acceleration opposite a_forward. Tilting the pipe by this angle makes
     * the gravity component along the pipe cancel that inertial acceleration. */
    return -atan2f(ROCKER_ACCEL_FEEDFORWARD_GAIN * forward_accel_mps2,
                   ACCEL_GRAVITY_MPS2);
}
