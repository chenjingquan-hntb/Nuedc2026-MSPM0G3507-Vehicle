/**
 * @file    attitude_math.c
 * @brief   姿态模块内部四元数数学实现
 * @version 1.0
 * @date    2026-07-10
 */

#include <math.h>
#include <stddef.h>

#include "attitude_math.h"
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
