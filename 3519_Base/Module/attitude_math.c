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
#include "Config/config_params.h"

#define ATTITUDE_MATH_NORM_MIN  0.000001f

int AttitudeMath_CalculateVectorNorm(const Attitude_Vector_t *vector,
                                     float *norm)
{
    if ((vector == NULL) || (norm == NULL)) {
        return ERR_PARAM;
    }
    *norm = sqrtf((vector->x * vector->x) + (vector->y * vector->y)
                  + (vector->z * vector->z));
    return ERR_OK;
}

int AttitudeMath_CalculateAccelWeight(const Attitude_Vector_t *accel_mg,
                                      float *accel_norm, float *weight)
{
    float deviation_mg;
    int ret;

    if ((accel_mg == NULL) || (accel_norm == NULL) || (weight == NULL)) {
        return ERR_PARAM;
    }
    ret = AttitudeMath_CalculateVectorNorm(accel_mg, accel_norm);
    if (ret != ERR_OK) {
        return ret;
    }
    deviation_mg = fabsf(*accel_norm - ATTITUDE_GRAVITY_MG);
    if (deviation_mg <= ATTITUDE_ACCEL_FULL_WEIGHT_MG) {
        *weight = 1.0f;
    } else if (deviation_mg >= ATTITUDE_ACCEL_REJECT_MG) {
        *weight = 0.0f;
    } else {
        *weight = (ATTITUDE_ACCEL_REJECT_MG - deviation_mg)
                  / (ATTITUDE_ACCEL_REJECT_MG
                     - ATTITUDE_ACCEL_FULL_WEIGHT_MG);
    }
    return ERR_OK;
}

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
    float horizontal_norm;
    float accel_norm;
    float cos_roll;
    float sin_roll;
    float cos_pitch;
    float sin_pitch;
    float half_roll_cos;
    float half_roll_sin;
    float half_pitch_cos;
    float half_pitch_sin;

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
    if (horizontal_norm < ATTITUDE_MATH_NORM_MIN) {
        cos_roll = 1.0f;
        sin_roll = 0.0f;
    } else {
        cos_roll = accel_mg->z / horizontal_norm;
        sin_roll = accel_mg->y / horizontal_norm;
    }
    cos_pitch = horizontal_norm / accel_norm;
    sin_pitch = -accel_mg->x / accel_norm;
    half_roll_cos = sqrtf(fmaxf(0.0f, 0.5f * (1.0f + cos_roll)));
    half_roll_sin = copysignf(
        sqrtf(fmaxf(0.0f, 0.5f * (1.0f - cos_roll))), sin_roll);
    half_pitch_cos = sqrtf(fmaxf(0.0f, 0.5f * (1.0f + cos_pitch)));
    half_pitch_sin = copysignf(
        sqrtf(fmaxf(0.0f, 0.5f * (1.0f - cos_pitch))), sin_pitch);
    quaternion->w = half_roll_cos * half_pitch_cos;
    quaternion->x = half_roll_sin * half_pitch_cos;
    quaternion->y = half_roll_cos * half_pitch_sin;
    quaternion->z = -half_roll_sin * half_pitch_sin;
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
