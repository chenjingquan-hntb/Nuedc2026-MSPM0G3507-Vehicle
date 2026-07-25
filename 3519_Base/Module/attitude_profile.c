/**
 * @file    attitude_profile.c
 * @brief   小车与云台姿�?Profile 的编译期行为选择
 * @version 1.0
 * @date    2026-07-17
 */

#include <math.h>
#include <stddef.h>

#include "attitude_profile.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

typedef struct {
    bool initialized;
    bool motion_expected;
    bool angular_rate_ready;
    Attitude_Vector_t angular_rate_dps;
} AttitudeProfile_State_t;

static AttitudeProfile_State_t G_attitude_profile_state;

/** @brief 恢复当前编译 Profile 的安全默认状态�?*/
static int reset_profile_state(void)
{
    bool initialized = G_attitude_profile_state.initialized;

    G_attitude_profile_state = (AttitudeProfile_State_t){0};
    G_attitude_profile_state.initialized = initialized;
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    // 未接入云�?App 时默认冻�?bias，避免把真实微动学习成零偏�?    G_attitude_profile_state.motion_expected = true;
#endif
    return ERR_OK;
}

int AttitudeProfile_Init(void)
{
    G_attitude_profile_state = (AttitudeProfile_State_t){0};
    G_attitude_profile_state.initialized = true;
    return reset_profile_state();
}

int AttitudeProfile_DeInit(void)
{
    G_attitude_profile_state = (AttitudeProfile_State_t){0};
    return ERR_OK;
}

int AttitudeProfile_Reset(void)
{
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
    return reset_profile_state();
}

int Attitude_SetMotionExpected(bool expected)
{
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
    G_attitude_profile_state.motion_expected = expected;
    return ERR_OK;
}

int AttitudeProfile_IsMotionForced(bool *forced_motion)
{
    if (forced_motion == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    *forced_motion = G_attitude_profile_state.motion_expected;
#else
    *forced_motion = false;
#endif
    return ERR_OK;
}

int AttitudeProfile_AllowBiasLearning(bool sensor_candidate,
                                      bool stationary_confirmed,
                                      bool *bias_allowed)
{
    if (bias_allowed == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    *bias_allowed = sensor_candidate && stationary_confirmed
                    && !G_attitude_profile_state.motion_expected;
#else
    (void)stationary_confirmed;
    *bias_allowed = sensor_candidate;
#endif
    return ERR_OK;
}

int AttitudeProfile_UpdateAngularRate(const Attitude_Vector_t *gyro_dps,
                                      const Attitude_Vector_t *bias_dps)
{
    if ((gyro_dps == NULL) || (bias_dps == NULL)) {
        return ERR_PARAM;
    }
    if (!isfinite(gyro_dps->x) || !isfinite(gyro_dps->y)
        || !isfinite(gyro_dps->z) || !isfinite(bias_dps->x)
        || !isfinite(bias_dps->y) || !isfinite(bias_dps->z)) {
        return ERR_PARAM;
    }
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
    G_attitude_profile_state.angular_rate_dps.x =
        (gyro_dps->x - bias_dps->x) * ATTITUDE_GYRO_SCALE_X;
    G_attitude_profile_state.angular_rate_dps.y =
        (gyro_dps->y - bias_dps->y) * ATTITUDE_GYRO_SCALE_Y;
    G_attitude_profile_state.angular_rate_dps.z =
        (gyro_dps->z - bias_dps->z) * ATTITUDE_GYRO_SCALE_Z;
    G_attitude_profile_state.angular_rate_ready = true;
    return ERR_OK;
}

int Attitude_GetAngularRate(Attitude_Vector_t *angular_rate_dps)
{
    if (angular_rate_dps == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
    if (!G_attitude_profile_state.angular_rate_ready) {
        return ERR_BUSY;
    }
    *angular_rate_dps = G_attitude_profile_state.angular_rate_dps;
    return ERR_OK;
}

int AttitudeProfile_GetStatus(bool *motion_expected, uint8_t *active_profile)
{
    if ((motion_expected == NULL) || (active_profile == NULL)) {
        return ERR_PARAM;
    }
    if (!G_attitude_profile_state.initialized) {
        return ERR_NOT_INIT;
    }
    *motion_expected = G_attitude_profile_state.motion_expected;
    *active_profile = (uint8_t)ATTITUDE_ACTIVE_PROFILE;
    return ERR_OK;
}
