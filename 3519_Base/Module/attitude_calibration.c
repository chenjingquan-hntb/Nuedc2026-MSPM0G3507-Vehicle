/**
 * @file    attitude_calibration.c
 * @brief   Internal stationary startup calibration accumulator
 * @version 1.0
 * @date    2026-07-18
 */

#include "attitude_calibration.h"

#include <math.h>
#include <stddef.h>

#include "attitude_math.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

/** @brief Clear samples while retaining lifecycle state. */
int AttitudeCalibration_Reset(AttitudeCalibration_State_t *state)
{
    bool initialized;

    if (state == NULL) return ERR_PARAM;
    if (!state->initialized) return ERR_NOT_INIT;
    initialized = state->initialized;
    *state = (AttitudeCalibration_State_t){0};
    state->initialized = initialized;
    return ERR_OK;
}

int AttitudeCalibration_Init(AttitudeCalibration_State_t *state)
{
    if (state == NULL) return ERR_PARAM;
    *state = (AttitudeCalibration_State_t){0};
    state->initialized = true;
    return ERR_OK;
}

/** @brief Accumulate one sample accepted by the stationary gate. */
static int accumulate_sample(AttitudeCalibration_State_t *state,
                             const Attitude_Sample_t *sample)
{
    if ((state == NULL) || (sample == NULL)) return ERR_PARAM;
    state->accel_sum_mg.x += sample->accel_mg.x;
    state->accel_sum_mg.y += sample->accel_mg.y;
    state->accel_sum_mg.z += sample->accel_mg.z;
    state->gyro_sum_dps.x += sample->gyro_dps.x;
    state->gyro_sum_dps.y += sample->gyro_dps.y;
    state->gyro_sum_dps.z += sample->gyro_dps.z;
    state->temperature_sum_c += sample->temperature_c;
    state->elapsed_s += sample->dt_s;
    state->sample_count++;
    return ERR_OK;
}

/** @brief Convert the completed window into mean calibration values. */
static int calculate_result(const AttitudeCalibration_State_t *state,
                            AttitudeCalibration_Result_t *result)
{
    float inverse_count;

    if ((state == NULL) || (result == NULL)) return ERR_PARAM;
    if (state->sample_count == 0U) return ERR_RANGE;
    inverse_count = 1.0f / (float)state->sample_count;
    result->accel_mean_mg.x = state->accel_sum_mg.x * inverse_count;
    result->accel_mean_mg.y = state->accel_sum_mg.y * inverse_count;
    result->accel_mean_mg.z = state->accel_sum_mg.z * inverse_count;
    result->gyro_bias_dps.x = state->gyro_sum_dps.x * inverse_count;
    result->gyro_bias_dps.y = state->gyro_sum_dps.y * inverse_count;
    result->gyro_bias_dps.z = state->gyro_sum_dps.z * inverse_count;
    result->temperature_mean_c = state->temperature_sum_c * inverse_count;
    result->complete = true;
    return ERR_OK;
}

int AttitudeCalibration_Update(AttitudeCalibration_State_t *state,
                               const Attitude_Sample_t *sample,
                               float accel_weight, bool motion_expected,
                               AttitudeCalibration_Result_t *result)
{
    float gyro_norm;
    int ret;

    if ((state == NULL) || (sample == NULL) || (result == NULL)) {
        return ERR_PARAM;
    }
    if (!isfinite(accel_weight)) return ERR_PARAM;
    if ((accel_weight < 0.0f) || (accel_weight > 1.0f)) return ERR_RANGE;
    if (!state->initialized) return ERR_NOT_INIT;
    *result = (AttitudeCalibration_Result_t){0};
    ret = AttitudeMath_CalculateVectorNorm(&sample->gyro_dps, &gyro_norm);
    if (ret != ERR_OK) return ret;
    if (motion_expected || (accel_weight < ATTITUDE_ACCEL_TRUST_MIN) ||
        (gyro_norm > ATTITUDE_CALIBRATION_GYRO_MAX_DPS)) {
        return AttitudeCalibration_Reset(state);
    }
    ret = accumulate_sample(state, sample);
    if (ret != ERR_OK) return ret;
    if ((state->elapsed_s + (0.5f * sample->dt_s)) <
        ATTITUDE_CALIBRATION_TIME_S) return ERR_OK;
    return calculate_result(state, result);
}

int AttitudeCalibration_GetProgress(const AttitudeCalibration_State_t *state,
                                    float *progress)
{
    if ((state == NULL) || (progress == NULL)) return ERR_PARAM;
    if (!state->initialized) return ERR_NOT_INIT;
    *progress = fminf(1.0f, state->elapsed_s /
        ATTITUDE_CALIBRATION_TIME_S);
    return ERR_OK;
}
