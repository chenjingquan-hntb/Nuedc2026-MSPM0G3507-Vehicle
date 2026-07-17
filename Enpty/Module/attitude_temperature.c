/**
 * @file    attitude_temperature.c
 * @brief   姿态模块内部陀螺 bias 在线温度回归
 * @version 1.0
 * @date    2026-07-10
 */

#include <math.h>
#include <stddef.h>

#include "attitude_temperature.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

/** @brief 检查温度和三轴向量是否为有限值。 */
static int validate_observation(float temperature_c,
                                const Attitude_Vector_t *gyro_dps)
{
    if (gyro_dps == NULL) {
        return ERR_PARAM;
    }
    if (!isfinite(temperature_c) || !isfinite(gyro_dps->x)
        || !isfinite(gyro_dps->y) || !isfinite(gyro_dps->z)) {
        return ERR_PARAM;
    }
    if ((temperature_c < ATTITUDE_TEMPERATURE_MIN_C)
        || (temperature_c > ATTITUDE_TEMPERATURE_MAX_C)) {
        return ERR_RANGE;
    }
    return ERR_OK;
}

/** @brief 对温漂斜率限幅，防止窄温区噪声产生过度补偿。 */
static int clamp_slope(float slope_input, float *slope_output)
{
    if (slope_output == NULL) {
        return ERR_PARAM;
    }
    if (!isfinite(slope_input)) {
        return ERR_PARAM;
    }
    *slope_output = fmaxf(-ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C,
        fminf(ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C, slope_input));
    return ERR_OK;
}

/** @brief Load a bounded offline slope while retaining the boot bias anchor. */
static int initialize_prior(AttitudeTemperature_Model_t *model)
{
    if (model == NULL) return ERR_PARAM;
    model->prediction_min_c = model->temperature_min_c;
    model->prediction_max_c = model->temperature_max_c;
#if ATTITUDE_TEMP_PRIOR_ENABLED
    if (!isfinite(ATTITUDE_TEMP_PRIOR_MIN_C)
        || !isfinite(ATTITUDE_TEMP_PRIOR_MAX_C)
        || !isfinite(ATTITUDE_TEMP_PRIOR_SLOPE_X_DPS_PER_C)
        || !isfinite(ATTITUDE_TEMP_PRIOR_SLOPE_Y_DPS_PER_C)
        || !isfinite(ATTITUDE_TEMP_PRIOR_SLOPE_Z_DPS_PER_C)) return ERR_PARAM;
    if ((ATTITUDE_TEMP_PRIOR_MIN_C < ATTITUDE_TEMPERATURE_MIN_C)
        || (ATTITUDE_TEMP_PRIOR_MAX_C > ATTITUDE_TEMPERATURE_MAX_C)
        || (ATTITUDE_TEMP_PRIOR_MAX_C <= ATTITUDE_TEMP_PRIOR_MIN_C)
        || (fabsf(ATTITUDE_TEMP_PRIOR_SLOPE_X_DPS_PER_C) > ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C)
        || (fabsf(ATTITUDE_TEMP_PRIOR_SLOPE_Y_DPS_PER_C) > ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C)
        || (fabsf(ATTITUDE_TEMP_PRIOR_SLOPE_Z_DPS_PER_C) > ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C)) {
        return ERR_RANGE;
    }
    model->slope_dps_per_c.x = ATTITUDE_TEMP_PRIOR_SLOPE_X_DPS_PER_C;
    model->slope_dps_per_c.y = ATTITUDE_TEMP_PRIOR_SLOPE_Y_DPS_PER_C;
    model->slope_dps_per_c.z = ATTITUDE_TEMP_PRIOR_SLOPE_Z_DPS_PER_C;
    model->prediction_min_c = ATTITUDE_TEMP_PRIOR_MIN_C;
    model->prediction_max_c = ATTITUDE_TEMP_PRIOR_MAX_C;
    model->using_prior = true;
    model->ready = true;
#endif
    return ERR_OK;
}

/** @brief 用一个静止窗口均值更新 Welford 在线协方差。 */
static int update_regression(AttitudeTemperature_Model_t *model,
                             float temperature_c,
                             const Attitude_Vector_t *bias_dps)
{
    float temperature_delta;
    Attitude_Vector_t bias_delta;
    float inverse_count;
    float span_c;
    int ret;

    if ((model == NULL) || (bias_dps == NULL)) {
        return ERR_PARAM;
    }
    model->observation_count++;
    inverse_count = 1.0f / (float)model->observation_count;
    temperature_delta = temperature_c - model->temperature_mean_c;
    bias_delta.x = bias_dps->x - model->bias_mean_dps.x;
    bias_delta.y = bias_dps->y - model->bias_mean_dps.y;
    bias_delta.z = bias_dps->z - model->bias_mean_dps.z;
    model->temperature_mean_c += temperature_delta * inverse_count;
    model->bias_mean_dps.x += bias_delta.x * inverse_count;
    model->bias_mean_dps.y += bias_delta.y * inverse_count;
    model->bias_mean_dps.z += bias_delta.z * inverse_count;
    model->temperature_m2_c2 += temperature_delta
                                * (temperature_c - model->temperature_mean_c);
    model->covariance_dps_c.x += temperature_delta
                                 * (bias_dps->x - model->bias_mean_dps.x);
    model->covariance_dps_c.y += temperature_delta
                                 * (bias_dps->y - model->bias_mean_dps.y);
    model->covariance_dps_c.z += temperature_delta
                                 * (bias_dps->z - model->bias_mean_dps.z);
    model->temperature_min_c = fminf(model->temperature_min_c, temperature_c);
    model->temperature_max_c = fmaxf(model->temperature_max_c, temperature_c);
    span_c = model->temperature_max_c - model->temperature_min_c;
    if ((model->observation_count < ATTITUDE_TEMP_MIN_OBSERVATIONS)
        || (span_c < ATTITUDE_TEMP_MIN_SPAN_C)
        || (model->temperature_m2_c2 < ATTITUDE_TEMP_MIN_M2_C2)) {
        return ERR_OK;
    }
    ret = clamp_slope(model->covariance_dps_c.x / model->temperature_m2_c2,
                      &model->slope_dps_per_c.x);
    if (ret != ERR_OK) return ret;
    ret = clamp_slope(model->covariance_dps_c.y / model->temperature_m2_c2,
                      &model->slope_dps_per_c.y);
    if (ret != ERR_OK) return ret;
    ret = clamp_slope(model->covariance_dps_c.z / model->temperature_m2_c2,
                      &model->slope_dps_per_c.z);
    if (ret != ERR_OK) return ret;
    model->prediction_min_c = model->temperature_min_c;
    model->prediction_max_c = model->temperature_max_c;
    model->using_prior = false;
    model->ready = true;
    return ERR_OK;
}

int AttitudeTemperature_ResetWindow(AttitudeTemperature_Model_t *model)
{
    if (model == NULL) {
        return ERR_PARAM;
    }
    model->window_temperature_sum_c = 0.0f;
    model->window_gyro_sum_dps = (Attitude_Vector_t){0};
    model->window_elapsed_s = 0.0f;
    model->window_sample_count = 0U;
    return ERR_OK;
}

int AttitudeTemperature_Init(AttitudeTemperature_Model_t *model,
                             float temperature_c,
                             const Attitude_Vector_t *bias_dps)
{
    int ret;

    if (model == NULL) {
        return ERR_PARAM;
    }
    ret = validate_observation(temperature_c, bias_dps);
    if (ret != ERR_OK) {
        return ret;
    }
    *model = (AttitudeTemperature_Model_t){0};
    model->temperature_mean_c = temperature_c;
    model->temperature_min_c = temperature_c;
    model->temperature_max_c = temperature_c;
    model->bias_mean_dps = *bias_dps;
    model->observation_count = 1U;
    return initialize_prior(model);
}

int AttitudeTemperature_Observe(AttitudeTemperature_Model_t *model,
                                float temperature_c,
                                const Attitude_Vector_t *gyro_dps,
                                float dt_s)
{
    Attitude_Vector_t bias_mean_dps;
    float temperature_mean_c;
    float inverse_count;
    int ret;

    if (model == NULL) {
        return ERR_PARAM;
    }
    ret = validate_observation(temperature_c, gyro_dps);
    if (ret != ERR_OK) return ret;
    if (!isfinite(dt_s)) return ERR_PARAM;
    if ((dt_s <= 0.0f) || (dt_s > ATTITUDE_DT_MAX_S)) return ERR_RANGE;
    model->window_temperature_sum_c += temperature_c;
    model->window_gyro_sum_dps.x += gyro_dps->x;
    model->window_gyro_sum_dps.y += gyro_dps->y;
    model->window_gyro_sum_dps.z += gyro_dps->z;
    model->window_elapsed_s += dt_s;
    model->window_sample_count++;
    if ((model->window_elapsed_s + (0.5f * dt_s))
        < ATTITUDE_TEMP_WINDOW_TIME_S) {
        return ERR_OK;
    }
    inverse_count = 1.0f / (float)model->window_sample_count;
    temperature_mean_c = model->window_temperature_sum_c * inverse_count;
    bias_mean_dps.x = model->window_gyro_sum_dps.x * inverse_count;
    bias_mean_dps.y = model->window_gyro_sum_dps.y * inverse_count;
    bias_mean_dps.z = model->window_gyro_sum_dps.z * inverse_count;
    ret = update_regression(model, temperature_mean_c, &bias_mean_dps);
    (void)AttitudeTemperature_ResetWindow(model);
    return ret;
}

int AttitudeTemperature_Predict(const AttitudeTemperature_Model_t *model,
                                float temperature_c,
                                const Attitude_Vector_t *fallback_bias_dps,
                                Attitude_Vector_t *bias_dps)
{
    float temperature_limited_c;
    float temperature_delta_c;
    int ret;

    if ((model == NULL) || (fallback_bias_dps == NULL) || (bias_dps == NULL)) {
        return ERR_PARAM;
    }
    ret = validate_observation(temperature_c, fallback_bias_dps);
    if (ret != ERR_OK) return ret;
    if (!model->ready) {
        *bias_dps = *fallback_bias_dps;
        return ERR_OK;
    }
    temperature_limited_c = fmaxf(
        model->prediction_min_c - ATTITUDE_TEMP_EXTRAPOLATION_MAX_C,
        fminf(model->prediction_max_c + ATTITUDE_TEMP_EXTRAPOLATION_MAX_C,
              temperature_c));
    temperature_delta_c = temperature_limited_c - model->temperature_mean_c;
    bias_dps->x = model->bias_mean_dps.x
                  + (model->slope_dps_per_c.x * temperature_delta_c);
    bias_dps->y = model->bias_mean_dps.y
                  + (model->slope_dps_per_c.y * temperature_delta_c);
    bias_dps->z = model->bias_mean_dps.z
                  + (model->slope_dps_per_c.z * temperature_delta_c);
    return ERR_OK;
}
