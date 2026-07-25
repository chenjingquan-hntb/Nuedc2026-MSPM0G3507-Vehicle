/**
 * @file    app_imu_adapter.c
 * @brief   Converts coherent BMI088 timestamps into attitude integration time
 * @version 1.0
 * @date    2026-07-24
 */

#include "app_imu_adapter.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/attitude.h"

#define APP_IMU_ADAPTER_US_PER_S  1000000.0f

typedef struct {
    Imu_Vec3_t accel_mg;
    Imu_Vec3_t gyro_dps;
    float temperature_c;
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint16_t timestamp_counter_us;
    bool initialized;
    bool sample_ready;
    bool timestamp_ready;
} AppImuAdapter_State_t;

static AppImuAdapter_State_t G_app_imu_adapter_state;

/** @brief Clear adapter state without changing the underlying IMU state machine. */
static int reset_state(void)
{
    G_app_imu_adapter_state = (AppImuAdapter_State_t){0};
    return ERR_OK;
}

/** @brief Store the most recent raw sample for telemetry and snapshots. */
static int store_sample(const Imu_Sample_t *sample)
{
    if (sample == NULL) return ERR_PARAM;
    G_app_imu_adapter_state.accel_mg = sample->accel_mg;
    G_app_imu_adapter_state.gyro_dps = sample->gyro_dps;
    if (sample->temperature_valid) {
        G_app_imu_adapter_state.temperature_c = sample->temperature_c;
    }
    G_app_imu_adapter_state.sequence = sample->sequence;
    G_app_imu_adapter_state.sample_ready = true;
    return ERR_OK;
}

/** @brief Calculate a bounded elapsed interval from the coherent IMU timestamp. */
static int calculate_dt(const Imu_Sample_t *sample, float *dt_s)
{
    uint32_t elapsed_ms;
    uint16_t elapsed_us;

    if ((sample == NULL) || (dt_s == NULL)) return ERR_PARAM;
    if (!G_app_imu_adapter_state.timestamp_ready) {
        G_app_imu_adapter_state.timestamp_ms = sample->timestamp_ms;
        G_app_imu_adapter_state.timestamp_counter_us =
            sample->timestamp_counter_us;
        G_app_imu_adapter_state.timestamp_ready = true;
        return ERR_BUSY;
    }
    elapsed_ms = sample->timestamp_ms - G_app_imu_adapter_state.timestamp_ms;
    G_app_imu_adapter_state.timestamp_ms = sample->timestamp_ms;
    elapsed_us = (uint16_t)(sample->timestamp_counter_us -
                            G_app_imu_adapter_state.timestamp_counter_us);
    G_app_imu_adapter_state.timestamp_counter_us = sample->timestamp_counter_us;
    if ((elapsed_ms == 0U) || (elapsed_ms > (uint32_t)(ATTITUDE_DT_MAX_S * 1000.0f))) {
        return ERR_TIMING;
    }
    *dt_s = (float)elapsed_us / APP_IMU_ADAPTER_US_PER_S;
    if ((*dt_s < ATTITUDE_DT_MIN_S) || (*dt_s > ATTITUDE_DT_MAX_S)) {
        return ERR_TIMING;
    }
    return ERR_OK;
}

int AppImuAdapter_Init(void)
{
    int ret = reset_state();

    if (ret != ERR_OK) return ret;
    G_app_imu_adapter_state.initialized = true;
    return ERR_OK;
}

int AppImuAdapter_DeInit(void)
{
    if (!G_app_imu_adapter_state.initialized) return ERR_NOT_INIT;
    return reset_state();
}

int AppImuAdapter_SelfTest(void)
{
    if (!G_app_imu_adapter_state.initialized) return ERR_NOT_INIT;
    return ERR_OK;
}

int AppImuAdapter_ProcessSample(const Imu_Sample_t *sample)
{
    Attitude_Sample_t attitude_sample;
    int ret;

    if (sample == NULL) return ERR_PARAM;
    if (!G_app_imu_adapter_state.initialized) return ERR_NOT_INIT;
    if (sample->sequence == G_app_imu_adapter_state.sequence) return ERR_BUSY;
    ret = store_sample(sample);
    if (ret != ERR_OK) return ret;
    if (!sample->temperature_valid) return ERR_BUSY;
    ret = calculate_dt(sample, &attitude_sample.dt_s);
    if (ret != ERR_OK) return ret;
    attitude_sample.accel_mg.x = sample->accel_mg.x;
    attitude_sample.accel_mg.y = sample->accel_mg.y;
    attitude_sample.accel_mg.z = sample->accel_mg.z;
    attitude_sample.gyro_dps.x = sample->gyro_dps.x;
    attitude_sample.gyro_dps.y = sample->gyro_dps.y;
    attitude_sample.gyro_dps.z = sample->gyro_dps.z;
    attitude_sample.temperature_c = sample->temperature_c;
    attitude_sample.timestamp_ms = sample->timestamp_ms;
    attitude_sample.sequence = sample->sequence;
    return Attitude_Update(&attitude_sample);
}

int AppImuAdapter_GetLatest(Imu_Vec3_t *accel_mg, Imu_Vec3_t *gyro_dps,
                            float *temperature_c)
{
    if ((accel_mg == NULL) || (gyro_dps == NULL) || (temperature_c == NULL)) {
        return ERR_PARAM;
    }
    if (!G_app_imu_adapter_state.initialized) return ERR_NOT_INIT;
    if (!G_app_imu_adapter_state.sample_ready) return ERR_BUSY;
    *accel_mg = G_app_imu_adapter_state.accel_mg;
    *gyro_dps = G_app_imu_adapter_state.gyro_dps;
    *temperature_c = G_app_imu_adapter_state.temperature_c;
    return ERR_OK;
}
