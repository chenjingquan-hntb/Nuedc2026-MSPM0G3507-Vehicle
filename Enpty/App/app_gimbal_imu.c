/**
 * @file    app_gimbal_imu.c
 * @brief   Timestamp-aware gimbal IMU and attitude snapshot adapter
 * @version 1.0
 * @date    2026-07-18
 */

#include "app_gimbal_imu.h"

#include <stddef.h>

#include "App/app_health.h"
#include "Config/config_errors.h"
#include "Module/attitude.h"
#include "Module/imu.h"

#define APP_GIMBAL_IMU_DT_MIN_US  500U
#define APP_GIMBAL_IMU_DT_MAX_US 10000U
#define APP_GIMBAL_US_TO_S        0.000001f

typedef struct {
    uint32_t last_sequence;
    uint16_t last_counter_us;
    bool initialized;
    bool time_ready;
} AppGimbalImu_State_t;

static AppGimbalImu_State_t G_gimbal_imu_state;

/** @brief Convert adjacent profiler samples into the actual sample period. */
static int calculate_dt(const Imu_Sample_t *sample, float *dt_s)
{
    uint16_t delta_us;

    if ((sample == NULL) || (dt_s == NULL)) return ERR_PARAM;
    if (!G_gimbal_imu_state.initialized) return ERR_NOT_INIT;
    if (!G_gimbal_imu_state.time_ready) {
        G_gimbal_imu_state.last_counter_us = sample->timestamp_counter_us;
        G_gimbal_imu_state.time_ready = true;
        return ERR_BUSY;
    }
    delta_us = (uint16_t)(sample->timestamp_counter_us -
                          G_gimbal_imu_state.last_counter_us);
    G_gimbal_imu_state.last_counter_us = sample->timestamp_counter_us;
    if ((delta_us < APP_GIMBAL_IMU_DT_MIN_US) ||
        (delta_us > APP_GIMBAL_IMU_DT_MAX_US)) return ERR_TIMING;
    *dt_s = (float)delta_us * APP_GIMBAL_US_TO_S;
    return ERR_OK;
}

/** @brief Build the attitude input without losing IMU timestamp semantics. */
static int update_attitude(const Imu_Sample_t *imu_sample, float dt_s)
{
    Attitude_Sample_t sample;

    if (imu_sample == NULL) return ERR_PARAM;
    sample.accel_mg.x = imu_sample->accel_mg.x;
    sample.accel_mg.y = imu_sample->accel_mg.y;
    sample.accel_mg.z = imu_sample->accel_mg.z;
    sample.gyro_dps.x = imu_sample->gyro_dps.x;
    sample.gyro_dps.y = imu_sample->gyro_dps.y;
    sample.gyro_dps.z = imu_sample->gyro_dps.z;
    sample.temperature_c = imu_sample->temperature_c;
    sample.dt_s = dt_s;
    sample.timestamp_ms = imu_sample->timestamp_ms;
    sample.sequence = imu_sample->sequence;
    return Attitude_Update(&sample);
}

/** @brief Publish the latest valid attitude values into the app snapshot. */
static int update_snapshot(const Imu_Sample_t *sample,
                           AppGimbal_Snapshot_t *snapshot, bool *imu_ready)
{
    Attitude_Status_t status;
    int ret;

    if ((sample == NULL) || (snapshot == NULL) || (imu_ready == NULL)) {
        return ERR_PARAM;
    }
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    *imu_ready = status.ready;
    snapshot->attitude_ready = status.ready;
    snapshot->imu_sequence = sample->sequence;
    snapshot->imu_timestamp_ms = sample->timestamp_ms;
    snapshot->timestamp_ms = sample->timestamp_ms;
    if (!status.ready) return ERR_OK;
    ret = Attitude_GetEuler(&snapshot->attitude_deg);
    if (ret != ERR_OK) return ret;
    return Attitude_GetAngularRate(&snapshot->angular_rate_dps);
}

int AppGimbalImu_Init(void)
{
    if (G_gimbal_imu_state.initialized) return ERR_BUSY;
    G_gimbal_imu_state = (AppGimbalImu_State_t){0};
    G_gimbal_imu_state.initialized = true;
    return ERR_OK;
}

int AppGimbalImu_DeInit(void)
{
    if (!G_gimbal_imu_state.initialized) return ERR_NOT_INIT;
    G_gimbal_imu_state = (AppGimbalImu_State_t){0};
    return ERR_OK;
}

int AppGimbalImu_Service(AppGimbal_Snapshot_t *snapshot, bool *imu_ready)
{
    Imu_Sample_t sample;
    float dt_s;
    int ret;

    if ((snapshot == NULL) || (imu_ready == NULL)) return ERR_PARAM;
    if (!G_gimbal_imu_state.initialized) return ERR_NOT_INIT;
    ret = Imu_GetSample(&sample);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    if (sample.sequence == G_gimbal_imu_state.last_sequence) return ERR_OK;
    ret = calculate_dt(&sample, &dt_s);
    G_gimbal_imu_state.last_sequence = sample.sequence;
    if (ret == ERR_BUSY) return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
    if (ret != ERR_OK) return ret;
    if (!sample.temperature_valid) {
        return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
    }
    ret = update_attitude(&sample, dt_s);
    if (ret != ERR_OK) return ret;
    ret = update_snapshot(&sample, snapshot, imu_ready);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
}
