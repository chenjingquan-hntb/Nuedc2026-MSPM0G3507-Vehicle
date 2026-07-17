/**
 * @file    app_telemetry.c
 * @brief   BMI088 posture acceptance telemetry implementation
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_telemetry.h"

#include <math.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/attitude.h"
#include "System/sys_debug.h"

#define APP_TELEMETRY_CHANNEL_COUNT 26U

int AppTelemetry_SendAttitude(const Imu_Vec3_t *accel_mg,
                              const Imu_Vec3_t *gyro_dps,
                              float temperature_c)
{
    Attitude_Euler_t euler;
    Attitude_Vector_t effective_bias_dps;
    Attitude_Status_t status;
    float values[APP_TELEMETRY_CHANNEL_COUNT];
    int ret;

    if ((accel_mg == NULL) || (gyro_dps == NULL) || !isfinite(temperature_c)) {
        return ERR_PARAM;
    }
    if ((temperature_c < ATTITUDE_TEMPERATURE_MIN_C) ||
        (temperature_c > ATTITUDE_TEMPERATURE_MAX_C)) return ERR_RANGE;
    ret = Attitude_GetEuler(&euler);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetGyroBias(&effective_bias_dps);
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    values[0] = accel_mg->x;
    values[1] = accel_mg->y;
    values[2] = accel_mg->z;
    values[3] = gyro_dps->x;
    values[4] = gyro_dps->y;
    values[5] = gyro_dps->z;
    values[6] = euler.roll_deg;
    values[7] = euler.pitch_deg;
    values[8] = euler.yaw_deg;
    values[9] = temperature_c;
    values[10] = effective_bias_dps.x;
    values[11] = effective_bias_dps.y;
    values[12] = effective_bias_dps.z;
    values[13] = status.gyro_bias_anchor_dps.x;
    values[14] = status.gyro_bias_anchor_dps.y;
    values[15] = status.gyro_bias_anchor_dps.z;
    values[16] = status.gyro_temperature_slope_dps_per_c.x;
    values[17] = status.gyro_temperature_slope_dps_per_c.y;
    values[18] = status.gyro_temperature_slope_dps_per_c.z;
    values[19] = status.stationary ? 1.0f : 0.0f;
    values[20] = status.stationary_confidence;
    values[21] = status.temperature_compensation_ready ? 1.0f : 0.0f;
    values[22] = status.temperature_using_prior ? 1.0f : 0.0f;
    values[23] = status.temperature_span_c;
    values[24] = (float)status.temperature_observation_count;
    values[25] = (float)status.accel_reject_count;
    return Debug_SendFloat(values, APP_TELEMETRY_CHANNEL_COUNT);
}
