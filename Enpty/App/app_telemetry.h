/**
 * @file    app_telemetry.h
 * @brief   BMI088 posture acceptance telemetry
 * @version 1.0
 * @date    2026-07-15
 *
 * @依赖层:   Module (imu, attitude), System (sys_debug)
 * @被依赖层: App (app_runtime)
 * @note     Channels 0-9 remain accel XYZ, gyro XYZ, roll, pitch, yaw, temperature.
 * @note     Channels 10-25 contain effective bias XYZ, anchor bias XYZ,
 *           temperature slope XYZ, stationary flag/confidence, temperature model
 *           ready/prior flags, temperature span, observation count and accel rejects.
 */

#ifndef APP_TELEMETRY_H
#define APP_TELEMETRY_H

#include "Module/imu.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   Send one 26-channel BMI088 posture and bias diagnostic frame.
 * @param   accel_mg: Current acceleration in mg.
 * @param   gyro_dps: Current angular rate in deg/s.
 * @param   temperature_c: BMI088 temperature in degrees Celsius.
 * @retval  ERR_OK: Frame queued or attitude calibration is still active.
 * @retval  ERR_PARAM: Vector pointer is NULL or temperature is not finite.
 * @retval  ERR_RANGE: Temperature is outside the supported BMI088 range.
 * @retval  ERR_BUSY: UART queue has insufficient space.
 */
int AppTelemetry_SendAttitude(const Imu_Vec3_t *accel_mg,
                              const Imu_Vec3_t *gyro_dps,
                              float temperature_c);

#ifdef __cplusplus
}
#endif

#endif /* APP_TELEMETRY_H */
