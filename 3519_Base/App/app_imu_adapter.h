/**
 * @file    app_imu_adapter.h
 * @brief   App-layer BMI088 sample time adaptation
 * @version 1.0
 * @date    2026-07-24
 */

#ifndef APP_IMU_ADAPTER_H
#define APP_IMU_ADAPTER_H

#include "Module/imu.h"

#ifdef __cplusplus
extern "C" {
#endif

int AppImuAdapter_Init(void);
int AppImuAdapter_DeInit(void);
int AppImuAdapter_SelfTest(void);
int AppImuAdapter_ProcessSample(const Imu_Sample_t *sample);
int AppImuAdapter_GetLatest(Imu_Vec3_t *accel_mg, Imu_Vec3_t *gyro_dps,
                            float *temperature_c);

#ifdef __cplusplus
}
#endif

#endif /* APP_IMU_ADAPTER_H */
