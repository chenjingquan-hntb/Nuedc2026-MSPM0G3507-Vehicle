/**
 * @file    app_snapshot.h
 * @brief   Coherent sensor snapshot for strategy execution
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_SNAPSHOT_H
#define APP_SNAPSHOT_H

#include "App/app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

int AppSnapshot_Init(void);
int AppSnapshot_DeInit(void);
int AppSnapshot_SelfTest(void);
int AppSnapshot_UpdateImu(const Imu_Vec3_t *accel, const Imu_Vec3_t *gyro,
                          float temperature_c);
int AppSnapshot_UpdateLine(const LineSensor_Data_t *line);
int AppSnapshot_Get(App_Snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* APP_SNAPSHOT_H */
