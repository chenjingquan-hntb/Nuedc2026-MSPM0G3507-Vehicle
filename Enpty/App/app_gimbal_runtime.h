/**
 * @file    app_gimbal_runtime.h
 * @brief   Gimbal startup and cooperative runtime integration
 * @version 1.0
 * @date    2026-07-17
 */

#ifndef APP_GIMBAL_RUNTIME_H
#define APP_GIMBAL_RUNTIME_H

#include "App/app_gimbal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

int AppGimbalRuntime_Init(void);
int AppGimbalRuntime_DeInit(void);
int AppGimbalRuntime_SelfTest(void);
int AppGimbalRuntime_RunOnce(void);
int AppGimbalRuntime_GetStatus(AppGimbal_RuntimeStatus_t *status);
int AppGimbalRuntime_GetSnapshot(AppGimbal_Snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* APP_GIMBAL_RUNTIME_H */
