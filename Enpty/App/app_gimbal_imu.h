/**
 * @file    app_gimbal_imu.h
 * @brief   Timestamp-aware gimbal IMU and attitude snapshot adapter
 */

#ifndef APP_GIMBAL_IMU_H
#define APP_GIMBAL_IMU_H

#include <stdbool.h>

#include "App/app_gimbal_types.h"

/**
 * @brief  Initialize timestamp-aware gimbal IMU adaptation state.
 * @retval ERR_OK Initialized successfully.
 * @retval ERR_BUSY The adapter is already initialized.
 */
int AppGimbalImu_Init(void);

/**
 * @brief  Release gimbal IMU adaptation state.
 * @retval ERR_OK Released successfully.
 * @retval ERR_NOT_INIT The adapter was not initialized.
 */
int AppGimbalImu_DeInit(void);

/**
 * @brief  Consume the latest IMU sample using its measured sample period.
 * @param  snapshot Destination for the latest coherent gimbal snapshot.
 * @param  imu_ready Destination for attitude readiness.
 * @retval ERR_OK Sample consumed or no new sample is available.
 * @retval ERR_PARAM A destination pointer is NULL.
 * @retval ERR_TIMING The measured sample period is outside the safe range.
 * @note   The first sample establishes the timestamp baseline and is not integrated.
 */
int AppGimbalImu_Service(AppGimbal_Snapshot_t *snapshot, bool *imu_ready);

#endif /* APP_GIMBAL_IMU_H */
