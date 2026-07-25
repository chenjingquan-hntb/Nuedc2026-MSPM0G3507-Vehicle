/**
 * @file    attitude_profile.h
 * @brief   姿态应用 Profile、运动门控和校正角速度内部接口
 * @version 1.0
 * @date    2026-07-17
 *
 * @note    公共 App 接口声明在 attitude.h，本文件仅供姿态内部单元使用。
 */

#ifndef ATTITUDE_PROFILE_H
#define ATTITUDE_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#include "attitude.h"

int AttitudeProfile_Init(void);
int AttitudeProfile_DeInit(void);
int AttitudeProfile_Reset(void);
int AttitudeProfile_IsMotionForced(bool *forced_motion);
int AttitudeProfile_AllowBiasLearning(bool sensor_candidate,
                                      bool stationary_confirmed,
                                      bool *bias_allowed);
int AttitudeProfile_UpdateAngularRate(const Attitude_Vector_t *gyro_dps,
                                      const Attitude_Vector_t *bias_dps);
int AttitudeProfile_GetStatus(bool *motion_expected, uint8_t *active_profile);

#endif /* ATTITUDE_PROFILE_H */
