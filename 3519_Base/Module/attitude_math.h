/**
 * @file    attitude_math.h
 * @brief   姿态模块内部四元数数学接口
 * @version 1.0
 * @date    2026-07-10
 *
 * @note    仅供 attitude.c 使用，不持有算法状态。
 */

#ifndef ATTITUDE_MATH_H
#define ATTITUDE_MATH_H

#include "attitude.h"

/**
 * @brief   计算三维向量模长
 * @param   vector: 输入向量
 * @param   norm: [out] 向量模长
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 任一指针为 NULL
 */
int AttitudeMath_CalculateVectorNorm(const Attitude_Vector_t *vector,
                                     float *norm);

/**
 * @brief   根据加速度模长计算重力校正可信度
 * @param   accel_mg: 三轴加速度，单位为 mg
 * @param   accel_norm: [out] 加速度模长，单位为 mg
 * @param   weight: [out] 重力校正权重，范围 [0, 1]
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 任一指针为 NULL
 */
int AttitudeMath_CalculateAccelWeight(const Attitude_Vector_t *accel_mg,
                                      float *accel_norm, float *weight);

/**
 * @brief   归一化四元数
 * @param   quaternion: [in/out] 待归一化四元数
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: quaternion 为 NULL
 * @retval  ERR_FAULT: 四元数模长无效
 */
int AttitudeMath_NormalizeQuaternion(Attitude_Quaternion_t *quaternion);

/**
 * @brief   用重力向量建立零 yaw 的初始 roll/pitch
 * @param   accel_mg: 平均静止加速度，单位为 mg
 * @param   quaternion: [out] body 到 world 四元数
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 任一指针为 NULL
 * @retval  ERR_FAULT: 归一化失败
 */
int AttitudeMath_AlignFromAccel(const Attitude_Vector_t *accel_mg,
                                Attitude_Quaternion_t *quaternion);

/**
 * @brief   用一阶四元数微分积分角速度
 * @param   quaternion: [in/out] body 到 world 四元数
 * @param   omega_rad_s: body 三轴角速度，单位为 rad/s
 * @param   dt_s: 积分周期，单位为 s
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 任一指针为 NULL
 * @retval  ERR_FAULT: 归一化失败
 */
int AttitudeMath_IntegrateQuaternion(Attitude_Quaternion_t *quaternion,
                                     const Attitude_Vector_t *omega_rad_s,
                                     float dt_s);

#endif /* ATTITUDE_MATH_H */
