/**
 * @file    attitude_temperature.h
 * @brief   姿态模块内部陀螺 bias 温度回归接口
 * @version 1.0
 * @date    2026-07-10
 *
 * @note    仅供 attitude.c 使用，不访问硬件或持有姿态状态。
 */

#ifndef ATTITUDE_TEMPERATURE_H
#define ATTITUDE_TEMPERATURE_H

#include <stdbool.h>
#include <stdint.h>

#include "attitude.h"

/** 在线线性温漂模型及静止观测窗口 */
typedef struct {
    bool ready;
    bool using_prior;
    float temperature_mean_c;
    float temperature_min_c;
    float temperature_max_c;
    float prediction_min_c;
    float prediction_max_c;
    float temperature_m2_c2;
    Attitude_Vector_t bias_mean_dps;
    Attitude_Vector_t covariance_dps_c;
    Attitude_Vector_t slope_dps_per_c;
    float window_temperature_sum_c;
    Attitude_Vector_t window_gyro_sum_dps;
    float window_elapsed_s;
    uint32_t window_sample_count;
    uint32_t observation_count;
} AttitudeTemperature_Model_t;

/**
 * @brief   用上电静止校准结果初始化温漂模型
 * @param   model: [out] 温漂模型
 * @param   temperature_c: 校准平均温度
 * @param   bias_dps: 校准三轴 gyro bias
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 指针或数值非法
 * @retval  ERR_RANGE: 温度超出传感器范围
 */
int AttitudeTemperature_Init(AttitudeTemperature_Model_t *model,
                             float temperature_c,
                             const Attitude_Vector_t *bias_dps);

/**
 * @brief   累积静止样本并按窗口更新温漂回归
 * @param   model: 温漂模型
 * @param   temperature_c: 当前温度
 * @param   gyro_dps: 当前三轴角速度
 * @param   dt_s: 样本周期
 * @retval  ERR_OK: 成功或窗口尚未完成
 * @retval  ERR_PARAM: 指针或数值非法
 * @retval  ERR_RANGE: 温度或周期越界
 */
int AttitudeTemperature_Observe(AttitudeTemperature_Model_t *model,
                                float temperature_c,
                                const Attitude_Vector_t *gyro_dps,
                                float dt_s);

/**
 * @brief   丢弃被运动打断的静止观测窗口
 * @param   model: 温漂模型
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: model 为 NULL
 */
int AttitudeTemperature_ResetWindow(AttitudeTemperature_Model_t *model);

/**
 * @brief   预测当前温度下的三轴 gyro bias
 * @param   model: 温漂模型
 * @param   temperature_c: 当前温度
 * @param   fallback_bias_dps: 模型未就绪时使用的自适应 bias
 * @param   bias_dps: [out] 有效三轴 bias
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: 指针或数值非法
 * @retval  ERR_RANGE: 温度越界
 */
int AttitudeTemperature_Predict(const AttitudeTemperature_Model_t *model,
                                float temperature_c,
                                const Attitude_Vector_t *fallback_bias_dps,
                                Attitude_Vector_t *bias_dps);

#endif /* ATTITUDE_TEMPERATURE_H */
