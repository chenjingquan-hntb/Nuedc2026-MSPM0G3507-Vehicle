/**
 * @file    attitude_history.h
 * @brief   Internal gyro-only cumulative rotation history
 */

#ifndef ATTITUDE_HISTORY_H
#define ATTITUDE_HISTORY_H

#include <stdint.h>

#include "attitude.h"

#define ATTITUDE_HISTORY_CAPACITY  96U
#define ATTITUDE_HISTORY_WINDOW_MS 120U

/**
 * @brief  初始化空的 gyro-only 历史状态。
 * @retval ERR_OK 初始化成功。
 * @note   该内部单元随 Attitude 模块统一管理生命周期。
 */
int AttitudeHistory_Init(void);

/**
 * @brief  在启动校准完成时建立单位旋转基线。
 * @param  timestamp_ms 基线 IMU 样本的毫秒时间戳。
 * @param  sequence 基线 IMU 样本序号。
 * @retval ERR_OK 基线建立成功。
 * @retval ERR_NOT_INIT 历史尚未初始化。
 */
int AttitudeHistory_Seed(uint32_t timestamp_ms, uint32_t sequence);

/**
 * @brief  用 bias/scale 修正角速度推进 gyro-only 累计旋转。
 * @param  timestamp_ms 当前 IMU 样本毫秒时间戳。
 * @param  sequence 当前 IMU 样本序号。
 * @param  angular_rate_dps 修正后三轴角速度，单位 deg/s。
 * @param  dt_s 相邻 IMU 样本真实周期，单位 s。
 * @retval ERR_OK 更新成功。
 * @retval ERR_TIMING 时间或样本序列不连续，历史已重建基线。
 * @note   使用相邻样本梯形积分，不使用 stationary 置零后的角速度。
 */
int AttitudeHistory_Update(uint32_t timestamp_ms, uint32_t sequence,
                           const Attitude_Vector_t *angular_rate_dps,
                           float dt_s);

/**
 * @brief  查询从 source body 坐标到 destination body 坐标的主动旋转。
 * @param  from_timestamp_ms source body 对应的 IMU 时间戳。
 * @param  to_timestamp_ms destination body 对应的 IMU 时间戳。
 * @param  rotation 输出单位相对旋转四元数。
 * @retval ERR_OK 查询成功。
 * @retval ERR_RANGE 时间方向错误或超过历史窗口。
 * @retval ERR_BUSY 历史尚未覆盖请求时刻。
 * @retval ERR_TIMING 查询跨越历史断点。
 */
int AttitudeHistory_GetRelativeRotation(uint32_t from_timestamp_ms,
                                        uint32_t to_timestamp_ms,
                                        Attitude_Quaternion_t *rotation);

#endif /* ATTITUDE_HISTORY_H */
