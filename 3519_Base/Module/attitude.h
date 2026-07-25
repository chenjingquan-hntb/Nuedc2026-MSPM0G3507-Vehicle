/**
 * @file    attitude.h
 * @brief   六轴 IMU 四元数姿态解算模块
 * @version 1.0
 * @date    2026-07-10
 *
 * @依赖层:   Config (config_errors)
 * @被依赖层: App
 *
 * @note     坐标系为右手系，四元数表示 body 到 world 的旋转。
 * @note     欧拉角采用 ZYX 顺序，输出 roll/pitch/yaw，单位为度。
 * @warning  六轴 IMU 无法观测绝对航向；yaw 仅在确认静止时通过零角速率约束抑制漂移。
 */

#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 三维向量 */
typedef struct {
    float x;
    float y;
    float z;
} Attitude_Vector_t;

/** 单次姿态解算输入 */
typedef struct {
    Attitude_Vector_t accel_mg;
    Attitude_Vector_t gyro_dps;
    float temperature_c;
    float dt_s;
    uint32_t timestamp_ms;
    uint32_t sequence;
} Attitude_Sample_t;

/** body 到 world 的单位四元数 */
typedef struct {
    float w;
    float x;
    float y;
    float z;
} Attitude_Quaternion_t;

/** ZYX 欧拉角，单位为度 */
typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} Attitude_Euler_t;

/** 算法运行状态 */
typedef struct {
    bool ready;
    bool stationary;
    bool temperature_compensation_ready;
    bool temperature_using_prior;
    bool motion_expected;
    uint8_t active_profile;
    float calibration_progress;
    float stationary_confidence;
    float temperature_c;
    float temperature_span_c;
    Attitude_Vector_t gyro_bias_anchor_dps;
    Attitude_Vector_t gyro_temperature_slope_dps_per_c;
    uint32_t temperature_observation_count;
    uint32_t accel_reject_count;
} Attitude_Status_t;

/**
 * @brief   初始化姿态解算状态
 * @retval  ERR_OK: 成功
 * @note    初始化后需保持传感器静止，直至 status.ready 为 true。
 */
int Attitude_Init(void);

/**
 * @brief   反初始化姿态解算模块
 * @retval  ERR_OK: 成功
 */
int Attitude_DeInit(void);

/**
 * @brief   检查算法状态和四元数数值有效性
 * @retval  ERR_OK: 正常
 * @retval  ERR_NOT_INIT: 未初始化
 * @retval  ERR_FAULT: 状态损坏
 */
int Attitude_SelfTest(void);

/**
 * @brief   清除姿态、bias 和校准状态
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 未初始化
 */
int Attitude_Reset(void);

/**
 * @brief   声明应用是否预期云台正在运动
 * @param   expected: true 表示视觉命令或电机动作尚未结束
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 未初始化
 * @note    小车 Profile 保留该状态但不改变既有静止算法。
 * @warning 云台 Profile 应在下发运动命令前置 true，确认静止后再置 false。
 */
int Attitude_SetMotionExpected(bool expected);

/**
 * @brief   输入一帧六轴数据并推进姿态状态
 * @param   sample: 加速度 mg、角速度 deg/s、温度 C 和实际采样周期 s
 * @retval  ERR_OK: 更新成功或正在校准
 * @retval  ERR_PARAM: sample 为 NULL 或包含非有限数
 * @retval  ERR_RANGE: 输入或采样周期超出可处理范围
 * @retval  ERR_NOT_INIT: 未初始化
 */
int Attitude_Update(const Attitude_Sample_t *sample);

/**
 * @brief   获取当前四元数
 * @param   quaternion: [out] body 到 world 的单位四元数
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: quaternion 为 NULL
 * @retval  ERR_NOT_INIT: 未初始化
 * @retval  ERR_BUSY: 上电静止校准未完成
 */
int Attitude_GetQuaternion(Attitude_Quaternion_t *quaternion);

/**
 * @brief   获取当前 ZYX 欧拉角
 * @param   euler: [out] roll/pitch/yaw，单位为度
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: euler 为 NULL
 * @retval  ERR_NOT_INIT: 未初始化
 * @retval  ERR_BUSY: 上电静止校准未完成
 */
int Attitude_GetEuler(Attitude_Euler_t *euler);

/**
 * @brief   获取当前陀螺 bias 估计
 * @param   bias_dps: [out] 三轴 bias，单位为 deg/s
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: bias_dps 为 NULL
 * @retval  ERR_NOT_INIT: 未初始化
 */
int Attitude_GetGyroBias(Attitude_Vector_t *bias_dps);

/**
 * @brief   获取 bias 和 scale 修正后的实时角速度
 * @param   angular_rate_dps: [out] 三轴角速度，单位为 deg/s
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: angular_rate_dps 为 NULL
 * @retval  ERR_NOT_INIT: 未初始化
 * @retval  ERR_BUSY: 上电静止校准尚未完成
 * @note    该值不应用零角速率置零，适合作为云台角速度内环反馈。
 */
int Attitude_GetAngularRate(Attitude_Vector_t *angular_rate_dps);

/**
 * @brief   查询从较早 BMI088 body 坐标到较晚 body 坐标的 gyro-only 旋转
 * @param   from_timestamp_ms: source body 对应的 IMU 时间戳
 * @param   to_timestamp_ms: destination body 对应的 IMU 时间戳
 * @param   rotation: [out] source body 到 destination body 的主动旋转
 * @retval  ERR_OK: 成功
 * @retval  ERR_RANGE: 时间方向错误或间隔超过历史窗口
 * @retval  ERR_BUSY: 历史尚未覆盖请求时刻
 * @retval  ERR_TIMING: 请求跨越样本或时间断点
 * @note    该接口不包含相机安装旋转，也不依赖绝对欧拉角。
 */
int Attitude_GetRelativeRotation(uint32_t from_timestamp_ms,
                                 uint32_t to_timestamp_ms,
                                 Attitude_Quaternion_t *rotation);

/**
 * @brief   获取校准和静止检测状态
 * @param   status: [out] 算法状态
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: status 为 NULL
 * @retval  ERR_NOT_INIT: 未初始化
 */
int Attitude_GetStatus(Attitude_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_H */
