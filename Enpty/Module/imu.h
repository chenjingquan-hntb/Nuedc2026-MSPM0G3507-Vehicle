/**
 * @file    imu.h
 * @brief   BMI088 六轴 IMU 驱动模块
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   BSP (bsp_spi)
 * @被依赖层: App (app_scheduler)
 * @硬件资源: SPI1 总线 + PB6 (CS_A) + PB27 (CS_G)
 *
 * @note     加速度计和陀螺仪共享 SPI 总线，通过独立 CS 引脚分时访问
 * @note     加速度计读操作含 1 byte dummy，陀螺仪无此差异
 * @warning  必须按 Init → SelfTest → 周期读取的顺序使用
 */

#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  数据类型
 * ================================================================ */

/** 三维向量 — 加速度 (mg) 或 角速度 (°/s) */
typedef struct {
    float x;
    float y;
    float z;
} Imu_Vec3_t;

/** BMI088 active operating mode. */
typedef enum {
    IMU_MODE_OFF = 0,
    IMU_MODE_ACCEL_ONLY,
    IMU_MODE_FULL,
} Imu_Mode_t;

/** 加速度计量程枚举 */
typedef enum {
    IMU_ACCEL_RANGE_3G  = 0x00,
    IMU_ACCEL_RANGE_6G  = 0x01,
    IMU_ACCEL_RANGE_12G = 0x02,
    IMU_ACCEL_RANGE_24G = 0x03,
} Imu_AccelRange_t;

/** 陀螺仪量程枚举 */
typedef enum {
    IMU_GYRO_RANGE_2000 = 0x00,
    IMU_GYRO_RANGE_1000 = 0x01,
    IMU_GYRO_RANGE_500  = 0x02,
    IMU_GYRO_RANGE_250  = 0x03,
    IMU_GYRO_RANGE_125  = 0x04,
} Imu_GyroRange_t;

/* ================================================================
 *  生命周期
 * ================================================================ */

/**
 * @brief   初始化 BMI088 传感器
 * @retval  ERR_OK:     初始化成功
 * @retval  ERR_NACK:   芯片 ID 验证失败 (通信异常)
 * @retval  ERR_TIMEOUT: 加速度计上电未就绪
 * @note    自动执行: SPI 模式切换 → ID 验证 → 上电 → 配置量程/ODR
 * @note    陀螺仪上电后默认在 Normal Mode，无需额外上电操作
 */
int Imu_Init(void);

/** Initialize only the accelerometer and suspend the gyro. */
int Imu_InitAccelOnly(void);

/**
 * @brief   反初始化 — 传感器进入挂起模式
 * @retval  ERR_OK: 成功
 */
int Imu_DeInit(void);

/**
 * @brief   自检 — 读取 CHIP_ID 验证 SPI 通信
 * @retval  ERR_OK:   通信正常
 * @retval  ERR_NACK: CHIP_ID 不匹配 (加速度计 0x1E / 陀螺仪 0x0F)
 */
int Imu_SelfTest(void);

/** Verify only the accelerometer die used by accel-only mode. */
int Imu_AccelSelfTest(void);

/** Return the current low-level BMI088 operating mode. */
Imu_Mode_t Imu_GetMode(void);

/* ================================================================
 *  数据读取
 * ================================================================ */

/**
 * @brief   读取三轴加速度数据
 * @param   data: [out] 加速度值 (mg)
 * @retval  ERR_OK:     成功
 * @retval  ERR_PARAM:  data 为 NULL
 * @retval  ERR_NOT_INIT: 模块未初始化
 * @note    使用突发读 (Burst Read)，三轴数据为同一次采样
 * @note    Current configuration: +/-6g, approximately 0.183 mg/LSB.
 */
int Imu_ReadAccel(Imu_Vec3_t *data);

/** Poll the accelerometer new-data status bit without reading a sample. */
int Imu_IsAccelDataReady(bool *ready);

/**
 * @brief   读取三轴陀螺仪数据
 * @param   data: [out] 角速度 (°/s)
 * @retval  ERR_OK:     成功
 * @retval  ERR_PARAM:  data 为 NULL
 * @retval  ERR_NOT_INIT: 模块未初始化
 * @note    使用突发读，三轴数据为同一次采样
 * @note    量程 ±2000 °/s, 分辨率 0.061 °/s/LSB
 */
int Imu_ReadGyro(Imu_Vec3_t *data);

/**
 * @brief   读取温度
 * @param   temp: [out] 温度 (°C)
 * @retval  ERR_OK:     成功
 * @retval  ERR_PARAM:  temp 为 NULL
 * @retval  ERR_NOT_INIT: 模块未初始化
 * @note    温度传感器集成在加速度计内部，更新频率约 0.78 Hz
 */
int Imu_ReadTemp(float *temp);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
