/**
 * @file    imu.h
 * @brief   Non-blocking BMI088 initialization and sampling module
 * @version 2.0
 * @date    2026-07-15
 */

#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} Imu_Vec3_t;

typedef enum {
    IMU_ACCEL_RANGE_3G = 0x00,
    IMU_ACCEL_RANGE_6G = 0x01,
    IMU_ACCEL_RANGE_12G = 0x02,
    IMU_ACCEL_RANGE_24G = 0x03,
} Imu_AccelRange_t;

typedef enum {
    IMU_GYRO_RANGE_2000 = 0x00,
    IMU_GYRO_RANGE_1000 = 0x01,
    IMU_GYRO_RANGE_500 = 0x02,
    IMU_GYRO_RANGE_250 = 0x03,
    IMU_GYRO_RANGE_125 = 0x04,
} Imu_GyroRange_t;

typedef struct {
    Imu_Vec3_t accel_mg;
    Imu_Vec3_t gyro_dps;
    float temperature_c;
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint16_t timestamp_counter_us;
    bool temperature_valid;
} Imu_Sample_t;

typedef struct {
    bool initialized;
    bool ready;
    uint32_t sample_sequence;
    uint32_t fault_count;
    int last_error;
} Imu_Status_t;

int Imu_Init(void);
int Imu_DeInit(void);
int Imu_SelfTest(void);
int Imu_Service(void);
int Imu_RequestTemperature(void);
int Imu_GetSample(Imu_Sample_t *sample);
int Imu_GetStatus(Imu_Status_t *status);
int Imu_ReadAccel(Imu_Vec3_t *data);
int Imu_ReadGyro(Imu_Vec3_t *data);
int Imu_ReadTemp(float *temperature_c);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
