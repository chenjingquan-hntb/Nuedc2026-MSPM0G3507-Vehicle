/**
 * @file    app_types.h
 * @brief   Shared application state, snapshot, and command contracts
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "Module/imu.h"
#include "Module/line_sensor.h"

typedef enum {
    APP_STATE_BOOT = 0,
    APP_STATE_SELF_TEST,
    APP_STATE_STANDBY,
    APP_STATE_ARMED,
    APP_STATE_RUNNING,
    APP_STATE_DEGRADED,
    APP_STATE_SAFE_STOP,
    APP_STATE_FAULT,
    APP_STATE_COUNT,
} App_State_t;

typedef struct {
    Imu_Vec3_t accel_mg;
    Imu_Vec3_t gyro_dps;
    float temperature_c;
    LineSensor_Data_t line;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool imu_valid;
    bool line_valid;
} App_Snapshot_t;

typedef struct {
    int16_t left_output;
    int16_t right_output;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool enable_outputs;
} App_Command_t;

#endif /* APP_TYPES_H */
