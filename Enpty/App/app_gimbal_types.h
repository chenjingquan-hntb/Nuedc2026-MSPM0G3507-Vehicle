/**
 * @file    app_gimbal_types.h
 * @brief   Gimbal application state, snapshot, and command contracts
 * @version 1.0
 * @date    2026-07-17
 */

#ifndef APP_GIMBAL_TYPES_H
#define APP_GIMBAL_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "Module/attitude.h"

typedef enum {
    APP_GIMBAL_STATE_BOOT = 0,
    APP_GIMBAL_STATE_SELF_TEST,
    APP_GIMBAL_STATE_IMU_CALIBRATING,
    APP_GIMBAL_STATE_STANDBY,
    APP_GIMBAL_STATE_MOTOR_ARMED,
    APP_GIMBAL_STATE_TRACKING,
    APP_GIMBAL_STATE_TARGET_LOST_HOLD,
    APP_GIMBAL_STATE_SAFE_STOP,
    APP_GIMBAL_STATE_FAULT,
    APP_GIMBAL_STATE_COUNT,
} AppGimbal_State_t;

typedef struct {
    Attitude_Euler_t attitude_deg;
    Attitude_Vector_t angular_rate_dps;
    int16_t vision_error_x_px;
    int16_t vision_error_y_px;
    uint32_t imu_timestamp_ms;
    uint32_t imu_sequence;
    uint32_t vision_sequence;
    uint32_t vision_received_ms;
    uint16_t vision_source_age_ms;
    uint8_t vision_confidence;
    bool attitude_ready;
    bool target_valid;
    bool yaw_motor_online;
    bool pitch_motor_online;
} AppGimbal_Snapshot_t;

typedef struct {
    float target_yaw_rate_dps;
    float target_pitch_rate_dps;
    float target_yaw_current_a;
    float target_pitch_current_a;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool enable_outputs;
} AppGimbal_Command_t;

typedef struct {
    AppGimbal_State_t state;
    uint8_t active_profile;
    uint8_t registered_task_count;
    uint8_t reserved_task_slots;
    bool initialized;
    bool imu_ready;
    bool can_ready;
    bool vision_ready;
    bool oled_degraded;
    bool healthy;
    bool safe_stop_requested;
    bool fault_latched;
} AppGimbal_RuntimeStatus_t;

#endif /* APP_GIMBAL_TYPES_H */
