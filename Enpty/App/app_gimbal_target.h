/**
 * @file    app_gimbal_target.h
 * @brief   Timestamp-aligned inertial propagation of a vision target ray
 * @version 1.0
 * @date    2026-07-18
 */

#ifndef APP_GIMBAL_TARGET_H
#define APP_GIMBAL_TARGET_H

#include <stdbool.h>
#include <stdint.h>

#include "App/app_gimbal_types.h"

typedef struct {
    Attitude_Quaternion_t body_to_camera;
    float focal_length_x_px;
    float focal_length_y_px;
    int8_t image_y_sign;
    bool valid;
} AppGimbal_Calibration_t;

typedef struct {
    float yaw_error_deg;
    float pitch_error_deg;
    uint32_t source_sequence;
    uint32_t corrected_timestamp_ms;
    uint16_t source_age_ms;
    bool valid;
    bool delay_compensated;
} AppGimbal_TargetEstimate_t;

typedef struct {
    uint32_t accepted_vision_count;
    uint32_t duplicate_vision_count;
    uint32_t rejected_vision_count;
    uint32_t delay_compensation_miss_count;
    bool initialized;
    bool calibration_valid;
    bool source_ready;
} AppGimbal_TargetStatus_t;

int AppGimbalTarget_Init(void);
int AppGimbalTarget_DeInit(void);
int AppGimbalTarget_SelfTest(void);
int AppGimbalTarget_UpdateVision(const AppGimbal_Snapshot_t *snapshot);
int AppGimbalTarget_Propagate(uint32_t now_ms);
int AppGimbalTarget_GetEstimate(AppGimbal_TargetEstimate_t *estimate);
int AppGimbalTarget_GetStatus(AppGimbal_TargetStatus_t *status);

#ifdef INCLUDE_TESTS
int AppGimbalTarget_TestSetCalibration(
    const AppGimbal_Calibration_t *calibration);
#endif

#endif /* APP_GIMBAL_TARGET_H */
