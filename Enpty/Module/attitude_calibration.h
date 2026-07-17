/**
 * @file    attitude_calibration.h
 * @brief   Internal stationary startup calibration accumulator
 */

#ifndef ATTITUDE_CALIBRATION_H
#define ATTITUDE_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#include "attitude.h"

typedef struct {
    Attitude_Vector_t accel_sum_mg;
    Attitude_Vector_t gyro_sum_dps;
    float temperature_sum_c;
    float elapsed_s;
    uint32_t sample_count;
    bool initialized;
} AttitudeCalibration_State_t;

typedef struct {
    Attitude_Vector_t accel_mean_mg;
    Attitude_Vector_t gyro_bias_dps;
    float temperature_mean_c;
    bool complete;
} AttitudeCalibration_Result_t;

/** @brief Initialize an empty startup calibration window. */
int AttitudeCalibration_Init(AttitudeCalibration_State_t *state);

/** @brief Clear the current window while retaining lifecycle state. */
int AttitudeCalibration_Reset(AttitudeCalibration_State_t *state);

/**
 * @brief  Gate and accumulate one startup calibration sample.
 * @param  state Calibration accumulator state.
 * @param  sample Validated attitude input sample.
 * @param  accel_weight Current gravity trust weight.
 * @param  motion_expected True when the App cannot guarantee stillness.
 * @param  result Completed means when the full stationary window is ready.
 * @retval ERR_OK Sample accepted, rejected, or window completed deterministically.
 * @note   Constant slow yaw and constant bias are not separable by a six-axis IMU.
 */
int AttitudeCalibration_Update(AttitudeCalibration_State_t *state,
                               const Attitude_Sample_t *sample,
                               float accel_weight, bool motion_expected,
                               AttitudeCalibration_Result_t *result);

/** @brief Read normalized startup calibration progress in the range 0 to 1. */
int AttitudeCalibration_GetProgress(const AttitudeCalibration_State_t *state,
                                    float *progress);

#endif /* ATTITUDE_CALIBRATION_H */
