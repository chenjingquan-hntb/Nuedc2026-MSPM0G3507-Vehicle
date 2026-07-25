/**
 * @file    motor_speed.h
 * @brief   Dual brushed-motor encoder speed controller
 * @version 1.0
 * @date    2026-07-24
 */

#ifndef MOTOR_SPEED_H
#define MOTOR_SPEED_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTOR_SPEED_AXIS_LEFT = 0,
    MOTOR_SPEED_AXIS_RIGHT,
    MOTOR_SPEED_AXIS_COUNT,
} MotorSpeed_Axis_t;

typedef struct {
    int32_t requested_target_cps;
    int32_t ramped_target_cps;
    int32_t raw_speed_cps;
    int32_t measured_speed_cps;
    int32_t integral_permyriad;
    int16_t output_permyriad;
    uint32_t encoder_sequence;
    bool encoder_seen;
    bool encoder_stale;
    bool reversal_blocked;
} MotorSpeed_AxisStatus_t;

typedef struct {
    MotorSpeed_AxisStatus_t axis[MOTOR_SPEED_AXIS_COUNT];
    uint32_t last_command_ms;
    uint32_t last_control_ms;
    bool command_stale;
    bool outputs_enabled;
    bool initialized;
} MotorSpeed_Status_t;

/** @brief Initialize TB6612 hardware and subscribe to encoder events. */
int MotorSpeed_Init(void);

/** @brief Disable both bridges and release controller state. */
int MotorSpeed_DeInit(void);

/** @brief Verify controller state and the underlying TB6612 BSP. */
int MotorSpeed_SelfTest(void);

/**
 * @brief Set signed wheel-speed targets in encoder counts per second.
 * @param left_target_cps Left wheel target.
 * @param right_target_cps Right wheel target.
 * @retval ERR_OK Targets accepted and command timeout refreshed.
 * @retval ERR_RANGE One target exceeds MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S.
 */
int MotorSpeed_SetTargets(int32_t left_target_cps,
                          int32_t right_target_cps);

/** @brief Immediately coast both channels and disable TB6612 STBY. */
int MotorSpeed_Stop(void);

/** @brief Execute one time-aware speed-control update. */
int MotorSpeed_Service(void);

/** @brief Copy controller targets, feedback, outputs, and safety state. */
int MotorSpeed_GetStatus(MotorSpeed_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_SPEED_H */
