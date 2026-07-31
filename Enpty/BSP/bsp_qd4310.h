/**
 * @file    bsp_qd4310.h
 * @brief   QD4310 CAN balance-actuator driver
 * @version 1.0
 * @date    2026-07-30
 *
 * This driver is independent from bsp_motor. The existing TB6612 driver keeps
 * controlling the left/right traction motors used by the line follower.
 */

#ifndef BSP_QD4310_H
#define BSP_QD4310_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_QD4310_ERROR_CALIBRATION  0x01U
#define BSP_QD4310_ERROR_VOLTAGE      0x02U
#define BSP_QD4310_ERROR_TIMEOUT      0x04U
#define BSP_QD4310_ERROR_TEMPERATURE  0x08U

typedef enum {
    BSP_QD4310_MODE_CURRENT = 0,
    BSP_QD4310_MODE_SPEED = 1,
    BSP_QD4310_MODE_ANGLE = 2,
    BSP_QD4310_MODE_ANGLE_STEP = 3,
    BSP_QD4310_MODE_LOW_SPEED = 4,
    BSP_QD4310_MODE_UNKNOWN = 0xFF
} BSP_QD4310_Mode_t;

typedef enum {
    BSP_QD4310_STOP_NONE = 0,
    BSP_QD4310_STOP_USER,
    BSP_QD4310_STOP_COMMAND_TIMEOUT,
    BSP_QD4310_STOP_FEEDBACK_TIMEOUT,
    BSP_QD4310_STOP_MOTOR_FAULT,
    BSP_QD4310_STOP_CAN_FAULT
} BSP_QD4310_StopReason_t;

typedef struct {
    bool initialized;
    bool online;
    bool armed;
    bool enabled;
    bool safety_latched;
    bool node_id_detected;
    uint8_t node_id;
    uint8_t discovery_probe_id;
    uint8_t error_flags;
    BSP_QD4310_Mode_t mode;
    BSP_QD4310_StopReason_t stop_reason;
    int16_t current_raw;
    int16_t speed_raw;
    uint16_t angle_raw;
    uint32_t feedback_age_ms;
    uint32_t last_feedback_tick;
    uint32_t last_target_update_tick;
    uint32_t command_queue_count;
    uint32_t discovery_probe_count;
    uint32_t feedback_count;
    uint32_t ignored_frame_count;
    uint32_t malformed_frame_count;
    uint32_t send_busy_count;
    uint32_t safety_stop_count;
} BSP_QD4310_Status_t;

/** Initialize the QD4310 protocol state. The actuator remains disabled. */
int BSP_QD4310_Init(void);

/** Request a safe disable and release the local protocol state. */
int BSP_QD4310_DeInit(void);

/** Service feedback, communication health, watchdogs, and deferred commands. */
int BSP_QD4310_Service(void);

/** Verify CAN health and that a fresh, error-free QD4310 feedback exists. */
int BSP_QD4310_SelfTest(void);

/**
 * Arm after fresh, error-free feedback confirms the actuator is disabled.
 * The caller must immediately start refreshing a control target; otherwise
 * the command watchdog disarms the actuator.
 */
int BSP_QD4310_Arm(void);

/** Stop control normally and repeatedly request QD4310 disable. */
int BSP_QD4310_Disarm(void);

/** Latch an application-requested safety stop and request QD4310 disable. */
int BSP_QD4310_EmergencyStop(void);

/** Fast path for an external current/torque loop. Range is full int16. */
int BSP_QD4310_SetCurrentRaw(int16_t current_raw);

/** Set Q-axis current in milliamps. Valid range: -10000 to 10000 mA. */
int BSP_QD4310_SetCurrentMilliamp(int32_t current_mA);

/** Set internal speed-loop target in rpm. Valid range: -1000 to 1000 rpm. */
int BSP_QD4310_SetSpeedRpm(int16_t speed_rpm);

/** Set internal low-speed-loop target in rpm. Valid range: -1000 to 1000. */
int BSP_QD4310_SetLowSpeedRpm(int16_t speed_rpm);

/** Set absolute angle in milliradians. Valid range: 0 to 6283 mrad. */
int BSP_QD4310_SetAngleMilliRad(uint16_t angle_mrad);

/** Set incremental angle in milliradians. Valid range: -6283 to 6283. */
int BSP_QD4310_StepAngleMilliRad(int32_t delta_mrad);

/** Queue a NOP command so the actuator returns one feedback frame. */
int BSP_QD4310_RequestFeedback(void);

/** Clear errors after feedback confirms the disarmed actuator is disabled. */
int BSP_QD4310_ClearError(void);

/** Set zero after feedback confirms the disarmed actuator is disabled. */
int BSP_QD4310_SetZero(void);

/** Reboot after feedback confirms the disarmed actuator is disabled. */
int BSP_QD4310_Reboot(void);

/** Copy the latest driver and actuator state. */
int BSP_QD4310_GetStatus(BSP_QD4310_Status_t *status);

/** Lightweight conversion helpers for telemetry and control diagnostics. */
int32_t BSP_QD4310_CurrentRawToMilliamp(int16_t current_raw);
int16_t BSP_QD4310_SpeedRawToRpm(int16_t speed_raw);
uint16_t BSP_QD4310_AngleRawToMilliRad(uint16_t angle_raw);

#ifdef __cplusplus
}
#endif

#endif /* BSP_QD4310_H */
