/**
 * @file    qd4310_motor.h
 * @brief   QD4310 dual-motor CAN command, feedback, and safety module
 * @version 1.0
 * @date    2026-07-17
 *
 * @dependency BSP CAN, system time, and system events
 * @used_by App drive runtime
 *
 * @note    Positive direction signs remain subject to hardware mapping.
 * @warning Motor IDs must match the devices before any enable command is used.
 */

#ifndef QD4310_MOTOR_H
#define QD4310_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QD4310_CONTROL_DLC              3U
#define QD4310_FEEDBACK_DLC             8U
#define QD4310_CONTROL_ID_BASE          0x0400U
#define QD4310_FEEDBACK_ID_BASE         0x0500U
#define QD4310_CURRENT_FULL_SCALE_A     10.0f
#define QD4310_SPEED_FULL_SCALE_RPM     1000.0f

typedef enum {
    QD4310_AXIS_LEFT = 0,
    QD4310_AXIS_RIGHT,
    QD4310_AXIS_COUNT,
} Qd4310_Axis_t;

typedef enum {
    QD4310_COMMAND_NOP = 0x00,
    QD4310_COMMAND_ENABLE = 0x01,
    QD4310_COMMAND_DISABLE = 0x02,
    QD4310_COMMAND_CURRENT = 0x03,
    QD4310_COMMAND_LOW_SPEED = 0x06,
    QD4310_COMMAND_CLEAR_ERROR = 0xFB,
    QD4310_COMMAND_SET_ZERO = 0xFE,
} Qd4310_Command_t;

typedef enum {
    QD4310_MODE_CURRENT = 0,
    QD4310_MODE_SPEED = 1,
    QD4310_MODE_ANGLE = 2,
    QD4310_MODE_ANGLE_STEP = 3,
    QD4310_MODE_LOW_SPEED = 4,
} Qd4310_Mode_t;

typedef struct {
    uint16_t id;
    uint8_t length;
    uint8_t data[QD4310_CONTROL_DLC];
} Qd4310_CommandFrame_t;

typedef struct {
    uint32_t sequence;
    uint32_t last_feedback_ms;
    float current_a;
    float speed_rpm;
    float angle_rad;
    int16_t current_raw;
    int16_t speed_raw;
    uint16_t angle_raw;
    uint8_t status_raw;
    uint8_t error_raw;
    uint8_t mode;
    bool feedback_seen;
    bool enabled;
    bool online;
    bool stale;
    bool fault_latched;
    bool disable_confirmed;
} Qd4310_Feedback_t;

typedef struct {
    Qd4310_Feedback_t axis[QD4310_AXIS_COUNT];
    uint32_t ignored_frame_count;
    uint32_t malformed_frame_count;
    uint32_t tx_busy_count;
    bool initialized;
    bool bus_off;
    bool recovering;
    bool error_passive;
} Qd4310_Status_t;

/** @brief Initialize dual-motor protocol state without enabling either motor. */
int Qd4310_Init(void);

/** @brief Keep requesting both motors disabled until fresh feedback confirms it. */
int Qd4310_DeInit(void);

/** @brief Verify CAN state and fresh, fault-free feedback from both motors. */
int Qd4310_SelfTest(void);

/** @brief Consume queued feedback and update CAN/stale safety state. */
int Qd4310_Service(void);

/** @brief Send one enable command after fresh fault-free feedback. */
int Qd4310_Enable(Qd4310_Axis_t axis);

/** @brief Send one disable command for the selected motor. */
int Qd4310_Disable(Qd4310_Axis_t axis);

/** @brief Attempt a disable command for both motors and return the first error. */
int Qd4310_DisableAll(void);

/** @brief Send a bounded current command in amperes. */
int Qd4310_SetCurrent(Qd4310_Axis_t axis, float current_a);

/** @brief Send a bounded low-speed command in revolutions per minute. */
int Qd4310_SetLowSpeed(Qd4310_Axis_t axis, float speed_rpm);

/** @brief Send NOP to request one feedback frame without changing the target. */
int Qd4310_RequestFeedback(Qd4310_Axis_t axis);

/** @brief Send clear-error and require a later zero-error feedback to unlatch. */
int Qd4310_ClearError(Qd4310_Axis_t axis);

/** @brief Send set-zero command when motor is disabled and confirmed. */
int Qd4310_SetZero(Qd4310_Axis_t axis);

/** @brief Copy the latest feedback for one motor. */
int Qd4310_GetFeedback(Qd4310_Axis_t axis, Qd4310_Feedback_t *feedback);

/** @brief Copy dual-motor protocol and safety status. */
int Qd4310_GetStatus(Qd4310_Status_t *status);

/** @brief Report whether both motors freshly confirmed an accepted disable. */
int Qd4310_AreAxesDisabled(bool *confirmed);

/**
 * @brief Encode one command frame for tests, diagnostics, and transmission.
 * @param axis Selected motor index (LEFT or RIGHT).
 * @param command Supported QD4310 command.
 * @param value Physical current or speed; zero for commands without a value.
 * @param frame Output standard CAN command frame.
 */
int Qd4310_EncodeCommand(Qd4310_Axis_t axis, Qd4310_Command_t command,
                         float value, Qd4310_CommandFrame_t *frame);

/**
 * @brief Parse and commit one configured feedback frame.
 * @param can_id Standard feedback identifier.
 * @param data Eight-byte QD4310 payload.
 * @param length Payload length, which must be eight.
 */
int Qd4310_ProcessFeedback(uint16_t can_id, const uint8_t *data,
                           uint8_t length);

#ifdef INCLUDE_TESTS
/** @brief Run the production stale check at the current test time. */
int Qd4310_Test_CheckTimeouts(void);

/** @brief Record one accepted command without accessing CAN hardware. */
int Qd4310_Test_RecordCommand(Qd4310_Axis_t axis,
                              Qd4310_Command_t command);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QD4310_MOTOR_H */
