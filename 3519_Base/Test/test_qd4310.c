/**
 * @file  test_qd4310.c
 * @brief QD4310 pure protocol and module-state boundary tests
 */

#ifdef INCLUDE_TESTS

#include "test_qd4310.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/qd4310_motor.h"
#include "System/sys_event.h"
#include "System/sys_tick.h"

static bool G_test_motor_fault_event;
static bool G_test_motor_stale_event;

static void receive_motor_event(const Event_t *event)
{
    if (event == NULL) return;
    if (event->id == EVENT_DRIVE_MOTOR_FAULT) {
        G_test_motor_fault_event = true;
    }
    if (event->id == EVENT_DRIVE_MOTOR_STALE) {
        G_test_motor_stale_event = true;
    }
}

static bool near_value(float actual, float expected, float tolerance)
{
    float difference = actual - expected;

    if (difference < 0.0f) difference = -difference;
    return difference <= tolerance;
}

static int deinit_module_for_test(void)
{
    const uint8_t k_disabled[QD4310_FEEDBACK_DLC] = {0U};
    Qd4310_Status_t status;
    int ret = Qd4310_DeInit();

    if ((ret != ERR_OK) && (ret != ERR_NOT_INIT) &&
        (ret != ERR_BUSY) && (ret != ERR_COMM_LOST)) return ret;
    if (Qd4310_GetStatus(&status) == ERR_OK) {
        ret = Qd4310_Test_RecordCommand(QD4310_AXIS_LEFT,
                                        QD4310_COMMAND_DISABLE);
        if (ret != ERR_OK) return ret;
        ret = Qd4310_Test_RecordCommand(QD4310_AXIS_RIGHT,
                                        QD4310_COMMAND_DISABLE);
        if (ret != ERR_OK) return ret;
        ret = Qd4310_ProcessFeedback(0x0500U, k_disabled, 8U);
        if ((ret != ERR_OK) && (ret != ERR_FAULT)) return ret;
        ret = Qd4310_ProcessFeedback(0x0501U, k_disabled, 8U);
        if ((ret != ERR_OK) && (ret != ERR_FAULT)) return ret;
        ret = Qd4310_DeInit();
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

static int reset_module(void)
{
    int ret = deinit_module_for_test();

    if (ret != ERR_OK) return ret;
    ret = Event_Init();
    if (ret != ERR_OK) return ret;
    return Qd4310_Init();
}

static int test_command_encoding(void)
{
    Qd4310_CommandFrame_t frame;
    int ret = Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_CURRENT, 0.75f, &frame);

    if (ret != ERR_OK) return ret;
    if ((frame.id != 0x0400U) || (frame.length != 3U) ||
        (frame.data[0] != 0x03U) || (frame.data[1] != 0x9AU) ||
        (frame.data[2] != 0x09U)) return ERR_FAULT;
    ret = Qd4310_EncodeCommand(QD4310_AXIS_RIGHT,
        QD4310_COMMAND_LOW_SPEED, -5.0f, &frame);
    if (ret != ERR_OK) return ret;
    if ((frame.id != 0x0401U) || (frame.data[0] != 0x06U) ||
        (frame.data[1] != 0x5CU) || (frame.data[2] != 0xFFU)) {
        return ERR_FAULT;
    }
    ret = Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_DISABLE, 0.0f, &frame);
    if (ret != ERR_OK) return ret;
    return ((frame.data[0] == 0x02U) && (frame.data[1] == 0U) &&
            (frame.data[2] == 0U)) ? ERR_OK : ERR_FAULT;
}

static int test_set_zero_encode(void)
{
    Qd4310_CommandFrame_t frame;
    int ret = Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_SET_ZERO, 0.0f, &frame);

    if (ret != ERR_OK) return ret;
    if ((frame.id != 0x0400U) || (frame.length != 3U) ||
        (frame.data[0] != 0xFEU) || (frame.data[1] != 0U) ||
        (frame.data[2] != 0U)) return ERR_FAULT;
    ret = Qd4310_EncodeCommand(QD4310_AXIS_RIGHT,
        QD4310_COMMAND_SET_ZERO, 0.0f, &frame);
    if (ret != ERR_OK) return ret;
    if ((frame.id != 0x0401U) || (frame.data[0] != 0xFEU)) {
        return ERR_FAULT;
    }
    if (Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_SET_ZERO, 1.0f, &frame) != ERR_RANGE) {
        return ERR_FAULT;
    }
    return ERR_OK;
}


static int test_encoding_boundaries(void)
{
    Qd4310_CommandFrame_t frame;
    int ret = Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_CURRENT, QD4310_CURRENT_FULL_SCALE_A, &frame);

    if (ret != ERR_OK) return ret;
    if ((frame.data[1] != 0xFFU) || (frame.data[2] != 0x7FU)) {
        return ERR_FAULT;
    }
    ret = Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        QD4310_COMMAND_CURRENT, -QD4310_CURRENT_FULL_SCALE_A, &frame);
    if (ret != ERR_OK) return ret;
    if ((frame.data[1] != 0x01U) || (frame.data[2] != 0x80U)) {
        return ERR_FAULT;
    }
    if (Qd4310_EncodeCommand(QD4310_AXIS_LEFT, QD4310_COMMAND_CURRENT,
                             10.01f, &frame) != ERR_RANGE) return ERR_FAULT;
    return ERR_OK;
}

static int test_feedback_parsing(void)
{
    const uint8_t k_feedback[QD4310_FEEDBACK_DLC] = {
        0x01U, 0x00U, 0xCDU, 0x0CU, 0x33U, 0xF3U, 0x00U, 0x80U,
    };
    Qd4310_Feedback_t feedback;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0500U, k_feedback,
                                 QD4310_FEEDBACK_DLC);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_GetFeedback(QD4310_AXIS_LEFT, &feedback);
    if (ret != ERR_OK) return ret;
    if (!feedback.online || !feedback.enabled ||
        (feedback.mode != QD4310_MODE_CURRENT) ||
        (feedback.sequence != 1U) || (feedback.current_raw != 3277) ||
        (feedback.speed_raw != -3277) || (feedback.angle_raw != 32768U)) {
        return ERR_FAULT;
    }
    if (!near_value(feedback.current_a, 1.0f, 0.01f) ||
        !near_value(feedback.speed_rpm, -100.0f, 0.1f) ||
        !near_value(feedback.angle_rad, 3.1416f, 0.01f)) return ERR_FAULT;
    return ERR_OK;
}

static int test_feedback_fault(void)
{
    const uint8_t k_fault_feedback[QD4310_FEEDBACK_DLC] = {
        0x41U, 0x0AU, 0U, 0U, 0U, 0U, 0U, 0U,
    };
    Qd4310_Feedback_t feedback;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    G_test_motor_fault_event = false;
    ret = Event_Subscribe(EVENT_DRIVE_MOTOR_FAULT, receive_motor_event);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0501U, k_fault_feedback,
                                 QD4310_FEEDBACK_DLC);
    if (ret != ERR_FAULT) return ERR_FAULT;
    ret = Qd4310_GetFeedback(QD4310_AXIS_RIGHT, &feedback);
    if (ret != ERR_OK) return ret;
    if (!feedback.fault_latched || (feedback.error_raw != 0x0AU) ||
        !feedback.online) return ERR_FAULT;
    ret = Event_Dispatch(EVENT_DISPATCH_LIMIT);
    if ((ret != ERR_OK) || !G_test_motor_fault_event) return ERR_FAULT;
    return ERR_OK;
}

static int test_disable_confirmation(void)
{
    const uint8_t k_disabled[QD4310_FEEDBACK_DLC] = {0U};
    const uint8_t k_enabled[QD4310_FEEDBACK_DLC] = {0x01U};
    Qd4310_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = Qd4310_Test_RecordCommand(QD4310_AXIS_LEFT,
                                    QD4310_COMMAND_DISABLE);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_Test_RecordCommand(QD4310_AXIS_RIGHT,
                                    QD4310_COMMAND_DISABLE);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0500U, k_disabled, 8U);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0501U, k_disabled, 8U);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (!status.axis[QD4310_AXIS_LEFT].disable_confirmed ||
        !status.axis[QD4310_AXIS_RIGHT].disable_confirmed) return ERR_FAULT;
    ret = Qd4310_ProcessFeedback(0x0500U, k_enabled, 8U);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_GetStatus(&status);
    if ((ret != ERR_OK) ||
        status.axis[QD4310_AXIS_LEFT].disable_confirmed) return ERR_FAULT;
    return ERR_OK;
}

static int test_deinit_requires_confirmation(void)
{
    Qd4310_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = Qd4310_DeInit();
    if (ret == ERR_OK) return ERR_FAULT;
    ret = Qd4310_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    return status.initialized ? ERR_OK : ERR_FAULT;
}

static int test_dual_axis_interlock(void)
{
    const uint8_t k_yaw_enabled[QD4310_FEEDBACK_DLC] = {0x01U};
    const uint8_t k_pitch_fault[QD4310_FEEDBACK_DLC] = {0U, 0x01U};
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0500U, k_yaw_enabled, 8U);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0501U, k_pitch_fault, 8U);
    if (ret != ERR_FAULT) return ERR_FAULT;
    return (Qd4310_SetCurrent(QD4310_AXIS_LEFT, 0.1f) == ERR_FAULT) ?
        ERR_OK : ERR_FAULT;
}

static int test_stale_timeout(void)
{
    const uint8_t k_feedback[QD4310_FEEDBACK_DLC] = {0U};
    Qd4310_Status_t status;
    uint8_t elapsed;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    G_test_motor_stale_event = false;
    ret = Event_Subscribe(EVENT_DRIVE_MOTOR_STALE, receive_motor_event);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0500U, k_feedback,
                                 QD4310_FEEDBACK_DLC);
    if (ret != ERR_OK) return ret;
    ret = Qd4310_ProcessFeedback(0x0501U, k_feedback,
                                 QD4310_FEEDBACK_DLC);
    if (ret != ERR_OK) return ret;
    for (elapsed = 0U; elapsed <= QD4310_FEEDBACK_STALE_MS; elapsed++) {
        AppTick_IRQHandler();
    }
    if (Qd4310_Test_CheckTimeouts() != ERR_TIMEOUT) return ERR_FAULT;
    ret = Qd4310_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (!status.axis[QD4310_AXIS_LEFT].stale ||
        !status.axis[QD4310_AXIS_RIGHT].stale ||
        status.axis[QD4310_AXIS_LEFT].online ||
        status.axis[QD4310_AXIS_RIGHT].online) return ERR_FAULT;
    ret = Event_Dispatch(EVENT_DISPATCH_LIMIT);
    if ((ret != ERR_OK) || !G_test_motor_stale_event) return ERR_FAULT;
    return ERR_OK;
}

static int test_entry_checks(void)
{
    const uint8_t k_feedback[QD4310_FEEDBACK_DLC] = {0U};
    Qd4310_CommandFrame_t frame;
    int ret = deinit_module_for_test();

    if (ret != ERR_OK) return ret;
    if (Qd4310_EncodeCommand(QD4310_AXIS_LEFT, QD4310_COMMAND_NOP,
                             0.0f, NULL) != ERR_PARAM) return ERR_FAULT;
    if (Qd4310_EncodeCommand(QD4310_AXIS_COUNT, QD4310_COMMAND_NOP,
                             0.0f, &frame) != ERR_RANGE) return ERR_FAULT;
    if (Qd4310_EncodeCommand(QD4310_AXIS_LEFT,
        (Qd4310_Command_t)0x05, 0.0f, &frame) != ERR_RANGE) return ERR_FAULT;
    if (Qd4310_EncodeCommand(QD4310_AXIS_LEFT, QD4310_COMMAND_NOP,
                             1.0f, &frame) != ERR_RANGE) return ERR_FAULT;
    if (Qd4310_ProcessFeedback(0x0500U, NULL, 8U) != ERR_PARAM) {
        return ERR_FAULT;
    }
    if (Qd4310_ProcessFeedback(0x0510U, k_feedback, 8U) != ERR_RANGE) {
        return ERR_FAULT;
    }
    if (Qd4310_ProcessFeedback(0x0500U, k_feedback, 7U) !=
        ERR_COMM_PARSE) return ERR_FAULT;
    if (Qd4310_ProcessFeedback(0x0500U, k_feedback, 8U) != ERR_NOT_INIT) {
        return ERR_FAULT;
    }
    if (Qd4310_SetCurrent(QD4310_AXIS_LEFT, 1.0f) != ERR_RANGE) {
        return ERR_FAULT;
    }
    if (Qd4310_SetCurrent(QD4310_AXIS_LEFT, 0.0f) != ERR_NOT_INIT) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

int Test_Qd4310_RunAll(void)
{
    int ret = test_command_encoding();

    if (ret == ERR_OK) ret = test_encoding_boundaries();
    if (ret == ERR_OK) ret = test_feedback_parsing();
    if (ret == ERR_OK) ret = test_feedback_fault();
    if (ret == ERR_OK) ret = test_disable_confirmation();
    if (ret == ERR_OK) ret = test_deinit_requires_confirmation();
    if (ret == ERR_OK) ret = test_dual_axis_interlock();
    if (ret == ERR_OK) ret = test_stale_timeout();
    if (ret == ERR_OK) ret = test_entry_checks();
    (void)Qd4310_DeInit();
    return ret;
}

#endif /* INCLUDE_TESTS */
