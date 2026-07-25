/**
 * @file    qd4310_motor.c
 * @brief   QD4310 dual-axis CAN command, feedback, and safety implementation
 * @version 1.0
 * @date    2026-07-17
 */
#include "qd4310_motor.h"
#include <stddef.h>
#include "BSP/bsp_can.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_event.h"
#include "System/sys_time.h"
#define QD4310_SIGNED_RAW_MAX       32767
#define QD4310_ANGLE_RAW_MAX        65535.0f
#define QD4310_TWO_PI_RAD           6.28318530718f
#define QD4310_STATUS_ENABLED_MASK  0x01U
#define QD4310_STATUS_MODE_SHIFT    4U
#define QD4310_RX_SERVICE_LIMIT     2U
#define QD4310_NORMAL_TX_LIMIT      2U
#define QD4310_EVENT_BUS_OFF        0x0100U
static Qd4310_Status_t G_qd4310_status;
static bool G_qd4310_clear_pending[QD4310_AXIS_COUNT];
static bool G_qd4310_disable_request_valid[QD4310_AXIS_COUNT];
static uint32_t G_qd4310_disable_request_sequence[QD4310_AXIS_COUNT];
static uint32_t G_qd4310_initialized_ms;
static int validate_axis(Qd4310_Axis_t axis)
{
    return (axis < QD4310_AXIS_COUNT) ? ERR_OK : ERR_RANGE;
}
static int get_axis_from_feedback_id(uint16_t can_id, Qd4310_Axis_t *axis)
{
    uint16_t left_id = QD4310_FEEDBACK_ID_BASE + QD4310_LEFT_MOTOR_ID;
    uint16_t right_id = QD4310_FEEDBACK_ID_BASE + QD4310_RIGHT_MOTOR_ID;
    if (axis == NULL) return ERR_PARAM;
    if (can_id == left_id) {
        *axis = QD4310_AXIS_LEFT;
        return ERR_OK;
    }
    if (can_id == right_id) {
        *axis = QD4310_AXIS_RIGHT;
        return ERR_OK;
    }
    return ERR_RANGE;
}
static int send_encoded_frame(const Qd4310_CommandFrame_t *command_frame)
{
    BSP_CAN_Frame_t can_frame = {0U};
    BSP_CAN_Status_t can_status;
    int ret;
    if (command_frame == NULL) return ERR_PARAM;
    if (command_frame->data[0] != (uint8_t)QD4310_COMMAND_DISABLE) {
        ret = BSP_CAN_GetStatus(&can_status);
        if (ret != ERR_OK) return ret;
        if (can_status.tx_pending >= QD4310_NORMAL_TX_LIMIT) {
            G_qd4310_status.tx_busy_count++;
            return ERR_BUSY;
        }
    }
    can_frame.id = command_frame->id;
    can_frame.length = command_frame->length;
    can_frame.data[0] = command_frame->data[0];
    can_frame.data[1] = command_frame->data[1];
    can_frame.data[2] = command_frame->data[2];
    ret = BSP_CAN_SendAsync(&can_frame);
    if (ret == ERR_BUSY) G_qd4310_status.tx_busy_count++;
    return ret;
}
static int record_accepted_command(Qd4310_Axis_t axis,
                                   Qd4310_Command_t command)
{
    Qd4310_Feedback_t *feedback;
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    feedback = &G_qd4310_status.axis[axis];
    if (command == QD4310_COMMAND_DISABLE) {
        if (!feedback->disable_confirmed) {
            G_qd4310_disable_request_sequence[axis] = feedback->sequence;
            G_qd4310_disable_request_valid[axis] = true;
        }
    } else if ((command == QD4310_COMMAND_ENABLE) ||
               (command == QD4310_COMMAND_CURRENT) ||
               (command == QD4310_COMMAND_LOW_SPEED)) {
        feedback->disable_confirmed = false;
        G_qd4310_disable_request_valid[axis] = false;
    }
    return ERR_OK;
}
static int send_command(Qd4310_Axis_t axis, Qd4310_Command_t command,
                        float value)
{
    Qd4310_CommandFrame_t frame;
    int ret;
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = Qd4310_EncodeCommand(axis, command, value, &frame);
    if (ret != ERR_OK) return ret;
    ret = send_encoded_frame(&frame);
    if (ret != ERR_OK) return ret;
    return record_accepted_command(axis, command);
}
static int check_axes_healthy(void)
{
    uint8_t axis;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
        const Qd4310_Feedback_t *feedback = &G_qd4310_status.axis[axis];
        if (feedback->fault_latched) return ERR_FAULT;
        if (!feedback->online || feedback->stale) return ERR_COMM_LOST;
    }
    return ERR_OK;
}
static int16_t decode_signed_raw(uint8_t low, uint8_t high)
{
    uint16_t raw_unsigned = (uint16_t)low | ((uint16_t)high << 8U);
    int32_t raw_signed = (raw_unsigned <= INT16_MAX) ?
        (int32_t)raw_unsigned : (int32_t)raw_unsigned - 65536;
    return (int16_t)raw_signed;
}
static uint32_t pack_event_reason(Qd4310_Axis_t axis, uint16_t detail)
{
    return ((uint32_t)axis << 16U) | detail;
}
static int publish_axis_event(Event_ID_t id, Qd4310_Axis_t axis,
                              uint16_t detail)
{
    (void)Event_PublishValue(id, pack_event_reason(axis, detail));
    return ERR_OK;
}
static int commit_feedback(Qd4310_Axis_t axis, const uint8_t *data,
                           uint32_t now_ms)
{
    Qd4310_Feedback_t *feedback = &G_qd4310_status.axis[axis];
    feedback->status_raw = data[0];
    feedback->error_raw = data[1];
    feedback->current_raw = decode_signed_raw(data[2], data[3]);
    feedback->speed_raw = decode_signed_raw(data[4], data[5]);
    feedback->angle_raw = (uint16_t)data[6] | ((uint16_t)data[7] << 8U);
    feedback->current_a = (float)feedback->current_raw *
        QD4310_CURRENT_FULL_SCALE_A / (float)QD4310_SIGNED_RAW_MAX;
    feedback->speed_rpm = (float)feedback->speed_raw *
        QD4310_SPEED_FULL_SCALE_RPM / (float)QD4310_SIGNED_RAW_MAX;
    feedback->angle_rad = (float)feedback->angle_raw * QD4310_TWO_PI_RAD /
                          QD4310_ANGLE_RAW_MAX;
    feedback->enabled = ((feedback->status_raw &
                          QD4310_STATUS_ENABLED_MASK) != 0U);
    feedback->mode = feedback->status_raw >> QD4310_STATUS_MODE_SHIFT;
    feedback->sequence++;
    feedback->last_feedback_ms = now_ms;
    feedback->feedback_seen = true;
    feedback->online = true;
    feedback->stale = false;
    if (feedback->enabled) feedback->disable_confirmed = false;
    if (!feedback->enabled && G_qd4310_disable_request_valid[axis] &&
        ((feedback->sequence - G_qd4310_disable_request_sequence[axis]) !=
         0U)) {
        feedback->disable_confirmed = true;
        G_qd4310_disable_request_valid[axis] = false;
    }
    if (feedback->error_raw != 0U) {
        feedback->fault_latched = true;
        (void)publish_axis_event(EVENT_DRIVE_MOTOR_FAULT, axis,
                                 feedback->error_raw);
        return ERR_FAULT;
    }
    if (G_qd4310_clear_pending[axis]) {
        feedback->fault_latched = false;
        G_qd4310_clear_pending[axis] = false;
    }
    return feedback->fault_latched ? ERR_FAULT : ERR_OK;
}

static int process_feedback_at(uint16_t can_id, const uint8_t *data,
                               uint8_t length, uint32_t now_ms)
{
    Qd4310_Axis_t axis;
    int ret;

    if (data == NULL) return ERR_PARAM;
    ret = get_axis_from_feedback_id(can_id, &axis);
    if (ret != ERR_OK) return ret;
    if (length != QD4310_FEEDBACK_DLC) return ERR_COMM_PARSE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    return commit_feedback(axis, data, now_ms);
}

static int check_timeouts_at(uint32_t now_ms)
{
    uint8_t axis;
    bool stale_found = false;

    for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
        Qd4310_Feedback_t *feedback = &G_qd4310_status.axis[axis];
        uint32_t reference_ms = feedback->feedback_seen ?
            feedback->last_feedback_ms : G_qd4310_initialized_ms;
        bool stale = ((now_ms - reference_ms) > QD4310_FEEDBACK_STALE_MS);

        if (stale && !feedback->stale) {
            (void)publish_axis_event(EVENT_DRIVE_MOTOR_STALE,
                                     (Qd4310_Axis_t)axis, 0U);
        }
        feedback->stale = stale;
        if (stale) {
            feedback->online = false;
            stale_found = true;
        }
    }
    return stale_found ? ERR_TIMEOUT : ERR_OK;
}

static int synchronize_can_status(void)
{
    BSP_CAN_Status_t can_status;
    bool communication_lost;
    bool loss_transition;
    uint8_t axis;
    int ret = BSP_CAN_GetStatus(&can_status);

    if (ret != ERR_OK) return ret;
    communication_lost = can_status.bus_off || can_status.recovering;
    loss_transition = communication_lost &&
        !(G_qd4310_status.bus_off || G_qd4310_status.recovering);
    G_qd4310_status.bus_off = can_status.bus_off;
    G_qd4310_status.recovering = can_status.recovering;
    G_qd4310_status.error_passive = can_status.error_passive;
    if (communication_lost) {
        for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
            G_qd4310_status.axis[axis].online = false;
            G_qd4310_status.axis[axis].stale = true;
        }
        if (loss_transition) {
            (void)publish_axis_event(EVENT_DRIVE_MOTOR_FAULT,
                QD4310_AXIS_COUNT, QD4310_EVENT_BUS_OFF);
        }
        return ERR_COMM_LOST;
    }
    return can_status.error_passive ? ERR_BUSY : ERR_OK;
}

static int consume_received_frames(uint32_t now_ms)
{
    BSP_CAN_Frame_t frame;
    Qd4310_Axis_t axis;
    uint8_t processed = 0U;
    int first_error = ERR_OK;
    int ret;

    while (processed < QD4310_RX_SERVICE_LIMIT) {
        ret = BSP_CAN_Receive(&frame);
        if (ret == ERR_BUSY) break;
        if (ret != ERR_OK) return ret;
        processed++;
        if (get_axis_from_feedback_id(frame.id, &axis) != ERR_OK) {
            G_qd4310_status.ignored_frame_count++;
            continue;
        }
        ret = process_feedback_at(frame.id, frame.data, frame.length, now_ms);
        if (ret == ERR_COMM_PARSE) G_qd4310_status.malformed_frame_count++;
        if ((ret != ERR_OK) && (first_error == ERR_OK)) first_error = ret;
    }
    return first_error;
}

int Qd4310_Init(void)
{
    uint32_t now_ms;
    uint8_t axis;
    int ret;

    if (G_qd4310_status.initialized) return ERR_BUSY;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_qd4310_status = (Qd4310_Status_t){0};
    G_qd4310_initialized_ms = now_ms;
    for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
        G_qd4310_status.axis[axis].last_feedback_ms = now_ms;
        G_qd4310_clear_pending[axis] = false;
        G_qd4310_disable_request_valid[axis] = false;
        G_qd4310_disable_request_sequence[axis] = 0U;
    }
    G_qd4310_status.initialized = true;
    return ERR_OK;
}

int Qd4310_DeInit(void)
{
    bool disabled_confirmed;
    int ret;

    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = Qd4310_AreAxesDisabled(&disabled_confirmed);
    if (ret != ERR_OK) return ret;
    if (!disabled_confirmed) {
        ret = Qd4310_DisableAll();
        return (ret == ERR_OK) ? ERR_BUSY : ret;
    }
    G_qd4310_status.initialized = false;
    G_qd4310_status.axis[QD4310_AXIS_LEFT].online = false;
    G_qd4310_status.axis[QD4310_AXIS_RIGHT].online = false;
    return ERR_OK;
}

int Qd4310_SelfTest(void)
{
    uint8_t axis;
    int ret;

    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = synchronize_can_status();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
        const Qd4310_Feedback_t *feedback = &G_qd4310_status.axis[axis];
        if (!feedback->feedback_seen || !feedback->online) return ERR_BUSY;
        if (feedback->stale) return ERR_TIMEOUT;
        if (feedback->fault_latched) return ERR_FAULT;
        if (feedback->enabled || !feedback->disable_confirmed) return ERR_BUSY;
    }
    return ret;
}

int Qd4310_Service(void)
{
    uint32_t now_ms;
    int can_ret;
    int receive_ret;
    int stale_ret;
    int ret;

    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    can_ret = synchronize_can_status();
    if ((can_ret != ERR_OK) && (can_ret != ERR_BUSY)) return can_ret;
    receive_ret = consume_received_frames(now_ms);
    stale_ret = check_timeouts_at(now_ms);
    if (receive_ret != ERR_OK) return receive_ret;
    if (stale_ret != ERR_OK) return stale_ret;
    return can_ret;
}

int Qd4310_Enable(Qd4310_Axis_t axis)
{
    const Qd4310_Feedback_t *feedback;
    int ret;

    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    ret = check_axes_healthy();
    if (ret != ERR_OK) return ret;
    feedback = &G_qd4310_status.axis[axis];
    if (feedback->enabled || !feedback->disable_confirmed) return ERR_BUSY;
    return send_command(axis, QD4310_COMMAND_ENABLE, 0.0f);
}

int Qd4310_Disable(Qd4310_Axis_t axis)
{
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    return send_command(axis, QD4310_COMMAND_DISABLE, 0.0f);
}

int Qd4310_DisableAll(void)
{
    int left_ret;
    int right_ret;

    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    left_ret = Qd4310_Disable(QD4310_AXIS_LEFT);
    right_ret = Qd4310_Disable(QD4310_AXIS_RIGHT);
    return (left_ret != ERR_OK) ? left_ret : right_ret;
}

int Qd4310_SetCurrent(Qd4310_Axis_t axis, float current_a)
{
    int ret;

    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!(current_a >= -QD4310_CURRENT_LIMIT_A &&
          current_a <= QD4310_CURRENT_LIMIT_A)) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = check_axes_healthy();
    if (ret != ERR_OK) return ret;
    if (!G_qd4310_status.axis[axis].enabled) return ERR_BUSY;
    return send_command(axis, QD4310_COMMAND_CURRENT, current_a);
}

int Qd4310_SetLowSpeed(Qd4310_Axis_t axis, float speed_rpm)
{
    int ret;

    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!(speed_rpm >= -QD4310_LOW_SPEED_LIMIT_RPM &&
          speed_rpm <= QD4310_LOW_SPEED_LIMIT_RPM)) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = check_axes_healthy();
    if (ret != ERR_OK) return ret;
    if (!G_qd4310_status.axis[axis].enabled) return ERR_BUSY;
    return send_command(axis, QD4310_COMMAND_LOW_SPEED, speed_rpm);
}

int Qd4310_RequestFeedback(Qd4310_Axis_t axis)
{
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    return send_command(axis, QD4310_COMMAND_NOP, 0.0f);
}

int Qd4310_ClearError(Qd4310_Axis_t axis)
{
    int ret;

    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = send_command(axis, QD4310_COMMAND_CLEAR_ERROR, 0.0f);
    if (ret == ERR_OK) G_qd4310_clear_pending[axis] = true;
    return ret;
}

int Qd4310_SetZero(Qd4310_Axis_t axis)
{
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    if (check_axes_healthy() != ERR_OK) return ERR_FAULT;
    if (!G_qd4310_status.axis[axis].disable_confirmed) return ERR_BUSY;
    return send_command(axis, QD4310_COMMAND_SET_ZERO, 0.0f);
}

int Qd4310_GetFeedback(Qd4310_Axis_t axis, Qd4310_Feedback_t *feedback)
{
    if (feedback == NULL) return ERR_PARAM;
    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    *feedback = G_qd4310_status.axis[axis];
    return ERR_OK;
}

int Qd4310_GetStatus(Qd4310_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    *status = G_qd4310_status;
    return ERR_OK;
}

int Qd4310_AreAxesDisabled(bool *confirmed)
{
    uint8_t axis;

    if (confirmed == NULL) return ERR_PARAM;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    *confirmed = true;
    for (axis = 0U; axis < QD4310_AXIS_COUNT; axis++) {
        const Qd4310_Feedback_t *feedback = &G_qd4310_status.axis[axis];
        if (!feedback->online || feedback->stale || feedback->enabled ||
            !feedback->disable_confirmed) *confirmed = false;
    }
    return ERR_OK;
}

int Qd4310_ProcessFeedback(uint16_t can_id, const uint8_t *data,
                           uint8_t length)
{
    Qd4310_Axis_t axis;
    uint32_t now_ms;
    int ret;

    if (data == NULL) return ERR_PARAM;
    ret = get_axis_from_feedback_id(can_id, &axis);
    if (ret != ERR_OK) return ret;
    if (length != QD4310_FEEDBACK_DLC) return ERR_COMM_PARSE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    return process_feedback_at(can_id, data, length, now_ms);
}

#ifdef INCLUDE_TESTS
int Qd4310_Test_CheckTimeouts(void)
{
    uint32_t now_ms;
    int ret;

    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    return check_timeouts_at(now_ms);
}

int Qd4310_Test_RecordCommand(Qd4310_Axis_t axis,
                              Qd4310_Command_t command)
{
    Qd4310_CommandFrame_t frame;
    int ret;

    if (validate_axis(axis) != ERR_OK) return ERR_RANGE;
    if (!G_qd4310_status.initialized) return ERR_NOT_INIT;
    ret = Qd4310_EncodeCommand(axis, command, 0.0f, &frame);
    if (ret != ERR_OK) return ret;
    return record_accepted_command(axis, command);
}
#endif
