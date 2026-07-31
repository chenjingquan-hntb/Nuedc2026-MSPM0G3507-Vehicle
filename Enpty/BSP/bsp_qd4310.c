/**
 * @file    bsp_qd4310.c
 * @brief   QD4310 Classic CAN balance-actuator driver
 * @version 1.0
 * @date    2026-07-30
 */

#include "bsp_qd4310.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "BSP/bsp_can.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_tick.h"

#define QD4310_CONTROL_ID_BASE       0x400U
#define QD4310_FEEDBACK_ID_BASE      0x500U
#define QD4310_CONTROL_DLC           3U
#define QD4310_FEEDBACK_DLC          8U
#define QD4310_NODE_ID_MAX           0x0FU
#define QD4310_TWO_PI_MRAD           6283U
#define QD4310_CURRENT_LIMIT_MA       10000L
#define QD4310_SPEED_LIMIT_RPM        1000

#define QD4310_STATUS_ENABLE_MASK     0x01U
#define QD4310_STATUS_MODE_SHIFT      4U
#define QD4310_STATUS_MODE_MASK       0x0FU

typedef enum {
    QD4310_COMMAND_NOP = 0x00,
    QD4310_COMMAND_ENABLE = 0x01,
    QD4310_COMMAND_DISABLE = 0x02,
    QD4310_COMMAND_CURRENT = 0x03,
    QD4310_COMMAND_SPEED = 0x04,
    QD4310_COMMAND_ANGLE = 0x05,
    QD4310_COMMAND_LOW_SPEED = 0x06,
    QD4310_COMMAND_ANGLE_STEP = 0x07,
    QD4310_COMMAND_CLEAR_ERROR = 0xFB,
    QD4310_COMMAND_SET_ZERO = 0xFE,
    QD4310_COMMAND_REBOOT = 0xFF
} QD4310_Command_t;

typedef struct {
    BSP_QD4310_Status_t status;
    uint32_t init_tick;
    uint32_t last_tx_tick;
    uint8_t target_command;
    uint16_t target_value;
    uint8_t one_shot_command;
    uint16_t one_shot_value;
    uint8_t next_discovery_node_id;
    uint8_t preferred_probe_count;
    bool has_feedback;
    bool target_valid;
    bool target_pending;
    bool one_shot_pending;
    bool disable_pending;
} QD4310_Context_t;

static QD4310_Context_t G_qd4310;

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static int32_t scale_signed_to_raw(int32_t value, int32_t full_scale)
{
    int32_t product = value * INT16_MAX;

    if (product >= 0) {
        product += full_scale / 2;
    } else {
        product -= full_scale / 2;
    }
    return product / full_scale;
}

static BSP_QD4310_Mode_t decode_mode(uint8_t status_byte)
{
    uint8_t mode = (uint8_t)((status_byte >> QD4310_STATUS_MODE_SHIFT) &
                             QD4310_STATUS_MODE_MASK);

    if (mode <= (uint8_t)BSP_QD4310_MODE_LOW_SPEED) {
        return (BSP_QD4310_Mode_t)mode;
    }
    return BSP_QD4310_MODE_UNKNOWN;
}

static void refresh_feedback_age(uint32_t now)
{
    if (!G_qd4310.has_feedback) {
        G_qd4310.status.feedback_age_ms = UINT32_MAX;
        G_qd4310.status.online = false;
        return;
    }

    G_qd4310.status.feedback_age_ms =
        now - G_qd4310.status.last_feedback_tick;
    G_qd4310.status.online =
        (G_qd4310.status.feedback_age_ms <=
         QD4310_FEEDBACK_TIMEOUT_MS);
}

static void invalidate_feedback(void)
{
    G_qd4310.has_feedback = false;
    G_qd4310.status.online = false;
    G_qd4310.status.feedback_age_ms = UINT32_MAX;
}

static void latch_safety_stop(BSP_QD4310_StopReason_t reason)
{
    bool was_armed = G_qd4310.status.armed;
    bool new_stop = !G_qd4310.status.safety_latched ||
                    (G_qd4310.status.stop_reason != reason);
    bool preserve_clear_error =
        G_qd4310.one_shot_pending &&
        (G_qd4310.one_shot_command == QD4310_COMMAND_CLEAR_ERROR) &&
        (reason == BSP_QD4310_STOP_MOTOR_FAULT);

    if (new_stop) G_qd4310.status.safety_stop_count++;

    G_qd4310.status.armed = false;
    G_qd4310.status.safety_latched = true;
    G_qd4310.status.stop_reason = reason;
    if (reason == BSP_QD4310_STOP_CAN_FAULT) invalidate_feedback();
    G_qd4310.target_valid = false;
    G_qd4310.target_pending = false;
    if (!preserve_clear_error) G_qd4310.one_shot_pending = false;
    if (new_stop || was_armed) G_qd4310.disable_pending = true;
}

static int send_command_to_node(uint8_t node_id, uint8_t command,
                                uint16_t value, uint32_t now)
{
    BSP_CAN_Frame_t frame;
    int ret;

    if (node_id > QD4310_NODE_ID_MAX) return ERR_RANGE;

    (void)memset(&frame, 0, sizeof(frame));
    frame.id = (uint16_t)(QD4310_CONTROL_ID_BASE + node_id);
    frame.length = QD4310_CONTROL_DLC;
    frame.data[0] = command;
    frame.data[1] = (uint8_t)(value & 0x00FFU);
    frame.data[2] = (uint8_t)((value >> 8U) & 0x00FFU);

    ret = BSP_CAN_SendAsync(&frame);
    if (ret == ERR_OK) {
        G_qd4310.last_tx_tick = now;
        G_qd4310.status.command_queue_count++;
    } else if ((ret == ERR_BUSY) || (ret == ERR_COMM_LOST)) {
        G_qd4310.status.send_busy_count++;
    }
    return ret;
}

static int send_command(uint8_t command, uint16_t value, uint32_t now)
{
    return send_command_to_node(G_qd4310.status.node_id, command, value, now);
}

static void parse_feedback(const BSP_CAN_Frame_t *frame, uint32_t now)
{
    uint8_t status_byte;
    uint8_t feedback_node_id;

    if ((frame->id < QD4310_FEEDBACK_ID_BASE) ||
        (frame->id > (QD4310_FEEDBACK_ID_BASE + QD4310_NODE_ID_MAX))) {
        G_qd4310.status.ignored_frame_count++;
        return;
    }
    if (frame->length != QD4310_FEEDBACK_DLC) {
        G_qd4310.status.malformed_frame_count++;
        return;
    }

    feedback_node_id =
        (uint8_t)(frame->id - QD4310_FEEDBACK_ID_BASE);
    if (!G_qd4310.status.node_id_detected) {
        /* This product has exactly one QD4310. Lock onto the first valid
         * protocol feedback and immediately force a safe disabled state. */
        G_qd4310.status.node_id = feedback_node_id;
        G_qd4310.status.node_id_detected = true;
        G_qd4310.disable_pending = true;
    } else if (feedback_node_id != G_qd4310.status.node_id) {
        G_qd4310.status.ignored_frame_count++;
        return;
    }

    status_byte = frame->data[0];
    G_qd4310.status.enabled =
        ((status_byte & QD4310_STATUS_ENABLE_MASK) != 0U);
    G_qd4310.status.mode = decode_mode(status_byte);
    G_qd4310.status.error_flags = frame->data[1];
    G_qd4310.status.current_raw =
        (int16_t)read_u16_le(&frame->data[2]);
    G_qd4310.status.speed_raw =
        (int16_t)read_u16_le(&frame->data[4]);
    G_qd4310.status.angle_raw = read_u16_le(&frame->data[6]);
    G_qd4310.status.last_feedback_tick = now;
    G_qd4310.status.feedback_age_ms = 0U;
    G_qd4310.status.feedback_count++;
    G_qd4310.status.online = true;
    G_qd4310.has_feedback = true;

    if (G_qd4310.status.error_flags != 0U) {
        latch_safety_stop(BSP_QD4310_STOP_MOTOR_FAULT);
    }
}

/* The current product has one QD4310 as the only CAN application device,
 * so this driver intentionally owns the BSP CAN receive queue. */
static void drain_feedback(uint32_t now)
{
    BSP_CAN_Frame_t frame;
    uint8_t processed = 0U;
    int ret;

    while (processed < QD4310_RX_SERVICE_LIMIT) {
        ret = BSP_CAN_Receive(&frame);
        if (ret == ERR_NOT_FOUND) break;
        if (ret != ERR_OK) {
            if (ret == ERR_NOT_INIT) {
                latch_safety_stop(BSP_QD4310_STOP_CAN_FAULT);
            }
            break;
        }
        parse_feedback(&frame, now);
        processed++;
    }
}

static bool can_is_operational(void)
{
    BSP_CAN_Status_t can_status;
    int ret = BSP_CAN_GetStatus(&can_status);

    if (ret == ERR_NOT_INIT) return false;
    if ((ret == ERR_COMM_LOST) || can_status.bus_off ||
        can_status.recovering) {
        return false;
    }
    return true;
}

static bool can_is_control_ready(void)
{
    BSP_CAN_Status_t can_status;
    int ret = BSP_CAN_GetStatus(&can_status);

    if (ret == ERR_NOT_INIT) return false;
    if ((ret == ERR_COMM_LOST) || can_status.bus_off ||
        can_status.recovering || can_status.error_passive) {
        return false;
    }
    return true;
}

static int set_control_target(uint8_t command, uint16_t value)
{
    uint32_t now;

    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    if (!G_qd4310.status.armed) return ERR_STRATEGY;
    if (!G_qd4310.status.online) return ERR_COMM_LOST;
    if (G_qd4310.status.error_flags != 0U) return ERR_FAULT;

    now = AppTick_Get();
    G_qd4310.target_command = command;
    G_qd4310.target_value = value;
    G_qd4310.target_valid = true;
    G_qd4310.target_pending = true;
    G_qd4310.status.last_target_update_tick = now;
    return ERR_OK;
}

static int queue_one_shot(uint8_t command, bool require_disabled)
{
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    if (G_qd4310.status.armed || G_qd4310.one_shot_pending) return ERR_BUSY;
    if (!can_is_operational()) return ERR_COMM_LOST;

    refresh_feedback_age(AppTick_Get());
    if (!G_qd4310.status.online) return ERR_COMM_LOST;
    if (require_disabled && G_qd4310.status.enabled) return ERR_BUSY;

    G_qd4310.one_shot_command = command;
    G_qd4310.one_shot_value = 0U;
    G_qd4310.one_shot_pending = true;
    return ERR_OK;
}

int BSP_QD4310_Init(void)
{
    uint32_t now;

    if (G_qd4310.status.initialized) return ERR_BUSY;
    if (QD4310_NODE_ID > 0x0FU) return ERR_RANGE;
    if (!can_is_operational()) return ERR_NOT_INIT;

    now = AppTick_Get();
    (void)memset(&G_qd4310, 0, sizeof(G_qd4310));
    G_qd4310.status.initialized = true;
    G_qd4310.status.node_id = QD4310_NODE_ID;
    G_qd4310.status.node_id_detected =
        (QD4310_AUTO_DISCOVERY_ENABLED == 0U);
    G_qd4310.status.discovery_probe_id = QD4310_NODE_ID;
    G_qd4310.status.mode = BSP_QD4310_MODE_UNKNOWN;
    G_qd4310.status.stop_reason = BSP_QD4310_STOP_USER;
    G_qd4310.status.feedback_age_ms = UINT32_MAX;
    G_qd4310.init_tick = now;
    G_qd4310.last_tx_tick =
        now - QD4310_DISCOVERY_POLL_PERIOD_MS;
    G_qd4310.next_discovery_node_id =
        (QD4310_NODE_ID == 0U) ? 1U : 0U;
    G_qd4310.preferred_probe_count = 0U;
    G_qd4310.disable_pending = G_qd4310.status.node_id_detected;
    return ERR_OK;
}

int BSP_QD4310_DeInit(void)
{
    int ret;

    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    ret = BSP_QD4310_Disarm();
    if (ret == ERR_OK) {
        (void)send_command(QD4310_COMMAND_DISABLE, 0U, AppTick_Get());
    }
    (void)memset(&G_qd4310, 0, sizeof(G_qd4310));
    return ret;
}

int BSP_QD4310_Service(void)
{
    uint32_t now;
    uint32_t elapsed_since_tx;
    int ret;

    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;

    now = AppTick_Get();
    drain_feedback(now);
    refresh_feedback_age(now);

    {
        BSP_CAN_Status_t can_status;
        int can_ret = BSP_CAN_GetStatus(&can_status);

        if ((can_ret == ERR_NOT_INIT) || (can_ret == ERR_COMM_LOST) ||
            can_status.bus_off || can_status.recovering) {
            latch_safety_stop(BSP_QD4310_STOP_CAN_FAULT);
            return ERR_OK;
        }
        /* An error-passive bus is unsafe for closed-loop motion, but it must
         * not stop discovery while disarmed. Keeping NOP probes alive lets a
         * QD4310 that powers up after the MCU ACK a frame and recover the bus. */
        if (can_status.error_passive && G_qd4310.status.armed) {
            latch_safety_stop(BSP_QD4310_STOP_CAN_FAULT);
            return ERR_OK;
        }
    }

    elapsed_since_tx = now - G_qd4310.last_tx_tick;

    if (!G_qd4310.status.node_id_detected) {
        if ((QD4310_AUTO_DISCOVERY_ENABLED != 0U) &&
            (elapsed_since_tx >= QD4310_DISCOVERY_POLL_PERIOD_MS)) {
            uint8_t probe_id;
            bool preferred_probe =
                (G_qd4310.preferred_probe_count <
                 QD4310_DISCOVERY_PREFERRED_PROBES);

            if (preferred_probe) {
                probe_id = QD4310_NODE_ID;
            } else {
                probe_id = G_qd4310.next_discovery_node_id;
                if (probe_id == QD4310_NODE_ID) {
                    probe_id = (uint8_t)((probe_id + 1U) &
                                         QD4310_NODE_ID_MAX);
                }
            }

            ret = send_command_to_node(probe_id, QD4310_COMMAND_NOP, 0U, now);
            if (ret == ERR_OK) {
                G_qd4310.status.discovery_probe_id = probe_id;
                G_qd4310.status.discovery_probe_count++;
                if (preferred_probe) {
                    G_qd4310.preferred_probe_count++;
                } else {
                    G_qd4310.preferred_probe_count = 0U;
                    G_qd4310.next_discovery_node_id =
                        (uint8_t)((probe_id + 1U) & QD4310_NODE_ID_MAX);
                    if (G_qd4310.next_discovery_node_id == QD4310_NODE_ID) {
                        G_qd4310.next_discovery_node_id =
                            (uint8_t)((G_qd4310.next_discovery_node_id + 1U) &
                                     QD4310_NODE_ID_MAX);
                    }
                }
            }
        }
        return ERR_OK;
    }

    if (!G_qd4310.status.online) {
        if (G_qd4310.status.armed) {
            latch_safety_stop(BSP_QD4310_STOP_FEEDBACK_TIMEOUT);
        } else if ((now - G_qd4310.init_tick) >=
                   QD4310_STARTUP_GRACE_MS) {
            latch_safety_stop(BSP_QD4310_STOP_FEEDBACK_TIMEOUT);
        }
    }

    if (G_qd4310.status.armed &&
        ((now - G_qd4310.status.last_target_update_tick) >
         QD4310_CONTROL_WATCHDOG_MS)) {
        latch_safety_stop(BSP_QD4310_STOP_COMMAND_TIMEOUT);
    }

    /* Explicit maintenance commands are only accepted while disarmed. */
    if (G_qd4310.one_shot_pending) {
        ret = send_command(G_qd4310.one_shot_command,
                           G_qd4310.one_shot_value, now);
        if (ret == ERR_OK) G_qd4310.one_shot_pending = false;
        return ERR_OK;
    }

    if (!G_qd4310.status.armed) {
        uint32_t poll_period = G_qd4310.status.online ?
            QD4310_IDLE_POLL_PERIOD_MS : QD4310_OFFLINE_POLL_PERIOD_MS;

        if (G_qd4310.disable_pending ||
            (elapsed_since_tx >= poll_period)) {
            ret = send_command(QD4310_COMMAND_DISABLE, 0U, now);
            if (ret == ERR_OK) G_qd4310.disable_pending = false;
        }
        return ERR_OK;
    }

    /* Keep safety/feedback service at 1 kHz, but cap active CAN traffic at
     * the configured command rate. target_pending stores the newest command
     * and remains set when the CAN transmit queue is temporarily busy. */
    if (!G_qd4310.status.enabled) {
        if (elapsed_since_tx >= QD4310_ACTIVE_COMMAND_PERIOD_MS) {
            (void)send_command(QD4310_COMMAND_ENABLE, 0U, now);
        }
        return ERR_OK;
    }

    if (G_qd4310.target_valid &&
        (elapsed_since_tx >= QD4310_ACTIVE_COMMAND_PERIOD_MS)) {
        ret = send_command(G_qd4310.target_command,
                           G_qd4310.target_value, now);
        if (ret == ERR_OK) G_qd4310.target_pending = false;
    }
    return ERR_OK;
}

int BSP_QD4310_SelfTest(void)
{
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    if (!can_is_control_ready()) return ERR_COMM_LOST;
    refresh_feedback_age(AppTick_Get());
    if (!G_qd4310.status.online) return ERR_COMM_LOST;
    if (G_qd4310.status.error_flags != 0U) return ERR_FAULT;
    return ERR_OK;
}

int BSP_QD4310_Arm(void)
{
    uint32_t now;

    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    if (G_qd4310.status.armed) return ERR_BUSY;
    if (!can_is_control_ready()) return ERR_COMM_LOST;

    now = AppTick_Get();
    refresh_feedback_age(now);
    if (!G_qd4310.status.online) return ERR_COMM_LOST;
    if (G_qd4310.status.error_flags != 0U) return ERR_FAULT;
    if (G_qd4310.status.enabled) return ERR_BUSY;

    G_qd4310.status.armed = true;
    G_qd4310.status.safety_latched = false;
    G_qd4310.status.stop_reason = BSP_QD4310_STOP_NONE;
    G_qd4310.target_command = QD4310_COMMAND_CURRENT;
    G_qd4310.target_value = 0U;
    G_qd4310.target_valid = true;
    G_qd4310.target_pending = true;
    G_qd4310.one_shot_pending = false;
    G_qd4310.disable_pending = false;
    G_qd4310.status.last_target_update_tick = now;
    return ERR_OK;
}

int BSP_QD4310_Disarm(void)
{
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;

    G_qd4310.status.armed = false;
    G_qd4310.status.safety_latched = false;
    G_qd4310.status.stop_reason = BSP_QD4310_STOP_USER;
    G_qd4310.target_valid = false;
    G_qd4310.target_pending = false;
    G_qd4310.one_shot_pending = false;
    G_qd4310.disable_pending = true;
    return ERR_OK;
}

int BSP_QD4310_EmergencyStop(void)
{
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    latch_safety_stop(BSP_QD4310_STOP_USER);
    return ERR_OK;
}

int BSP_QD4310_SetCurrentRaw(int16_t current_raw)
{
    return set_control_target(QD4310_COMMAND_CURRENT,
                              (uint16_t)current_raw);
}

int BSP_QD4310_SetCurrentMilliamp(int32_t current_mA)
{
    int32_t raw;

    if ((current_mA < -QD4310_CURRENT_LIMIT_MA) ||
        (current_mA > QD4310_CURRENT_LIMIT_MA)) return ERR_RANGE;
    raw = scale_signed_to_raw(current_mA, QD4310_CURRENT_LIMIT_MA);
    return BSP_QD4310_SetCurrentRaw((int16_t)raw);
}

int BSP_QD4310_SetSpeedRpm(int16_t speed_rpm)
{
    int32_t raw;

    if ((speed_rpm < -QD4310_SPEED_LIMIT_RPM) ||
        (speed_rpm > QD4310_SPEED_LIMIT_RPM)) return ERR_RANGE;
    raw = scale_signed_to_raw(speed_rpm, QD4310_SPEED_LIMIT_RPM);
    return set_control_target(QD4310_COMMAND_SPEED, (uint16_t)(int16_t)raw);
}

int BSP_QD4310_SetLowSpeedRpm(int16_t speed_rpm)
{
    int32_t raw;

    if ((speed_rpm < -QD4310_SPEED_LIMIT_RPM) ||
        (speed_rpm > QD4310_SPEED_LIMIT_RPM)) return ERR_RANGE;
    raw = scale_signed_to_raw(speed_rpm, QD4310_SPEED_LIMIT_RPM);
    return set_control_target(QD4310_COMMAND_LOW_SPEED,
                              (uint16_t)(int16_t)raw);
}

int BSP_QD4310_SetAngleMilliRad(uint16_t angle_mrad)
{
    uint32_t raw;

    if (angle_mrad > QD4310_TWO_PI_MRAD) return ERR_RANGE;
    raw = (((uint32_t)angle_mrad * UINT16_MAX) +
           (QD4310_TWO_PI_MRAD / 2U)) / QD4310_TWO_PI_MRAD;
    return set_control_target(QD4310_COMMAND_ANGLE, (uint16_t)raw);
}

int BSP_QD4310_StepAngleMilliRad(int32_t delta_mrad)
{
    int32_t raw;

    if ((delta_mrad < -(int32_t)QD4310_TWO_PI_MRAD) ||
        (delta_mrad > (int32_t)QD4310_TWO_PI_MRAD)) return ERR_RANGE;
    raw = scale_signed_to_raw(delta_mrad,
                              (int32_t)QD4310_TWO_PI_MRAD);
    return set_control_target(QD4310_COMMAND_ANGLE_STEP,
                              (uint16_t)(int16_t)raw);
}

int BSP_QD4310_RequestFeedback(void)
{
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;
    if (G_qd4310.one_shot_pending) return ERR_BUSY;
    G_qd4310.one_shot_command = QD4310_COMMAND_NOP;
    G_qd4310.one_shot_value = 0U;
    G_qd4310.one_shot_pending = true;
    return ERR_OK;
}

int BSP_QD4310_ClearError(void)
{
    return queue_one_shot(QD4310_COMMAND_CLEAR_ERROR, true);
}

int BSP_QD4310_SetZero(void)
{
    return queue_one_shot(QD4310_COMMAND_SET_ZERO, true);
}

int BSP_QD4310_Reboot(void)
{
    return queue_one_shot(QD4310_COMMAND_REBOOT, true);
}

int BSP_QD4310_GetStatus(BSP_QD4310_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_qd4310.status.initialized) return ERR_NOT_INIT;

    refresh_feedback_age(AppTick_Get());
    *status = G_qd4310.status;
    return ERR_OK;
}

int32_t BSP_QD4310_CurrentRawToMilliamp(int16_t current_raw)
{
    return ((int32_t)current_raw * QD4310_CURRENT_LIMIT_MA) / INT16_MAX;
}

int16_t BSP_QD4310_SpeedRawToRpm(int16_t speed_raw)
{
    return (int16_t)(((int32_t)speed_raw * QD4310_SPEED_LIMIT_RPM) /
                     INT16_MAX);
}

uint16_t BSP_QD4310_AngleRawToMilliRad(uint16_t angle_raw)
{
    return (uint16_t)(((uint32_t)angle_raw * QD4310_TWO_PI_MRAD) /
                      UINT16_MAX);
}
