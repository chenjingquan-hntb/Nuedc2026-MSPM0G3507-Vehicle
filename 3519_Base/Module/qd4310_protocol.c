/**
 * @file    qd4310_protocol.c
 * @brief   Stateless QD4310 command frame encoding
 * @version 1.0
 * @date    2026-07-17
 */

#include "qd4310_motor.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"

#define QD4310_SIGNED_RAW_MAX 32767

static int validate_command(Qd4310_Command_t command)
{
    if ((command != QD4310_COMMAND_NOP) &&
        (command != QD4310_COMMAND_ENABLE) &&
        (command != QD4310_COMMAND_DISABLE) &&
        (command != QD4310_COMMAND_CURRENT) &&
        (command != QD4310_COMMAND_LOW_SPEED) &&
        (command != QD4310_COMMAND_SET_ZERO) &&
        (command != QD4310_COMMAND_CLEAR_ERROR)) return ERR_RANGE;
    return ERR_OK;
}

static int get_motor_id(Qd4310_Axis_t axis, uint8_t *motor_id)
{
    if (motor_id == NULL) return ERR_PARAM;
    if (axis >= QD4310_AXIS_COUNT) return ERR_RANGE;
    *motor_id = (axis == QD4310_AXIS_LEFT) ? QD4310_LEFT_MOTOR_ID :
                                           QD4310_RIGHT_MOTOR_ID;
    return ERR_OK;
}

static int scale_signed_value(float value, float full_scale, int16_t *raw)
{
    float scaled;
    int32_t rounded;

    if (raw == NULL) return ERR_PARAM;
    if (!(value >= -full_scale && value <= full_scale)) return ERR_RANGE;
    scaled = value * (float)QD4310_SIGNED_RAW_MAX / full_scale;
    rounded = (int32_t)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
    if (rounded > QD4310_SIGNED_RAW_MAX) rounded = QD4310_SIGNED_RAW_MAX;
    if (rounded < -QD4310_SIGNED_RAW_MAX) rounded = -QD4310_SIGNED_RAW_MAX;
    *raw = (int16_t)rounded;
    return ERR_OK;
}

static int encode_command_value(Qd4310_Command_t command, float value,
                                int16_t *raw)
{
    if (raw == NULL) return ERR_PARAM;
    if (command == QD4310_COMMAND_CURRENT) {
        return scale_signed_value(value, QD4310_CURRENT_FULL_SCALE_A, raw);
    }
    if (command == QD4310_COMMAND_LOW_SPEED) {
        return scale_signed_value(value, QD4310_SPEED_FULL_SCALE_RPM, raw);
    }
    if (value != 0.0f) return ERR_RANGE;
    *raw = 0;
    return ERR_OK;
}

int Qd4310_EncodeCommand(Qd4310_Axis_t axis, Qd4310_Command_t command,
                         float value, Qd4310_CommandFrame_t *frame)
{
    uint8_t motor_id;
    uint16_t raw_unsigned;
    int16_t raw;
    int ret;

    if (frame == NULL) return ERR_PARAM;
    if (axis >= QD4310_AXIS_COUNT) return ERR_RANGE;
    ret = validate_command(command);
    if (ret != ERR_OK) return ret;
    ret = encode_command_value(command, value, &raw);
    if (ret != ERR_OK) return ret;
    ret = get_motor_id(axis, &motor_id);
    if (ret != ERR_OK) return ret;
    raw_unsigned = (uint16_t)raw;
    frame->id = QD4310_CONTROL_ID_BASE + motor_id;
    frame->length = QD4310_CONTROL_DLC;
    frame->data[0] = (uint8_t)command;
    frame->data[1] = (uint8_t)(raw_unsigned & 0xFFU);
    frame->data[2] = (uint8_t)(raw_unsigned >> 8U);
    return ERR_OK;
}
