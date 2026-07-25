/**
 * @file    app_telemetry.c
 * @brief   Versioned vehicle status telemetry implementation
 * @version 2.0
 * @date    2026-07-24
 */

#include "app_telemetry.h"

#include <math.h>
#include <stddef.h>

#include "App/app_snapshot.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "Module/attitude.h"
#if (TB6612_HARDWARE_CONFIGURED != 0U)
#include "Module/motor_speed.h"
#endif
#include "System/sys_debug.h"

#define APP_TELEMETRY_KNOWN_VALID_MASK \
    (APP_VEHICLE_STATUS_VALID_ATTITUDE | APP_VEHICLE_STATUS_VALID_LINE | \
     APP_VEHICLE_STATUS_VALID_MOTOR)

_Static_assert(APP_VEHICLE_STATUS_LINE_CHANNEL_COUNT ==
               LINE_SENSOR_CHANNEL_COUNT,
               "Vehicle status and line sensor channel counts differ");
_Static_assert(APP_TELEMETRY_CHANNEL_COUNT <= 31U,
               "JustFloat channel count exceeds Debug_SendFloat limit");

/** @brief Copy the latest Euler solution without blocking line-only telemetry. */
static int collect_attitude(App_VehicleStatus_t *status)
{
    Attitude_Euler_t euler;
    int ret;

    if (status == NULL) return ERR_PARAM;
    ret = Attitude_GetEuler(&euler);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    status->attitude.roll_deg = euler.roll_deg;
    status->attitude.pitch_deg = euler.pitch_deg;
    status->attitude.yaw_deg = euler.yaw_deg;
    status->valid_mask |= APP_VEHICLE_STATUS_VALID_ATTITUDE;
    return ERR_OK;
}

/** @brief Copy only processed line results needed by vehicle supervision. */
static int collect_line(const App_Snapshot_t *snapshot,
                        App_VehicleStatus_t *status)
{
    uint8_t channel;

    if ((snapshot == NULL) || (status == NULL)) return ERR_PARAM;
    if (!snapshot->line_valid) return ERR_OK;
    status->line.sequence = snapshot->line.sequence;
    status->line.dropped_frames = snapshot->line.dropped_frames;
    status->line.position_0p1_mm = snapshot->line.position_0p1_mm;
    status->line.digital_mask = snapshot->line.digital_mask;
    status->line.active_count = snapshot->line.active_count;
    status->line.status = (uint8_t)snapshot->line.status;
    status->line.normalized_error = snapshot->line.normalized_error;
    status->line.filtered_error = snapshot->line.filtered_error;
    status->line.confidence = snapshot->line.confidence;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        status->line.normalized[channel] = snapshot->line.normalized[channel];
    }
    status->valid_mask |= APP_VEHICLE_STATUS_VALID_LINE;
    return ERR_OK;
}

/** @brief Copy wheel targets and measured speeds when TB6612 is available. */
static int collect_motor(App_VehicleStatus_t *status)
{
    if (status == NULL) return ERR_PARAM;
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    MotorSpeed_Status_t motor_status;
    int ret = MotorSpeed_GetStatus(&motor_status);

    if (ret == ERR_NOT_INIT) return ERR_OK;
    if (ret != ERR_OK) return ret;
    status->motor.left_target_cps =
        motor_status.axis[MOTOR_SPEED_AXIS_LEFT].requested_target_cps;
    status->motor.right_target_cps =
        motor_status.axis[MOTOR_SPEED_AXIS_RIGHT].requested_target_cps;
    status->motor.left_measured_cps =
        motor_status.axis[MOTOR_SPEED_AXIS_LEFT].measured_speed_cps;
    status->motor.right_measured_cps =
        motor_status.axis[MOTOR_SPEED_AXIS_RIGHT].measured_speed_cps;
    status->valid_mask |= APP_VEHICLE_STATUS_VALID_MOTOR;
#endif
    return ERR_OK;
}

/** @brief Reject invalid V1 status objects before exposing bytes on UART. */
static int validate_status(const App_VehicleStatus_t *status)
{
    uint32_t unknown_mask;

    if (status == NULL) return ERR_PARAM;
    if ((status->version != APP_VEHICLE_STATUS_VERSION) ||
        (status->size_bytes != (uint16_t)sizeof(*status))) return ERR_RANGE;
    unknown_mask = status->valid_mask & ~APP_TELEMETRY_KNOWN_VALID_MASK;
    if ((status->valid_mask == APP_VEHICLE_STATUS_VALID_NONE) ||
        (unknown_mask != 0U)) return ERR_RANGE;
    if (((status->valid_mask & APP_VEHICLE_STATUS_VALID_ATTITUDE) != 0U) &&
        (!isfinite(status->attitude.roll_deg) ||
         !isfinite(status->attitude.pitch_deg) ||
         !isfinite(status->attitude.yaw_deg))) return ERR_RANGE;
    if (((status->valid_mask & APP_VEHICLE_STATUS_VALID_LINE) != 0U) &&
        (!isfinite(status->line.normalized_error) ||
         !isfinite(status->line.filtered_error) ||
         !isfinite(status->line.confidence))) return ERR_RANGE;
    return ERR_OK;
}

int AppTelemetry_GetVehicleStatus(App_VehicleStatus_t *status)
{
    App_Snapshot_t snapshot;
    int ret;

    if (status == NULL) return ERR_PARAM;
    *status = (App_VehicleStatus_t){0};
    status->version = APP_VEHICLE_STATUS_VERSION;
    status->size_bytes = (uint16_t)sizeof(*status);
    ret = AppSnapshot_Get(&snapshot);
    if (ret != ERR_OK) return ret;
    status->sequence = snapshot.sequence;
    status->timestamp_ms = snapshot.timestamp_ms;
    ret = collect_line(&snapshot, status);
    if (ret != ERR_OK) return ret;
    ret = collect_attitude(status);
    if (ret != ERR_OK) return ret;
    ret = collect_motor(status);
    if (ret != ERR_OK) return ret;
    if (status->valid_mask == APP_VEHICLE_STATUS_VALID_NONE) return ERR_BUSY;
    return ERR_OK;
}

/** @brief Encode the processed line section and all eight normalized inputs. */
static int encode_line(const AppVehicleStatus_Line_t *line, float *values)
{
    uint8_t channel;

    if ((line == NULL) || (values == NULL)) return ERR_PARAM;
    values[APP_TELEMETRY_CHANNEL_LINE_POSITION_0P1_MM] =
        (float)line->position_0p1_mm;
    values[APP_TELEMETRY_CHANNEL_LINE_DIGITAL_MASK] =
        (float)line->digital_mask;
    values[APP_TELEMETRY_CHANNEL_LINE_ACTIVE_COUNT] =
        (float)line->active_count;
    values[APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_ERROR] =
        line->normalized_error;
    values[APP_TELEMETRY_CHANNEL_LINE_FILTERED_ERROR] = line->filtered_error;
    values[APP_TELEMETRY_CHANNEL_LINE_CONFIDENCE] = line->confidence;
    values[APP_TELEMETRY_CHANNEL_LINE_STATUS] = (float)line->status;
    values[APP_TELEMETRY_CHANNEL_LINE_SEQUENCE] = (float)line->sequence;
    values[APP_TELEMETRY_CHANNEL_LINE_DROPPED_FRAMES] =
        (float)line->dropped_frames;
    for (channel = 0U; channel < APP_VEHICLE_STATUS_LINE_CHANNEL_COUNT;
         channel++) {
        values[APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_1 + channel] =
            (float)line->normalized[channel];
    }
    return ERR_OK;
}

/** @brief Encode motor demand and feedback for the current test stage. */
static int encode_motor(const AppVehicleStatus_Motor_t *motor, float *values)
{
    if ((motor == NULL) || (values == NULL)) return ERR_PARAM;
    values[APP_TELEMETRY_CHANNEL_MOTOR_LEFT_TARGET_CPS] =
        (float)motor->left_target_cps;
    values[APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_TARGET_CPS] =
        (float)motor->right_target_cps;
    values[APP_TELEMETRY_CHANNEL_MOTOR_LEFT_MEASURED_CPS] =
        (float)motor->left_measured_cps;
    values[APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_MEASURED_CPS] =
        (float)motor->right_measured_cps;
    return ERR_OK;
}

int AppTelemetry_EncodeVehicleStatus(const App_VehicleStatus_t *status,
                                     float *values, uint8_t capacity,
                                     uint8_t *count)
{
    uint8_t index;
    int ret;

    if ((status == NULL) || (values == NULL) || (count == NULL)) return ERR_PARAM;
    if (capacity < (uint8_t)APP_TELEMETRY_CHANNEL_COUNT) return ERR_RANGE;
    ret = validate_status(status);
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < (uint8_t)APP_TELEMETRY_CHANNEL_COUNT; index++) {
        values[index] = 0.0f;
    }
    values[APP_TELEMETRY_CHANNEL_VERSION] = (float)status->version;
    values[APP_TELEMETRY_CHANNEL_VALID_MASK] = (float)status->valid_mask;
    if ((status->valid_mask & APP_VEHICLE_STATUS_VALID_ATTITUDE) != 0U) {
        values[APP_TELEMETRY_CHANNEL_ROLL_DEG] = status->attitude.roll_deg;
        values[APP_TELEMETRY_CHANNEL_PITCH_DEG] = status->attitude.pitch_deg;
        values[APP_TELEMETRY_CHANNEL_YAW_DEG] = status->attitude.yaw_deg;
    }
    if ((status->valid_mask & APP_VEHICLE_STATUS_VALID_LINE) != 0U) {
        ret = encode_line(&status->line, values);
        if (ret != ERR_OK) return ret;
    }
    if ((status->valid_mask & APP_VEHICLE_STATUS_VALID_MOTOR) != 0U) {
        ret = encode_motor(&status->motor, values);
        if (ret != ERR_OK) return ret;
    }
    *count = (uint8_t)APP_TELEMETRY_CHANNEL_COUNT;
    return ERR_OK;
}

int AppTelemetry_SendVehicleStatus(void)
{
    App_VehicleStatus_t status;
    float values[APP_TELEMETRY_CHANNEL_COUNT];
    uint8_t count;
    int ret = AppTelemetry_GetVehicleStatus(&status);

    if (ret != ERR_OK) return ret;
    ret = AppTelemetry_EncodeVehicleStatus(&status, values,
                                           APP_TELEMETRY_CHANNEL_COUNT, &count);
    if (ret != ERR_OK) return ret;
    return Debug_SendFloat(values, count);
}