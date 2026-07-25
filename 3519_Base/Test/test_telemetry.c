/**
 * @file  test_telemetry.c
 * @brief Vehicle status telemetry contract tests
 */

#ifdef INCLUDE_TESTS

#include "test_telemetry.h"

#include <stddef.h>

#include "App/app_telemetry.h"
#include "Config/config_errors.h"

/** @brief Build a valid deterministic V1 status for telemetry tests. */
static int initialize_status(App_VehicleStatus_t *status, uint32_t valid_mask)
{
    if (status == NULL) return ERR_PARAM;
    *status = (App_VehicleStatus_t){0};
    status->version = APP_VEHICLE_STATUS_VERSION;
    status->size_bytes = (uint16_t)sizeof(*status);
    status->valid_mask = valid_mask;
    return ERR_OK;
}

static int test_argument_checks(void)
{
    App_VehicleStatus_t status;
    float values[APP_TELEMETRY_CHANNEL_COUNT];
    uint8_t count;
    int ret = initialize_status(&status, APP_VEHICLE_STATUS_VALID_ATTITUDE);

    if (ret != ERR_OK) return ret;
    if (AppTelemetry_EncodeVehicleStatus(NULL, values,
            APP_TELEMETRY_CHANNEL_COUNT, &count) != ERR_PARAM) return ERR_FAULT;
    if (AppTelemetry_EncodeVehicleStatus(&status, NULL,
            APP_TELEMETRY_CHANNEL_COUNT, &count) != ERR_PARAM) return ERR_FAULT;
    if (AppTelemetry_EncodeVehicleStatus(&status, values,
            APP_TELEMETRY_CHANNEL_COUNT, NULL) != ERR_PARAM) return ERR_FAULT;
    if (AppTelemetry_EncodeVehicleStatus(&status, values,
            APP_TELEMETRY_CHANNEL_COUNT - 1U, &count) != ERR_RANGE) {
        return ERR_FAULT;
    }
    status.version++;
    return (AppTelemetry_EncodeVehicleStatus(&status, values,
            APP_TELEMETRY_CHANNEL_COUNT, &count) == ERR_RANGE) ? ERR_OK : ERR_FAULT;
}

static int test_full_frame(void)
{
    App_VehicleStatus_t status;
    float values[APP_TELEMETRY_CHANNEL_COUNT];
    uint8_t count;
    int ret = initialize_status(&status, APP_VEHICLE_STATUS_VALID_ATTITUDE |
                                APP_VEHICLE_STATUS_VALID_LINE |
                                APP_VEHICLE_STATUS_VALID_MOTOR);

    if (ret != ERR_OK) return ret;
    status.attitude.roll_deg = 1.25f;
    status.attitude.pitch_deg = -2.5f;
    status.attitude.yaw_deg = 30.0f;
    status.line.position_0p1_mm = -42;
    status.line.digital_mask = 0x5AU;
    status.line.active_count = 4U;
    status.line.normalized_error = -0.25f;
    status.line.filtered_error = -0.125f;
    status.line.confidence = 0.75f;
    status.line.status = 2U;
    status.line.sequence = 123U;
    status.line.dropped_frames = 4U;
    status.line.normalized[0U] = 10U;
    status.line.normalized[1U] = 20U;
    status.line.normalized[2U] = 30U;
    status.line.normalized[3U] = 40U;
    status.line.normalized[4U] = 50U;
    status.line.normalized[5U] = 60U;
    status.line.normalized[6U] = 70U;
    status.line.normalized[7U] = 80U;
    status.motor.left_target_cps = 2500;
    status.motor.right_target_cps = -2500;
    status.motor.left_measured_cps = 2400;
    status.motor.right_measured_cps = -2350;
    ret = AppTelemetry_EncodeVehicleStatus(&status, values,
                                           APP_TELEMETRY_CHANNEL_COUNT, &count);
    if (ret != ERR_OK) return ret;
    if (count != APP_TELEMETRY_CHANNEL_COUNT) return ERR_FAULT;
    if ((values[APP_TELEMETRY_CHANNEL_VERSION] !=
             (float)APP_VEHICLE_STATUS_VERSION) ||
        (values[APP_TELEMETRY_CHANNEL_VALID_MASK] !=
             (float)(APP_VEHICLE_STATUS_VALID_ATTITUDE |
                     APP_VEHICLE_STATUS_VALID_LINE | APP_VEHICLE_STATUS_VALID_MOTOR))) return ERR_FAULT;
    if ((values[APP_TELEMETRY_CHANNEL_ROLL_DEG] != 1.25f) ||
        (values[APP_TELEMETRY_CHANNEL_PITCH_DEG] != -2.5f) ||
        (values[APP_TELEMETRY_CHANNEL_YAW_DEG] != 30.0f)) return ERR_FAULT;
    if ((values[APP_TELEMETRY_CHANNEL_LINE_POSITION_0P1_MM] != -42.0f) ||
        (values[APP_TELEMETRY_CHANNEL_LINE_DIGITAL_MASK] != 90.0f) ||
        (values[APP_TELEMETRY_CHANNEL_LINE_SEQUENCE] != 123.0f) ||
        (values[APP_TELEMETRY_CHANNEL_LINE_DROPPED_FRAMES] != 4.0f) ||
        (values[APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_1] != 10.0f) ||
        (values[APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_8] != 80.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_LEFT_TARGET_CPS] != 2500.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_TARGET_CPS] != -2500.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_LEFT_MEASURED_CPS] != 2400.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_MEASURED_CPS] != -2350.0f)) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

static int test_invalid_section_is_zeroed(void)
{
    App_VehicleStatus_t status;
    float values[APP_TELEMETRY_CHANNEL_COUNT];
    uint8_t count;
    int ret = initialize_status(&status, APP_VEHICLE_STATUS_VALID_LINE);

    if (ret != ERR_OK) return ret;
    status.attitude.roll_deg = 99.0f;
    status.line.confidence = 0.5f;
    status.motor.left_target_cps = 99;
    status.motor.right_measured_cps = -99;
    ret = AppTelemetry_EncodeVehicleStatus(&status, values,
                                           APP_TELEMETRY_CHANNEL_COUNT, &count);
    if (ret != ERR_OK) return ret;
    if ((values[APP_TELEMETRY_CHANNEL_ROLL_DEG] != 0.0f) ||
        (values[APP_TELEMETRY_CHANNEL_PITCH_DEG] != 0.0f) ||
        (values[APP_TELEMETRY_CHANNEL_YAW_DEG] != 0.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_LEFT_TARGET_CPS] != 0.0f) ||
        (values[APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_MEASURED_CPS] != 0.0f)) {
        return ERR_FAULT;
    }
    return (values[APP_TELEMETRY_CHANNEL_LINE_CONFIDENCE] == 0.5f) ?
        ERR_OK : ERR_FAULT;
}

int Test_Telemetry_RunAll(void)
{
    int ret = test_argument_checks();

    if (ret == ERR_OK) ret = test_full_frame();
    if (ret == ERR_OK) ret = test_invalid_section_is_zeroed();
    return ret;
}

#endif /* INCLUDE_TESTS */