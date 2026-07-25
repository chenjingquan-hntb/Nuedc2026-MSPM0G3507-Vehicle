/**
 * @file    app_telemetry.h
 * @brief   Versioned vehicle status telemetry
 * @version 2.0
 * @date    2026-07-24
 *
 * @note    The JustFloat layout is append-only. Existing channel indexes must
 *          remain stable when later vehicle status sections are added.
 */

#ifndef APP_TELEMETRY_H
#define APP_TELEMETRY_H

#include <stdint.h>

#include "App/app_vehicle_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_TELEMETRY_CHANNEL_VERSION = 0,
    APP_TELEMETRY_CHANNEL_VALID_MASK,
    APP_TELEMETRY_CHANNEL_ROLL_DEG,
    APP_TELEMETRY_CHANNEL_PITCH_DEG,
    APP_TELEMETRY_CHANNEL_YAW_DEG,
    APP_TELEMETRY_CHANNEL_LINE_POSITION_0P1_MM,
    APP_TELEMETRY_CHANNEL_LINE_DIGITAL_MASK,
    APP_TELEMETRY_CHANNEL_LINE_ACTIVE_COUNT,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_ERROR,
    APP_TELEMETRY_CHANNEL_LINE_FILTERED_ERROR,
    APP_TELEMETRY_CHANNEL_LINE_CONFIDENCE,
    APP_TELEMETRY_CHANNEL_LINE_STATUS,
    APP_TELEMETRY_CHANNEL_LINE_SEQUENCE,
    APP_TELEMETRY_CHANNEL_LINE_DROPPED_FRAMES,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_1,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_2,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_3,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_4,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_5,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_6,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_7,
    APP_TELEMETRY_CHANNEL_LINE_NORMALIZED_8,
    APP_TELEMETRY_CHANNEL_MOTOR_LEFT_TARGET_CPS,
    APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_TARGET_CPS,
    APP_TELEMETRY_CHANNEL_MOTOR_LEFT_MEASURED_CPS,
    APP_TELEMETRY_CHANNEL_MOTOR_RIGHT_MEASURED_CPS,
    APP_TELEMETRY_CHANNEL_COUNT,
} AppTelemetry_Channel_t;

/**
 * @brief   Collect the latest solved attitude and processed line state.
 * @param   status: [out] Versioned vehicle status.
 * @retval  ERR_OK: At least one status section is valid.
 * @retval  ERR_PARAM: status is NULL.
 * @retval  ERR_NOT_INIT: Snapshot or attitude service is not initialized.
 * @retval  ERR_BUSY: No status section is ready yet.
 */
int AppTelemetry_GetVehicleStatus(App_VehicleStatus_t *status);

/**
 * @brief   Encode one vehicle status into the append-only JustFloat channel layout.
 * @param   status: Vehicle status to encode.
 * @param   values: [out] Float channel buffer.
 * @param   capacity: Number of float elements available in values.
 * @param   count: [out] Number of encoded channels.
 * @retval  ERR_OK: Encoding succeeded.
 * @retval  ERR_PARAM: Any pointer is NULL.
 * @retval  ERR_RANGE: Capacity or status contract is invalid.
 */
int AppTelemetry_EncodeVehicleStatus(const App_VehicleStatus_t *status,
                                     float *values, uint8_t capacity,
                                     uint8_t *count);

/**
 * @brief   Collect and queue one vehicle status JustFloat frame.
 * @retval  ERR_OK: Frame queued.
 * @retval  ERR_BUSY: No status is ready or the UART queue is full.
 * @retval  Other negative code: Status collection or encoding failed.
 */
int AppTelemetry_SendVehicleStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_TELEMETRY_H */