/**
 * @file    app_vehicle_status.h
 * @brief   Versioned application vehicle status contract
 * @version 2.0
 * @date    2026-07-24
 *
 * @note    This DTO owns App-layer types and does not expose Module-layer types.
 * @warning Add new fields at the end and increment APP_VEHICLE_STATUS_VERSION.
 */

#ifndef APP_VEHICLE_STATUS_H
#define APP_VEHICLE_STATUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_VEHICLE_STATUS_VERSION             2U
#define APP_VEHICLE_STATUS_LINE_CHANNEL_COUNT  8U

typedef enum {
    APP_VEHICLE_STATUS_VALID_NONE = 0U,
    APP_VEHICLE_STATUS_VALID_ATTITUDE = (1UL << 0),
    APP_VEHICLE_STATUS_VALID_LINE = (1UL << 1),
    APP_VEHICLE_STATUS_VALID_MOTOR = (1UL << 2),
} AppVehicleStatus_ValidMask_t;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} AppVehicleStatus_Attitude_t;

typedef struct {
    uint32_t sequence;
    uint32_t dropped_frames;
    int16_t position_0p1_mm;
    uint8_t digital_mask;
    uint8_t active_count;
    uint8_t status;
    float normalized_error;
    float filtered_error;
    float confidence;
    uint16_t normalized[APP_VEHICLE_STATUS_LINE_CHANNEL_COUNT];
} AppVehicleStatus_Line_t;

typedef struct {
    int32_t left_target_cps;
    int32_t right_target_cps;
    int32_t left_measured_cps;
    int32_t right_measured_cps;
} AppVehicleStatus_Motor_t;

typedef struct {
    uint16_t version;
    uint16_t size_bytes;
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint32_t valid_mask;
    AppVehicleStatus_Attitude_t attitude;
    AppVehicleStatus_Line_t line;
    AppVehicleStatus_Motor_t motor;
} App_VehicleStatus_t;

#ifdef __cplusplus
}
#endif

#endif /* APP_VEHICLE_STATUS_H */