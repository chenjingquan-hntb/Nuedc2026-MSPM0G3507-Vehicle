/**
 * @file    app_vehicle_test.h
 * @brief   Non-blocking button-triggered vehicle diagnostic sequence
 * @version 1.0
 * @date    2026-07-25
 */

#ifndef APP_VEHICLE_TEST_H
#define APP_VEHICLE_TEST_H

#include <stdbool.h>
#include <stdint.h>

#include "Module/attitude.h"
#include "Module/line_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_VEHICLE_TEST_STAGE_IDLE = 0,
    APP_VEHICLE_TEST_STAGE_ARMING,
    APP_VEHICLE_TEST_STAGE_STARTING,
    APP_VEHICLE_TEST_STAGE_LEFT_FORWARD,
    APP_VEHICLE_TEST_STAGE_LEFT_STOP,
    APP_VEHICLE_TEST_STAGE_LEFT_REVERSE,
    APP_VEHICLE_TEST_STAGE_CENTER_STOP,
    APP_VEHICLE_TEST_STAGE_RIGHT_FORWARD,
    APP_VEHICLE_TEST_STAGE_RIGHT_STOP,
    APP_VEHICLE_TEST_STAGE_RIGHT_REVERSE,
    APP_VEHICLE_TEST_STAGE_MOTOR_STOP,
    APP_VEHICLE_TEST_STAGE_IMU,
    APP_VEHICLE_TEST_STAGE_LINE,
    APP_VEHICLE_TEST_STAGE_UART,
    APP_VEHICLE_TEST_STAGE_STOPPING,
    APP_VEHICLE_TEST_STAGE_RESETTING,
    APP_VEHICLE_TEST_STAGE_COMPLETE,
    APP_VEHICLE_TEST_STAGE_FAULT,
    APP_VEHICLE_TEST_STAGE_COUNT,
} AppVehicleTest_Stage_t;

typedef enum {
    APP_VEHICLE_TEST_RESULT_NONE = 0,
    APP_VEHICLE_TEST_RESULT_PASS,
    APP_VEHICLE_TEST_RESULT_WARNING,
    APP_VEHICLE_TEST_RESULT_ABORTED,
    APP_VEHICLE_TEST_RESULT_FAILED,
} AppVehicleTest_Result_t;

typedef struct {
    AppVehicleTest_Stage_t stage;
    AppVehicleTest_Result_t result;
    Attitude_Euler_t attitude;
    uint16_t line_normalized[LINE_SENSOR_CHANNEL_COUNT];
    int32_t motor_measured_cps[2];
    float line_error;
    uint32_t elapsed_ms;
    uint16_t uart_frames_queued;
    int last_error;
    LineSensor_Status_t line_status;
    bool attitude_valid;
    bool line_valid;
    bool active;
} AppVehicleTest_Status_t;

/** @brief Initialize the diagnostic sequence state. */
int AppVehicleTest_Init(void);

/** @brief Force safe outputs and release diagnostic state. */
int AppVehicleTest_DeInit(void);

/** @brief Verify diagnostic dependencies without enabling motors. */
int AppVehicleTest_SelfTest(void);

/** @brief Start the full sequence while the application is in standby. */
int AppVehicleTest_Start(void);

/** @brief Abort the active sequence and begin a safe application reset. */
int AppVehicleTest_Abort(void);

/** @brief Advance the non-blocking diagnostic state machine. */
int AppVehicleTest_Service(void);

/** @brief Report whether the sequence currently owns strategy commands. */
int AppVehicleTest_IsActive(bool *active);

/** @brief Copy the latest diagnostic stage, measurements, and result. */
int AppVehicleTest_GetStatus(AppVehicleTest_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* APP_VEHICLE_TEST_H */
