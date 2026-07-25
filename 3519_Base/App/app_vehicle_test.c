/**
 * @file    app_vehicle_test.c
 * @brief   Non-blocking button-triggered vehicle diagnostic sequence
 * @version 1.0
 * @date    2026-07-25
 */

#include "app_vehicle_test.h"

#include <stddef.h>

#include "App/app_command.h"
#include "App/app_fsm.h"
#include "App/app_telemetry.h"
#include "App/app_types.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/motor_speed.h"
#include "System/sys_event.h"
#include "System/sys_time.h"

#define APP_VEHICLE_TEST_LEFT_INDEX  0U
#define APP_VEHICLE_TEST_RIGHT_INDEX 1U

static AppVehicleTest_Status_t G_vehicle_test_status;
static AppVehicleTest_Result_t G_vehicle_test_pending_result;
static uint32_t G_vehicle_test_stage_started_ms;
static uint32_t G_vehicle_test_last_uart_ms;
static bool G_vehicle_test_initialized;

static int set_active_flag(void)
{
    AppVehicleTest_Stage_t stage = G_vehicle_test_status.stage;

    G_vehicle_test_status.active =
        (stage >= APP_VEHICLE_TEST_STAGE_ARMING) &&
        (stage <= APP_VEHICLE_TEST_STAGE_RESETTING);
    return ERR_OK;
}

static int enter_stage(AppVehicleTest_Stage_t stage)
{
    int ret;

    if (stage >= APP_VEHICLE_TEST_STAGE_COUNT) return ERR_RANGE;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&G_vehicle_test_stage_started_ms);
    if (ret != ERR_OK) return ret;
    G_vehicle_test_status.stage = stage;
    G_vehicle_test_status.elapsed_ms = 0U;
    return set_active_flag();
}

static int update_elapsed(uint32_t *elapsed_ms)
{
    uint32_t now_ms;
    int ret;

    if (elapsed_ms == NULL) return ERR_PARAM;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    *elapsed_ms = now_ms - G_vehicle_test_stage_started_ms;
    G_vehicle_test_status.elapsed_ms = *elapsed_ms;
    return ERR_OK;
}

static int submit_motor_command(int16_t left_output, int16_t right_output)
{
    App_Command_t command = {0};

    if ((left_output < -APP_COMMAND_OUTPUT_MAX) ||
        (left_output > APP_COMMAND_OUTPUT_MAX) ||
        (right_output < -APP_COMMAND_OUTPUT_MAX) ||
        (right_output > APP_COMMAND_OUTPUT_MAX)) return ERR_RANGE;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    command.left_output = left_output;
    command.right_output = right_output;
    command.enable_outputs = (left_output != 0) || (right_output != 0);
    return AppCommand_Submit(&command);
}

static int update_motor_feedback(void)
{
    MotorSpeed_Status_t status;
    int ret = MotorSpeed_GetStatus(&status);

    if (ret != ERR_OK) return ret;
    G_vehicle_test_status.motor_measured_cps[APP_VEHICLE_TEST_LEFT_INDEX] =
        status.axis[MOTOR_SPEED_AXIS_LEFT].measured_speed_cps;
    G_vehicle_test_status.motor_measured_cps[APP_VEHICLE_TEST_RIGHT_INDEX] =
        status.axis[MOTOR_SPEED_AXIS_RIGHT].measured_speed_cps;
    return ERR_OK;
}

static int begin_shutdown(AppVehicleTest_Result_t result, int error_code)
{
    int command_ret;
    int event_ret;
    int stage_ret;

    if ((result <= APP_VEHICLE_TEST_RESULT_NONE) ||
        (result > APP_VEHICLE_TEST_RESULT_FAILED)) return ERR_RANGE;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    G_vehicle_test_pending_result = result;
    G_vehicle_test_status.last_error = error_code;
    command_ret = AppCommand_ForceSafe();
    event_ret = Event_PublishValue(EVENT_STOP_REQUEST, 0U);
    stage_ret = enter_stage(APP_VEHICLE_TEST_STAGE_STOPPING);
    if (command_ret != ERR_OK) return command_ret;
    if (event_ret != ERR_OK) return event_ret;
    return stage_ret;
}

static int fail_test(int error_code)
{
    int ret;

    if (error_code == ERR_OK) return ERR_PARAM;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = begin_shutdown(APP_VEHICLE_TEST_RESULT_FAILED, error_code);
    return (ret == ERR_OK) ? ERR_OK : ret;
}

static int motor_stage_parameters(int16_t *left_output,
                                  int16_t *right_output,
                                  uint32_t *duration_ms,
                                  AppVehicleTest_Stage_t *next_stage)
{
    AppVehicleTest_Stage_t stage = G_vehicle_test_status.stage;

    if ((left_output == NULL) || (right_output == NULL) ||
        (duration_ms == NULL) || (next_stage == NULL)) return ERR_PARAM;
    *left_output = 0;
    *right_output = 0;
    *duration_ms = APP_VEHICLE_TEST_MOTOR_STOP_MS;
    if (stage == APP_VEHICLE_TEST_STAGE_LEFT_FORWARD) {
        *left_output = APP_VEHICLE_TEST_MOTOR_COMMAND;
        *duration_ms = APP_VEHICLE_TEST_MOTOR_RUN_MS;
        *next_stage = APP_VEHICLE_TEST_STAGE_LEFT_STOP;
    } else if (stage == APP_VEHICLE_TEST_STAGE_LEFT_STOP) {
        *next_stage = APP_VEHICLE_TEST_STAGE_LEFT_REVERSE;
    } else if (stage == APP_VEHICLE_TEST_STAGE_LEFT_REVERSE) {
        *left_output = -APP_VEHICLE_TEST_MOTOR_COMMAND;
        *duration_ms = APP_VEHICLE_TEST_MOTOR_RUN_MS;
        *next_stage = APP_VEHICLE_TEST_STAGE_CENTER_STOP;
    } else if (stage == APP_VEHICLE_TEST_STAGE_CENTER_STOP) {
        *next_stage = APP_VEHICLE_TEST_STAGE_RIGHT_FORWARD;
    } else if (stage == APP_VEHICLE_TEST_STAGE_RIGHT_FORWARD) {
        *right_output = APP_VEHICLE_TEST_MOTOR_COMMAND;
        *duration_ms = APP_VEHICLE_TEST_MOTOR_RUN_MS;
        *next_stage = APP_VEHICLE_TEST_STAGE_RIGHT_STOP;
    } else if (stage == APP_VEHICLE_TEST_STAGE_RIGHT_STOP) {
        *next_stage = APP_VEHICLE_TEST_STAGE_RIGHT_REVERSE;
    } else if (stage == APP_VEHICLE_TEST_STAGE_RIGHT_REVERSE) {
        *right_output = -APP_VEHICLE_TEST_MOTOR_COMMAND;
        *duration_ms = APP_VEHICLE_TEST_MOTOR_RUN_MS;
        *next_stage = APP_VEHICLE_TEST_STAGE_MOTOR_STOP;
    } else if (stage == APP_VEHICLE_TEST_STAGE_MOTOR_STOP) {
        *next_stage = APP_VEHICLE_TEST_STAGE_IMU;
    } else {
        return ERR_RANGE;
    }
    return ERR_OK;
}

static int service_motor_stage(void)
{
    AppVehicleTest_Stage_t next_stage;
    uint32_t duration_ms;
    uint32_t elapsed_ms;
    int16_t left_output;
    int16_t right_output;
    int ret = motor_stage_parameters(&left_output, &right_output,
                                     &duration_ms, &next_stage);

    if (ret != ERR_OK) return ret;
    ret = submit_motor_command(left_output, right_output);
    if (ret != ERR_OK) return ret;
    ret = update_motor_feedback();
    if (ret != ERR_OK) return ret;
    ret = update_elapsed(&elapsed_ms);
    if (ret != ERR_OK) return ret;
    return (elapsed_ms >= duration_ms) ? enter_stage(next_stage) : ERR_OK;
}

static int service_imu_stage(void)
{
    uint32_t elapsed_ms;
    int ret = Attitude_GetEuler(&G_vehicle_test_status.attitude);

    if (ret == ERR_OK) G_vehicle_test_status.attitude_valid = true;
    else if (ret != ERR_BUSY) return ret;
    ret = update_elapsed(&elapsed_ms);
    if (ret != ERR_OK) return ret;
    if (elapsed_ms < APP_VEHICLE_TEST_IMU_MS) return ERR_OK;
    if (G_vehicle_test_status.attitude_valid) {
        return enter_stage(APP_VEHICLE_TEST_STAGE_LINE);
    }
    if (elapsed_ms >= (APP_VEHICLE_TEST_IMU_MS +
                       APP_VEHICLE_TEST_STAGE_TIMEOUT_MS)) return ERR_TIMEOUT;
    return ERR_BUSY;
}

static int copy_line_data(const LineSensor_Data_t *data)
{
    uint8_t channel;

    if (data == NULL) return ERR_PARAM;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_vehicle_test_status.line_normalized[channel] =
            data->normalized[channel];
    }
    G_vehicle_test_status.line_error = data->normalized_error;
    G_vehicle_test_status.line_status = data->status;
    G_vehicle_test_status.line_valid =
        (data->status != LINE_SENSOR_STATUS_CALIBRATION_INVALID) &&
        (data->status != LINE_SENSOR_STATUS_HARDWARE_FAULT);
    return ERR_OK;
}

static int service_line_stage(void)
{
    LineSensor_Data_t data;
    uint32_t elapsed_ms;
    int ret = LineSensor_GetData(&data);

    if (ret == ERR_OK) ret = copy_line_data(&data);
    else if (ret == ERR_BUSY) ret = ERR_OK;
    if (ret != ERR_OK) return ret;
    ret = update_elapsed(&elapsed_ms);
    if (ret != ERR_OK) return ret;
    if (elapsed_ms < APP_VEHICLE_TEST_LINE_MS) return ERR_OK;
    if (!G_vehicle_test_status.line_valid) {
        G_vehicle_test_pending_result = APP_VEHICLE_TEST_RESULT_WARNING;
    }
    G_vehicle_test_last_uart_ms = 0U;
    return enter_stage(APP_VEHICLE_TEST_STAGE_UART);
}

static int service_uart_stage(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    int ret = SysTime_GetMs(&now_ms);

    if (ret != ERR_OK) return ret;
    if ((G_vehicle_test_last_uart_ms == 0U) ||
        ((now_ms - G_vehicle_test_last_uart_ms) >=
         APP_VEHICLE_TEST_UART_PERIOD_MS)) {
        ret = AppTelemetry_SendVehicleStatus();
        if (ret == ERR_OK) {
            G_vehicle_test_status.uart_frames_queued++;
            G_vehicle_test_last_uart_ms = now_ms;
        } else if (ret != ERR_BUSY) {
            return ret;
        }
    }
    ret = update_elapsed(&elapsed_ms);
    if (ret != ERR_OK) return ret;
    if (elapsed_ms < APP_VEHICLE_TEST_UART_MS) return ERR_OK;
    if (G_vehicle_test_status.uart_frames_queued == 0U) {
        if (elapsed_ms >= (APP_VEHICLE_TEST_UART_MS +
                           APP_VEHICLE_TEST_STAGE_TIMEOUT_MS)) {
            return ERR_TIMEOUT;
        }
        return ERR_BUSY;
    }
    if (G_vehicle_test_pending_result == APP_VEHICLE_TEST_RESULT_NONE) {
        G_vehicle_test_pending_result = APP_VEHICLE_TEST_RESULT_PASS;
    }
    return begin_shutdown(G_vehicle_test_pending_result, ERR_OK);
}

static int service_startup_stage(void)
{
    App_State_t state;
    int ret = AppFsm_GetState(&state);

    if (ret != ERR_OK) return ret;
    if (G_vehicle_test_status.stage == APP_VEHICLE_TEST_STAGE_ARMING) {
        if (state == APP_STATE_ARMED) {
            ret = Event_PublishValue(EVENT_START_REQUEST, 0U);
            if (ret == ERR_OK) {
                ret = enter_stage(APP_VEHICLE_TEST_STAGE_STARTING);
            }
        } else if (state != APP_STATE_STANDBY) {
            ret = ERR_STRATEGY;
        }
    } else if (G_vehicle_test_status.stage ==
               APP_VEHICLE_TEST_STAGE_STARTING) {
        if (state == APP_STATE_RUNNING) {
            ret = enter_stage(APP_VEHICLE_TEST_STAGE_LEFT_FORWARD);
        } else if (state != APP_STATE_ARMED) {
            ret = ERR_STRATEGY;
        }
    } else {
        ret = ERR_RANGE;
    }
    return ret;
}

static int finish_shutdown(void)
{
    G_vehicle_test_status.result = G_vehicle_test_pending_result;
    if (G_vehicle_test_pending_result == APP_VEHICLE_TEST_RESULT_FAILED) {
        return enter_stage(APP_VEHICLE_TEST_STAGE_FAULT);
    }
    return enter_stage(APP_VEHICLE_TEST_STAGE_COMPLETE);
}

static int finish_fault_shutdown(void)
{
    G_vehicle_test_pending_result = APP_VEHICLE_TEST_RESULT_FAILED;
    G_vehicle_test_status.result = APP_VEHICLE_TEST_RESULT_FAILED;
    if (G_vehicle_test_status.last_error == ERR_OK) {
        G_vehicle_test_status.last_error = ERR_FAULT;
    }
    return enter_stage(APP_VEHICLE_TEST_STAGE_FAULT);
}

static int service_shutdown_stage(void)
{
    App_State_t state;
    int ret = AppFsm_GetState(&state);

    if (ret != ERR_OK) return ret;
    if (state == APP_STATE_FAULT) return finish_fault_shutdown();
    if (G_vehicle_test_status.stage == APP_VEHICLE_TEST_STAGE_STOPPING) {
        if (state == APP_STATE_SAFE_STOP) {
            ret = Event_PublishValue(EVENT_RESET_REQUEST, 0U);
            if (ret == ERR_OK) {
                ret = enter_stage(APP_VEHICLE_TEST_STAGE_RESETTING);
            }
        } else if (state == APP_STATE_STANDBY) {
            ret = finish_shutdown();
        }
    } else if (G_vehicle_test_status.stage ==
               APP_VEHICLE_TEST_STAGE_RESETTING) {
        if (state == APP_STATE_STANDBY) ret = finish_shutdown();
    } else {
        ret = ERR_RANGE;
    }
    return ret;
}

int AppVehicleTest_Init(void)
{
    if (G_vehicle_test_initialized) return ERR_BUSY;
    G_vehicle_test_status = (AppVehicleTest_Status_t){0};
    G_vehicle_test_status.stage = APP_VEHICLE_TEST_STAGE_IDLE;
    G_vehicle_test_pending_result = APP_VEHICLE_TEST_RESULT_NONE;
    G_vehicle_test_stage_started_ms = 0U;
    G_vehicle_test_last_uart_ms = 0U;
    G_vehicle_test_initialized = true;
    return ERR_OK;
}

int AppVehicleTest_DeInit(void)
{
    int ret;

    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = AppCommand_ForceSafe();
    G_vehicle_test_status = (AppVehicleTest_Status_t){0};
    G_vehicle_test_initialized = false;
    return ret;
}

int AppVehicleTest_SelfTest(void)
{
    App_State_t state;
    MotorSpeed_Status_t motor_status;
    int ret;

    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = AppFsm_GetState(&state);
    if (ret != ERR_OK) return ret;
    if (state >= APP_STATE_COUNT) return ERR_FAULT;
    ret = MotorSpeed_GetStatus(&motor_status);
    if (ret != ERR_OK) return ret;
    return motor_status.initialized ? ERR_OK : ERR_FAULT;
}

int AppVehicleTest_Start(void)
{
    App_State_t state;
    bool active;
    int ret;

    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = AppVehicleTest_IsActive(&active);
    if (ret != ERR_OK) return ret;
    if (active) return ERR_BUSY;
    ret = AppFsm_GetState(&state);
    if (ret != ERR_OK) return ret;
    if (state != APP_STATE_STANDBY) return ERR_STRATEGY;
    G_vehicle_test_status = (AppVehicleTest_Status_t){0};
    G_vehicle_test_pending_result = APP_VEHICLE_TEST_RESULT_NONE;
    ret = Event_PublishValue(EVENT_ARM_REQUEST, 0U);
    if (ret != ERR_OK) return ret;
    return enter_stage(APP_VEHICLE_TEST_STAGE_ARMING);
}

int AppVehicleTest_Abort(void)
{
    bool active;
    int ret;

    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    ret = AppVehicleTest_IsActive(&active);
    if (ret != ERR_OK) return ret;
    if (!active) return ERR_BUSY;
    return begin_shutdown(APP_VEHICLE_TEST_RESULT_ABORTED, ERR_OK);
}

int AppVehicleTest_Service(void)
{
    AppVehicleTest_Stage_t stage;
    int ret;

    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    stage = G_vehicle_test_status.stage;
    if ((stage == APP_VEHICLE_TEST_STAGE_IDLE) ||
        (stage == APP_VEHICLE_TEST_STAGE_COMPLETE) ||
        (stage == APP_VEHICLE_TEST_STAGE_FAULT)) return ERR_OK;
    if ((stage == APP_VEHICLE_TEST_STAGE_ARMING) ||
        (stage == APP_VEHICLE_TEST_STAGE_STARTING)) {
        ret = service_startup_stage();
    } else if ((stage >= APP_VEHICLE_TEST_STAGE_LEFT_FORWARD) &&
               (stage <= APP_VEHICLE_TEST_STAGE_MOTOR_STOP)) {
        ret = service_motor_stage();
    } else if (stage == APP_VEHICLE_TEST_STAGE_IMU) {
        ret = service_imu_stage();
    } else if (stage == APP_VEHICLE_TEST_STAGE_LINE) {
        ret = service_line_stage();
    } else if (stage == APP_VEHICLE_TEST_STAGE_UART) {
        ret = service_uart_stage();
    } else {
        ret = service_shutdown_stage();
    }
    if ((ret == ERR_BUSY) || (ret == ERR_OK)) return ERR_OK;
    return fail_test(ret);
}

int AppVehicleTest_IsActive(bool *active)
{
    AppVehicleTest_Stage_t stage;

    if (active == NULL) return ERR_PARAM;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    stage = G_vehicle_test_status.stage;
    *active = (stage >= APP_VEHICLE_TEST_STAGE_ARMING) &&
              (stage <= APP_VEHICLE_TEST_STAGE_RESETTING);
    return ERR_OK;
}

int AppVehicleTest_GetStatus(AppVehicleTest_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_vehicle_test_initialized) return ERR_NOT_INIT;
    *status = G_vehicle_test_status;
    return ERR_OK;
}
