/**
 * @file    app_motor_adapter.c
 * @brief   App-command to wheel-speed execution adapter
 * @version 1.0
 * @date    2026-07-24
 */

#include "app_motor_adapter.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "App/app_command.h"
#include "App/app_health.h"
#include "App/app_types.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/motor_speed.h"

static uint32_t G_motor_adapter_sequence;
static bool G_motor_adapter_command_seen;
static bool G_motor_adapter_initialized;

static int scale_command(int16_t command, int32_t *target_cps)
{
    if (target_cps == NULL) return ERR_PARAM;
    if ((command < -APP_COMMAND_OUTPUT_MAX) ||
        (command > APP_COMMAND_OUTPUT_MAX)) return ERR_RANGE;
    *target_cps = (int32_t)(((int64_t)command *
                  MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S) /
                  APP_COMMAND_OUTPUT_MAX);
    return ERR_OK;
}

static int apply_new_command(const App_Command_t *command)
{
    int32_t left_target_cps;
    int32_t right_target_cps;
    int ret;

    if (command == NULL) return ERR_PARAM;
    if (!command->enable_outputs) return MotorSpeed_Stop();
    ret = scale_command(command->left_output, &left_target_cps);
    if (ret != ERR_OK) return ret;
    ret = scale_command(command->right_output, &right_target_cps);
    if (ret != ERR_OK) return ret;
    return MotorSpeed_SetTargets(left_target_cps, right_target_cps);
}

static int report_motor_health(void)
{
    MotorSpeed_Status_t status;
    int ret = MotorSpeed_GetStatus(&status);

    if (ret != ERR_OK) return ret;
    if (status.command_stale ||
        status.axis[MOTOR_SPEED_AXIS_LEFT].encoder_stale ||
        status.axis[MOTOR_SPEED_AXIS_RIGHT].encoder_stale) {
        return ERR_COMM_LOST;
    }
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_LEFT_MOTOR);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_RIGHT_MOTOR);
}

int AppMotorAdapter_Init(void)
{
    int ret;

    if (G_motor_adapter_initialized) return ERR_BUSY;
    ret = MotorSpeed_Init();
    if (ret != ERR_OK) return ret;
    G_motor_adapter_sequence = 0U;
    G_motor_adapter_command_seen = false;
    G_motor_adapter_initialized = true;
    return ERR_OK;
}

int AppMotorAdapter_DeInit(void)
{
    int ret;

    if (!G_motor_adapter_initialized) return ERR_NOT_INIT;
    ret = MotorSpeed_DeInit();
    G_motor_adapter_initialized = false;
    return ret;
}

int AppMotorAdapter_SelfTest(void)
{
    if (!G_motor_adapter_initialized) return ERR_NOT_INIT;
    return MotorSpeed_SelfTest();
}

int AppMotorAdapter_ForceSafe(void)
{
    if (!G_motor_adapter_initialized) return ERR_NOT_INIT;
    G_motor_adapter_command_seen = false;
    return MotorSpeed_Stop();
}

int AppMotorAdapter_Service(void)
{
    App_Command_t command;
    int ret;

    if (!G_motor_adapter_initialized) return ERR_NOT_INIT;
    ret = AppCommand_GetLatest(&command);
    if (ret != ERR_OK) return ret;
    if ((!G_motor_adapter_command_seen) ||
        (command.sequence != G_motor_adapter_sequence)) {
        ret = apply_new_command(&command);
        if (ret != ERR_OK) return ret;
        G_motor_adapter_sequence = command.sequence;
        G_motor_adapter_command_seen = true;
    }
    ret = MotorSpeed_Service();
    if (ret != ERR_OK) return ret;
    return report_motor_health();
}
