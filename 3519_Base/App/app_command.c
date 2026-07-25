/**
 * @file    app_command.c
 * @brief   State-gated strategy command gateway
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_command.h"

#include <stddef.h>

#include "App/app_types.h"
#include "Config/config_errors.h"
#include "System/sys_event.h"
#include "System/sys_time.h"

static App_Command_t G_app_command;
static bool G_app_command_operational;
static bool G_app_command_initialized;

static uint32_t decode_state(const Event_t *event)
{
    if ((event == NULL) || (event->payload_length < sizeof(uint32_t))) {
        return APP_STATE_SAFE_STOP;
    }
    return (uint32_t)event->payload[0] |
        ((uint32_t)event->payload[1] << 8U) |
        ((uint32_t)event->payload[2] << 16U) |
        ((uint32_t)event->payload[3] << 24U);
}

static void handle_state_change(const Event_t *event)
{
    uint32_t state = decode_state(event);

    G_app_command_operational =
        ((state == APP_STATE_RUNNING) || (state == APP_STATE_DEGRADED));
    if (!G_app_command_operational) {
        G_app_command.left_output = 0;
        G_app_command.right_output = 0;
        G_app_command.enable_outputs = false;
    }
}

int AppCommand_Init(void)
{
    int ret;

    G_app_command = (App_Command_t){0};
    G_app_command_operational = false;
    ret = Event_Subscribe(EVENT_APP_STATE_CHANGED, handle_state_change);
    if (ret != ERR_OK) return ret;
    G_app_command_initialized = true;
    return ERR_OK;
}

int AppCommand_DeInit(void)
{
    if (!G_app_command_initialized) return ERR_NOT_INIT;
    G_app_command = (App_Command_t){0};
    G_app_command_initialized = false;
    return ERR_OK;
}

int AppCommand_SelfTest(void)
{
    if (!G_app_command_initialized) return ERR_NOT_INIT;
    if (G_app_command.enable_outputs) return ERR_FAULT;
    return ERR_OK;
}

int AppCommand_Submit(const App_Command_t *command)
{
    int ret;

    if (command == NULL) return ERR_PARAM;
    if ((command->left_output < -APP_COMMAND_OUTPUT_MAX) ||
        (command->left_output > APP_COMMAND_OUTPUT_MAX) ||
        (command->right_output < -APP_COMMAND_OUTPUT_MAX) ||
        (command->right_output > APP_COMMAND_OUTPUT_MAX)) return ERR_RANGE;
    if (!G_app_command_initialized) return ERR_NOT_INIT;
    if (command->enable_outputs && (!G_app_command_operational)) {
        return ERR_STRATEGY;
    }
    G_app_command = *command;
    G_app_command.sequence++;
    ret = SysTime_GetMs(&G_app_command.timestamp_ms);
    return ret;
}

int AppCommand_ForceSafe(void)
{
    if (!G_app_command_initialized) return ERR_NOT_INIT;
    G_app_command.left_output = 0;
    G_app_command.right_output = 0;
    G_app_command.enable_outputs = false;
    G_app_command.sequence++;
    return SysTime_GetMs(&G_app_command.timestamp_ms);
}

int AppCommand_GetLatest(App_Command_t *command)
{
    if (command == NULL) return ERR_PARAM;
    if (!G_app_command_initialized) return ERR_NOT_INIT;
    *command = G_app_command;
    return ERR_OK;
}
