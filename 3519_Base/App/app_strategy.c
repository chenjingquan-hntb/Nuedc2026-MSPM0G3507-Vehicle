/**
 * @file    app_strategy.c
 * @brief   Replaceable contest strategy step interface
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_strategy.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"

static bool G_app_strategy_initialized;

int AppStrategy_Init(void)
{
    G_app_strategy_initialized = true;
    return ERR_OK;
}

int AppStrategy_DeInit(void)
{
    if (!G_app_strategy_initialized) return ERR_NOT_INIT;
    G_app_strategy_initialized = false;
    return ERR_OK;
}

int AppStrategy_SelfTest(void)
{
    if (!G_app_strategy_initialized) return ERR_NOT_INIT;
    return ERR_OK;
}

int AppStrategy_Step(const App_Snapshot_t *snapshot, App_Command_t *command)
{
    if ((snapshot == NULL) || (command == NULL)) return ERR_PARAM;
    if (!G_app_strategy_initialized) return ERR_NOT_INIT;
    *command = (App_Command_t){0};
    command->sequence = snapshot->sequence;
    command->enable_outputs = false;
    return ERR_OK;
}
