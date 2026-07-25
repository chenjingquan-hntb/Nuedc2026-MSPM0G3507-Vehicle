/**
 * @file    app_command.h
 * @brief   State-gated strategy command gateway
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_COMMAND_H
#define APP_COMMAND_H

#include "App/app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_COMMAND_OUTPUT_MAX 1000

int AppCommand_Init(void);
int AppCommand_DeInit(void);
int AppCommand_SelfTest(void);
int AppCommand_Submit(const App_Command_t *command);
int AppCommand_ForceSafe(void);
int AppCommand_GetLatest(App_Command_t *command);

#ifdef __cplusplus
}
#endif

#endif /* APP_COMMAND_H */
