/**
 * @file    app_strategy.h
 * @brief   Replaceable contest strategy step interface
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_STRATEGY_H
#define APP_STRATEGY_H

#include "App/app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

int AppStrategy_Init(void);
int AppStrategy_DeInit(void);
int AppStrategy_SelfTest(void);
int AppStrategy_Step(const App_Snapshot_t *snapshot, App_Command_t *command);

#ifdef __cplusplus
}
#endif

#endif /* APP_STRATEGY_H */
