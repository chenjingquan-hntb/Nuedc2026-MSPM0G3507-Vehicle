/**
 * @file    app_fsm.h
 * @brief   Event-driven application safety state machine
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_FSM_H
#define APP_FSM_H

#include <stdbool.h>

#include "App/app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

int AppFsm_Init(void);
int AppFsm_DeInit(void);
int AppFsm_SelfTest(void);
int AppFsm_Service(void);
int AppFsm_GetState(App_State_t *state);
int AppFsm_IsOperational(bool *operational);

#ifdef __cplusplus
}
#endif

#endif /* APP_FSM_H */
