/**
 * @file    app_runtime.h
 * @brief   Application startup and cooperative runtime integration
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H

#ifdef __cplusplus
extern "C" {
#endif

int AppRuntime_Init(void);
int AppRuntime_DeInit(void);
int AppRuntime_SelfTest(void);
int AppRuntime_RunOnce(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_RUNTIME_H */
