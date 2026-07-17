/**
 * @file    app_gimbal_runtime_services.h
 * @brief   Private service lifecycle support for the gimbal runtime
 */

#ifndef APP_GIMBAL_RUNTIME_SERVICES_H
#define APP_GIMBAL_RUNTIME_SERVICES_H

#include <stdbool.h>

int AppGimbalRuntimeServices_Init(bool *oled_degraded,
                                  bool *startup_safe_stop);
int AppGimbalRuntimeServices_DeInit(void);

#endif /* APP_GIMBAL_RUNTIME_SERVICES_H */
