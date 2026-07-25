/**
 * @file    app_health.h
 * @brief   Runtime heartbeat supervision and watchdog gate
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef APP_HEALTH_H
#define APP_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_HEALTH_COMPONENT_IMU = 0,
    APP_HEALTH_COMPONENT_LINE_SENSOR,
    APP_HEALTH_COMPONENT_SCHEDULER,
    APP_HEALTH_COMPONENT_UART,
    APP_HEALTH_COMPONENT_CAN,
    APP_HEALTH_COMPONENT_LEFT_MOTOR,
    APP_HEALTH_COMPONENT_RIGHT_MOTOR,
    APP_HEALTH_COMPONENT_VISION,
    APP_HEALTH_COMPONENT_COUNT,
} AppHealth_Component_t;

typedef struct {
    uint32_t last_heartbeat_ms[APP_HEALTH_COMPONENT_COUNT];
    uint32_t stale_count[APP_HEALTH_COMPONENT_COUNT];
    bool stale[APP_HEALTH_COMPONENT_COUNT];
    bool heartbeat_seen[APP_HEALTH_COMPONENT_COUNT];
    bool healthy;
    uint32_t watchdog_feed_count;
} AppHealth_Status_t;

int AppHealth_Init(void);
int AppHealth_DeInit(void);
int AppHealth_SelfTest(void);
int AppHealth_Heartbeat(AppHealth_Component_t component);
int AppHealth_Service(void);
int AppHealth_GetStatus(AppHealth_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* APP_HEALTH_H */
