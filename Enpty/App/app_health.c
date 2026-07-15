/**
 * @file    app_health.c
 * @brief   Runtime heartbeat supervision and watchdog gate
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_health.h"

#include <stddef.h>

#include "BSP/bsp_watchdog.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_event.h"
#include "System/sys_time.h"

static const uint32_t k_timeout_ms[APP_HEALTH_COMPONENT_COUNT] = {
    APP_HEALTH_IMU_TIMEOUT_MS,
    APP_HEALTH_LINE_TIMEOUT_MS,
    APP_HEALTH_SCHEDULER_TIMEOUT_MS,
    APP_HEALTH_UART_TIMEOUT_MS,
    APP_HEALTH_CAN_TIMEOUT_MS,
};

static const bool k_component_critical[APP_HEALTH_COMPONENT_COUNT] = {
    true, true, true, false, false,
};

static AppHealth_Status_t G_health_status;
static uint32_t G_health_started_ms;
static bool G_health_initialized;

static int publish_stale(AppHealth_Component_t component)
{
    if (k_component_critical[component]) {
        (void)Event_PublishValue(EVENT_HEALTH_STALE, (uint32_t)component);
        (void)Event_PublishValue(EVENT_EMERGENCY_STOP, (uint32_t)component);
    } else {
        (void)Event_PublishValue(EVENT_COMM_LOST, (uint32_t)component);
    }
    return ERR_OK;
}

static int check_component(AppHealth_Component_t component, uint32_t now_ms,
                           bool *critical_healthy)
{
    bool stale;

    if (critical_healthy == NULL) return ERR_PARAM;
    if (!G_health_status.heartbeat_seen[component]) {
        stale = ((now_ms - G_health_started_ms) >
                 APP_HEALTH_STARTUP_GRACE_MS);
    } else {
        stale = ((now_ms - G_health_status.last_heartbeat_ms[component]) >
                 k_timeout_ms[component]);
    }
    if (stale && (!G_health_status.stale[component])) {
        G_health_status.stale_count[component]++;
        (void)publish_stale(component);
    }
    G_health_status.stale[component] = stale;
    if (stale && k_component_critical[component]) *critical_healthy = false;
    return ERR_OK;
}

int AppHealth_Init(void)
{
    uint32_t now_ms;
    uint8_t component;
    int ret = SysTime_GetMs(&now_ms);

    if (ret != ERR_OK) return ret;
    G_health_status = (AppHealth_Status_t){0};
    G_health_started_ms = now_ms;
    G_health_status.healthy = true;
    for (component = 0U; component < APP_HEALTH_COMPONENT_COUNT; component++) {
        G_health_status.last_heartbeat_ms[component] = now_ms;
    }
    ret = BSP_Watchdog_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_Watchdog_Feed();
    if (ret != ERR_OK) return ret;
    G_health_status.watchdog_feed_count = 1U;
    G_health_initialized = true;
    return ERR_OK;
}

int AppHealth_DeInit(void)
{
    int ret;

    if (!G_health_initialized) return ERR_NOT_INIT;
    ret = BSP_Watchdog_DeInit();
    G_health_initialized = false;
    return ret;
}

int AppHealth_SelfTest(void)
{
    if (!G_health_initialized) return ERR_NOT_INIT;
    return BSP_Watchdog_SelfTest();
}

int AppHealth_Heartbeat(AppHealth_Component_t component)
{
    if (component >= APP_HEALTH_COMPONENT_COUNT) return ERR_RANGE;
    if (!G_health_initialized) return ERR_NOT_INIT;
    G_health_status.stale[component] = false;
    G_health_status.heartbeat_seen[component] = true;
    return SysTime_GetMs(&G_health_status.last_heartbeat_ms[component]);
}

int AppHealth_Service(void)
{
    uint32_t now_ms;
    uint8_t component;
    bool critical_healthy = true;
    int ret;

    if (!G_health_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    for (component = 0U; component < APP_HEALTH_COMPONENT_COUNT; component++) {
#if !APP_CAN_ENABLED
        if (component == APP_HEALTH_COMPONENT_CAN) continue;
#endif
        ret = check_component((AppHealth_Component_t)component, now_ms,
                              &critical_healthy);
        if (ret != ERR_OK) return ret;
    }
    G_health_status.healthy = critical_healthy;
    if (!critical_healthy) return ERR_OK;
    ret = BSP_Watchdog_Feed();
    if (ret == ERR_OK) G_health_status.watchdog_feed_count++;
    return ret;
}

int AppHealth_GetStatus(AppHealth_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_health_initialized) return ERR_NOT_INIT;
    *status = G_health_status;
    return ERR_OK;
}
