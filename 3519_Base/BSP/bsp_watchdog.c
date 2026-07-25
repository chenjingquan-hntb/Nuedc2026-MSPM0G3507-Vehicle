/**
 * @file    bsp_watchdog.c
 * @brief   WWDT health-gated board support
 * @version 1.0
 * @date    2026-07-15
 */

#include "bsp_watchdog.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

static BSP_Watchdog_Status_t G_watchdog_status;

int BSP_Watchdog_Init(void)
{
    if (G_watchdog_status.initialized) return ERR_OK;
    if (!DL_WWDT_isRunning(SYSTEM_WATCHDOG_INST)) return ERR_FAULT;
    G_watchdog_status = (BSP_Watchdog_Status_t){0};
    G_watchdog_status.initialized = true;
    G_watchdog_status.running = true;
    G_watchdog_status.reset_cause = (uint32_t)DL_SYSCTL_getResetCause();
    return ERR_OK;
}

int BSP_Watchdog_DeInit(void)
{
    if (!G_watchdog_status.initialized) return ERR_NOT_INIT;
    G_watchdog_status.initialized = false;
    return ERR_OK;
}

int BSP_Watchdog_SelfTest(void)
{
    if (!G_watchdog_status.initialized) return ERR_NOT_INIT;
    if (!DL_WWDT_isRunning(SYSTEM_WATCHDOG_INST)) return ERR_FAULT;
    return ERR_OK;
}

int BSP_Watchdog_Feed(void)
{
    if (!G_watchdog_status.initialized) return ERR_NOT_INIT;
    if (!DL_WWDT_isRunning(SYSTEM_WATCHDOG_INST)) return ERR_FAULT;
    DL_WWDT_restart(SYSTEM_WATCHDOG_INST);
    G_watchdog_status.feed_count++;
    return ERR_OK;
}

int BSP_Watchdog_GetStatus(BSP_Watchdog_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_watchdog_status.initialized) return ERR_NOT_INIT;
    G_watchdog_status.running =
        DL_WWDT_isRunning(SYSTEM_WATCHDOG_INST);
    *status = G_watchdog_status;
    return ERR_OK;
}
