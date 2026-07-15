/**
 * @file    sys_time.c
 * @brief   Monotonic millisecond time and microsecond profiling service
 * @version 1.0
 * @date    2026-07-15
 */

#include "sys_time.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "System/sys_tick.h"
#include "ti_msp_dl_config.h"

static bool G_sys_time_initialized;

int SysTime_Init(void)
{
    DL_TimerG_startCounter(PROFILER_US_INST);
    G_sys_time_initialized = true;
    return ERR_OK;
}

int SysTime_GetCounterUs(uint16_t *counter_us)
{
    if (counter_us == NULL) return ERR_PARAM;
    if (!G_sys_time_initialized) return ERR_NOT_INIT;
    *counter_us = (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    return ERR_OK;
}

int SysTime_GetElapsedUs(uint16_t start_us, uint16_t *elapsed_us)
{
    uint16_t now_us;
    int ret;

    if (elapsed_us == NULL) return ERR_PARAM;
    if (!G_sys_time_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetCounterUs(&now_us);
    if (ret != ERR_OK) return ret;
    *elapsed_us = (uint16_t)(now_us - start_us);
    return ERR_OK;
}

int SysTime_GetMs(uint32_t *time_ms)
{
    if (time_ms == NULL) return ERR_PARAM;
    if (!G_sys_time_initialized) return ERR_NOT_INIT;
    return AppTick_Get(time_ms);
}
