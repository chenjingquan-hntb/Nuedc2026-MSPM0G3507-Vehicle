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

/** @brief Capture millisecond time and profiler count within one tick. */
int SysTime_GetStamp(SysTime_Stamp_t *stamp)
{
    const uint8_t k_max_attempts = 2U;
    uint32_t time_before_ms;
    uint32_t time_after_ms;
    uint8_t attempt;
    int ret;

    if (stamp == NULL) return ERR_PARAM;
    if (!G_sys_time_initialized) return ERR_NOT_INIT;
    for (attempt = 0U; attempt < k_max_attempts; attempt++) {
        ret = AppTick_Get(&time_before_ms);
        if (ret != ERR_OK) return ret;
        stamp->counter_us =
            (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
        ret = AppTick_Get(&time_after_ms);
        if (ret != ERR_OK) return ret;
        if (time_before_ms == time_after_ms) {
            stamp->time_ms = time_after_ms;
            return ERR_OK;
        }
    }
    return ERR_BUSY;
}
