/**
 * @file    sys_tick.c
 * @brief   TIMG12 1 ms monotonic application tick
 * @version 2.0
 * @date    2026-07-15
 */

#include "sys_tick.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

static volatile uint32_t G_app_tick_ms;
static bool G_app_tick_initialized;

int AppTick_Init(void)
{
    G_app_tick_ms = 0U;
    NVIC_ClearPendingIRQ(SYS1MS_INST_INT_IRQN);
    NVIC_EnableIRQ(SYS1MS_INST_INT_IRQN);
    DL_TimerG_startCounter(SYS1MS_INST);
    G_app_tick_initialized = true;
    return ERR_OK;
}

int AppTick_Get(uint32_t *tick_ms)
{
    if (tick_ms == NULL) return ERR_PARAM;
    if (!G_app_tick_initialized) return ERR_NOT_INIT;
    *tick_ms = G_app_tick_ms;
    return ERR_OK;
}

int AppTick_CheckElapsed(uint32_t start_tick, uint32_t duration_ms,
                         bool *elapsed)
{
    if (elapsed == NULL) return ERR_PARAM;
    if (!G_app_tick_initialized) return ERR_NOT_INIT;
    *elapsed = ((G_app_tick_ms - start_tick) >= duration_ms);
    return ERR_OK;
}

void AppTick_IRQHandler(void)
{
    DL_TimerG_clearInterruptStatus(SYS1MS_INST,
        DL_TIMERG_INTERRUPT_ZERO_EVENT);
    G_app_tick_ms++;
}
