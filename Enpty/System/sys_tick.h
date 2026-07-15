/**
 * @file    sys_tick.h
 * @brief   TIMG12 1 ms monotonic application tick
 * @version 2.0
 * @date    2026-07-15
 */

#ifndef SYS_TICK_H
#define SYS_TICK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int AppTick_Init(void);
int AppTick_Get(uint32_t *tick_ms);
int AppTick_CheckElapsed(uint32_t start_tick, uint32_t duration_ms,
                         bool *elapsed);
void AppTick_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* SYS_TICK_H */
