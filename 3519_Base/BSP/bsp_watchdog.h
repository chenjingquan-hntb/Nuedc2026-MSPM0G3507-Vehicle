/**
 * @file    bsp_watchdog.h
 * @brief   WWDT health-gated board support
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef BSP_WATCHDOG_H
#define BSP_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool initialized;
    bool running;
    uint32_t reset_cause;
    uint32_t feed_count;
} BSP_Watchdog_Status_t;

int BSP_Watchdog_Init(void);
int BSP_Watchdog_DeInit(void);
int BSP_Watchdog_SelfTest(void);
int BSP_Watchdog_Feed(void);
int BSP_Watchdog_GetStatus(BSP_Watchdog_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* BSP_WATCHDOG_H */
