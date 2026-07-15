/**
 * @file    sys_time.h
 * @brief   Monotonic millisecond time and microsecond profiling service
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef SYS_TIME_H
#define SYS_TIME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int SysTime_Init(void);
int SysTime_GetCounterUs(uint16_t *counter_us);
int SysTime_GetElapsedUs(uint16_t start_us, uint16_t *elapsed_us);
int SysTime_GetMs(uint32_t *time_ms);

#ifdef __cplusplus
}
#endif

#endif /* SYS_TIME_H */
