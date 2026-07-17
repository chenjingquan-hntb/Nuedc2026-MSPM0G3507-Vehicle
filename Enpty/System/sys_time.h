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

typedef struct {
    uint32_t time_ms;
    uint16_t counter_us;
} SysTime_Stamp_t;

int SysTime_Init(void);
int SysTime_GetCounterUs(uint16_t *counter_us);
int SysTime_GetElapsedUs(uint16_t start_us, uint16_t *elapsed_us);
int SysTime_GetMs(uint32_t *time_ms);

/**
 * @brief  Capture millisecond time and the 1 MHz profiler count coherently.
 * @param  stamp Destination timestamp snapshot.
 * @retval ERR_OK A stable snapshot was captured.
 * @retval ERR_BUSY The millisecond tick changed during both bounded attempts.
 */
int SysTime_GetStamp(SysTime_Stamp_t *stamp);

#ifdef __cplusplus
}
#endif

#endif /* SYS_TIME_H */
