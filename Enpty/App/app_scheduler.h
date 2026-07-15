/**
 * @file    app_scheduler.h
 * @brief   Measurable cooperative time-triggered scheduler
 * @version 2.0
 * @date    2026-07-15
 */

#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_SCHEDULER_MAX_TASKS          16U
#define APP_SCHEDULER_WINDOW_BUDGET_US  800U
#define APP_SCHEDULER_MAX_TASK_BUDGET_US 700U

typedef int (*AppTask_Func_t)(void);

typedef enum {
    APP_TASK_CRITICALITY_HARD = 0,
    APP_TASK_CRITICALITY_CONTROL,
    APP_TASK_CRITICALITY_CONTROL_COMM,
    APP_TASK_CRITICALITY_SERVICE,
    APP_TASK_CRITICALITY_DIAGNOSTIC,
    APP_TASK_CRITICALITY_COUNT,
} AppTask_Criticality_t;

typedef enum {
    APP_TASK_FAILURE_CONTINUE = 0,
    APP_TASK_FAILURE_DEGRADE,
    APP_TASK_FAILURE_SAFE_STOP,
    APP_TASK_FAILURE_LATCH_FAULT,
    APP_TASK_FAILURE_POLICY_COUNT,
} AppTask_FailurePolicy_t;

typedef enum {
    APP_TASK_ENABLED = 0,
    APP_TASK_DISABLED,
} AppTask_State_t;

typedef struct {
    const char *name;
    AppTask_Func_t function;
    uint32_t period_ms;
    uint32_t phase_ms;
    uint16_t budget_us;
    AppTask_Criticality_t criticality;
    AppTask_FailurePolicy_t failure_policy;
} AppTask_Config_t;

typedef struct {
    uint32_t run_count;
    uint32_t fail_count;
    uint32_t missed_releases;
    uint32_t deferred_count;
    uint32_t budget_overruns;
    uint16_t last_wcet_us;
    uint16_t max_wcet_us;
    int last_error;
    AppTask_State_t state;
} AppTask_Stats_t;

typedef struct {
    uint32_t overrun_count;
    uint32_t tick_missed;
    uint32_t window_overruns;
    uint8_t task_count;
    bool safe_stop_requested;
    bool fault_latched;
} AppScheduler_Stats_t;

int AppScheduler_Init(void);
int AppScheduler_Register(const AppTask_Config_t *config);
int AppScheduler_RegisterTask(const char *name, AppTask_Func_t function,
                              uint32_t period_ms, uint32_t phase_ms,
                              uint16_t budget_us);
int AppScheduler_Run(void);
int AppScheduler_DisableTask(const char *name);
int AppScheduler_EnableTask(const char *name);
int AppScheduler_GetTaskStats(const char *name, AppTask_Stats_t *stats);
int AppScheduler_GetFaultInfo(const char **name, int *last_error,
                              uint32_t *fail_count);
int AppScheduler_GetStats(AppScheduler_Stats_t *stats);
int AppScheduler_GetSafetyState(bool *safe_stop_requested,
                                bool *fault_latched);
int AppScheduler_ClearSafetyRequest(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCHEDULER_H */
