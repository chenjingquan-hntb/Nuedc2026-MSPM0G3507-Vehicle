/**
 * @file  test_scheduler.c
 * @brief Scheduler release and fault-isolation tests
 */

#ifdef INCLUDE_TESTS

#include "test_scheduler.h"

#include <stdbool.h>

#include "App/app_scheduler.h"
#include "Config/config_errors.h"
#include "System/sys_tick.h"

static uint32_t G_test_success_count;

static int failing_task(void)
{
    return ERR_FAULT;
}

static int successful_task(void)
{
    G_test_success_count++;
    return ERR_OK;
}

static int register_test_task(const char *name, AppTask_Func_t function,
                              AppTask_FailurePolicy_t policy)
{
    const AppTask_Config_t k_config = {
        .name = name,
        .function = function,
        .period_ms = 1U,
        .phase_ms = 0U,
        .budget_us = 100U,
        .criticality = APP_TASK_CRITICALITY_HARD,
        .failure_policy = policy,
    };
    return AppScheduler_Register(&k_config);
}

static int test_fault_isolation(void)
{
    AppScheduler_Stats_t stats;
    uint8_t iteration;
    int ret = AppScheduler_Init();

    if (ret != ERR_OK) return ret;
    ret = register_test_task("Fail", failing_task,
                             APP_TASK_FAILURE_CONTINUE);
    if (ret != ERR_OK) return ret;
    ret = register_test_task("Success", successful_task,
                             APP_TASK_FAILURE_CONTINUE);
    if (ret != ERR_OK) return ret;
    G_test_success_count = 0U;
    for (iteration = 0U; iteration < 3U; iteration++) {
        AppTick_IRQHandler();
        ret = AppScheduler_Run();
    }
    if (ret != ERR_FAULT) return ERR_FAULT;
    if (G_test_success_count != 3U) return ERR_FAULT;
    AppTick_IRQHandler();
    AppTick_IRQHandler();
    AppTick_IRQHandler();
    ret = AppScheduler_Run();
    if ((ret != ERR_OK) && (ret != ERR_FAULT)) return ret;
    ret = AppScheduler_GetStats(&stats);
    if (ret != ERR_OK) return ret;
    if (stats.tick_missed < 2U) return ERR_FAULT;
    return ERR_OK;
}

static int test_safe_stop_policy(void)
{
    bool safe_stop;
    bool fault_latched;
    int ret = AppScheduler_Init();

    if (ret != ERR_OK) return ret;
    ret = register_test_task("SafeStop", failing_task,
                             APP_TASK_FAILURE_SAFE_STOP);
    if (ret != ERR_OK) return ret;
    AppTick_IRQHandler();
    ret = AppScheduler_Run();
    if (ret != ERR_FAULT) return ERR_FAULT;
    ret = AppScheduler_GetSafetyState(&safe_stop, &fault_latched);
    if (ret != ERR_OK) return ret;
    if ((!safe_stop) || fault_latched) return ERR_FAULT;
    return AppScheduler_ClearSafetyRequest();
}

static int test_capacity_boundary(void)
{
    AppScheduler_Stats_t stats;
    uint8_t index;
    int ret = AppScheduler_Init();

    if (ret != ERR_OK) return ret;
    for (index = 0U; index < APP_SCHEDULER_MAX_TASKS; index++) {
        ret = register_test_task("Capacity", successful_task,
                                 APP_TASK_FAILURE_CONTINUE);
        if (ret != ERR_OK) return ret;
    }
    ret = register_test_task("Overflow", successful_task,
                             APP_TASK_FAILURE_CONTINUE);
    if (ret != ERR_RANGE) return ERR_FAULT;
    ret = AppScheduler_GetStats(&stats);
    if (ret != ERR_OK) return ret;
    return (stats.task_count == APP_SCHEDULER_MAX_TASKS) ?
        ERR_OK : ERR_FAULT;
}

int Test_Scheduler_RunAll(void)
{
    int ret = test_fault_isolation();

    if (ret == ERR_OK) ret = test_safe_stop_policy();
    if (ret == ERR_OK) ret = test_capacity_boundary();
    return ret;
}

#endif /* INCLUDE_TESTS */
