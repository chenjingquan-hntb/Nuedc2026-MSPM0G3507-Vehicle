/**
 * @file    app_scheduler.c
 * @brief   Measurable cooperative time-triggered scheduler
 * @version 2.0
 * @date    2026-07-15
 */

#include "app_scheduler.h"

#include <stddef.h>
#include <string.h>

#include "Config/config_errors.h"
#include "System/sys_time.h"

#define APP_SCHEDULER_FAILURE_THRESHOLD 3U

typedef struct {
    AppTask_Config_t config;
    AppTask_Stats_t stats;
    uint32_t next_release_ms;
    uint32_t consecutive_failures;
} AppTask_t;

static AppTask_t G_scheduler_tasks[APP_SCHEDULER_MAX_TASKS];
static AppScheduler_Stats_t G_scheduler_stats;
static uint32_t G_scheduler_base_tick;
static uint32_t G_scheduler_last_tick;
static int8_t G_scheduler_fault_index;
static bool G_scheduler_initialized;

static int find_task_index(const char *name, uint8_t *index)
{
    uint8_t task_index;

    if ((name == NULL) || (index == NULL)) return ERR_PARAM;
    for (task_index = 0U; task_index < G_scheduler_stats.task_count;
         task_index++) {
        if (strcmp(G_scheduler_tasks[task_index].config.name, name) == 0) {
            *index = task_index;
            return ERR_OK;
        }
    }
    return ERR_PARAM;
}

static int advance_release(AppTask_t *task, uint32_t now_ms)
{
    uint32_t late_ms;
    uint32_t release_count;

    if (task == NULL) return ERR_PARAM;
    late_ms = now_ms - task->next_release_ms;
    release_count = (late_ms / task->config.period_ms) + 1U;
    if (release_count > 1U) {
        task->stats.missed_releases += release_count - 1U;
    }
    task->next_release_ms += release_count * task->config.period_ms;
    return ERR_OK;
}

static int should_defer(const AppTask_t *task, uint16_t window_start_us,
                        bool *defer)
{
    uint16_t elapsed_us;
    int ret;

    if ((task == NULL) || (defer == NULL)) return ERR_PARAM;
    *defer = false;
    if (task->config.criticality < APP_TASK_CRITICALITY_SERVICE) return ERR_OK;
    ret = SysTime_GetElapsedUs(window_start_us, &elapsed_us);
    if (ret != ERR_OK) return ret;
    *defer = ((uint32_t)elapsed_us + task->config.budget_us >
        APP_SCHEDULER_WINDOW_BUDGET_US);
    return ERR_OK;
}

static int apply_failure_policy(uint8_t index, int task_result)
{
    AppTask_t *task = &G_scheduler_tasks[index];

    task->stats.last_error = task_result;
    if ((task_result == ERR_OK) || (task_result == ERR_BUSY)) {
        task->consecutive_failures = 0U;
        return ERR_OK;
    }
    task->stats.fail_count++;
    task->consecutive_failures++;
    if (task->config.failure_policy == APP_TASK_FAILURE_SAFE_STOP) {
        G_scheduler_stats.safe_stop_requested = true;
        G_scheduler_fault_index = (int8_t)index;
        return ERR_FAULT;
    }
    if (task->config.failure_policy == APP_TASK_FAILURE_LATCH_FAULT) {
        G_scheduler_stats.safe_stop_requested = true;
        G_scheduler_stats.fault_latched = true;
        task->stats.state = APP_TASK_DISABLED;
        G_scheduler_fault_index = (int8_t)index;
        return ERR_FAULT;
    }
    if (task->consecutive_failures < APP_SCHEDULER_FAILURE_THRESHOLD) {
        return ERR_OK;
    }
    G_scheduler_fault_index = (int8_t)index;
    if (task->config.failure_policy == APP_TASK_FAILURE_DEGRADE) {
        task->stats.state = APP_TASK_DISABLED;
    }
    return ERR_FAULT;
}

static int execute_task(uint8_t index, uint32_t now_ms,
                        uint16_t window_start_us)
{
    AppTask_t *task = &G_scheduler_tasks[index];
    uint16_t start_us;
    uint16_t elapsed_us;
    bool defer;
    int task_result;
    int ret;

    ret = advance_release(task, now_ms);
    if (ret != ERR_OK) return ret;
    ret = should_defer(task, window_start_us, &defer);
    if (ret != ERR_OK) return ret;
    if (defer) {
        task->stats.deferred_count++;
        return ERR_OK;
    }
    ret = SysTime_GetCounterUs(&start_us);
    if (ret != ERR_OK) return ret;
    task_result = task->config.function();
    ret = SysTime_GetElapsedUs(start_us, &elapsed_us);
    if (ret != ERR_OK) return ret;
    task->stats.run_count++;
    task->stats.last_wcet_us = elapsed_us;
    if (elapsed_us > task->stats.max_wcet_us) {
        task->stats.max_wcet_us = elapsed_us;
    }
    if (elapsed_us > task->config.budget_us) {
        task->stats.budget_overruns++;
        task_result = ERR_TIMING;
    }
    return apply_failure_policy(index, task_result);
}

static int run_criticality(AppTask_Criticality_t criticality,
                           uint32_t now_ms, uint16_t window_start_us,
                           int *scheduler_result)
{
    uint8_t index;
    int ret;

    if (scheduler_result == NULL) return ERR_PARAM;
    for (index = 0U; index < G_scheduler_stats.task_count; index++) {
        AppTask_t *task = &G_scheduler_tasks[index];
        if ((task->stats.state == APP_TASK_DISABLED) ||
            (task->config.criticality != criticality)) continue;
        if ((int32_t)(now_ms - task->next_release_ms) < 0) continue;
        ret = execute_task(index, now_ms, window_start_us);
        if (ret == ERR_FAULT) {
            *scheduler_result = ERR_FAULT;
        } else if ((ret != ERR_OK) && (*scheduler_result == ERR_OK)) {
            *scheduler_result = ret;
        }
    }
    return ERR_OK;
}

int AppScheduler_Init(void)
{
    uint32_t now_ms;
    int ret = SysTime_GetMs(&now_ms);

    if (ret != ERR_OK) return ret;
    G_scheduler_stats = (AppScheduler_Stats_t){0};
    G_scheduler_base_tick = now_ms + 1U;
    G_scheduler_last_tick = now_ms;
    G_scheduler_fault_index = -1;
    G_scheduler_initialized = true;
    return ERR_OK;
}

int AppScheduler_Register(const AppTask_Config_t *config)
{
    AppTask_t *task;

    if ((config == NULL) || (config->name == NULL) ||
        (config->function == NULL)) return ERR_PARAM;
    if ((config->period_ms == 0U) ||
        (config->phase_ms >= config->period_ms) ||
        (config->budget_us == 0U) ||
        (config->budget_us > APP_SCHEDULER_MAX_TASK_BUDGET_US) ||
        (config->criticality >= APP_TASK_CRITICALITY_COUNT) ||
        (config->failure_policy >= APP_TASK_FAILURE_POLICY_COUNT)) {
        return ERR_RANGE;
    }
    if (!G_scheduler_initialized) return ERR_NOT_INIT;
    if (G_scheduler_stats.task_count >= APP_SCHEDULER_MAX_TASKS) {
        return ERR_RANGE;
    }
    task = &G_scheduler_tasks[G_scheduler_stats.task_count];
    *task = (AppTask_t){0};
    task->config = *config;
    task->stats.state = APP_TASK_ENABLED;
    task->stats.last_error = ERR_OK;
    task->next_release_ms = G_scheduler_base_tick + config->phase_ms;
    G_scheduler_stats.task_count++;
    return ERR_OK;
}

int AppScheduler_RegisterTask(const char *name, AppTask_Func_t function,
                              uint32_t period_ms, uint32_t phase_ms,
                              uint16_t budget_us)
{
    AppTask_Config_t config = {
        .name = name,
        .function = function,
        .period_ms = period_ms,
        .phase_ms = phase_ms,
        .budget_us = budget_us,
        .criticality = APP_TASK_CRITICALITY_SERVICE,
        .failure_policy = APP_TASK_FAILURE_CONTINUE,
    };
    return AppScheduler_Register(&config);
}

int AppScheduler_Run(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ticks;
    uint16_t window_start_us;
    uint16_t window_elapsed_us;
    uint8_t criticality;
    int result = ERR_OK;
    int ret;

    if (!G_scheduler_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    if (now_ms == G_scheduler_last_tick) return ERR_OK;
    elapsed_ticks = now_ms - G_scheduler_last_tick;
    if (elapsed_ticks > 1U) {
        G_scheduler_stats.tick_missed += elapsed_ticks - 1U;
        G_scheduler_stats.overrun_count++;
        G_scheduler_stats.safe_stop_requested = true;
        result = ERR_TIMING;
    }
    G_scheduler_last_tick = now_ms;
    ret = SysTime_GetCounterUs(&window_start_us);
    if (ret != ERR_OK) return ret;
    for (criticality = 0U; criticality < APP_TASK_CRITICALITY_COUNT;
         criticality++) {
        ret = run_criticality((AppTask_Criticality_t)criticality, now_ms,
                              window_start_us, &result);
        if ((ret != ERR_OK) && (result == ERR_OK)) result = ret;
    }
    ret = SysTime_GetElapsedUs(window_start_us, &window_elapsed_us);
    if (ret != ERR_OK) return ret;
    if (window_elapsed_us > APP_SCHEDULER_WINDOW_BUDGET_US) {
        G_scheduler_stats.window_overruns++;
        G_scheduler_stats.overrun_count++;
        G_scheduler_stats.safe_stop_requested = true;
        if (result == ERR_OK) result = ERR_TIMING;
    }
    return result;
}

int AppScheduler_DisableTask(const char *name)
{
    uint8_t index;
    int ret = find_task_index(name, &index);

    if (ret != ERR_OK) return ret;
    G_scheduler_tasks[index].stats.state = APP_TASK_DISABLED;
    return ERR_OK;
}

int AppScheduler_EnableTask(const char *name)
{
    uint8_t index;
    uint32_t now_ms;
    AppTask_t *task;
    int ret = find_task_index(name, &index);

    if (ret != ERR_OK) return ret;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    task = &G_scheduler_tasks[index];
    task->stats.state = APP_TASK_ENABLED;
    task->consecutive_failures = 0U;
    task->next_release_ms = now_ms + task->config.period_ms;
    return ERR_OK;
}

int AppScheduler_GetTaskStats(const char *name, AppTask_Stats_t *stats)
{
    uint8_t index;
    int ret;

    if (stats == NULL) return ERR_PARAM;
    ret = find_task_index(name, &index);
    if (ret != ERR_OK) return ret;
    *stats = G_scheduler_tasks[index].stats;
    return ERR_OK;
}

int AppScheduler_GetFaultInfo(const char **name, int *last_error,
                              uint32_t *fail_count)
{
    AppTask_t *task;

    if ((name == NULL) && (last_error == NULL) && (fail_count == NULL)) {
        return ERR_PARAM;
    }
    if (G_scheduler_fault_index < 0) return ERR_BUSY;
    task = &G_scheduler_tasks[G_scheduler_fault_index];
    if (name != NULL) *name = task->config.name;
    if (last_error != NULL) *last_error = task->stats.last_error;
    if (fail_count != NULL) *fail_count = task->stats.fail_count;
    return ERR_OK;
}

int AppScheduler_GetStats(AppScheduler_Stats_t *stats)
{
    if (stats == NULL) return ERR_PARAM;
    if (!G_scheduler_initialized) return ERR_NOT_INIT;
    *stats = G_scheduler_stats;
    return ERR_OK;
}

int AppScheduler_GetSafetyState(bool *safe_stop_requested,
                                bool *fault_latched)
{
    if ((safe_stop_requested == NULL) || (fault_latched == NULL)) {
        return ERR_PARAM;
    }
    if (!G_scheduler_initialized) return ERR_NOT_INIT;
    *safe_stop_requested = G_scheduler_stats.safe_stop_requested;
    *fault_latched = G_scheduler_stats.fault_latched;
    return ERR_OK;
}

int AppScheduler_ClearSafetyRequest(void)
{
    if (!G_scheduler_initialized) return ERR_NOT_INIT;
    if (G_scheduler_stats.fault_latched) return ERR_FAULT;
    G_scheduler_stats.safe_stop_requested = false;
    return ERR_OK;
}
