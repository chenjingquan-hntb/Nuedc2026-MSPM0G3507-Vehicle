/**
 * @file    app_scheduler.c
 * @brief   TTA 时间触发调度器实现 — 合作式周期性任务调度
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   System (sys_tick)
 * @被依赖层: App, Module
 *
 * @note     调度器自身不依赖任何 Module 层代码
 * @note     任务函数在调度上下文中同步执行，无优先级/无抢占
 * @note     设计原则：不追赶（错过就错过）、连续失败告警、成功清零
 */

#include "app_scheduler.h"
#include "System/sys_tick.h"
#include "Config/config_errors.h"
#include <stdbool.h>
#include <stddef.h>

/* ================================================================
 *  内部类型
 * ================================================================ */

/** 按名称查找任务的结果 */
typedef enum {
    LOOKUP_OK = 0,       /**< 找到目标任务 */
    LOOKUP_NOT_FOUND,    /**< 未找到 */
    LOOKUP_BAD_PARAM     /**< name 为 NULL */
} Lookup_Result_t;

/* ================================================================
 *  调度器全局状态
 * ================================================================ */

static AppTask_t  G_scheduler_tasks[APP_SCHEDULER_MAX_TASKS];
static uint8_t    G_scheduler_task_count;
static uint32_t   G_scheduler_last_tick;
static uint32_t   G_scheduler_overrun_count;
static uint32_t   G_scheduler_tick_missed;
static int        G_scheduler_fault_index = -1;

/* ================================================================
 *  内部辅助函数
 * ================================================================ */

/**
 * @brief 按名称在任务表中查找任务，返回索引
 *
 * @param name:  任务名称（不允许 NULL）
 * @param index: [out] 找到的索引（仅 LOOKUP_OK 时有效）
 * @retval LOOKUP_OK / LOOKUP_NOT_FOUND / LOOKUP_BAD_PARAM
 */
static Lookup_Result_t find_task_index(const char *name, uint8_t *index)
{
    if (name == NULL) {
        return LOOKUP_BAD_PARAM;
    }
    for (uint8_t i = 0; i < G_scheduler_task_count; i++) {
        const char *a = G_scheduler_tasks[i].name;
        const char *b = name;
        while (*a && *b && (*a == *b)) {
            a++;
            b++;
        }
        if (*a == '\0' && *b == '\0') {
            *index = i;
            return LOOKUP_OK;
        }
    }
    return LOOKUP_NOT_FOUND;
}

/* ================================================================
 *  API 实现
 * ================================================================ */

int AppScheduler_Init(void)
{
    G_scheduler_task_count   = 0;
    G_scheduler_last_tick    = AppTick_Get();
    G_scheduler_overrun_count = 0;
    G_scheduler_tick_missed   = 0;
    G_scheduler_fault_index   = -1;

    return ERR_OK;
}

int AppScheduler_RegisterTask(const char *name, AppTask_Func_t func,
                               uint32_t period_ms, uint32_t offset_ms,
                               uint16_t budget_us)
{
    /* 1. 参数校验 */
    if ((name == NULL) || (func == NULL) || (period_ms == 0)) {
        return ERR_PARAM;
    }

    /* 2. 范围校验：offset 必须在 [0, period) 内 */
    if (offset_ms >= period_ms) {
        return ERR_PARAM;
    }

    /* 3. 状态校验：任务表是否已满 */
    if (G_scheduler_task_count >= APP_SCHEDULER_MAX_TASKS) {
        return ERR_RANGE;
    }

    /* 4. 注册 */
    AppTask_t *task = &G_scheduler_tasks[G_scheduler_task_count];
    task->name       = name;
    task->func       = func;
    task->period_ms  = period_ms;
    task->offset_ms  = offset_ms;
    task->last_run   = G_scheduler_last_tick;
    task->run_count  = 0;
    task->fail_count = 0;
    task->last_error = ERR_OK;
    task->state      = APP_TASK_ENABLED;
    task->budget_us  = budget_us;

    G_scheduler_task_count++;

    return ERR_OK;
}

int AppScheduler_Run(void)
{
    uint32_t now = AppTick_Get();
    bool overrun_detected = false;

    /* 未到新的 1ms 节拍 → 空转返回 */
    if (now == G_scheduler_last_tick) {
        return ERR_OK;
    }

    /* 检测 tick 丢失：上一轮某任务执行时间超过 1ms */
    if ((now - G_scheduler_last_tick) > 1U) {
        G_scheduler_tick_missed += (now - G_scheduler_last_tick - 1U);
        G_scheduler_overrun_count++;
        overrun_detected = true;
    }

    /* 遍历任务表，执行就绪任务 */
    int result = ERR_OK;
    for (uint8_t i = 0; i < G_scheduler_task_count; i++) {
        AppTask_t *task = &G_scheduler_tasks[i];

        if (task->state == APP_TASK_DISABLED) {
            continue;
        }

        if ((now - task->last_run) >= task->period_ms) {
            int ret = task->func();
            task->run_count++;
            task->last_error = ret;
            task->last_run   = now;

            if (ret != ERR_OK) {
                task->fail_count++;
                if (task->fail_count >= APP_SCHEDULER_FAULT_THRESHOLD) {
                    G_scheduler_fault_index = i;
                    result = ERR_FAULT;
                }
            } else {
                /* 成功一次即清零连续失败计数 */
                task->fail_count = 0;
            }

            /* 一旦触发故障立即返回，不继续执行后续任务
             * 让上层有机会在下一轮调度前处理 */
            if (result == ERR_FAULT) {
                break;
            }
        }
    }

    G_scheduler_last_tick = now;

    /* 如果本轮有 overrun 但没触发 FAULT，优先报 overrun */
    if ((result == ERR_OK) && overrun_detected) {
        result = ERR_OVERRUN;
    }

    return result;
}

int AppScheduler_DisableTask(const char *name)
{
    uint8_t index;
    if (find_task_index(name, &index) != LOOKUP_OK) {
        return (name == NULL) ? ERR_PARAM : ERR_NOT_FOUND;
    }
    G_scheduler_tasks[index].state = APP_TASK_DISABLED;
    return ERR_OK;
}

int AppScheduler_EnableTask(const char *name)
{
    uint8_t index;
    if (find_task_index(name, &index) != LOOKUP_OK) {
        return (name == NULL) ? ERR_PARAM : ERR_NOT_FOUND;
    }
    G_scheduler_tasks[index].state = APP_TASK_ENABLED;
    return ERR_OK;
}

int AppScheduler_GetFaultInfo(const char **name_out, int *last_error_out,
                               uint32_t *fail_count_out)
{
    if (G_scheduler_fault_index < 0) {
        return ERR_NOT_FOUND;
    }
    AppTask_t *task = &G_scheduler_tasks[G_scheduler_fault_index];
    if (name_out       != NULL) { *name_out       = task->name; }
    if (last_error_out != NULL) { *last_error_out = task->last_error; }
    if (fail_count_out != NULL) { *fail_count_out = task->fail_count; }
    return ERR_OK;
}

void AppScheduler_GetStats(uint32_t *overrun_count, uint32_t *tick_missed,
                            uint32_t *task_count)
{
    if (overrun_count != NULL) { *overrun_count = G_scheduler_overrun_count; }
    if (tick_missed   != NULL) { *tick_missed   = G_scheduler_tick_missed; }
    if (task_count    != NULL) { *task_count    = G_scheduler_task_count; }
}
