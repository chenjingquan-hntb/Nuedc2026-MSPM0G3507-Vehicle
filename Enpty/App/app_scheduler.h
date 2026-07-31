/**
 * @file    app_scheduler.h
 * @brief   TTA 时间触发调度器 — 软件级周期性任务时间片管理
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   System (sys_tick)
 * @被依赖层: App, Module
 *
 * @note      所有需要周期性执行的软件模块必须在此注册任务
 * @note      硬件级实时逻辑（PWM/编码器捕获/高速电流环）不应进入 TTA
 * @warning   任务函数必须快速返回（≤500us），长时间任务请拆分状态机
 */

#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  宏定义
 * ================================================================ */

/** 任务表最大容量 — 根据实际需求调整 */
#define APP_SCHEDULER_MAX_TASKS   16

/** 连续失败超过此阈值 → 触发 ERR_FAULT */
#define APP_SCHEDULER_FAULT_THRESHOLD  3

/* ================================================================
 *  类型定义
 * ================================================================ */

/** 任务回调函数类型 — 返回 int 错误码，无参数 */
typedef int (*AppTask_Func_t)(void);

/** 任务使能状态 */
typedef enum {
    APP_TASK_ENABLED  = 0,   /**< 正常参与调度 */
    APP_TASK_DISABLED = 1    /**< 被禁用，跳过执行 */
} AppTask_State_t;

/** 任务描述符 — 每个注册任务对应一个实例 */
typedef struct {
    const char       *name;          /**< 任务名称（调试用，建议 ≤16 字符） */
    AppTask_Func_t    func;          /**< 任务回调函数指针 */
    uint32_t          period_ms;     /**< 执行周期 (ms)，必须 > 0 */
    uint32_t          offset_ms;     /**< First-run phase offset (ms) */
    uint32_t          last_run;      /**< Last actual execution tick */
    uint32_t          next_run;      /**< Next scheduled execution tick */
    uint32_t          run_count;     /**< Total execution count */
    uint32_t          fail_count;    /**< Consecutive callback failures */
    int               last_error;    /**< Most recent callback result */
    AppTask_State_t   state;         /**< ENABLED / DISABLED */
    uint16_t          budget_us;     /**< Runtime budget; 0 disables check */
    uint32_t          last_exec_us;  /**< Most recent execution time */
    uint32_t          max_exec_us;   /**< Maximum observed execution time */
    uint32_t          budget_overrun_count; /**< Runtime budget violations */
} AppTask_t;

/* ================================================================
 *  API 声明
 * ================================================================ */

/**
 * @brief   初始化 TTA 调度器
 * @retval  ERR_OK: 成功
 * @note    必须在 AppTick_Init() 之后调用
 * @note    必须在任何 RegisterTask() 之前调用
 */
int AppScheduler_Init(void);

/**
 * @brief   注册周期性任务到调度器
 * @param   name:       任务名称（仅调试用，字符串需常驻内存）
 * @param   func:       任务回调函数指针
 * @param   period_ms:  执行周期 (ms)，必须 ≥ 1
 * @param   offset_ms:  相位偏移 (ms)，必须 0 ≤ offset < period
 * @param   budget_us:  CPU 时间预算 (us)，0 表示不启用超时检测
 * @retval  ERR_OK:       注册成功
 * @retval  ERR_PARAM:    name/func 为 NULL 或 period=0 或 offset≥period
 * @retval  ERR_RANGE:    任务表已满
 * @note    仅在 main() 初始化阶段调用，运行时不支持动态注册
 * @note    任务按注册顺序执行，通过 offset 分散同一 tick 内的负载
 */
int AppScheduler_RegisterTask(const char *name, AppTask_Func_t func,
                               uint32_t period_ms, uint32_t offset_ms,
                               uint16_t budget_us);

/**
 * @brief   执行一轮调度循环
 * @retval  ERR_OK:       本轮无异常
 * @retval  ERR_OVERRUN:  某任务导致 tick 丢失（调度器级告警）
 * @retval  ERR_FAULT:    某任务连续失败达到阈值（任务级故障）
 * @note    在 main() 的 while(1) 中循环调用
 * @note    合作式调度：每个任务必须快速返回，不得阻塞
 */
int AppScheduler_Run(void);

/**
 * @brief   禁用指定任务（调试/降级运行）
 * @param   name: 任务名称
 * @retval  ERR_OK:         成功
 * @retval  ERR_PARAM:      name 为 NULL
 * @retval  ERR_NOT_FOUND:  未找到该名称的任务
 */
int AppScheduler_DisableTask(const char *name);

/**
 * @brief   启用此前被禁用的任务
 * @param   name: 任务名称
 * @retval  ERR_OK:         成功
 * @retval  ERR_PARAM:      name 为 NULL
 * @retval  ERR_NOT_FOUND:  未找到该名称的任务
 */
int AppScheduler_EnableTask(const char *name);

/**
 * @brief   获取最近故障任务的详细信息
 * @param   name_out:       [out] 故障任务名称（可为 NULL）
 * @param   last_error_out: [out] 最近错误码（可为 NULL）
 * @param   fail_count_out: [out] 连续失败次数（可为 NULL）
 * @retval  ERR_OK:         有故障记录
 * @retval  ERR_NOT_FOUND:  无故障记录（调度器正常运行中）
 */
int AppScheduler_GetFaultInfo(const char **name_out, int *last_error_out,
                               uint32_t *fail_count_out);

/**
 * @brief   获取调度器运行统计
 * @param   overrun_count: [out] 累计时间溢出次数（可为 NULL）
 * @param   tick_missed:   [out] 累计丢失 tick 数（可为 NULL）
 * @param   task_count:    [out] 已注册任务总数（可为 NULL）
 */
void AppScheduler_GetStats(uint32_t *overrun_count, uint32_t *tick_missed,
                            uint32_t *task_count);

/** Return execution-time statistics for one registered task. */
int AppScheduler_GetTaskTiming(const char *name, uint32_t *last_exec_us_out,
                               uint32_t *max_exec_us_out,
                               uint32_t *budget_overrun_count_out);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCHEDULER_H */
