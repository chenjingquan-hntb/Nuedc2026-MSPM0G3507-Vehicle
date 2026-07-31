/**
 * @file    sys_tick.h
 * @brief   应用时基模块 — 基于 TIMG12 的 1ms 非阻塞 tick
 * @version 1.0
 * @date    2026-07-06
 *
 * @依赖层:   HAL (TIMG12, DL_TimerG)
 * @被依赖层: App, Module, System
 * @硬件资源: TIMG12 (Periodic Up, 1ms, ZERO 中断, 80MHz BUSCLK)
 *
 * @note     AppTick 是 TTA 架构的时钟基础，所有定时任务基于此 tick
 * @note     最大计时窗口 ≈ 49.7 天 (uint32_t @ 1ms)，翻转已处理
 * @warning  必须在 SYSCFG_DL_init() 之后调用 AppTick_Init()
 */

#ifndef SYS_TICK_H
#define SYS_TICK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   初始化并启动 1ms 应用时基
 * @retval  0: 成功
 * @note    调用 DL_TimerG_startCounter(TIMG12) 启动计数
 *          配置的 TIMG12 在 SysConfig 中已禁用上电启动
 * @warning 必须在所有外设初始化之后、主循环之前调用
 */
int AppTick_Init(void);

/**
 * @brief   获取系统上电后累计的毫秒 tick 数
 * @retval  当前 tick 值 (uint32_t, 约 49.7 天翻转)
 * @note    可在 ISR 中安全调用
 */
uint32_t AppTick_Get(void);

/** Return a microsecond timestamp using the existing 1 ms hardware timer. */
uint32_t AppTick_GetMicroseconds(void);

/**
 * @brief   非阻塞延时检查 — 检测从 start_tick 起是否已经过指定毫秒数
 * @param   start_tick: 起始 tick 值 (由 AppTick_Get() 获取)
 * @param   ms:         期望经过的毫秒数
 * @retval  true:  已到达或超过目标时间
 * @retval  false: 尚未到达
 * @note    正确处理 uint32_t 翻转 (约 49.7 天发生一次)
 */
bool AppTick_CheckElapsed(uint32_t start_tick, uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* SYS_TICK_H */
