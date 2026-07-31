/**
 * @file    sys_tick.c
 * @brief   应用时基模块实现 — TIMG12 1ms 中断驱动 tick
 * @version 1.0
 * @date    2026-07-06
 *
 * @依赖层:   HAL (TIMG12, DL_TimerG)
 * @被依赖层: App, Module, System
 * @硬件资源: TIMG12 (Periodic Up, 1ms ZERO 中断)
 *
 * @note     TIMG12 ISR 在此文件中实现，因为 TIMG12 由本模块独占
 *           ISR 只做三件事：清标志 → 递增 tick → 无其他逻辑
 * @note     定时器由 SysConfig 配置，AppTick_Init() 仅启动计数
 */

#include "sys_tick.h"
#include "ti_msp_dl_config.h"

#if ((SYS1MS_INST_LOAD_VALUE + 1U) < 1000U)
#error "SYS1MS timer must provide at least one count per microsecond"
#endif

#if (((SYS1MS_INST_LOAD_VALUE + 1U) % 1000U) != 0U)
#error "SYS1MS timer period must be an integer number of counts per microsecond"
#endif

/* ================================================================
 *  全局变量
 * ================================================================ */

/** 系统上电后累计毫秒数，仅 TIMG12 ISR 写入，其他模块只读 */
static volatile uint32_t G_app_tick_ms;

/* ================================================================
 *  ISR
 * ================================================================ */

/**
 * @brief TIMG12 ZERO 中断服务函数
 *
 * 覆盖 startup 文件中的弱定义 Default_Handler。
 * 在 Periodic Up 模式下，计数器到达 LOAD_VALUE 后回绕到 0，
 * 触发 ZERO 事件，此 ISR 被调用。
 *
 * @note 执行时间 ≈ 200ns @ 80MHz，符合 ISR ≤ 5μs 规范
 * @note 禁止在此 ISR 中调用任何阻塞函数或浮点运算
 */
void TIMG12_IRQHandler(void)
{
    DL_TimerG_clearInterruptStatus(SYS1MS_INST, DL_TIMERG_INTERRUPT_ZERO_EVENT);
    G_app_tick_ms++;
}

/* ================================================================
 *  API 实现
 * ================================================================ */

/**
 * @brief 启动 TIMG12 计数器并使能 NVIC
 *
 * SysConfig 已配置时钟、周期和中断使能，但禁用了上电自动启动。
 * 此函数完成最后一步：启动计数器 + 使能 NVIC。
 *
 * 设计意图：SysConfig 不自动启动是为了让各模块有机会在定时器
 * 启动前完成自身初始化，避免 ISR 在系统未就绪时被触发。
 */
int AppTick_Init(void)
{
    G_app_tick_ms = 0;

    /*
     * NVIC 使能顺序（不可调换）：
     * 1. 清除残留 pending 位 — MSPM0 上电或外设配置期间可能产生
     *    虚假中断标志，不先清除会导致使能后立即触发一次误中断
     * 2. 使能 NVIC — SysConfig 的 DL_TimerG_enableInterrupt 只
     *    配置了外设级中断掩码，NVIC 级需要单独使能
     * 3. 启动计数 — 在 NVIC 就绪后才启动，确保第一个 tick 不会被丢失
     */
    NVIC_ClearPendingIRQ(SYS1MS_INST_INT_IRQN);
    NVIC_EnableIRQ(SYS1MS_INST_INT_IRQN);
    DL_TimerG_startCounter(SYS1MS_INST);

    return 0;
}

uint32_t AppTick_Get(void)
{
    return G_app_tick_ms;
}

uint32_t AppTick_GetMicroseconds(void)
{
    uint32_t tick_before;
    uint32_t tick_after;
    uint32_t timer_count;
    const uint32_t counts_per_us =
        (SYS1MS_INST_LOAD_VALUE + 1U) / 1000U;

    /* Read the millisecond tick around the free-running counter so a timer
     * rollover cannot produce a mixed timestamp. The timer counts upward. */
    do {
        tick_before = G_app_tick_ms;
        timer_count = DL_TimerG_getTimerCount(SYS1MS_INST);
        tick_after = G_app_tick_ms;
    } while (tick_before != tick_after);

    return (tick_before * 1000U) + (timer_count / counts_per_us);
}

/**
 * @brief 非阻塞延时检查
 *
 * 使用无符号整数减法处理翻转：如果 (now - start) >= ms，
 * 说明已到达目标时间。此计算在 uint32_t 翻转时仍正确，
 * 因为无符号减法在 C 标准中定义为模 2^32 运算。
 *
 * 示例：
 *   start = 0xFFFFFFFE, ms = 5, now = 0x00000002
 *   (now - start) = 0x00000002 - 0xFFFFFFFE = 4 < 5 → false ✓
 */
bool AppTick_CheckElapsed(uint32_t start_tick, uint32_t ms)
{
    uint32_t now = G_app_tick_ms;
    return ((now - start_tick) >= ms);
}
