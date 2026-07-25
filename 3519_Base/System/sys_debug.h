/**
 * @file    sys_debug.h
 * @brief   调试日志系统 — 格式化日志 + JustFloat 数据上报
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   BSP (bsp_uart)
 * @被依赖层: App, Module, BSP (全工程)
 * @硬件资源: UART0 (PA10=TX, PA11=RX), 115200 8N1, DMA_CH0/1
 *
 * @note     Debug_Log() 是工程唯一的格式化输出通道，替代 printf/sprintf
 * @note     All APIs enqueue one bounded frame and never wait for UART hardware.
 * @note     Debug_SendFloat() 使用 VOFA+ JustFloat 协议，用于上位机可视化
 * @warning  禁止在 ISR 中调用任何 Debug_* 函数
 * @warning  LOG_FATAL 后调用方应进入安全模式
 */

#ifndef SYS_DEBUG_H
#define SYS_DEBUG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  日志级别 (与编码规范 §11 对齐)
 * ================================================================ */

typedef enum {
    LOG_DEBUG,    /**< 详细调试信息 — 发布时删除 */
    LOG_INFO,     /**< 状态变更、任务切换 */
    LOG_WARN,     /**< 可恢复异常 (参数超限、重试成功) */
    LOG_ERROR,    /**< 不可恢复错误 (模块故障、通信失败) */
    LOG_FATAL     /**< 系统级故障 → 进入安全模式 */
} Log_Level_t;

/* ================================================================
 *  生命周期
 * ================================================================ */

int Debug_Init(void);
int Debug_DeInit(void);
int Debug_SelfTest(void);

/* ================================================================
 *  文本日志
 * ================================================================ */

/**
 * @brief   格式化调试日志输出
 * @param   level: 日志级别
 * @param   tag:   模块标签 (如 "IMU", "SPI")，≤ 12 字符
 * @param   fmt:   printf 风格格式化字符串
 * @param   ...:   可变参数
 * @retval  ERR_OK:     发送成功
 * @retval  ERR_PARAM:  fmt 为 NULL
 * @note    输出格式: [L] TAG: message\r\n
 * @note    单次调用总输出 ≤ 128 字节，超长会被截断
 */
int Debug_Log(Log_Level_t level, const char *tag, const char *fmt, ...);

/**
 * @brief   原始数据透传 (二进制协议、自定义帧)
 * @param   data: 数据缓冲区
 * @param   len:  数据长度
 * @retval  ERR_OK:     发送成功
 * @retval  ERR_PARAM:  data 为 NULL
 */
int Debug_LogRaw(const uint8_t *data, uint16_t len);

/**
 * @brief   纯格式化输出 (无日志前缀)，适合 CSV/数据流
 * @param   fmt: printf 风格格式化字符串
 * @param   ...: 可变参数
 * @retval  ERR_OK:     发送成功
 * @retval  ERR_PARAM:  fmt 为 NULL
 * @note    输出 fmt + \r\n，无 [L] TAG: 前缀
 */
int Debug_Printf(const char *fmt, ...);

/* ================================================================
 *  JustFloat 协议 (VOFA+ 可视化)
 * ================================================================ */

/**
 * @brief   以 JustFloat 协议发送浮点数据帧
 * @param   data:  浮点数组
 * @param   count: 浮点数数量 (通道数)
 * @retval  ERR_OK:     发送成功
 * @retval  ERR_PARAM:  data 为 NULL
 * @retval  ERR_RANGE:  count 为 0 或大于 31
 * @note    每帧 = count × 4 字节 (IEEE 754 小端序) + 00 00 80 7F 帧尾
 * @note    VOFA+ 上位机配置: JustFloat 协议, 通道数 = count
 */
int Debug_SendFloat(const float *data, uint8_t count);

#ifdef INCLUDE_TESTS
/** @brief Encode a JustFloat frame without accessing UART for deterministic tests. */
int Debug_TestEncodeFloat(const float *data, uint8_t count, uint8_t *frame,
                          uint16_t capacity, uint16_t *length);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SYS_DEBUG_H */
