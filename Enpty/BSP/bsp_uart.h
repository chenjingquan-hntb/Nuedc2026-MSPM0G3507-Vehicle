/**
 * @file    bsp_uart.h
 * @brief   UART 板级支持包 — 封装 UART0 阻塞式发送
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   HAL (DL_UART)
 * @被依赖层: System (sys_debug)
 * @硬件资源: UART0 (PA0=TX, PA1=RX), 115200 8N1, BUSCLK 40MHz
 *
 * @note     仅实现 TX (发送)，调试串口无需接收
 * @note     阻塞式发送 — 波特率 115200 下每字节约 86us
 * @warning  禁止在 ISR 中调用 — 阻塞等待 TX FIFO 会破坏中断延迟
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  生命周期
 * ================================================================ */

int BSP_UART_Init(void);
int BSP_UART_DeInit(void);
int BSP_UART_SelfTest(void);

/* ================================================================
 *  数据发送
 * ================================================================ */

/**
 * @brief   阻塞式发送单字节
 * @param   byte: 待发送字节
 * @retval  ERR_OK: 发送成功
 */
int BSP_UART_SendByte(uint8_t byte);

/**
 * @brief   阻塞式发送缓冲区
 * @param   buf: 数据缓冲区
 * @param   len: 发送字节数
 * @retval  ERR_OK:     成功
 * @retval  ERR_PARAM:  buf 为 NULL
 */
int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len);

/**
 * @brief   阻塞式发送字符串 (以 '\0' 结尾)
 * @param   str: 字符串指针
 * @retval  ERR_OK:     成功
 * @retval  ERR_PARAM:  str 为 NULL
 */
int BSP_UART_SendString(const char *str);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
