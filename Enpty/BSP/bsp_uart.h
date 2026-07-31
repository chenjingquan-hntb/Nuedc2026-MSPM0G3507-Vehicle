/**
 * @file    bsp_uart.h
 * @brief   UART0 asynchronous DMA transmit support
 * @version 2.0
 * @date    2026-07-31
 *
 * @dependency HAL (DL_UART, DL_DMA)
 * @used_by System (sys_debug)
 * @hardware UART0 (PA10=TX, PA11=RX), 115200 8N1, BUSCLK 40MHz
 *
 * @note    TX only. Calls enqueue a complete frame and return immediately.
 * @note    Queue exhaustion returns ERR_BUSY; no partial frame is enqueued.
 * @warning Do not call BSP_UART_Send* from an ISR.
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int BSP_UART_Init(void);
int BSP_UART_DeInit(void);
int BSP_UART_SelfTest(void);

/**
 * @brief   Enqueue one byte for DMA transmission.
 * @retval  ERR_OK: accepted
 * @retval  ERR_BUSY: TX queue has insufficient space
 * @retval  ERR_NOT_INIT: module is not initialized
 */
int BSP_UART_SendByte(uint8_t byte);

/**
 * @brief   Atomically enqueue a complete buffer for DMA transmission.
 * @param   buf: data buffer
 * @param   len: byte count
 * @retval  ERR_OK: complete buffer accepted
 * @retval  ERR_BUSY: TX queue has insufficient space
 * @retval  ERR_PARAM: buf is NULL
 * @retval  ERR_RANGE: len exceeds queue capacity
 * @retval  ERR_NOT_INIT: module is not initialized
 */
int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len);

/**
 * @brief   Enqueue a null-terminated string for DMA transmission.
 * @param   str: null-terminated string
 */
int BSP_UART_SendString(const char *str);

/** @brief Handle the UART DMA-done interrupt. */
void BSP_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
