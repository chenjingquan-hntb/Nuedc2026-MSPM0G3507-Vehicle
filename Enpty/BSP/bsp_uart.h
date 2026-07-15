/**
 * @file    bsp_uart.h
 * @brief   UART0 DMA asynchronous transport
 * @version 2.0
 * @date    2026-07-15
 *
 * @依赖层:   HAL (DL_UART, DL_DMA)
 * @被依赖层: System (sys_debug), Module (comm)
 * @硬件资源: UART0 PA10/PA11, DMA_CH0 TX, DMA_CH1 RX
 *
 * @note    Send APIs copy data into a static ring and never wait for hardware.
 * @warning BSP_UART_Service() must run periodically from task context.
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_UART_TX_RING_SIZE       1024U
#define BSP_UART_MAX_MESSAGE_SIZE   128U
#define BSP_UART_RX_BLOCK_SIZE       64U

typedef struct {
    bool initialized;
    bool tx_busy;
    uint16_t queued_bytes;
    uint16_t high_watermark;
    uint32_t sent_bytes;
    uint32_t dropped_messages;
    uint32_t dropped_bytes;
    uint32_t abort_count;
    uint32_t timeout_count;
    uint32_t rx_ready_blocks;
    uint32_t rx_overrun_blocks;
} BSP_UART_Status_t;

int BSP_UART_Init(void);
int BSP_UART_DeInit(void);
int BSP_UART_SelfTest(void);
int BSP_UART_SendAsync(const uint8_t *data, uint16_t length);
int BSP_UART_SendByte(uint8_t byte);
int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len);
int BSP_UART_SendString(const char *str);
int BSP_UART_ReadBlock(uint8_t *data, uint16_t capacity, uint16_t *length);
int BSP_UART_Service(void);
int BSP_UART_GetStatus(BSP_UART_Status_t *status);
int BSP_UART_Abort(void);
void BSP_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
