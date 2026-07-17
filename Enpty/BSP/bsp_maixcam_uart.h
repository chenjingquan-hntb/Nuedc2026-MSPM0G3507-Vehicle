/**
 * @file    bsp_maixcam_uart.h
 * @brief   MaixCAM UART1 DMA asynchronous byte-stream transport
 * @version 1.0
 * @date    2026-07-18
 *
 * @依赖层:   HAL (DL_UART, DL_DMA)
 * @被依赖层: Module (vision_comm)
 * @硬件资源: UART1 PA8/PA9, DMA_CH4 TX, DMA_CH5 RX
 *
 * @note    RX DMA uses bounded ping-pong blocks and a task-context byte ring.
 * @warning BSP_MaixcamUART_Service() must run every 1 ms.
 */

#ifndef BSP_MAIXCAM_UART_H
#define BSP_MAIXCAM_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE  16U
#define BSP_MAIXCAM_UART_RX_RING_SIZE       128U
#define BSP_MAIXCAM_UART_TX_MAX_SIZE         64U

#define BSP_MAIXCAM_UART_FAULT_OVERRUN  (1U << 0U)
#define BSP_MAIXCAM_UART_FAULT_BREAK    (1U << 1U)
#define BSP_MAIXCAM_UART_FAULT_PARITY   (1U << 2U)
#define BSP_MAIXCAM_UART_FAULT_FRAMING  (1U << 3U)
#define BSP_MAIXCAM_UART_FAULT_NOISE    (1U << 4U)

typedef struct {
    bool initialized;
    bool tx_busy;
    bool rx_dma_armed;
    uint16_t available_bytes;
    uint32_t received_bytes;
    uint32_t sent_bytes;
    uint32_t rx_completed_blocks;
    uint32_t rx_overrun_blocks;
    uint32_t dropped_rx_bytes;
    uint32_t dropped_tx_messages;
    uint32_t abort_count;
    uint32_t timeout_count;
    uint32_t rx_recovery_count;
    uint32_t rx_dma_stall_count;
    uint32_t uart_overrun_errors;
    uint32_t uart_break_errors;
    uint32_t uart_parity_errors;
    uint32_t uart_framing_errors;
    uint32_t uart_noise_errors;
    uint32_t uart_rx_timeout_events;
} BSP_MaixcamUART_Status_t;

int BSP_MaixcamUART_Init(void);
int BSP_MaixcamUART_DeInit(void);
int BSP_MaixcamUART_SelfTest(void);
int BSP_MaixcamUART_SendAsync(const uint8_t *data, uint16_t length);
int BSP_MaixcamUART_ReadAvailable(uint8_t *data, uint16_t capacity,
                                  uint16_t *length);
int BSP_MaixcamUART_Service(void);
int BSP_MaixcamUART_GetStatus(BSP_MaixcamUART_Status_t *status);
int BSP_MaixcamUART_Abort(void);
void BSP_MaixcamUART_IRQHandler(void);

#ifdef INCLUDE_TESTS
int BSP_MaixcamUART_TestInjectRx(const uint8_t *data, uint16_t length);
int BSP_MaixcamUART_TestSignalRxFault(uint8_t fault_mask);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BSP_MAIXCAM_UART_H */
