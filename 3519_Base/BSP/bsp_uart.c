/**
 * @file    bsp_uart.c
 * @brief   UART0 DMA asynchronous transport implementation
 * @version 2.0
 * @date    2026-07-15
 */

#include "bsp_uart.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

typedef enum {
    BSP_UART_TX_IDLE = 0,
    BSP_UART_TX_DMA_ACTIVE,
    BSP_UART_TX_WAIT_EOT,
} BSP_UART_TxState_t;

#define BSP_UART_BYTE_TIME_US       100U
#define BSP_UART_TIMEOUT_MARGIN_US 10000U

static uint8_t G_uart_tx_ring[BSP_UART_TX_RING_SIZE];
static volatile uint8_t G_uart_rx_buffers[2][BSP_UART_RX_BLOCK_SIZE];
static uint16_t G_uart_tx_head;
static uint16_t G_uart_tx_tail;
static uint16_t G_uart_tx_count;
static uint16_t G_uart_tx_active_length;
static uint8_t G_uart_rx_active;
static uint8_t G_uart_rx_read_index;
static bool G_uart_rx_ready[2];
static volatile bool G_uart_tx_dma_done;
static volatile bool G_uart_tx_eot_done;
static volatile bool G_uart_rx_dma_done;
static uint16_t G_uart_tx_last_us;
static uint32_t G_uart_tx_elapsed_us;
static uint32_t G_uart_tx_timeout_us;
static BSP_UART_TxState_t G_uart_tx_state;
static BSP_UART_Status_t G_uart_status;

static int arm_rx_dma(uint8_t buffer_index)
{
    if (buffer_index > 1U) return ERR_RANGE;

    DL_DMA_disableChannel(DMA, UART_RX_DMA_CHAN_ID);
    DL_DMA_setSrcAddr(DMA, UART_RX_DMA_CHAN_ID,
        (uint32_t) &DEBUG_UART_INST->RXDATA);
    DL_DMA_setDestAddr(DMA, UART_RX_DMA_CHAN_ID,
        (uint32_t) &G_uart_rx_buffers[buffer_index][0]);
    DL_DMA_setTransferSize(DMA, UART_RX_DMA_CHAN_ID,
        BSP_UART_RX_BLOCK_SIZE);
    DL_DMA_enableChannel(DMA, UART_RX_DMA_CHAN_ID);
    return ERR_OK;
}

static int start_tx_dma(void)
{
    uint16_t contiguous;

    if (G_uart_tx_state != BSP_UART_TX_IDLE) return ERR_BUSY;
    if (G_uart_tx_count == 0U) return ERR_OK;

    contiguous = (uint16_t)(BSP_UART_TX_RING_SIZE - G_uart_tx_tail);
    if (contiguous > G_uart_tx_count) contiguous = G_uart_tx_count;
    G_uart_tx_active_length = contiguous;
    G_uart_tx_dma_done = false;
    G_uart_tx_eot_done = false;
    DL_UART_Main_clearInterruptStatus(DEBUG_UART_INST,
        DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
        DL_UART_MAIN_INTERRUPT_EOT_DONE);
    DL_DMA_setSrcAddr(DMA, UART_TX_DMA_CHAN_ID,
        (uint32_t) &G_uart_tx_ring[G_uart_tx_tail]);
    DL_DMA_setDestAddr(DMA, UART_TX_DMA_CHAN_ID,
        (uint32_t) &DEBUG_UART_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, UART_TX_DMA_CHAN_ID, contiguous);
    G_uart_tx_state = BSP_UART_TX_DMA_ACTIVE;
    G_uart_status.tx_busy = true;
    G_uart_tx_last_us =
        (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    G_uart_tx_elapsed_us = 0U;
    G_uart_tx_timeout_us =
        ((uint32_t)contiguous * BSP_UART_BYTE_TIME_US) +
        BSP_UART_TIMEOUT_MARGIN_US;
    DL_DMA_enableChannel(DMA, UART_TX_DMA_CHAN_ID);
    return ERR_OK;
}

static int complete_tx(void)
{
    if (!G_uart_tx_dma_done) return ERR_OK;
    G_uart_tx_state = BSP_UART_TX_WAIT_EOT;
    if (!G_uart_tx_eot_done) return ERR_OK;

    G_uart_tx_tail = (uint16_t)((G_uart_tx_tail + G_uart_tx_active_length) %
        BSP_UART_TX_RING_SIZE);
    G_uart_tx_count = (uint16_t)(G_uart_tx_count - G_uart_tx_active_length);
    G_uart_status.sent_bytes += G_uart_tx_active_length;
    G_uart_tx_active_length = 0U;
    G_uart_tx_state = BSP_UART_TX_IDLE;
    G_uart_status.tx_busy = false;
    return start_tx_dma();
}

static int complete_rx(void)
{
    uint8_t completed;
    uint8_t next;

    if (!G_uart_rx_dma_done) return ERR_OK;
    G_uart_rx_dma_done = false;
    completed = G_uart_rx_active;
    next = (uint8_t)(completed ^ 1U);
    G_uart_rx_ready[completed] = true;
    G_uart_status.rx_ready_blocks++;
    if (G_uart_rx_ready[next]) {
        G_uart_rx_ready[next] = false;
        G_uart_status.rx_overrun_blocks++;
        G_uart_rx_read_index = completed;
    }
    G_uart_rx_active = next;
    return arm_rx_dma(next);
}

static int check_tx_timeout(void)
{
    uint16_t now_us;
    int ret;

    if (G_uart_tx_state == BSP_UART_TX_IDLE) return ERR_OK;
    now_us = (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    G_uart_tx_elapsed_us += (uint16_t)(now_us - G_uart_tx_last_us);
    G_uart_tx_last_us = now_us;
    if (G_uart_tx_elapsed_us < G_uart_tx_timeout_us) return ERR_OK;
    G_uart_status.timeout_count++;
    ret = BSP_UART_Abort();
    return (ret == ERR_OK) ? ERR_TIMEOUT : ret;
}

int BSP_UART_Init(void)
{
    if (G_uart_status.initialized) return ERR_OK;

    G_uart_tx_head = 0U;
    G_uart_tx_tail = 0U;
    G_uart_tx_count = 0U;
    G_uart_tx_active_length = 0U;
    G_uart_rx_active = 0U;
    G_uart_rx_read_index = 0U;
    G_uart_rx_ready[0] = false;
    G_uart_rx_ready[1] = false;
    G_uart_tx_dma_done = false;
    G_uart_tx_eot_done = false;
    G_uart_rx_dma_done = false;
    G_uart_tx_last_us = 0U;
    G_uart_tx_elapsed_us = 0U;
    G_uart_tx_timeout_us = 0U;
    G_uart_tx_state = BSP_UART_TX_IDLE;
    G_uart_status = (BSP_UART_Status_t){0};
    G_uart_status.initialized = true;
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
    return arm_rx_dma(0U);
}

int BSP_UART_DeInit(void)
{
    if (!G_uart_status.initialized) return ERR_NOT_INIT;

    NVIC_DisableIRQ(DEBUG_UART_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, UART_TX_DMA_CHAN_ID);
    DL_DMA_disableChannel(DMA, UART_RX_DMA_CHAN_ID);
    DL_UART_Main_disable(DEBUG_UART_INST);
    G_uart_status.initialized = false;
    G_uart_status.tx_busy = false;
    return ERR_OK;
}

int BSP_UART_SelfTest(void)
{
    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    return BSP_UART_SendString("[BSP_UART] DMA SelfTest queued\r\n");
}

int BSP_UART_SendAsync(const uint8_t *data, uint16_t length)
{
    uint16_t free_bytes;
    uint16_t first;
    uint16_t index;

    if (data == NULL) return ERR_PARAM;
    if ((length == 0U) || (length > BSP_UART_MAX_MESSAGE_SIZE)) return ERR_RANGE;
    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    free_bytes = (uint16_t)(BSP_UART_TX_RING_SIZE - G_uart_tx_count);
    if (length > free_bytes) {
        G_uart_status.dropped_messages++;
        G_uart_status.dropped_bytes += length;
        return ERR_BUSY;
    }
    first = (uint16_t)(BSP_UART_TX_RING_SIZE - G_uart_tx_head);
    if (first > length) first = length;
    for (index = 0U; index < first; index++) {
        G_uart_tx_ring[G_uart_tx_head + index] = data[index];
    }
    for (index = first; index < length; index++) {
        G_uart_tx_ring[index - first] = data[index];
    }
    G_uart_tx_head = (uint16_t)((G_uart_tx_head + length) %
        BSP_UART_TX_RING_SIZE);
    G_uart_tx_count = (uint16_t)(G_uart_tx_count + length);
    if (G_uart_tx_count > G_uart_status.high_watermark) {
        G_uart_status.high_watermark = G_uart_tx_count;
    }
    G_uart_status.queued_bytes = G_uart_tx_count;
    if (G_uart_tx_state == BSP_UART_TX_IDLE) return start_tx_dma();
    return ERR_OK;
}

int BSP_UART_SendByte(uint8_t byte)
{
    return BSP_UART_SendAsync(&byte, 1U);
}

int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len)
{
    return BSP_UART_SendAsync(buf, len);
}

int BSP_UART_SendString(const char *str)
{
    uint16_t length = 0U;

    if (str == NULL) return ERR_PARAM;
    while ((length <= BSP_UART_MAX_MESSAGE_SIZE) &&
           (str[length] != '\0')) {
        length++;
    }
    if (length > BSP_UART_MAX_MESSAGE_SIZE) return ERR_RANGE;
    return BSP_UART_SendAsync((const uint8_t *)str, length);
}

int BSP_UART_ReadBlock(uint8_t *data, uint16_t capacity, uint16_t *length)
{
    uint16_t index;
    uint8_t buffer_index;

    if ((data == NULL) || (length == NULL)) return ERR_PARAM;
    if (capacity < BSP_UART_RX_BLOCK_SIZE) return ERR_RANGE;
    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    buffer_index = G_uart_rx_read_index;
    if (!G_uart_rx_ready[buffer_index]) buffer_index ^= 1U;
    if (!G_uart_rx_ready[buffer_index]) return ERR_BUSY;
    for (index = 0U; index < BSP_UART_RX_BLOCK_SIZE; index++) {
        data[index] = G_uart_rx_buffers[buffer_index][index];
    }
    G_uart_rx_ready[buffer_index] = false;
    G_uart_rx_read_index = (uint8_t)(buffer_index ^ 1U);
    *length = BSP_UART_RX_BLOCK_SIZE;
    return ERR_OK;
}

int BSP_UART_Service(void)
{
    int ret;

    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    ret = complete_rx();
    if (ret != ERR_OK) return ret;
    ret = complete_tx();
    if (ret == ERR_OK) ret = check_tx_timeout();
    G_uart_status.queued_bytes = G_uart_tx_count;
    return ret;
}

int BSP_UART_GetStatus(BSP_UART_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    *status = G_uart_status;
    status->queued_bytes = G_uart_tx_count;
    return ERR_OK;
}

int BSP_UART_Abort(void)
{
    int ret;

    if (!G_uart_status.initialized) return ERR_NOT_INIT;
    NVIC_DisableIRQ(DEBUG_UART_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, UART_TX_DMA_CHAN_ID);
    DL_DMA_disableChannel(DMA, UART_RX_DMA_CHAN_ID);
    DL_UART_Main_clearInterruptStatus(DEBUG_UART_INST,
        DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_EOT_DONE);
    G_uart_tx_head = 0U;
    G_uart_tx_tail = 0U;
    G_uart_tx_count = 0U;
    G_uart_tx_active_length = 0U;
    G_uart_tx_state = BSP_UART_TX_IDLE;
    G_uart_tx_dma_done = false;
    G_uart_tx_eot_done = false;
    G_uart_rx_dma_done = false;
    G_uart_tx_elapsed_us = 0U;
    G_uart_tx_timeout_us = 0U;
    G_uart_status.tx_busy = false;
    G_uart_status.queued_bytes = 0U;
    G_uart_status.abort_count++;
    G_uart_rx_ready[0] = false;
    G_uart_rx_ready[1] = false;
    G_uart_rx_active = 0U;
    ret = arm_rx_dma(0U);
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
    return ret;
}

void BSP_UART_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(DEBUG_UART_INST)) {
        case DL_UART_MAIN_IIDX_DMA_DONE_TX:
            G_uart_tx_dma_done = true;
            break;
        case DL_UART_MAIN_IIDX_EOT_DONE:
            G_uart_tx_eot_done = true;
            break;
        case DL_UART_MAIN_IIDX_DMA_DONE_RX:
            G_uart_rx_dma_done = true;
            break;
        default:
            break;
    }
}
