/**
 * @file    bsp_uart.c
 * @brief   UART0 asynchronous DMA transmit support
 * @version 2.0
 * @date    2026-07-31
 */

#include "bsp_uart.h"

#include <stdbool.h>
#include <stdint.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define UART_TX_BUFFER_SIZE   1024U
#define UART_TX_BUFFER_MASK   (UART_TX_BUFFER_SIZE - 1U)
#define UART_TX_DMA_CHANNEL   0U

#if ((UART_TX_BUFFER_SIZE & UART_TX_BUFFER_MASK) != 0U)
#error "UART_TX_BUFFER_SIZE must be a power of two"
#endif

static uint8_t G_uart_tx_buffer[UART_TX_BUFFER_SIZE];
static volatile uint16_t G_uart_tx_head;
static volatile uint16_t G_uart_tx_tail;
static volatile uint16_t G_uart_tx_dma_length;
static volatile bool G_uart_tx_dma_active;
static volatile bool G_uart_initialized;

static void uart_enter_critical(bool *restore_irq)
{
    if (restore_irq != NULL) *restore_irq = (__get_PRIMASK() == 0U);
    __disable_irq();
}

static void uart_leave_critical(bool restore_irq)
{
    if (restore_irq) __enable_irq();
}

static uint16_t uart_tx_used_locked(void)
{
    return (uint16_t)((G_uart_tx_head - G_uart_tx_tail) & UART_TX_BUFFER_MASK);
}

static uint16_t uart_tx_free_locked(void)
{
    return (uint16_t)(UART_TX_BUFFER_MASK - uart_tx_used_locked());
}

static void uart_start_dma_locked(void)
{
    uint16_t length;

    if (G_uart_tx_dma_active || (G_uart_tx_head == G_uart_tx_tail)) return;
    length = (G_uart_tx_head >= G_uart_tx_tail) ?
             (uint16_t)(G_uart_tx_head - G_uart_tx_tail) :
             (uint16_t)(UART_TX_BUFFER_SIZE - G_uart_tx_tail);
    if (length == 0U) return;

    DL_DMA_setSrcAddr(DMA, UART_TX_DMA_CHANNEL,
                      (uint32_t)&G_uart_tx_buffer[G_uart_tx_tail]);
    DL_DMA_setDestAddr(DMA, UART_TX_DMA_CHANNEL,
                       (uint32_t)&VOFA_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, UART_TX_DMA_CHANNEL, length);
    G_uart_tx_dma_length = length;
    G_uart_tx_dma_active = true;
    DL_DMA_enableChannel(DMA, UART_TX_DMA_CHANNEL);
}

int BSP_UART_Init(void)
{
    static const DL_DMA_Config dma_config = {
        .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
        .extendedMode = DL_DMA_NORMAL_MODE,
        .destIncrement = DL_DMA_ADDR_UNCHANGED,
        .srcIncrement = DL_DMA_ADDR_INCREMENT,
        .destWidth = DL_DMA_WIDTH_BYTE,
        .srcWidth = DL_DMA_WIDTH_BYTE,
        .trigger = DMA_UART0_TX_TRIG,
        .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
    };
    bool restore_irq;

    uart_enter_critical(&restore_irq);
    if (!G_uart_initialized) {
        DL_DMA_initChannel(DMA, UART_TX_DMA_CHANNEL,
                           (const DL_DMA_Config *)&dma_config);
        DL_UART_Main_disable(VOFA_INST);
        DL_UART_Main_enableFIFOs(VOFA_INST);
        DL_UART_Main_setTXFIFOThreshold(VOFA_INST,
                                         DL_UART_TX_FIFO_LEVEL_ONE_ENTRY);
        DL_UART_Main_enableDMATransmitEvent(VOFA_INST);
        DL_UART_Main_enableInterrupt(VOFA_INST,
                                     DL_UART_MAIN_INTERRUPT_DMA_DONE_TX);
        DL_UART_Main_enable(VOFA_INST);

        G_uart_tx_head = 0U;
        G_uart_tx_tail = 0U;
        G_uart_tx_dma_length = 0U;
        G_uart_tx_dma_active = false;
        G_uart_initialized = true;
        NVIC_ClearPendingIRQ(VOFA_INST_INT_IRQN);
        NVIC_EnableIRQ(VOFA_INST_INT_IRQN);
    }
    uart_leave_critical(restore_irq);
    return ERR_OK;
}

int BSP_UART_DeInit(void)
{
    bool restore_irq;

    uart_enter_critical(&restore_irq);
    NVIC_DisableIRQ(VOFA_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, UART_TX_DMA_CHANNEL);
    DL_UART_Main_disableInterrupt(VOFA_INST,
                                  DL_UART_MAIN_INTERRUPT_DMA_DONE_TX);
    DL_UART_Main_disable(VOFA_INST);
    G_uart_tx_dma_active = false;
    G_uart_initialized = false;
    uart_leave_critical(restore_irq);
    return ERR_OK;
}

int BSP_UART_SelfTest(void)
{
    return BSP_UART_SendString("[BSP_UART] SelfTest OK\r\n");
}

int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len)
{
    uint16_t index;
    uint16_t next_head;
    bool restore_irq;

    if (buf == NULL) return ERR_PARAM;
    if (len == 0U) return ERR_OK;
    if (!G_uart_initialized) return ERR_NOT_INIT;
    if (len >= UART_TX_BUFFER_SIZE) return ERR_RANGE;

    uart_enter_critical(&restore_irq);
    if (uart_tx_free_locked() < len) {
        uart_leave_critical(restore_irq);
        return ERR_BUSY;
    }
    next_head = G_uart_tx_head;
    uart_leave_critical(restore_irq);

    /* The head is published only after the complete frame has been copied. */
    for (index = 0U; index < len; index++) {
        G_uart_tx_buffer[next_head] = buf[index];
        next_head = (uint16_t)((next_head + 1U) & UART_TX_BUFFER_MASK);
    }

    uart_enter_critical(&restore_irq);
    G_uart_tx_head = next_head;
    uart_start_dma_locked();
    uart_leave_critical(restore_irq);
    return ERR_OK;
}

int BSP_UART_SendByte(uint8_t byte)
{
    return BSP_UART_SendBuffer(&byte, 1U);
}

int BSP_UART_SendString(const char *str)
{
    uint16_t len = 0U;

    if (str == NULL) return ERR_PARAM;
    while ((str[len] != '\0') && (len < UINT16_MAX)) len++;
    return BSP_UART_SendBuffer((const uint8_t *)str, len);
}

void BSP_UART_IRQHandler(void)
{
    if (DL_UART_Main_getPendingInterrupt(VOFA_INST) !=
        DL_UART_MAIN_IIDX_DMA_DONE_TX) {
        return;
    }

    DL_DMA_disableChannel(DMA, UART_TX_DMA_CHANNEL);
    G_uart_tx_tail = (uint16_t)((G_uart_tx_tail + G_uart_tx_dma_length) &
                                 UART_TX_BUFFER_MASK);
    G_uart_tx_dma_length = 0U;
    G_uart_tx_dma_active = false;
    uart_start_dma_locked();
}
