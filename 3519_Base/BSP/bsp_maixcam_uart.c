/**
 * @file    bsp_maixcam_uart.c
 * @brief   MaixCAM UART1 DMA asynchronous byte-stream transport
 * @version 1.0
 * @date    2026-07-18
 */

#include "bsp_maixcam_uart.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define BSP_MAIXCAM_UART_BYTE_TIME_US       100U
#define BSP_MAIXCAM_UART_TIMEOUT_MARGIN_US 2000U
#define BSP_MAIXCAM_UART_ERROR_INTERRUPTS \
    (DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR | \
     DL_UART_MAIN_INTERRUPT_BREAK_ERROR | \
     DL_UART_MAIN_INTERRUPT_PARITY_ERROR | \
     DL_UART_MAIN_INTERRUPT_FRAMING_ERROR | \
     DL_UART_MAIN_INTERRUPT_NOISE_ERROR | \
     DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR)

static uint8_t G_maixcam_tx_buffer[BSP_MAIXCAM_UART_TX_MAX_SIZE];
static volatile uint8_t G_maixcam_rx_dma[2U]
    [BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE];
static uint8_t G_maixcam_rx_ring[BSP_MAIXCAM_UART_RX_RING_SIZE];
static volatile bool G_maixcam_rx_ready[2U];
static volatile bool G_maixcam_rx_dma_armed;
static volatile bool G_maixcam_tx_dma_done;
static volatile bool G_maixcam_tx_eot_done;
static volatile uint8_t G_maixcam_rx_fault_pending;
static volatile uint8_t G_maixcam_rx_active;
static volatile uint32_t G_maixcam_rx_dma_stall_count;
static volatile uint32_t G_maixcam_uart_overrun_errors;
static volatile uint32_t G_maixcam_uart_break_errors;
static volatile uint32_t G_maixcam_uart_parity_errors;
static volatile uint32_t G_maixcam_uart_framing_errors;
static volatile uint32_t G_maixcam_uart_noise_errors;
static volatile uint32_t G_maixcam_uart_rx_timeout_events;
static uint16_t G_maixcam_rx_head;
static uint16_t G_maixcam_rx_tail;
static uint16_t G_maixcam_rx_count;
static uint16_t G_maixcam_tx_length;
static uint16_t G_maixcam_tx_last_us;
static uint32_t G_maixcam_tx_elapsed_us;
static uint32_t G_maixcam_tx_timeout_us;
static BSP_MaixcamUART_Status_t G_maixcam_status;
/** @brief Arm one RX DMA ping-pong buffer. */
static int arm_rx_dma(uint8_t buffer_index)
{
    if (buffer_index > 1U) return ERR_RANGE;
    DL_DMA_disableChannel(DMA, MAIXCAM_RX_DMA_CHAN_ID);
    DL_DMA_setSrcAddr(DMA, MAIXCAM_RX_DMA_CHAN_ID,
        (uint32_t)&MAIXCAM_UART_INST->RXDATA);
    DL_DMA_setDestAddr(DMA, MAIXCAM_RX_DMA_CHAN_ID,
        (uint32_t)&G_maixcam_rx_dma[buffer_index][0]);
    DL_DMA_setTransferSize(DMA, MAIXCAM_RX_DMA_CHAN_ID,
        BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE);
    G_maixcam_rx_dma_armed = true;
    DL_DMA_enableChannel(DMA, MAIXCAM_RX_DMA_CHAN_ID);
    return ERR_OK;
}

/** @brief Start the single outstanding asynchronous TX transfer. */
static int start_tx_dma(void)
{
    if (G_maixcam_status.tx_busy) return ERR_BUSY;
    if (G_maixcam_tx_length == 0U) return ERR_OK;
    G_maixcam_tx_dma_done = false;
    G_maixcam_tx_eot_done = false;
    DL_UART_Main_clearInterruptStatus(MAIXCAM_UART_INST,
        DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
        DL_UART_MAIN_INTERRUPT_EOT_DONE);
    DL_DMA_setSrcAddr(DMA, MAIXCAM_TX_DMA_CHAN_ID,
        (uint32_t)&G_maixcam_tx_buffer[0]);
    DL_DMA_setDestAddr(DMA, MAIXCAM_TX_DMA_CHAN_ID,
        (uint32_t)&MAIXCAM_UART_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, MAIXCAM_TX_DMA_CHAN_ID,
        G_maixcam_tx_length);
    G_maixcam_status.tx_busy = true;
    G_maixcam_tx_last_us =
        (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    G_maixcam_tx_elapsed_us = 0U;
    G_maixcam_tx_timeout_us =
        ((uint32_t)G_maixcam_tx_length * BSP_MAIXCAM_UART_BYTE_TIME_US) +
        BSP_MAIXCAM_UART_TIMEOUT_MARGIN_US;
    DL_DMA_enableChannel(DMA, MAIXCAM_TX_DMA_CHAN_ID);
    return ERR_OK;
}

/** @brief Move one completed DMA block into the task-context byte ring. */
static int push_rx_block(uint8_t buffer_index)
{
    uint16_t index;
    if (buffer_index > 1U) return ERR_RANGE;
    if (G_maixcam_rx_count > (BSP_MAIXCAM_UART_RX_RING_SIZE -
        BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE)) {
        G_maixcam_status.rx_overrun_blocks++;
        G_maixcam_status.dropped_rx_bytes +=
            BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE;
        return ERR_BUSY;
    }
    for (index = 0U; index < BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE; index++) {
        G_maixcam_rx_ring[G_maixcam_rx_head] =
            G_maixcam_rx_dma[buffer_index][index];
        G_maixcam_rx_head = (uint16_t)((G_maixcam_rx_head + 1U) %
            BSP_MAIXCAM_UART_RX_RING_SIZE);
    }
    G_maixcam_rx_count += BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE;
    G_maixcam_status.received_bytes +=
        BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE;
    G_maixcam_status.rx_completed_blocks++;
    return ERR_OK;
}

/** @brief Release a consumed DMA buffer and restart RX if it had stalled. */
static int release_rx_buffer(uint8_t buffer_index)
{
    int ret = ERR_OK;
    if (buffer_index > 1U) return ERR_RANGE;
    NVIC_DisableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    G_maixcam_rx_ready[buffer_index] = false;
    if (!G_maixcam_rx_dma_armed) {
        G_maixcam_rx_active = buffer_index;
        ret = arm_rx_dma(buffer_index);
    }
    NVIC_EnableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    return ret;
}

/** @brief Move all completed ping-pong blocks into the byte ring. */
static int move_ready_blocks(void)
{
    uint8_t index;
    int first_error = ERR_OK;
    int ret;
    for (index = 0U; index < 2U; index++) {
        if (!G_maixcam_rx_ready[index]) continue;
        ret = push_rx_block(index);
        if ((ret != ERR_OK) && (ret != ERR_BUSY) &&
            (first_error == ERR_OK)) first_error = ret;
        ret = release_rx_buffer(index);
        if ((ret != ERR_OK) && (first_error == ERR_OK)) first_error = ret;
    }
    G_maixcam_status.available_bytes = G_maixcam_rx_count;
    G_maixcam_status.rx_dma_armed = G_maixcam_rx_dma_armed;
    return first_error;
}

/** @brief Discard a damaged partial RX transfer and restart DMA reception. */
static int recover_rx_fault(void)
{
    uint8_t drained_data[BSP_MAIXCAM_UART_RX_DMA_BLOCK_SIZE];
    uint32_t drained_count;
    int ret;
    if (G_maixcam_rx_fault_pending == 0U) return ERR_OK;
    NVIC_DisableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, MAIXCAM_RX_DMA_CHAN_ID);
    drained_count = DL_UART_Main_drainRXFIFO(MAIXCAM_UART_INST,
        drained_data, sizeof(drained_data));
    G_maixcam_status.dropped_rx_bytes += drained_count;
    G_maixcam_rx_ready[0U] = false;
    G_maixcam_rx_ready[1U] = false;
    G_maixcam_rx_dma_armed = false;
    G_maixcam_rx_active = 0U;
    G_maixcam_rx_fault_pending = 0U;
    DL_UART_Main_clearInterruptStatus(MAIXCAM_UART_INST,
        BSP_MAIXCAM_UART_ERROR_INTERRUPTS);
    ret = arm_rx_dma(0U);
    G_maixcam_status.rx_recovery_count++;
    NVIC_ClearPendingIRQ(MAIXCAM_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    return ret;
}

/** @brief Complete TX only after both DMA and shift-register events arrive. */
static int complete_tx(void)
{
    if (!G_maixcam_status.tx_busy || !G_maixcam_tx_dma_done ||
        !G_maixcam_tx_eot_done) return ERR_OK;
    G_maixcam_status.sent_bytes += G_maixcam_tx_length;
    G_maixcam_tx_length = 0U;
    G_maixcam_status.tx_busy = false;
    return ERR_OK;
}

/** @brief Abort a TX transfer that exceeds its byte-time deadline. */
static int check_tx_timeout(void)
{
    uint16_t now_us;
    int ret;
    if (!G_maixcam_status.tx_busy) return ERR_OK;
    now_us = (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    G_maixcam_tx_elapsed_us += (uint16_t)(now_us - G_maixcam_tx_last_us);
    G_maixcam_tx_last_us = now_us;
    if (G_maixcam_tx_elapsed_us < G_maixcam_tx_timeout_us) return ERR_OK;
    G_maixcam_status.timeout_count++;
    ret = BSP_MaixcamUART_Abort();
    return (ret == ERR_OK) ? ERR_TIMEOUT : ret;
}

/** @brief Reset volatile transport indices while preserving diagnostics. */
static int reset_state(void)
{
    G_maixcam_rx_ready[0U] = false;
    G_maixcam_rx_ready[1U] = false;
    G_maixcam_rx_dma_armed = false;
    G_maixcam_tx_dma_done = false;
    G_maixcam_tx_eot_done = false;
    G_maixcam_rx_fault_pending = 0U;
    G_maixcam_rx_active = 0U;
    G_maixcam_rx_head = 0U;
    G_maixcam_rx_tail = 0U;
    G_maixcam_rx_count = 0U;
    G_maixcam_tx_length = 0U;
    G_maixcam_tx_last_us = 0U;
    G_maixcam_tx_elapsed_us = 0U;
    G_maixcam_tx_timeout_us = 0U;
    return ERR_OK;
}

/** @brief Clear ISR-owned diagnostic counters for a fresh initialization. */
static int reset_diagnostics(void)
{
    G_maixcam_rx_dma_stall_count = 0U;
    G_maixcam_uart_overrun_errors = 0U;
    G_maixcam_uart_break_errors = 0U;
    G_maixcam_uart_parity_errors = 0U;
    G_maixcam_uart_framing_errors = 0U;
    G_maixcam_uart_noise_errors = 0U;
    G_maixcam_uart_rx_timeout_events = 0U;
    return ERR_OK;
}

/** @brief Initialize UART1 DMA transport and arm the first RX block. */
int BSP_MaixcamUART_Init(void)
{
    int ret;

    if (G_maixcam_status.initialized) return ERR_OK;
    G_maixcam_status = (BSP_MaixcamUART_Status_t){0};
    (void)reset_state();
    (void)reset_diagnostics();
    DL_UART_Main_enable(MAIXCAM_UART_INST);
    DL_UART_Main_clearInterruptStatus(MAIXCAM_UART_INST,
        DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_EOT_DONE |
        BSP_MAIXCAM_UART_ERROR_INTERRUPTS);
    G_maixcam_status.initialized = true;
    ret = arm_rx_dma(0U);
    if (ret != ERR_OK) {
        G_maixcam_status.initialized = false;
        return ret;
    }
    NVIC_ClearPendingIRQ(MAIXCAM_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    return ERR_OK;
}

/** @brief Disable UART1 and both DMA channels. */
int BSP_MaixcamUART_DeInit(void)
{
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    NVIC_DisableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, MAIXCAM_TX_DMA_CHAN_ID);
    DL_DMA_disableChannel(DMA, MAIXCAM_RX_DMA_CHAN_ID);
    DL_UART_Main_disable(MAIXCAM_UART_INST);
    G_maixcam_status.initialized = false;
    G_maixcam_status.tx_busy = false;
    G_maixcam_rx_dma_armed = false;
    return ERR_OK;
}

/** @brief Verify initialized ring bounds and active RX DMA. */
int BSP_MaixcamUART_SelfTest(void)
{
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    if ((G_maixcam_rx_count > BSP_MAIXCAM_UART_RX_RING_SIZE) ||
        !G_maixcam_rx_dma_armed) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Copy and start one bounded asynchronous TX message. */
int BSP_MaixcamUART_SendAsync(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    if (data == NULL) return ERR_PARAM;
    if ((length == 0U) || (length > BSP_MAIXCAM_UART_TX_MAX_SIZE)) {
        return ERR_RANGE;
    }
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    if (G_maixcam_status.tx_busy || (G_maixcam_tx_length != 0U)) {
        G_maixcam_status.dropped_tx_messages++;
        return ERR_BUSY;
    }
    for (index = 0U; index < length; index++) {
        G_maixcam_tx_buffer[index] = data[index];
    }
    G_maixcam_tx_length = length;
    return start_tx_dma();
}

/** @brief Drain up to capacity bytes from the RX software ring. */
int BSP_MaixcamUART_ReadAvailable(uint8_t *data, uint16_t capacity,
                                  uint16_t *length)
{
    uint16_t copy_length;
    uint16_t index;

    if ((data == NULL) || (length == NULL)) return ERR_PARAM;
    if (capacity == 0U) return ERR_RANGE;
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    *length = 0U;
    if (G_maixcam_rx_count == 0U) return ERR_BUSY;
    copy_length = capacity;
    if (copy_length > G_maixcam_rx_count) copy_length = G_maixcam_rx_count;
    for (index = 0U; index < copy_length; index++) {
        data[index] = G_maixcam_rx_ring[G_maixcam_rx_tail];
        G_maixcam_rx_tail = (uint16_t)((G_maixcam_rx_tail + 1U) %
            BSP_MAIXCAM_UART_RX_RING_SIZE);
    }
    G_maixcam_rx_count = (uint16_t)(G_maixcam_rx_count - copy_length);
    G_maixcam_status.available_bytes = G_maixcam_rx_count;
    *length = copy_length;
    return ERR_OK;
}

/** @brief Move RX blocks, complete TX, and enforce TX timeout. */
int BSP_MaixcamUART_Service(void)
{
    int ret;

    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    ret = recover_rx_fault();
    if (ret != ERR_OK) return ret;
    ret = move_ready_blocks();
    if (ret != ERR_OK) return ret;
    ret = complete_tx();
    if (ret != ERR_OK) return ret;
    return check_tx_timeout();
}

/** @brief Copy current transport diagnostics. */
int BSP_MaixcamUART_GetStatus(BSP_MaixcamUART_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    G_maixcam_status.available_bytes = G_maixcam_rx_count;
    G_maixcam_status.rx_dma_armed = G_maixcam_rx_dma_armed;
    G_maixcam_status.rx_dma_stall_count = G_maixcam_rx_dma_stall_count;
    G_maixcam_status.uart_overrun_errors = G_maixcam_uart_overrun_errors;
    G_maixcam_status.uart_break_errors = G_maixcam_uart_break_errors;
    G_maixcam_status.uart_parity_errors = G_maixcam_uart_parity_errors;
    G_maixcam_status.uart_framing_errors = G_maixcam_uart_framing_errors;
    G_maixcam_status.uart_noise_errors = G_maixcam_uart_noise_errors;
    G_maixcam_status.uart_rx_timeout_events =
        G_maixcam_uart_rx_timeout_events;
    *status = G_maixcam_status;
    return ERR_OK;
}

/** @brief Cancel current transfers, clear buffers, and restart RX. */
int BSP_MaixcamUART_Abort(void)
{
    int ret;

    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    NVIC_DisableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, MAIXCAM_TX_DMA_CHAN_ID);
    DL_DMA_disableChannel(DMA, MAIXCAM_RX_DMA_CHAN_ID);
    DL_UART_Main_clearInterruptStatus(MAIXCAM_UART_INST,
        DL_UART_MAIN_INTERRUPT_DMA_DONE_TX |
        DL_UART_MAIN_INTERRUPT_DMA_DONE_RX |
        DL_UART_MAIN_INTERRUPT_EOT_DONE |
        BSP_MAIXCAM_UART_ERROR_INTERRUPTS);
    (void)reset_state();
    G_maixcam_status.tx_busy = false;
    G_maixcam_status.available_bytes = 0U;
    G_maixcam_status.abort_count++;
    ret = arm_rx_dma(0U);
    NVIC_ClearPendingIRQ(MAIXCAM_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(MAIXCAM_UART_INST_INT_IRQN);
    return ret;
}

/** @brief Record UART DMA/EOT flags and immediately re-arm RX DMA. */
void BSP_MaixcamUART_IRQHandler(void)
{
    uint8_t completed;
    uint8_t next;

    switch (DL_UART_Main_getPendingInterrupt(MAIXCAM_UART_INST)) {
        case DL_UART_MAIN_IIDX_DMA_DONE_TX:
            G_maixcam_tx_dma_done = true;
            break;
        case DL_UART_MAIN_IIDX_EOT_DONE:
            G_maixcam_tx_eot_done = true;
            break;
        case DL_UART_MAIN_IIDX_DMA_DONE_RX:
            completed = G_maixcam_rx_active;
            next = (uint8_t)(completed ^ 1U);
            G_maixcam_rx_ready[completed] = true;
            G_maixcam_rx_dma_armed = false;
            if (!G_maixcam_rx_ready[next]) {
                G_maixcam_rx_active = next;
                (void)arm_rx_dma(next);
            } else {
                G_maixcam_rx_dma_stall_count++;
            }
            break;
        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
            G_maixcam_uart_overrun_errors++;
            G_maixcam_rx_fault_pending |= BSP_MAIXCAM_UART_FAULT_OVERRUN;
            break;
        case DL_UART_MAIN_IIDX_BREAK_ERROR:
            G_maixcam_uart_break_errors++;
            G_maixcam_rx_fault_pending |= BSP_MAIXCAM_UART_FAULT_BREAK;
            break;
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
            G_maixcam_uart_parity_errors++;
            G_maixcam_rx_fault_pending |= BSP_MAIXCAM_UART_FAULT_PARITY;
            break;
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
            G_maixcam_uart_framing_errors++;
            G_maixcam_rx_fault_pending |= BSP_MAIXCAM_UART_FAULT_FRAMING;
            break;
        case DL_UART_MAIN_IIDX_NOISE_ERROR:
            G_maixcam_uart_noise_errors++;
            G_maixcam_rx_fault_pending |= BSP_MAIXCAM_UART_FAULT_NOISE;
            break;
        case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
            G_maixcam_uart_rx_timeout_events++;
            break;
        default:
            break;
    }
}

#ifdef INCLUDE_TESTS
/** @brief Inject bytes directly into the RX ring for deterministic tests. */
int BSP_MaixcamUART_TestInjectRx(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    if (data == NULL) return ERR_PARAM;
    if ((length == 0U) || (length > BSP_MAIXCAM_UART_RX_RING_SIZE)) {
        return ERR_RANGE;
    }
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    if (length > (BSP_MAIXCAM_UART_RX_RING_SIZE - G_maixcam_rx_count)) {
        return ERR_BUSY;
    }
    for (index = 0U; index < length; index++) {
        G_maixcam_rx_ring[G_maixcam_rx_head] = data[index];
        G_maixcam_rx_head = (uint16_t)((G_maixcam_rx_head + 1U) %
            BSP_MAIXCAM_UART_RX_RING_SIZE);
    }
    G_maixcam_rx_count = (uint16_t)(G_maixcam_rx_count + length);
    G_maixcam_status.received_bytes += length;
    G_maixcam_status.available_bytes = G_maixcam_rx_count;
    return ERR_OK;
}

/** @brief Inject line-fault flags so service recovery can be tested. */
int BSP_MaixcamUART_TestSignalRxFault(uint8_t fault_mask)
{
    uint8_t valid_mask = BSP_MAIXCAM_UART_FAULT_OVERRUN |
        BSP_MAIXCAM_UART_FAULT_BREAK | BSP_MAIXCAM_UART_FAULT_PARITY |
        BSP_MAIXCAM_UART_FAULT_FRAMING | BSP_MAIXCAM_UART_FAULT_NOISE;

    if ((fault_mask == 0U) || ((fault_mask & (uint8_t)~valid_mask) != 0U)) {
        return ERR_RANGE;
    }
    if (!G_maixcam_status.initialized) return ERR_NOT_INIT;
    if ((fault_mask & BSP_MAIXCAM_UART_FAULT_OVERRUN) != 0U) {
        G_maixcam_uart_overrun_errors++;
    }
    if ((fault_mask & BSP_MAIXCAM_UART_FAULT_BREAK) != 0U) {
        G_maixcam_uart_break_errors++;
    }
    if ((fault_mask & BSP_MAIXCAM_UART_FAULT_PARITY) != 0U) {
        G_maixcam_uart_parity_errors++;
    }
    if ((fault_mask & BSP_MAIXCAM_UART_FAULT_FRAMING) != 0U) {
        G_maixcam_uart_framing_errors++;
    }
    if ((fault_mask & BSP_MAIXCAM_UART_FAULT_NOISE) != 0U) {
        G_maixcam_uart_noise_errors++;
    }
    G_maixcam_rx_fault_pending |= fault_mask;
    return ERR_OK;
}
#endif
