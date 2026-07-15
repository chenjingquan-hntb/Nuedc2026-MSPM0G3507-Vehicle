/**
 * @file    bsp_spi.c
 * @brief   DMA-driven SPI transaction owner for BMI088
 * @version 2.0
 * @date    2026-07-15
 */

#include "bsp_spi.h"

#include <stddef.h>

#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

typedef struct {
    uint8_t tx_data[BSP_SPI_MAX_TRANSFER_SIZE];
    uint8_t rx_data[BSP_SPI_MAX_TRANSFER_SIZE];
    uint8_t *rx_output;
    uint16_t started_us;
    uint16_t timeout_us;
    uint8_t length;
    BSP_SPI_Target_t target;
    volatile bool tx_done;
    volatile bool rx_done;
} BSP_SPI_Transaction_t;

static BSP_SPI_Transaction_t G_spi_transaction;
static BSP_SPI_Status_t G_spi_status;
static bool G_spi_recovering;

static int set_chip_select(BSP_SPI_Target_t target, bool active)
{
    if (target >= BSP_SPI_TARGET_COUNT) return ERR_RANGE;
    if (target == BSP_SPI_TARGET_ACCEL) {
        if (active) DL_GPIO_clearPins(BMI088_CS_ACCEL_PORT,
                                      BMI088_CS_ACCEL_PIN);
        else DL_GPIO_setPins(BMI088_CS_ACCEL_PORT, BMI088_CS_ACCEL_PIN);
    } else {
        if (active) DL_GPIO_clearPins(BMI088_CS_GYRO_PORT,
                                      BMI088_CS_GYRO_PIN);
        else DL_GPIO_setPins(BMI088_CS_GYRO_PORT, BMI088_CS_GYRO_PIN);
    }
    return ERR_OK;
}

static int release_bus(int result, bool recover)
{
    bool irq_enabled;
    int cs_ret;

    irq_enabled = (NVIC_GetEnableIRQ(BMI088SPI_INST_INT_IRQN) != 0U);
    NVIC_DisableIRQ(BMI088SPI_INST_INT_IRQN);
    DL_DMA_disableChannel(DMA, SPI_TX_DMA_CHAN_ID);
    DL_DMA_disableChannel(DMA, SPI_RX_DMA_CHAN_ID);
    DL_SPI_clearInterruptStatus(BMI088SPI_INST,
        DL_SPI_INTERRUPT_DMA_DONE_TX | DL_SPI_INTERRUPT_DMA_DONE_RX);
    NVIC_ClearPendingIRQ(BMI088SPI_INST_INT_IRQN);
    cs_ret = set_chip_select(G_spi_transaction.target, false);
    G_spi_status.busy = false;
    G_spi_recovering = recover;
    G_spi_status.recovering = recover;
    G_spi_status.last_error = (cs_ret == ERR_OK) ? result : cs_ret;
    if (irq_enabled) NVIC_EnableIRQ(BMI088SPI_INST_INT_IRQN);
    return G_spi_status.last_error;
}

static int copy_result(void)
{
    uint8_t index;

    if (G_spi_transaction.rx_output == NULL) return ERR_OK;
    for (index = 0U; index < G_spi_transaction.length; index++) {
        G_spi_transaction.rx_output[index] = G_spi_transaction.rx_data[index];
    }
    return ERR_OK;
}

int BSP_SPI_Init(void)
{
    if (G_spi_status.initialized) return ERR_OK;
    G_spi_transaction = (BSP_SPI_Transaction_t){0};
    G_spi_status = (BSP_SPI_Status_t){0};
    G_spi_recovering = false;
    (void)set_chip_select(BSP_SPI_TARGET_ACCEL, false);
    (void)set_chip_select(BSP_SPI_TARGET_GYRO, false);
    NVIC_ClearPendingIRQ(BMI088SPI_INST_INT_IRQN);
    NVIC_EnableIRQ(BMI088SPI_INST_INT_IRQN);
    G_spi_status.initialized = true;
    G_spi_status.last_error = ERR_OK;
    return ERR_OK;
}

int BSP_SPI_DeInit(void)
{
    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    if (G_spi_status.busy) (void)BSP_SPI_Abort();
    NVIC_DisableIRQ(BMI088SPI_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(BMI088SPI_INST_INT_IRQN);
    (void)set_chip_select(BSP_SPI_TARGET_ACCEL, false);
    (void)set_chip_select(BSP_SPI_TARGET_GYRO, false);
    G_spi_status.initialized = false;
    return ERR_OK;
}

int BSP_SPI_SelfTest(void)
{
    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    if (G_spi_status.busy || G_spi_recovering) return ERR_BUSY;
    if (!DL_SPI_isEnabled(BMI088SPI_INST)) return ERR_FAULT;
    return ERR_OK;
}

int BSP_SPI_TransferAsync(BSP_SPI_Target_t target, const uint8_t *tx_data,
                          uint8_t *rx_data, uint8_t length,
                          uint16_t timeout_ms)
{
    uint8_t drain[BSP_SPI_MAX_TRANSFER_SIZE];
    uint8_t index;
    int ret;

    if (tx_data == NULL) return ERR_PARAM;
    if ((target >= BSP_SPI_TARGET_COUNT) || (length == 0U) ||
        (length > BSP_SPI_MAX_TRANSFER_SIZE) || (timeout_ms == 0U) ||
        (timeout_ms > 65U)) {
        return ERR_RANGE;
    }
    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    if (G_spi_status.busy || G_spi_recovering) return ERR_BUSY;
    for (index = 0U; index < length; index++) {
        G_spi_transaction.tx_data[index] = tx_data[index];
        G_spi_transaction.rx_data[index] = 0U;
    }
    (void)DL_SPI_drainRXFIFO8(BMI088SPI_INST, drain,
                              BSP_SPI_MAX_TRANSFER_SIZE);
    G_spi_transaction.started_us =
        (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    G_spi_transaction.rx_output = rx_data;
    G_spi_transaction.timeout_us = (uint16_t)(timeout_ms * 1000U);
    G_spi_transaction.length = length;
    G_spi_transaction.target = target;
    G_spi_transaction.tx_done = false;
    G_spi_transaction.rx_done = false;
    ret = set_chip_select(target, true);
    if (ret != ERR_OK) return ret;
    DL_DMA_setSrcAddr(DMA, SPI_RX_DMA_CHAN_ID,
                      (uint32_t)&BMI088SPI_INST->RXDATA);
    DL_DMA_setDestAddr(DMA, SPI_RX_DMA_CHAN_ID,
                       (uint32_t)&G_spi_transaction.rx_data[0]);
    DL_DMA_setTransferSize(DMA, SPI_RX_DMA_CHAN_ID, length);
    DL_DMA_setSrcAddr(DMA, SPI_TX_DMA_CHAN_ID,
                      (uint32_t)&G_spi_transaction.tx_data[0]);
    DL_DMA_setDestAddr(DMA, SPI_TX_DMA_CHAN_ID,
                       (uint32_t)&BMI088SPI_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, SPI_TX_DMA_CHAN_ID, length);
    G_spi_status.busy = true;
    DL_DMA_enableChannel(DMA, SPI_RX_DMA_CHAN_ID);
    DL_DMA_enableChannel(DMA, SPI_TX_DMA_CHAN_ID);
    return ERR_OK;
}

int BSP_SPI_Service(void)
{
    uint16_t now_us;
    int ret;

    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    if (G_spi_recovering) {
        if (DL_SPI_isBusy(BMI088SPI_INST) ||
            (!DL_SPI_isTXFIFOEmpty(BMI088SPI_INST))) return ERR_BUSY;
        (void)DL_SPI_drainRXFIFO8(BMI088SPI_INST,
                                  G_spi_transaction.rx_data,
                                  BSP_SPI_MAX_TRANSFER_SIZE);
        G_spi_recovering = false;
        G_spi_status.recovering = false;
    }
    if (!G_spi_status.busy) return ERR_OK;
    if (G_spi_transaction.tx_done && G_spi_transaction.rx_done) {
        ret = copy_result();
        if (ret != ERR_OK) return release_bus(ret, true);
        G_spi_status.completed_count++;
        return release_bus(ERR_OK, false);
    }
    now_us = (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
    if ((uint16_t)(now_us - G_spi_transaction.started_us) >=
        G_spi_transaction.timeout_us) {
        G_spi_status.timeout_count++;
        return release_bus(ERR_TIMEOUT, true);
    }
    return ERR_BUSY;
}

int BSP_SPI_Abort(void)
{
    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    if (!G_spi_status.busy) return ERR_OK;
    G_spi_status.abort_count++;
    return release_bus(ERR_OK, true);
}

int BSP_SPI_GetStatus(BSP_SPI_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_spi_status.initialized) return ERR_NOT_INIT;
    *status = G_spi_status;
    return ERR_OK;
}

void BSP_SPI_IRQHandler(void)
{
    switch (DL_SPI_getPendingInterrupt(BMI088SPI_INST)) {
        case DL_SPI_IIDX_DMA_DONE_TX:
            G_spi_transaction.tx_done = true;
            break;
        case DL_SPI_IIDX_DMA_DONE_RX:
            G_spi_transaction.rx_done = true;
            break;
        default:
            break;
    }
}
