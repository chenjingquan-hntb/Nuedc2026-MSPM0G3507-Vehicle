/**
 * @file    bsp_i2c.c
 * @brief   Non-blocking I2C controller implementation
 * @version 1.0
 * @date    2026-07-13
 */

#include "bsp_i2c.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define BSP_I2C_MAX_ADDRESS       0x7FU
#define BSP_I2C_MAX_TRANSFER_SIZE 0x0FFFU
#define BSP_I2C_BASE_INTERRUPTS   \
    (DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | \
     DL_I2C_INTERRUPT_CONTROLLER_NACK | \
     DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST)
#define BSP_I2C_ALL_INTERRUPTS    \
    (BSP_I2C_BASE_INTERRUPTS | \
     DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER)

typedef enum {
    BSP_I2C_STATE_IDLE = 0,
    BSP_I2C_STATE_BUSY,
    BSP_I2C_STATE_COMPLETE,
    BSP_I2C_STATE_NACK,
    BSP_I2C_STATE_FAULT,
} BspI2C_State_t;

static bool G_i2c_initialized = false;
static volatile BspI2C_State_t G_i2c_state = BSP_I2C_STATE_IDLE;
static const uint8_t *volatile G_i2c_tx_data = NULL;
static volatile uint16_t G_i2c_tx_length = 0U;
static volatile uint16_t G_i2c_tx_count = 0U;
static BSP_I2C_Owner_t G_i2c_owner = BSP_I2C_OWNER_COUNT;
static uint16_t G_i2c_started_us;
static uint16_t G_i2c_timeout_us;

static int reset_context(void)
{
    G_i2c_tx_data = NULL;
    G_i2c_tx_length = 0U;
    G_i2c_tx_count = 0U;
    G_i2c_owner = BSP_I2C_OWNER_COUNT;
    G_i2c_started_us = 0U;
    G_i2c_timeout_us = 0U;
    G_i2c_state = BSP_I2C_STATE_IDLE;
    return ERR_OK;
}

static int reset_hardware(void)
{
    DL_I2C_disableInterrupt(OLEDI2C_INST,
                            DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_resetControllerTransfer(OLEDI2C_INST);
    DL_I2C_flushControllerTXFIFO(OLEDI2C_INST);
    DL_I2C_clearInterruptStatus(OLEDI2C_INST, BSP_I2C_ALL_INTERRUPTS);
    return ERR_OK;
}

static int consume_terminal_result(int result)
{
    bool irq_enabled;
    int reset_result;

    irq_enabled = (NVIC_GetEnableIRQ(OLEDI2C_INST_INT_IRQN) != 0U);
    NVIC_DisableIRQ(OLEDI2C_INST_INT_IRQN);
    if (result != ERR_OK) {
        reset_result = reset_hardware();
        if (reset_result != ERR_OK) {
            if (irq_enabled) NVIC_EnableIRQ(OLEDI2C_INST_INT_IRQN);
            return reset_result;
        }
    }
    NVIC_ClearPendingIRQ(OLEDI2C_INST_INT_IRQN);
    reset_result = reset_context();
    if (irq_enabled) NVIC_EnableIRQ(OLEDI2C_INST_INT_IRQN);
    if (reset_result != ERR_OK) return reset_result;
    return result;
}

int BSP_I2C_Init(void)
{
    if (G_i2c_initialized) return ERR_BUSY;

    (void)reset_hardware();
    (void)reset_context();
    DL_I2C_enableController(OLEDI2C_INST);
    DL_I2C_enableInterrupt(OLEDI2C_INST, BSP_I2C_BASE_INTERRUPTS);
    NVIC_ClearPendingIRQ(OLEDI2C_INST_INT_IRQN);
    NVIC_EnableIRQ(OLEDI2C_INST_INT_IRQN);
    G_i2c_initialized = true;
    return ERR_OK;
}

int BSP_I2C_DeInit(void)
{
    int ret;

    if (!G_i2c_initialized) return ERR_NOT_INIT;

    NVIC_DisableIRQ(OLEDI2C_INST_INT_IRQN);
    ret = reset_hardware();
    if (ret != ERR_OK) return ret;
    NVIC_ClearPendingIRQ(OLEDI2C_INST_INT_IRQN);
    DL_I2C_disableInterrupt(OLEDI2C_INST, BSP_I2C_ALL_INTERRUPTS);
    DL_I2C_disableController(OLEDI2C_INST);
    G_i2c_initialized = false;
    return reset_context();
}

int BSP_I2C_SelfTest(void)
{
    uint32_t status;

    if (!G_i2c_initialized) return ERR_NOT_INIT;
    if (G_i2c_state != BSP_I2C_STATE_IDLE) return ERR_BUSY;

    status = DL_I2C_getControllerStatus(OLEDI2C_INST);
    if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0U) return ERR_FAULT;
    if ((status & (DL_I2C_CONTROLLER_STATUS_BUSY |
                   DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U) {
        return ERR_BUSY;
    }
    if (!DL_I2C_isControllerEnabled(OLEDI2C_INST)) return ERR_FAULT;
    return ERR_OK;
}

int BSP_I2C_WriteAsync(BSP_I2C_Owner_t owner, uint8_t address,
                       const uint8_t *data, uint16_t length,
                       uint16_t timeout_ms)
{
    uint32_t status;
    if (data == NULL) return ERR_PARAM;
    if ((owner >= BSP_I2C_OWNER_COUNT) ||
        (address > BSP_I2C_MAX_ADDRESS) || (length == 0U) ||
        (length > BSP_I2C_MAX_TRANSFER_SIZE) || (timeout_ms == 0U) ||
        (timeout_ms > 65U)) {
        return ERR_RANGE;
    }
    if (!G_i2c_initialized) return ERR_NOT_INIT;
    if (G_i2c_state != BSP_I2C_STATE_IDLE) return ERR_BUSY;

    status = DL_I2C_getControllerStatus(OLEDI2C_INST);
    if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0U) return ERR_FAULT;
    if ((status & DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) return ERR_BUSY;
    G_i2c_started_us =
        (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);

    DL_I2C_flushControllerTXFIFO(OLEDI2C_INST);
    G_i2c_tx_data = data;
    G_i2c_tx_length = length;
    G_i2c_tx_count = DL_I2C_fillControllerTXFIFO(
        OLEDI2C_INST, data, length);
    G_i2c_owner = owner;
    G_i2c_timeout_us = (uint16_t)(timeout_ms * 1000U);
    G_i2c_state = BSP_I2C_STATE_BUSY;

    if (G_i2c_tx_count < G_i2c_tx_length) {
        DL_I2C_enableInterrupt(OLEDI2C_INST,
                               DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    }
    DL_I2C_startControllerTransfer(OLEDI2C_INST, address,
        DL_I2C_CONTROLLER_DIRECTION_TX, length);
    return ERR_OK;
}

int BSP_I2C_GetResult(BSP_I2C_Owner_t owner)
{
    BspI2C_State_t state;
    uint16_t now_us;
    int ret;

    if (owner >= BSP_I2C_OWNER_COUNT) return ERR_RANGE;
    if (!G_i2c_initialized) return ERR_NOT_INIT;
    if ((G_i2c_state != BSP_I2C_STATE_IDLE) &&
        (owner != G_i2c_owner)) return ERR_BUSY;

    state = G_i2c_state;
    if (state == BSP_I2C_STATE_BUSY) {
        now_us = (uint16_t)DL_TimerG_getTimerCount(PROFILER_US_INST);
        if ((uint16_t)(now_us - G_i2c_started_us) < G_i2c_timeout_us) {
            return ERR_BUSY;
        }
        ret = BSP_I2C_Abort(owner);
        return (ret == ERR_OK) ? ERR_TIMEOUT : ret;
    }
    if (state == BSP_I2C_STATE_COMPLETE) {
        return consume_terminal_result(ERR_OK);
    }
    if (state == BSP_I2C_STATE_NACK) {
        return consume_terminal_result(ERR_NACK);
    }
    if (state == BSP_I2C_STATE_FAULT) {
        return consume_terminal_result(ERR_FAULT);
    }
    return ERR_OK;
}

int BSP_I2C_Abort(BSP_I2C_Owner_t owner)
{
    bool irq_enabled;
    int ret;

    if (owner >= BSP_I2C_OWNER_COUNT) return ERR_RANGE;
    if (!G_i2c_initialized) return ERR_NOT_INIT;
    if ((G_i2c_state != BSP_I2C_STATE_IDLE) &&
        (owner != G_i2c_owner)) return ERR_BUSY;

    irq_enabled = (NVIC_GetEnableIRQ(OLEDI2C_INST_INT_IRQN) != 0U);
    NVIC_DisableIRQ(OLEDI2C_INST_INT_IRQN);
    ret = reset_hardware();
    NVIC_ClearPendingIRQ(OLEDI2C_INST_INT_IRQN);
    if (ret == ERR_OK) ret = reset_context();
    if (irq_enabled) NVIC_EnableIRQ(OLEDI2C_INST_INT_IRQN);
    return ret;
}

void BSP_I2C_IRQHandler(void)
{
    uint16_t written;

    switch (DL_I2C_getPendingInterrupt(OLEDI2C_INST)) {
        case DL_I2C_IIDX_CONTROLLER_TXFIFO_TRIGGER:
            if ((G_i2c_state == BSP_I2C_STATE_BUSY) &&
                (G_i2c_tx_count < G_i2c_tx_length)) {
                written = DL_I2C_fillControllerTXFIFO(OLEDI2C_INST,
                    &G_i2c_tx_data[G_i2c_tx_count],
                    (uint16_t)(G_i2c_tx_length - G_i2c_tx_count));
                G_i2c_tx_count = (uint16_t)(G_i2c_tx_count + written);
            }
            if (G_i2c_tx_count >= G_i2c_tx_length) {
                DL_I2C_disableInterrupt(OLEDI2C_INST,
                    DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            }
            break;
        case DL_I2C_IIDX_CONTROLLER_TX_DONE:
            DL_I2C_disableInterrupt(OLEDI2C_INST,
                DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            G_i2c_state = BSP_I2C_STATE_COMPLETE;
            break;
        case DL_I2C_IIDX_CONTROLLER_NACK:
            DL_I2C_disableInterrupt(OLEDI2C_INST,
                DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            G_i2c_state = BSP_I2C_STATE_NACK;
            break;
        case DL_I2C_IIDX_CONTROLLER_ARBITRATION_LOST:
            DL_I2C_disableInterrupt(OLEDI2C_INST,
                DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            G_i2c_state = BSP_I2C_STATE_FAULT;
            break;
        default:
            break;
    }
}
