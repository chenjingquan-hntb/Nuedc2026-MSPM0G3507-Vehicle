/**
 * @file    bsp_can.c
 * @brief   Non-blocking Classic CAN implementation
 * @version 1.0
 * @date    2026-07-13
 */

#include "bsp_can.h"

#include <stddef.h>
#include <string.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define BSP_CAN_TX_QUEUE_SIZE 8U
#define BSP_CAN_RX_QUEUE_SIZE 8U
#define BSP_CAN_TX_SERVICE_LIMIT 4U
#define BSP_CAN_RX_SERVICE_LIMIT 8U
#define BSP_CAN_ERROR_INTERRUPTS \
    (DL_MCAN_INTERRUPT_BO | DL_MCAN_INTERRUPT_EP | \
     DL_MCAN_INTERRUPT_EW | DL_MCAN_INTERRUPT_MRAF | \
     DL_MCAN_INTERRUPT_WDI)

typedef struct {
    BSP_CAN_Frame_t frames[BSP_CAN_TX_QUEUE_SIZE];
    uint8_t read_index;
    uint8_t write_index;
    uint8_t count;
} BspCAN_TxQueue_t;

typedef struct {
    BSP_CAN_Frame_t frames[BSP_CAN_RX_QUEUE_SIZE];
    uint8_t read_index;
    uint8_t write_index;
    uint8_t count;
} BspCAN_RxQueue_t;

static bool G_can_initialized = false;
static volatile uint32_t G_can_interrupt_status = 0U;
static uint32_t G_can_tx_active_mask = 0U;
static BspCAN_TxQueue_t G_can_tx_queue;
static BspCAN_RxQueue_t G_can_rx_queue;
static BSP_CAN_Status_t G_can_status;

static int reset_context(void)
{
    (void)memset(&G_can_tx_queue, 0, sizeof(G_can_tx_queue));
    (void)memset(&G_can_rx_queue, 0, sizeof(G_can_rx_queue));
    (void)memset(&G_can_status, 0, sizeof(G_can_status));
    G_can_interrupt_status = 0U;
    G_can_tx_active_mask = 0U;
    return ERR_OK;
}

static int update_protocol_status(void)
{
    DL_MCAN_ProtocolStatus protocol_status;
    DL_MCAN_ErrCntStatus error_counters;

    /* Reading Protocol Status resets LEC to NO_CHANGE. Persist the most recent
     * real error so the menu can still diagnose an intermittent bus fault. */
    DL_MCAN_getProtocolStatus(CAN0_INST, &protocol_status);
    DL_MCAN_getErrCounters(CAN0_INST, &error_counters);

    G_can_status.bus_off = (protocol_status.busOffStatus != 0U);
    G_can_status.error_passive = (protocol_status.errPassive != 0U);
    G_can_status.warning = (protocol_status.warningStatus != 0U);
    G_can_status.activity = (uint8_t)protocol_status.act;
    G_can_status.tx_error_count =
        (uint8_t)error_counters.transErrLogCnt;
    G_can_status.rx_error_count = (uint8_t)error_counters.recErrCnt;
    G_can_status.error_log_count =
        (uint8_t)error_counters.canErrLogCnt;

    if ((protocol_status.lastErrCode != DL_MCAN_ERR_CODE_NO_ERROR) &&
        (protocol_status.lastErrCode != DL_MCAN_ERR_CODE_NO_CHANGE)) {
        G_can_status.last_error_code =
            (uint8_t)protocol_status.lastErrCode;
        G_can_status.protocol_error_count++;
    }

    if (G_can_status.bus_off) return ERR_COMM_LOST;
    return ERR_OK;
}

static int queue_received_frame(const DL_MCAN_RxBufElement *rx_element)
{
    BSP_CAN_Frame_t *frame;

    if ((rx_element->xtd != 0U) || (rx_element->rtr != 0U) ||
        (rx_element->fdf != 0U) || (rx_element->brs != 0U) ||
        (rx_element->dlc > BSP_CAN_DATA_MAX_LENGTH)) {
        G_can_status.rejected_frame_count++;
        return ERR_COMM_PARSE;
    }
    if (G_can_rx_queue.count >= BSP_CAN_RX_QUEUE_SIZE) {
        G_can_status.rx_overflow_count++;
        return ERR_BUSY;
    }
    frame = &G_can_rx_queue.frames[G_can_rx_queue.write_index];
    frame->id = (uint16_t)((rx_element->id >> 18U) & BSP_CAN_STANDARD_ID_MAX);
    frame->length = (uint8_t)rx_element->dlc;
    (void)memcpy(frame->data, rx_element->data, frame->length);
    G_can_rx_queue.write_index =
        (uint8_t)((G_can_rx_queue.write_index + 1U) % BSP_CAN_RX_QUEUE_SIZE);
    G_can_rx_queue.count++;
    G_can_status.rx_count++;
    return ERR_OK;
}

static int service_receive(void)
{
    DL_MCAN_RxFIFOStatus fifo_status = {.num = DL_MCAN_RX_FIFO_NUM_0};
    DL_MCAN_RxBufElement rx_element;
    uint8_t processed = 0U;

    DL_MCAN_getRxFIFOStatus(CAN0_INST, &fifo_status);
    if (fifo_status.msgLost != 0U) G_can_status.rx_overflow_count++;
    while ((fifo_status.fillLvl > 0U) &&
           (processed < BSP_CAN_RX_SERVICE_LIMIT)) {
        (void)memset(&rx_element, 0, sizeof(rx_element));
        DL_MCAN_readMsgRam(CAN0_INST, DL_MCAN_MEM_TYPE_FIFO, 0U,
                           fifo_status.num, &rx_element);
        (void)queue_received_frame(&rx_element);
        if (DL_MCAN_writeRxFIFOAck(CAN0_INST, fifo_status.num,
                                   fifo_status.getIdx) != 0) return ERR_FAULT;
        processed++;
        DL_MCAN_getRxFIFOStatus(CAN0_INST, &fifo_status);
    }
    G_can_status.rx_pending = G_can_rx_queue.count;
    return ERR_OK;
}

static int write_transmit_element(const BSP_CAN_Frame_t *frame,
                                  uint32_t put_index)
{
    DL_MCAN_TxBufElement tx_element;

    (void)memset(&tx_element, 0, sizeof(tx_element));
    tx_element.id = ((uint32_t)frame->id << 18U);
    tx_element.dlc = frame->length;
    (void)memcpy(tx_element.data, frame->data, frame->length);
    DL_MCAN_writeMsgRam(CAN0_INST, DL_MCAN_MEM_TYPE_BUF, put_index,
                        &tx_element);
    if (DL_MCAN_TXBufTransIntrEnable(CAN0_INST, put_index, true) != 0) {
        return ERR_FAULT;
    }
    if (DL_MCAN_TXBufAddReq(CAN0_INST, put_index) != 0) return ERR_FAULT;
    G_can_tx_active_mask |= ((uint32_t)1U << put_index);
    return ERR_OK;
}

static int count_completed_transmissions(void)
{
    uint32_t completed;

    completed = DL_MCAN_getTxBufTransmissionStatus(CAN0_INST) &
                G_can_tx_active_mask;
    while (completed != 0U) {
        G_can_status.tx_count++;
        completed &= (completed - 1U);
    }
    G_can_tx_active_mask &=
        ~DL_MCAN_getTxBufTransmissionStatus(CAN0_INST);
    return ERR_OK;
}

static int begin_bus_off_recovery(void)
{
    uint32_t active_mask = G_can_tx_active_mask;
    uint8_t buffer_index = 0U;

    if (!G_can_status.recovering) G_can_status.bus_off_count++;
    G_can_status.recovering = true;
    G_can_tx_queue.read_index = 0U;
    G_can_tx_queue.write_index = 0U;
    G_can_tx_queue.count = 0U;
    G_can_status.tx_pending = 0U;
    while ((active_mask != 0U) && (buffer_index < 32U)) {
        if ((active_mask & 1U) != 0U) {
            (void)DL_MCAN_txBufCancellationReq(CAN0_INST, buffer_index);
        }
        active_mask >>= 1U;
        buffer_index++;
    }
    G_can_tx_active_mask = 0U;
    DL_MCAN_setOpMode(CAN0_INST, DL_MCAN_OPERATION_MODE_NORMAL);
    return ERR_COMM_LOST;
}

static int service_recovery(void)
{
    int ret = update_protocol_status();

    if (G_can_status.bus_off) return begin_bus_off_recovery();
    if (G_can_status.recovering) {
        if (DL_MCAN_getOpMode(CAN0_INST) != DL_MCAN_OPERATION_MODE_NORMAL) {
            DL_MCAN_setOpMode(CAN0_INST, DL_MCAN_OPERATION_MODE_NORMAL);
            return ERR_COMM_LOST;
        }
        G_can_status.recovering = false;
        G_can_status.recovered_count++;
    }
    return ret;
}

static int service_transmit(void)
{
    DL_MCAN_TxFIFOStatus fifo_status;
    BSP_CAN_Frame_t *frame;
    uint8_t processed = 0U;
    int ret;

    DL_MCAN_getTxFIFOQueStatus(CAN0_INST, &fifo_status);
    while ((G_can_tx_queue.count > 0U) && (fifo_status.fifoFull == 0U) &&
           (processed < BSP_CAN_TX_SERVICE_LIMIT)) {
        frame = &G_can_tx_queue.frames[G_can_tx_queue.read_index];
        ret = write_transmit_element(frame, fifo_status.putIdx);
        if (ret != ERR_OK) return ret;
        G_can_tx_queue.read_index =
            (uint8_t)((G_can_tx_queue.read_index + 1U) % BSP_CAN_TX_QUEUE_SIZE);
        G_can_tx_queue.count--;
        processed++;
        DL_MCAN_getTxFIFOQueStatus(CAN0_INST, &fifo_status);
    }
    G_can_status.tx_pending = G_can_tx_queue.count;
    return ERR_OK;
}

int BSP_CAN_Init(void)
{
    int ret;

    if (G_can_initialized) return ERR_BUSY;

    ret = reset_context();
    if (ret != ERR_OK) return ret;
    DL_MCAN_enableIntrLine(CAN0_INST, DL_MCAN_INTR_LINE_NUM_0, true);
    DL_MCAN_setOpMode(CAN0_INST, DL_MCAN_OPERATION_MODE_NORMAL);
    if (DL_MCAN_getOpMode(CAN0_INST) != DL_MCAN_OPERATION_MODE_NORMAL) return ERR_BUSY;
    DL_MCAN_clearIntrStatus(CAN0_INST, CAN0_INST_MCAN_INTERRUPTS,
                            DL_MCAN_INTR_SRC_MCAN_LINE_0);
    NVIC_ClearPendingIRQ(CAN0_INST_INT_IRQN);
    NVIC_EnableIRQ(CAN0_INST_INT_IRQN);
    G_can_initialized = true;
    G_can_status.initialized = true;
    ret = update_protocol_status();
    if (ret != ERR_OK) {
        G_can_initialized = false;
        (void)reset_context();
    }
    return ret;
}

int BSP_CAN_DeInit(void)
{
    if (!G_can_initialized) return ERR_NOT_INIT;

    NVIC_DisableIRQ(CAN0_INST_INT_IRQN);
    DL_MCAN_enableIntrLine(CAN0_INST, DL_MCAN_INTR_LINE_NUM_0, false);
    DL_MCAN_setOpMode(CAN0_INST, DL_MCAN_OPERATION_MODE_SW_INIT);
    G_can_initialized = false;
    return reset_context();
}

int BSP_CAN_SelfTest(void)
{
    if (!G_can_initialized) return ERR_NOT_INIT;
    if (DL_MCAN_getOpMode(CAN0_INST) != DL_MCAN_OPERATION_MODE_NORMAL) {
        return ERR_FAULT;
    }
    return update_protocol_status();
}

int BSP_CAN_SendAsync(const BSP_CAN_Frame_t *frame)
{
    if (frame == NULL) return ERR_PARAM;
    if ((frame->id > BSP_CAN_STANDARD_ID_MAX) ||
        (frame->length > BSP_CAN_DATA_MAX_LENGTH)) return ERR_RANGE;
    if (!G_can_initialized) return ERR_NOT_INIT;
    if (G_can_status.bus_off) return ERR_COMM_LOST;
    /* Error-passive is recoverable only if the controller is allowed to keep
     * transmitting. This is especially important when the actuator powers up
     * later than the MCU: a valid frame must remain possible so it can be ACKed
     * and bring the transmit error counter back down. */
    if (G_can_status.recovering) return ERR_BUSY;
    if (G_can_tx_queue.count >= BSP_CAN_TX_QUEUE_SIZE) {
        G_can_status.tx_overflow_count++;
        return ERR_BUSY;
    }

    G_can_tx_queue.frames[G_can_tx_queue.write_index] = *frame;
    G_can_tx_queue.write_index =
        (uint8_t)((G_can_tx_queue.write_index + 1U) % BSP_CAN_TX_QUEUE_SIZE);
    G_can_tx_queue.count++;
    G_can_status.tx_pending = G_can_tx_queue.count;
    return ERR_OK;
}

int BSP_CAN_Receive(BSP_CAN_Frame_t *frame)
{
    if (frame == NULL) return ERR_PARAM;
    if (!G_can_initialized) return ERR_NOT_INIT;
    if (G_can_rx_queue.count == 0U) return ERR_NOT_FOUND;

    *frame = G_can_rx_queue.frames[G_can_rx_queue.read_index];
    G_can_rx_queue.read_index =
        (uint8_t)((G_can_rx_queue.read_index + 1U) % BSP_CAN_RX_QUEUE_SIZE);
    G_can_rx_queue.count--;
    G_can_status.rx_pending = G_can_rx_queue.count;
    return ERR_OK;
}

int BSP_CAN_Service(void)
{
    uint32_t interrupt_status;
    int ret;

    if (!G_can_initialized) return ERR_NOT_INIT;

    bool interrupt_enabled = (NVIC_GetEnableIRQ(CAN0_INST_INT_IRQN) != 0U);

    NVIC_DisableIRQ(CAN0_INST_INT_IRQN);
    interrupt_status = G_can_interrupt_status;
    G_can_interrupt_status = 0U;
    if (interrupt_enabled) NVIC_EnableIRQ(CAN0_INST_INT_IRQN);
    ret = count_completed_transmissions();
    if (ret != ERR_OK) return ret;
    if ((interrupt_status & DL_MCAN_INTERRUPT_RF0L) != 0U) {
        G_can_status.rx_overflow_count++;
    }
    if ((interrupt_status & BSP_CAN_ERROR_INTERRUPTS) != 0U) {
        ret = service_recovery();
        if (ret != ERR_OK) return ret;
        if ((interrupt_status & (DL_MCAN_INTERRUPT_MRAF |
                                 DL_MCAN_INTERRUPT_WDI)) != 0U) return ERR_FAULT;
    }
    ret = service_recovery();
    if (ret != ERR_OK) return ret;
    ret = service_receive();
    if (ret != ERR_OK) return ret;
    return service_transmit();
}

int BSP_CAN_GetStatus(BSP_CAN_Status_t *status)
{
    int ret;

    if (status == NULL) return ERR_PARAM;
    if (!G_can_initialized) return ERR_NOT_INIT;

    ret = update_protocol_status();
    *status = G_can_status;
    return ret;
}

void BSP_CAN_IRQHandler(void)
{
    uint32_t interrupt_status;

    if (DL_MCAN_getPendingInterrupt(CAN0_INST) == DL_MCAN_IIDX_LINE0) {
        interrupt_status = DL_MCAN_getIntrStatus(CAN0_INST);
        G_can_interrupt_status |= interrupt_status;
        DL_MCAN_clearIntrStatus(CAN0_INST, interrupt_status,
                                DL_MCAN_INTR_SRC_MCAN_LINE_0);
    }
}
