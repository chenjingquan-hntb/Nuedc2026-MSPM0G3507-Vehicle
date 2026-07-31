/**
 * @file    bsp_can.h
 * @brief   Non-blocking Classic CAN abstraction for QD4310 communication
 * @version 1.0
 * @date    2026-07-13
 *
 * @dependency DriverLib MCAN and SysConfig CAN0
 * @used_by App and communication modules
 * @hardware CANFD0 on PA12 (TX) and PA13 (RX)
 *
 * @note    Supports only 11-bit Classic CAN data frames with 0 to 8 bytes.
 * @warning This layer does not define QD4310 command payloads.
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_CAN_STANDARD_ID_MAX 0x07FFU
#define BSP_CAN_DATA_MAX_LENGTH 8U

typedef struct {
    uint16_t id;
    uint8_t length;
    uint8_t data[BSP_CAN_DATA_MAX_LENGTH];
} BSP_CAN_Frame_t;

typedef struct {
    bool initialized;
    bool bus_off;
    bool recovering;
    bool error_passive;
    bool warning;
    uint8_t last_error_code;
    uint8_t activity;
    uint8_t tx_error_count;
    uint8_t rx_error_count;
    uint8_t error_log_count;
    uint8_t tx_pending;
    uint8_t rx_pending;
    uint32_t tx_count;
    uint32_t rx_count;
    uint32_t tx_overflow_count;
    uint32_t rx_overflow_count;
    uint32_t rejected_frame_count;
    uint32_t protocol_error_count;
    uint32_t bus_off_count;
    uint32_t recovered_count;
} BSP_CAN_Status_t;

/** @brief Initialize CAN queues, status, and the MCAN interrupt. */
int BSP_CAN_Init(void);

/** @brief Stop CAN interrupts and return the controller to init mode. */
int BSP_CAN_DeInit(void);

/** @brief Verify controller mode and protocol error state. */
int BSP_CAN_SelfTest(void);

/**
 * @brief Queue one standard Classic CAN data frame for transmission.
 * @param frame Stable input frame copied before return.
 * @retval ERR_OK Frame queued.
 * @retval ERR_PARAM frame is NULL.
 * @retval ERR_RANGE Identifier or payload length is invalid.
 * @retval ERR_NOT_INIT CAN BSP is not initialized.
 * @retval ERR_BUSY Software transmit queue is full.
 * @retval ERR_COMM_LOST Controller is bus-off.
 */
int BSP_CAN_SendAsync(const BSP_CAN_Frame_t *frame);

/**
 * @brief Read one received standard Classic CAN data frame.
 * @param frame Output frame.
 * @retval ERR_OK One frame returned.
 * @retval ERR_PARAM frame is NULL.
 * @retval ERR_NOT_INIT CAN BSP is not initialized.
 * @retval ERR_NOT_FOUND No frame is available.
 */
int BSP_CAN_Receive(BSP_CAN_Frame_t *frame);

/** @brief Service bounded MCAN receive and transmit work. */
int BSP_CAN_Service(void);

/** @brief Copy current CAN state and counters. */
int BSP_CAN_GetStatus(BSP_CAN_Status_t *status);

/** @brief Capture CAN interrupt state for deferred service. */
void BSP_CAN_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
