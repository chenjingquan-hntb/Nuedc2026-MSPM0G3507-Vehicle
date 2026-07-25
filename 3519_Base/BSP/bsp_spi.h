/**
 * @file    bsp_spi.h
 * @brief   DMA-driven SPI transaction owner for BMI088
 * @version 2.0
 * @date    2026-07-15
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_SPI_MAX_TRANSFER_SIZE 16U

typedef enum {
    BSP_SPI_TARGET_ACCEL = 0,
    BSP_SPI_TARGET_GYRO,
    BSP_SPI_TARGET_COUNT,
} BSP_SPI_Target_t;

typedef struct {
    bool initialized;
    bool busy;
    bool recovering;
    uint32_t completed_count;
    uint32_t timeout_count;
    uint32_t abort_count;
    int last_error;
} BSP_SPI_Status_t;

int BSP_SPI_Init(void);
int BSP_SPI_DeInit(void);
int BSP_SPI_SelfTest(void);
int BSP_SPI_TransferAsync(BSP_SPI_Target_t target, const uint8_t *tx_data,
                          uint8_t *rx_data, uint8_t length,
                          uint16_t timeout_ms);
int BSP_SPI_Service(void);
int BSP_SPI_Abort(void);
int BSP_SPI_GetStatus(BSP_SPI_Status_t *status);
void BSP_SPI_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SPI_H */
